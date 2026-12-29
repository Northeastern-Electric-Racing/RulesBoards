use cangen::ToCanFrame;
use defmt::warn;
use embassy_stm32::{
    Peri, PeripheralType, Peripherals,
    adc::{Adc, AdcChannel, RingBufferedAdc, SampleTime},
    bind_interrupts, pac, peripherals,
};
use embassy_time::{Duration, Ticker};
use uom::si::{
    electric_current::ampere,
    electric_potential::volt,
    f32::{ElectricCurrent, ElectricPotential},
};

use crate::can;

bind_interrupts!(struct Irqs {
    ADC1 => embassy_stm32::adc::InterruptHandler<peripherals::ADC1>;
    GPDMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH1>;
});

// uom's Quantity::new() is not a const fn, so the centers are stored as plain volts here and
// wrapped in ElectricPotential at the call site.
struct LfiuConstants {
    // Sensitivity in V/A, in the same voltage domain adc_to_voltage() returns
    pub ratio_low: f32,
    pub ratio_high: f32,
    // Zero-current voltage in volts, in the same voltage domain adc_to_voltage() returns
    pub center_low: f32,
    pub center_high: f32,
}
// TODO: placeholder values, calibrate on the board
const LFIU_CONSTANTS: LfiuConstants = LfiuConstants {
    ratio_low: 1.0,
    ratio_high: 1.0,
    center_low: 1.0,
    center_high: 1.0,
};

// Note for reviewer: verify that these are the correct inputs and outputs for bspd
pub struct BspdResources {
    pub adc: Peri<'static, peripherals::ADC1>,
    pub dma: Peri<'static, peripherals::GPDMA1_CH1>,
    pub integrity: Peri<'static, peripherals::PC14>,
    pub trigger: Peri<'static, peripherals::PC15>,
    pub window_max: Peri<'static, peripherals::PB0>,
    pub window_min: Peri<'static, peripherals::PB1>,
    pub threshold: Peri<'static, peripherals::PA7>,
    pub low_current: Peri<'static, peripherals::PA6>,
    pub high_current: Peri<'static, peripherals::PA5>,
}

#[derive(Debug)]
pub struct BspdAdcReadings {
    window_max: ElectricPotential,
    window_min: ElectricPotential,
    threshold: ElectricPotential,
    low_raw: u16,
    high_raw: u16,
}

// Each half-buffer read must hold a whole number of NUM_ADCS-channel sweeps.
const DMA_BUF_LEN: usize = 120;
const NUM_ADCS: usize = 2;

const BSPD_PERIOD: Duration = Duration::from_millis(100);

struct Adcs<'d> {
    // There are 2 adcs but only one is needed
    adc: RingBufferedAdc<'d, pac::adc::Adc>,
}

impl<'d> Adcs<'d> {
    pub fn new(mut r: BspdResources, buf: &'d mut [u16; DMA_BUF_LEN]) -> Self {
        let mut adc: RingBufferedAdc<'d, pac::adc::Adc> = Adc::new(r.adc, Irqs, Default::default())
            .into_ring_buffered(
                r.dma,
                buf,
                Irqs,
                [
                    // The ADC runs at a clock speed of 200MHZ
                    (r.window_max.reborrow_adc(), SampleTime::Cycles125),
                    (r.window_min.reborrow_adc(), SampleTime::Cycles125),
                    (r.threshold.reborrow_adc(), SampleTime::Cycles125),
                    (r.low_current.reborrow_adc(), SampleTime::Cycles125),
                    (r.high_current.reborrow_adc(), SampleTime::Cycles125),
                ]
                .into_iter(),
                None,
            );

        // Keep reads on sweep boundaries so index 0 is always low_current
        adc.set_alignment(NUM_ADCS);
        adc.start();
        Adcs { adc: adc }
    }
    pub async fn read(&mut self) -> Option<BspdAdcReadings> {
        let mut readings: [u16; DMA_BUF_LEN / 2] = [0u16; DMA_BUF_LEN / 2];
        let n = self.adc.read_latest(&mut readings);
        if n > 0 {
            Some(BspdAdcReadings::from(&readings[..n]))
        } else {
            None
        }
    }
}

impl From<&[u16]> for BspdAdcReadings {
    fn from(value: &[u16]) -> Self {
        // Go through the ADC buffer and average each field
        let sweeps = value.chunks_exact(NUM_ADCS);
        let count = sweeps.len() as u32;
        let mut sums = [0u32; NUM_ADCS];
        for sweep in sweeps {
            for (sum, v) in sums.iter_mut().zip(sweep) {
                *sum += u32::from(*v);
            }
        }
        let avg = |i: usize| (if count != 0 { sums[i] / count } else { 0 }) as u16;

        // Indices follow the regular sequence order in Adcs::new()

        BspdAdcReadings {
            window_max: ElectricPotential::new::<volt>(avg(0) as f32),
            window_min: ElectricPotential::new::<volt>(avg(1) as f32),
            threshold: ElectricPotential::new::<volt>(avg(2) as f32),
            low_raw: avg(3),
            high_raw: avg(4),
        }
    }
}

// LFIU data gets sent as a raw ADC value but represents a voltage value which represents a current
// value
// This goes from adc->voltage where 0<= voltage 0<=5
fn adc_to_voltage(adc: f32) -> ElectricPotential {
    // 3.3 b/c VREF=3V3; 4095 b/c ADC conversion
    ElectricPotential::new::<volt>(adc * 3.3 / 4095.0)
}

// Constructs the current field of a BSPD can frame given the raw ADC
fn adc_to_current(adc: f32, center: ElectricPotential, ratio: f32) -> ElectricCurrent {
    ElectricCurrent::new::<ampere>((adc_to_voltage(adc) - center).get::<volt>() / ratio)
}

#[embassy_executor::task]
pub async fn bspd_task(r: BspdResources) -> ! {
    let mut ticker = Ticker::every(BSPD_PERIOD);
    let mut buf: [u16; DMA_BUF_LEN] = [0; DMA_BUF_LEN];
    let mut adcs = Adcs::new(r, &mut buf);
    loop {
        ticker.next().await;

        if let Some(readings) = adcs.read().await {
            // function is known.
            let low = readings.low_raw as f32;
            let high = readings.high_raw as f32;
            can::OUTGOING
                .send(
                    cangen::LfiuLowCurrentAdcReadings::new()
                        .with_raw(readings.low_raw)
                        .with_voltage(adc_to_voltage(low).get::<volt>())
                        .with_current(
                            adc_to_current(
                                low,
                                ElectricPotential::new::<volt>(LFIU_CONSTANTS.center_low),
                                LFIU_CONSTANTS.ratio_low,
                            )
                            .get::<ampere>(),
                        )
                        .to_can_frame(),
                )
                .await;
            can::OUTGOING
                .send(
                    cangen::LfiuHighCurrentAdcReadings::new()
                        .with_raw(readings.high_raw)
                        .with_voltage(adc_to_voltage(high).get::<volt>())
                        .with_current(
                            adc_to_current(
                                high,
                                ElectricPotential::new::<volt>(LFIU_CONSTANTS.center_high),
                                LFIU_CONSTANTS.ratio_high,
                            )
                            .get::<ampere>(),
                        )
                        .to_can_frame(),
                )
                .await;
            can::OUTGOING
                .send(
                    cangen::BrakeWindows::new()
                        .with_window_min(readings.window_min.get::<volt>())
                        .with_window_max(readings.window_max.get::<volt>())
                        .with_threshold(readings.threshold.get::<volt>())
                        .to_can_frame(),
                )
                .await;
        }
    }
}
