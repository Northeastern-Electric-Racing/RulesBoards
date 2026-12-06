use cangen::ToCanFrame;
use defmt::warn;
use embassy_stm32::{
    Peri, PeripheralType, Peripherals,
    adc::{Adc, AdcChannel, RingBufferedAdc, SampleTime},
    bind_interrupts, pac, peripherals,
};
use embassy_time::{Duration, Ticker};
use uom::si::{electric_potential::volt, f32::ElectricPotential};

use crate::can;

bind_interrupts!(struct Irqs {
    ADC1 => embassy_stm32::adc::InterruptHandler<peripherals::ADC1>;
    GPDMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH1>;
});

// Note for reviewer: verify that these are the correct inputs and outputs for bspd
pub struct BspdResources {
    pub adc: Peri<'static, peripherals::ADC1>,
    pub dma: Peri<'static, peripherals::GPDMA1_CH1>,
    pub integrity: Peri<'static, peripherals::PC14>,
    pub trigger: Peri<'static, peripherals::PC15>,
    // pub window_max: Peri<'static, peripherals::PB0>,
    // pub window_min: Peri<'static, peripherals::PB1>,
    // pub threshold: Peri<'static, peripherals::PA7>,
    pub low_current: Peri<'static, peripherals::PA6>,
    pub high_current: Peri<'static, peripherals::PA5>,
}

#[derive(Debug)]
pub struct BspdAdcReadings {
    // window_max: ElectricPotential,
    // window_min: ElectricPotential,
    // threshold: ElectricPotential,
    low_voltage: ElectricPotential,
    high_voltage: ElectricPotential,
}

// Each half-buffer read must hold a whole number of NUM_ADCS-channel sweeps.
const DMA_BUF_LEN: usize = 120;
const NUM_ADCS: usize = 2;

const BSPD_PERIOD: Duration = Duration::from_millis(5);

struct Adcs<'d> {
    // ADC1 samples `low_current` and `high_current`, in that order
    adc: RingBufferedAdc<'d, pac::adc::Adc>,
}

impl<'d> Adcs<'d> {
    pub fn new(mut r: BspdResources, buf: &'d mut [u16; DMA_BUF_LEN]) -> Self {
        let mut rb_adc: RingBufferedAdc<'d, pac::adc::Adc> =
            Adc::new(r.adc, Irqs, Default::default()).into_ring_buffered(
                r.dma,
                buf,
                Irqs,
                [
                    // (r.window_max.reborrow_adc(), SampleTime::Cycles125),
                    // (r.window_min.reborrow_adc(), SampleTime::Cycles125),
                    // (r.threshold.reborrow_adc(), SampleTime::Cycles125),
                    (r.low_current.reborrow_adc(), SampleTime::Cycles125),
                    (r.high_current.reborrow_adc(), SampleTime::Cycles125),
                ]
                .into_iter(),
                None,
            );
        // Keep reads on sweep boundaries so index 0 is always low_current
        rb_adc.set_alignment(NUM_ADCS);
        rb_adc.start();
        Adcs {
            // resources: r,
            adc: rb_adc,
        }
    }
    pub async fn read(&mut self) -> Option<BspdAdcReadings> {
        let mut readings: [u16; DMA_BUF_LEN / 2] = [0u16; DMA_BUF_LEN / 2];
        if self.adc.read_latest(&mut readings) > 0 {
            Some(BspdAdcReadings::from(readings))
        } else {
            None
        }
    }
}

impl From<[u16; DMA_BUF_LEN / 2]> for BspdAdcReadings {
    fn from(value: [u16; DMA_BUF_LEN / 2]) -> Self {
        // Go through the ADC buffer and average each field
        let sweeps = value.chunks_exact(NUM_ADCS);
        let count = sweeps.len() as u32;
        let mut sums = [0u32; NUM_ADCS];
        for sweep in sweeps {
            for (sum, v) in sums.iter_mut().zip(sweep) {
                *sum += u32::from(*v);
            }
        }
        let avg = |i: usize| (sums[i] / count) as u16;

        BspdAdcReadings {
            // window_max: adc_to_voltage(avg(0) as f32),
            // window_min: adc_to_voltage(avg(1) as f32),
            // threshold: adc_to_voltage(avg(2) as f32),
            low_voltage: adc_to_voltage(avg(0) as f32),
            high_voltage: adc_to_voltage(avg(1) as f32),
        }
    }
}

fn adc_to_voltage(adc: f32) -> ElectricPotential {
    ElectricPotential::new::<volt>(adc * 5.0 / 4096.0)
}

#[embassy_executor::task]
pub async fn bspd_task(r: BspdResources) -> ! {
    let mut buf: [u16; DMA_BUF_LEN] = [0; DMA_BUF_LEN];
    let mut adcs = Adcs::new(r, &mut buf);
    loop {
        // TODO: Threshold and trigger checks
        if let Some(readings) = adcs.read().await {
            // function is known.
            can::OUTGOING
                .send(
                    cangen::LfiuLowCurrentAdcReadings::new()
                        .with_voltage(readings.low_voltage.get::<volt>())
                        .to_can_frame(),
                )
                .await;
            can::OUTGOING
                .send(
                    cangen::LfiuHighCurrentAdcReadings::new()
                        .with_voltage(readings.high_voltage.get::<volt>())
                        .to_can_frame(),
                )
                .await;
        }
    }
}
