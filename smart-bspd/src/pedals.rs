use cangen::ToCanFrame;
use defmt::warn;
use embassy_stm32::{
    Peri, PeripheralType, Peripherals,
    adc::{
        Adc, AdcChannel, RingBufferedAdc,
        SampleTime::{self, Cycles125},
    },
    bind_interrupts, pac, peripherals,
};
use embassy_time::{Duration, Ticker};

use crate::can;

bind_interrupts!(struct Irqs {
    ADC1 => embassy_stm32::adc::InterruptHandler<peripherals::ADC1>;
    GPDMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH1>;
});

// Note for reviewer: verify that these are the correct inputs and outputs for bspd
pub struct PedalsResources {
    pub adc: Peri<'static, peripherals::ADC1>,
    pub dma: Peri<'static, peripherals::GPDMA1_CH1>,
    pub window_max: Peri<'static, peripherals::PB0>,
    pub window_min: Peri<'static, peripherals::PB1>,
    pub threshold: Peri<'static, peripherals::PA7>,
    pub brakes_1: Peri<'static, peripherals::PA6>,
    pub brakes_2: Peri<'static, peripherals::PA5>,
    pub accel_1: Peri<'static, peripherals::PA0>,
    pub accel_2: Peri<'static, peripherals::PA1>,
}

#[derive(Debug)]
pub struct PedalsAdcReadings {
    window_max: ElectricPotential,
    window_min: ElectricPotential,
    threshold: ElectricPotential,
    brakes_1: ElectricPotential,
    brakes_2: ElectricPotential,
    accel_1: ElectricPotential,
    accel_2: ElectricPotential,
}

const NUM_ADCS: usize = 7;
const SWEEPS_PER_READ: usize = 8;
const READ_LEN: usize = NUM_ADCS * SWEEPS_PER_READ;
const DMA_BUF_LEN: usize = 2 * READ_LEN;

const APPS_PERIOD: Duration = Duration::from_millis(5);

struct Adcs<'d> {
    // ADC1 samples PedalsAdcReadings in the order they are passed to the adc in new()
    adc: RingBufferedAdc<'d, pac::adc::Adc>,
}

impl<'d> Adcs<'d> {
    pub fn new(mut r: PedalsResources, buf: &'d mut [u16; DMA_BUF_LEN]) -> Self {
        let mut rb_adc: RingBufferedAdc<'d, pac::adc::Adc> =
            Adc::new(r.adc, Irqs, Default::default()).into_ring_buffered(
                r.dma,
                buf,
                Irqs,
                [
                    // QUESTION: Are Cycles125 the correct number of cycles?
                    (r.accel_1.reborrow_adc(), Cycles125),
                    (r.accel_2.reborrow_adc(), Cycles125),
                    (r.brakes_1.reborrow_adc(), Cycles125),
                    (r.brakes_2.reborrow_adc(), Cycles125),
                    (r.window_min.reborrow_adc(), Cycles125),
                    (r.window_max.reborrow_adc(), Cycles125),
                    (r.threshold.reborrow_adc(), Cycles125),
                ]
                .into_iter(),
                None,
            );
        rb_adc.start();
        Adcs {
            // resources: r,
            adc: rb_adc,
        }
    }
    pub async fn read(&mut self) -> Option<PedalsAdcReadings> {
        let mut readings: [u16; DMA_BUF_LEN / 2] = [0u16; DMA_BUF_LEN / 2];
        match self.adc.read(&mut readings).await {
            Ok(_) => {
                return Some(PedalsAdcReadings::from(readings));
            }
            Err(e) => {
                warn!("Error reading ADC: {}", e);
            }
        };
        None
    }
}

// fn adc_to_voltage(adc: f32) -> ElectricPotential {
//     ElectricPotential::new::<volt>(adc * 5.0 / 4096.0)
// }

impl From<[u16; DMA_BUF_LEN / 2]> for PedalsAdcReadings {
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

        // Indices follow the channel order passed to into_ring_buffered() in Adcs::new()
        PedalsAdcReadings {
            accel_1: (avg(0)),
            accel_2: (avg(1)),
            brakes_1: (avg(2)),
            brakes_2: (avg(3)),
            window_min: (avg(4)),
            window_max: (avg(5)),
            threshold: (avg(6)),
        }
    }
}

impl PedalsAdcReadings {
    fn to_volt_frame(&self) -> cangen::PedalSensorVoltages {
        cangen::PedalSensorVoltages::new()
            .with_accel1_volts(self.accel_1.get::<volt>())
            .with_accel2_volts(self.accel_2.get::<volt>())
            .with_brake1_volts(self.brakes_1.get::<volt>())
            .with_brake2_volts(self.brakes_2.get::<volt>())
    }
}

#[embassy_executor::task]
pub async fn pedals_task(r: PedalsResources) -> ! {
    let mut buf: [u16; DMA_BUF_LEN] = [0; DMA_BUF_LEN];
    let mut adcs = Adcs::new(r, &mut buf);
    let mut ticker = Ticker::every(Duration::from_millis(5));
    let mut num_ticks: u16 = 0;
    loop {
        ticker.next().await;
        // TODO: Threshold and trigger checks
        if let Some(readings) = adcs.read().await {
            can::OUTGOING
                .send(
                    cangen::PedalSensorReadings::new()
                        .with_accel1_adc(readings.accel_1)
                        .with_accel2_adc(readings.accel_2)
                        .with_brake1_adc(readings.brakes_1)
                        .with_brake2_adc(readings.brakes_2)
                        .to_can_frame(),
                )
                .await;
            if num_ticks % 20 == 0 {
                can::OUTGOING
                    .send(
                        cangen::BrakeWindows::new()
                            .with_window_min(readings.window_min)
                            .with_window_max(readings.window_max)
                            .to_can_frame(),
                    )
                    .await
            }
        }
        num_ticks = num_ticks.wrapping_add(1);
    }
}
