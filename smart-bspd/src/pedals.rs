use cangen::ToCanFrame;
use defmt::warn;
use embassy_stm32::{
    Peri,
    adc::{
        Adc, AdcChannel, RingBufferedAdc,
        SampleTime::{Cycles125, Cycles6405},
    },
    bind_interrupts, pac, peripherals,
};
use embassy_time::{Duration, Ticker};

use crate::can;

bind_interrupts!(struct Irqs {
    ADC1 => embassy_stm32::adc::InterruptHandler<peripherals::ADC1>;
    ADC2 => embassy_stm32::adc::InterruptHandler<peripherals::ADC2>;
    GPDMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH1>;
    GPDMA1_CHANNEL2 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH2>;
});

// Note for reviewer: verify that these are the correct inputs and outputs for bspd
pub struct PedalsResources {
    pub adc_1: Peri<'static, peripherals::ADC1>,
    pub adc_2: Peri<'static, peripherals::ADC2>,
    // Each ADC needs its own DMA channel, since both stream continuously
    pub dma_1: Peri<'static, peripherals::GPDMA1_CH1>,
    pub dma_2: Peri<'static, peripherals::GPDMA1_CH2>,
    pub window_max: Peri<'static, peripherals::PB0>,
    pub window_min: Peri<'static, peripherals::PB1>,
    pub threshold: Peri<'static, peripherals::PA7>,
    pub brakes_1: Peri<'static, peripherals::PA6>,
    pub brakes_2: Peri<'static, peripherals::PA5>,
    pub accel_1: Peri<'static, peripherals::PA0>,
    pub accel_2: Peri<'static, peripherals::PA1>,
}

// Safety-critical pedal readings that need to be ran very quickly
#[derive(Debug)]
pub struct TimeSensitiveAdcReadings {
    brakes_1: u16,
    brakes_2: u16,
    accel_1: u16,
    accel_2: u16,
}

// Split the ADC into 2 channels to use less of the ADC
#[derive(Debug)]
pub struct SlowAdcReadings {
    window_max: u16,
    window_min: u16,
    threshold: u16,
}

const NUM_FAST: usize = 4;
const NUM_SLOW: usize = 3;

// Slow channels are read once every SLOW_EVERY_TICKS 5 ms ticks (5 s, i.e. 0.2 Hz)
const SLOW_EVERY_TICKS: u16 = 1000;

// Pretty much just taken from Claude, but
// floor((f*T_read)/(samples+1*12.5)) taking it down to a multiple of NUM_FAST
// Not quite sure this is right, but the clock speed for this ADC is set very high so it makes sense
// that the buffer would need to be big
const READ_LEN: usize = 10_000;
const FAST_DMA_BUF_LEN: usize = 2 * READ_LEN;

// Must be a multiple of NUM_SLOW or into_ring_buffered() panics. Only the newest sweep is ever read,
// so the 100 sweeps per half just keep the DMA half/full interrupt rate down
const SLOW_DMA_BUF_LEN: usize = 2 * NUM_SLOW * 100;

struct Adcs<'d> {
    // The fast sequence that gets ran automatically
    fast_adc: RingBufferedAdc<'d, pac::adc::Adc>,
    // The slow 2nd ADC
    slow_adc: RingBufferedAdc<'d, pac::adc::Adc>,
}

impl<'d> Adcs<'d> {
    pub fn new(
        r: PedalsResources,
        fast_buf: &'d mut [u16; FAST_DMA_BUF_LEN],
        slow_buf: &'d mut [u16; SLOW_DMA_BUF_LEN],
    ) -> Self {
        let mut fast_adc = Adc::new(r.adc_1, Irqs, Default::default()).into_ring_buffered(
            r.dma_1,
            fast_buf,
            Irqs,
            [
                // 125 was set arbitrarily and the adc buffer size was calculated based on this
                (r.accel_1.degrade_adc(), Cycles125),
                (r.accel_2.degrade_adc(), Cycles125),
                (r.brakes_1.degrade_adc(), Cycles125),
                (r.brakes_2.degrade_adc(), Cycles125),
            ]
            .into_iter(),
            None,
        );
        let mut slow_adc = Adc::new(r.adc_2, Irqs, Default::default()).into_ring_buffered(
            r.dma_2,
            slow_buf,
            Irqs,
            [
                // 6405 chosen just so it can cycle slower. Same method as the fast ones
                (r.window_min.degrade_adc(), Cycles6405),
                (r.window_max.degrade_adc(), Cycles6405),
                (r.threshold.degrade_adc(), Cycles6405),
            ]
            .into_iter(),
            None,
        );
        // Keep reads on sweep boundaries so index 0 is always accel_1
        fast_adc.set_alignment(NUM_FAST);
        fast_adc.start();
        slow_adc.start();
        Adcs { fast_adc, slow_adc }
    }

    pub fn read_fast(&mut self) -> Option<TimeSensitiveAdcReadings> {
        let mut readings: [u16; FAST_DMA_BUF_LEN / 2] = [0u16; FAST_DMA_BUF_LEN / 2];
        let n = self.fast_adc.read_latest(&mut readings);
        if n > 0 {
            Some(TimeSensitiveAdcReadings::from(&readings[..n]))
        } else {
            None
        }
    }

    // Takes the newest complete sweep. read() can't be used here: the DMA laps the buffer many times
    // between slow reads, so it would return OverrunError every time
    pub fn read_slow(&mut self) -> Option<SlowAdcReadings> {
        let mut readings = [0u16; NUM_SLOW];
        let n = self.slow_adc.read_latest(&mut readings);
        if n == NUM_SLOW {
            // Indices follow the slow sequence order in Adcs::new()
            Some(SlowAdcReadings {
                window_min: readings[0],
                window_max: readings[1],
                threshold: readings[2],
            })
        } else {
            None
        }
    }
}

impl From<&[u16]> for TimeSensitiveAdcReadings {
    fn from(value: &[u16]) -> Self {
        // Go through the ADC buffer and average each field
        let sweeps = value.chunks_exact(NUM_FAST);
        let count = sweeps.len() as u32;
        let mut sums = [0u32; NUM_FAST];
        for sweep in sweeps {
            for (sum, v) in sums.iter_mut().zip(sweep) {
                *sum += u32::from(*v);
            }
        }
        let avg = |i: usize| (if count != 0 { sums[i] / count } else { 0 }) as u16;

        // Indices follow the regular sequence order in Adcs::new()
        TimeSensitiveAdcReadings {
            accel_1: (avg(0)),
            accel_2: (avg(1)),
            brakes_1: (avg(2)),
            brakes_2: (avg(3)),
        }
    }
}

#[embassy_executor::task]
pub async fn pedals_task(r: PedalsResources) -> ! {
    let mut fast_buf: [u16; FAST_DMA_BUF_LEN] = [0; FAST_DMA_BUF_LEN];
    let mut slow_buf: [u16; SLOW_DMA_BUF_LEN] = [0; SLOW_DMA_BUF_LEN];
    let mut adcs = Adcs::new(r, &mut fast_buf, &mut slow_buf);
    let mut ticker = Ticker::every(Duration::from_millis(2));
    let mut num_ticks: u16 = 0;
    loop {
        ticker.next().await;
        if let Some(readings) = adcs.read_fast() {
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
        }
        if num_ticks % SLOW_EVERY_TICKS == 0
            && let Some(slow) = adcs.read_slow()
        {
            can::OUTGOING
                .send(
                    cangen::PedalsWindows::new()
                        .with_window_min(slow.window_min)
                        .with_window_max(slow.window_max)
                        .with_threshold(slow.threshold)
                        .to_can_frame(),
                )
                .await
        }
        num_ticks = num_ticks.wrapping_add(1);
    }
}
