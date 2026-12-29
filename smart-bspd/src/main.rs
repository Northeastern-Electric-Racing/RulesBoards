#![no_std]
#![no_main]

use cortex_m::peripheral::SCB;
use cortex_m_rt::{ExceptionFrame, exception};
use defmt::{debug, info};
use embassy_executor::Spawner;
use embassy_stm32::{gpio::Input, wdg::IndependentWatchdog};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

use embassy_stm32::peripherals::GPDMA1_CH0;
use embassy_stm32::time::Hertz;
use embassy_stm32::{Config, bind_interrupts, dma, interrupt};

use embassy_stm32::exti::{self};
use embassy_stm32::gpio::Pull;

mod can;

#[cfg(feature = "bspd")]
mod bspd;

#[cfg(feature = "pedals")]
mod pedals;

bind_interrupts!(struct Irqs {
    GPDMA1_CHANNEL0 => dma::InterruptHandler<GPDMA1_CH0>;
    EXTI13 => exti::InterruptHandler<interrupt::typelevel::EXTI13>;
    EXTI14 => exti::InterruptHandler<interrupt::typelevel::EXTI14>;
    EXTI15 => exti::InterruptHandler<interrupt::typelevel::EXTI15>;
});

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    info!("Initializing project...");

    // Just look at the IOC for this
    // See commit 4180955f if this doesn't work
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::*;

        config.rcc.hse = Some(Hse {
            freq: Hertz::mhz(25),
            mode: HseMode::Oscillator,
        });

        // Claude seems to think that this will panic on startup, I'm not necessarily convinced, but
        // look here if it panics on startup
        config.rcc.pll1 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div1,
            mul: PllMul::Mul100,
            divp: Some(PllDiv::Div2),
            divq: Some(PllDiv::Div11),
            divr: Some(PllDiv::Div2),
        });

        config.rcc.pll2 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div1,
            mul: PllMul::Mul129,
            divp: Some(PllDiv::Div2),
            divq: Some(PllDiv::Div2),
            divr: Some(PllDiv::Div2),
        });

        config.rcc.sys = Sysclk::Pll1P;
        config.rcc.ahb_pre = AHBPrescaler::Div1; // 200 Mhz
        config.rcc.apb1_pre = APBPrescaler::Div1; // 200 Mhz
        config.rcc.apb2_pre = APBPrescaler::Div1; // 200 Mhz
        config.rcc.apb3_pre = APBPrescaler::Div1; // 200 Mhz
        config.rcc.voltage_scale = VoltageScale::Scale1;
        config.rcc.mux.adcdacsel = mux::Adcdacsel::Hclk2;
        config.rcc.mux.fdcan12sel = mux::Fdcansel::Hse;
    }

    let p = embassy_stm32::init(config);

    can::start(
        spawner,
        can::CanPins {
            can: p.FDCAN2,
            rx: p.PB12,
            tx: p.PB13,
        },
    );

    let ident = Input::new(p.PB15, Pull::Down);

    #[cfg(all(feature = "bspd", feature = "pedals"))]
    {
        compile_error!("bspd and pedals are mutually exclusive features");
    }
    #[cfg(feature = "bspd")]
    {
        use crate::bspd::BspdResources;

        if ident.is_high() {
            panic!("The wrong code was deployed to the pedals board!");
        }
        spawner.spawn(
            bspd::bspd_task(BspdResources {
                adc: p.ADC1,
                dma: p.GPDMA1_CH1,
                window_max: p.PB0,
                window_min: p.PB1,
                threshold: p.PA7,
                integrity: p.PC14,
                trigger: p.PC15,
                low_current: p.PA6,
                high_current: p.PA5,
            })
            .expect("Failed to spawn BSPD Task"),
        );
    }

    #[cfg(feature = "pedals")]
    {
        if ident.is_low() {
            panic!("The wrong code was deployed to the bspd board!");
        }
        spawner.spawn(
            pedals::pedals_task(pedals::PedalsResources {
                adc_1: p.ADC1,
                adc_2: p.ADC2,
                dma_1: p.GPDMA1_CH1,
                dma_2: p.GPDMA1_CH2,
                brakes_1: p.PA6,
                brakes_2: p.PA5,
                accel_1: p.PA0,
                accel_2: p.PA1,
                window_max: p.PB0,
                window_min: p.PB1,
                threshold: p.PA7,
            })
            .expect("Failed to init pedals task"),
        );
    }

    let mut watchdog = IndependentWatchdog::new(p.IWDG, 1000000);
    watchdog.unleash();
    loop {
        debug!("Status: Alive");
        Timer::after_millis(500).await;
        watchdog.pet();
    }
}

#[exception]
unsafe fn HardFault(_frame: &ExceptionFrame) -> ! {
    SCB::sys_reset() // <- you could do something other than reset
}
