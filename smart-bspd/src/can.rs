//! CAN bring-up for Smart BSPD.

use can_handler::{NerCan, StdFilter};
use cangen::{CanMessage, Msg};
use defmt::debug;
use embassy_stm32::can::{
    CanConfigurator, CanRx, CanTx, Frame, IT0InterruptHandler, IT1InterruptHandler,
};
use embassy_stm32::{Peri, bind_interrupts, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => IT1InterruptHandler<peripherals::FDCAN1>;
});

/// Capacity of each CAN channel, in `Frame`s.
pub const CHANNEL_SIZE: usize = 256;

/// Frames received off the bus, waiting to be parsed by the rest of the program.
pub static INCOMING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();
/// Frames queued by the program, waiting to go out on the bus.
pub static OUTGOING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();

/// Peripherals the CAN bus is wired to.
pub struct CanPins {
    // WARN: (2026-11-08) h5-projects-rs assumes the other mc is in use.
    // It should be feature flagged and allow for FDCAN1 on this board
    // The difference between FDCAN1 and FDCAN2 is not significant for our usecase.
    pub can: Peri<'static, peripherals::FDCAN1>,
    // Pins current for board STM32H523CET6 on Smart-BSPD altium
    // link: https://northeastern-fsae.365.altium.com/designs/3F83113A-0E76-4380-83BD-698066433455
    pub rx: Peri<'static, peripherals::PB8>,
    pub tx: Peri<'static, peripherals::PB7>,
}

/// initializes FDCAN peripheral and returns the split CanTx and CanRx structs
pub fn init(pins: CanPins) -> (CanTx<'static>, CanRx<'static>) {
    let configurator = CanConfigurator::new(pins.can, pins.rx, pins.tx, Irqs);
    let filters = [
        StdFilter {
            slot: embassy_stm32::can::filter::StandardFilterSlot::_0,
            id1: cangen::PedalSensorVoltages::ID,
            id2: None,
        },
        StdFilter {
            slot: embassy_stm32::can::filter::StandardFilterSlot::_1,
            id1: cangen::LfiuHighCurrentAdcReadings::ID,
            id2: None,
        },
        StdFilter {
            slot: embassy_stm32::can::filter::StandardFilterSlot::_2,
            id1: cangen::LfiuLowCurrentAdcReadings::ID,
            id2: None,
        },
    ];
    let can = NerCan::init(configurator).with_standard_filters(&filters);
    let (tx, rx, _props) = can.start();

    (tx, rx)
}

#[embassy_executor::task]
pub async fn can_inbox_task() -> ! {
    loop {
        let frame = INCOMING.receive().await;
        match Msg::decode(&frame) {
            // TODO: Match on received frames (if any exist)
            Some(_) => debug!("Unknown message"),
            _ => {
                debug!("failed to parse id")
            }
        }
    }
}
