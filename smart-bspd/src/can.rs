//! CAN bring-up for Smart BSPD.

use can_handler::{ExtFilter, NerCan, StdFilter};
use cangen::Msg;
use defmt::debug;
use embassy_executor::Spawner;
use embassy_stm32::can::{
    CanConfigurator, CanRx, CanTx, Frame, IT0InterruptHandler, IT1InterruptHandler,
};
use embassy_stm32::{Peri, bind_interrupts, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
bind_interrupts!(struct Irqs {
    FDCAN2_IT0 => IT0InterruptHandler<peripherals::FDCAN2>;
    FDCAN2_IT1 => IT1InterruptHandler<peripherals::FDCAN2>;
});

/// Capacity of each CAN channel, in `Frame`s.
pub const CHANNEL_SIZE: usize = 256;

/// Frames received off the bus, waiting to be parsed by the rest of the program.
pub static INCOMING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();
/// Frames queued by the program, waiting to go out on the bus.
pub static OUTGOING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();

const STD_FILTERS: [StdFilter; 0] = [];
const EXT_FILTERS: [ExtFilter; 0] = [];

/// Peripherals the CAN bus is wired to.
pub struct CanPins {
    pub can: Peri<'static, peripherals::FDCAN2>,
    pub rx: Peri<'static, peripherals::PB12>,
    pub tx: Peri<'static, peripherals::PB13>,
}

/// initializes FDCAN peripheral and returns the split CanTx and CanRx structs
pub fn init(pins: CanPins) -> (CanTx<'static>, CanRx<'static>) {
    let configurator = CanConfigurator::new(pins.can, pins.rx, pins.tx, Irqs);
    let can = NerCan::init(configurator)
        .with_standard_filters(&STD_FILTERS)
        .with_extended_filters(&EXT_FILTERS);
    let (tx, rx, _props) = can.start();

    (tx, rx)
}

pub fn start(spawner: Spawner, pins: CanPins) {
    let (tx, rx) = init(pins);
    spawner.spawn(
        can_handler::can_tx(tx, OUTGOING.dyn_receiver(), OUTGOING.dyn_sender())
            .expect("Failed to spawn can_handler::can_tx()."),
    );
    spawner.spawn(
        can_handler::can_rx(rx, INCOMING.dyn_sender())
            .expect("Failed to spawn can_handler::can_rx()."),
    );
    spawner.spawn(can_inbox_task().expect("Failed to spawn can::can_inbox_task()."));
}

#[embassy_executor::task]
pub async fn can_inbox_task() -> ! {
    loop {
        let frame = INCOMING.receive().await;
        match Msg::decode(&frame) {
            // TODO: Match on received frames (if any exist)
            Some(_) => debug!("Received a CAN message with no handler"),
            None => debug!("Received a CAN frame with an unknown ID"),
        }
    }
}
