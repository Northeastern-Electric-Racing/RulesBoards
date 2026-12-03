use embassy_stm32::{self as embassy_adc, Peri, bind_interrupts, peripherals};
use uom::si::electric_potential::volt;
use uom::si::f32::{ElectricPotential, Pressure, Ratio};
use uom::si::pressure::psi;
use uom::si::ratio::ratio;

bind_interrupts!(pub(super) struct Irqs {
    ADC2 => embassy_stm32::adc::InterruptHandler<peripherals::ADC2>;
    GPDMA1_CHANNEL4 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH4>;
});

#[cfg(feature = "pedals")]
pub mod pedals {
    use embassy_stm32::{Peri, peripherals};

    // TODO: Update these channels
    pub(super) enum AdcChannels {
        Adc2Channel12, // APPS_1_ADC
        Adc2Channel10, // APPS_2_ADC
        Adc2Channel2,  // BSE_1_ADC
        Adc2Channel6,  // BSE_2_ADC
    }

    /// Peripherals ADC2.
    ///
    /// Channel pins follow the CubeMX rank order; see `Core/Inc/main.h:90-117` and
    /// the raw GPIOF writes in `Core/Src/stm32h5xx_hal_msp.c:155-158`.
    // TODO: Reassign these
    pub(crate) struct AdcPedalsResources {
        pub adc: Peri<'static, peripherals::ADC2>,
        pub dma: Peri<'static, peripherals::GPDMA1_CH4>,
        pub apps1: Peri<'static, peripherals::PC2>,
        pub apps2: Peri<'static, peripherals::PC0>,
        pub bse1: Peri<'static, peripherals::PF13>,
        pub bse2: Peri<'static, peripherals::PF14>,
    }

    /// Maps the raw adc value to equivalent 3.3 volt voltage.
    fn voltage_from_raw(raw_adc: u16) -> ElectricPotential {
        ElectricPotential::new::<volt>((raw_adc as f32) * 3.3 / 4096.0 * 5000.0 / 3000.0)
    }
}

#[cfg(feature = "bspd")]
pub mod bspd {
    // TODO: Add:
    // WINDOW_MAX_ADC
    // WINDOW_MIN_ADC
    // BSPD_ADC
    // BPPD_THRESH
    // BSPD_INTEGRITY
    // BSPD_TRIGGER
    pub(super) enum AdcChannels {
        Adc2Channel12, // APPS_1_ADC
        Adc2Channel10, // APPS_2_ADC
        Adc2Channel2,  // BSE_1_ADC
        Adc2Channel6,  // BSE_2_ADC
    }
}

fn fraction_from_voltage(
    value: ElectricPotential,
    min: ElectricPotential,
    max: ElectricPotential,
) -> Ratio {
    if value > max {
        return Ratio::new::<ratio>(1.0);
    }
    let val = (value - min) / (max - min);
    if value < min || val < Ratio::new::<ratio>(0.05) {
        return Ratio::new::<ratio>(0.0);
    }
    val
}

fn pressure_from_voltage(value: ElectricPotential) -> Pressure {
    Pressure::new::<psi>(1250.0f32 * value.get::<volt>() - 625f32)
}

#[derive(Clone, Copy)]
pub(super) struct PedalBuffer {
    pub(super) data: [u16; Adc2Channels::VARIANT_COUNT],
}

impl PedalBuffer {
    pub fn new() -> Self {
        Self {
            data: [0; Adc2Channels::VARIANT_COUNT],
        }
    }
}

pub(super) struct PedalData {
    pub(super) accel1_v: ElectricPotential,
    pub(super) accel2_v: ElectricPotential,
    pub(super) brake1_v: ElectricPotential,
    pub(super) brake2_v: ElectricPotential,
    pub(super) accel_r: Ratio,
    pub(super) accel_diff_r: Ratio,
    pub(super) brake_r: Ratio,
    brake1_p: Pressure,
    brake2_p: Pressure,
}

impl PedalData {
    pub(super) fn to_volt_frame(&self) -> cangen::PedalSensorVoltages {
        cangen::PedalSensorVoltages::new()
            .with_accel1_volts(self.accel1_v.get::<volt>())
            .with_accel2_volts(self.accel2_v.get::<volt>())
            .with_brake1_volts(self.brake1_v.get::<volt>())
            .with_brake2_volts(self.brake2_v.get::<volt>())
    }

    pub(super) fn to_per_frame(&self) -> cangen::PedalPercentPressedValues {
        cangen::PedalPercentPressedValues::new()
            .with_accel_norm(self.accel_r.get::<ratio>())
            .with_brake_norm(self.brake_r.get::<ratio>())
            .with_brake_psi_brake1(self.brake1_p.get::<psi>())
            .with_brake_psi_brake2(self.brake2_p.get::<psi>())
    }
}

impl From<PedalBuffer> for PedalData {
    fn from(value: PedalBuffer) -> Self {
        let accel1_v = voltage_from_raw(value.data[Adc2Channels::Adc2Channel12 as usize]);
        let accel2_v = voltage_from_raw(value.data[Adc2Channels::Adc2Channel10 as usize]);
        let brake1_v = voltage_from_raw(value.data[Adc2Channels::Adc2Channel2 as usize]);
        let brake2_v = voltage_from_raw(value.data[Adc2Channels::Adc2Channel6 as usize]);

        let accel1_r = fraction_from_voltage(accel1_v, MIN_APPS1_VOLTS, MAX_APPS1_VOLTS);
        let accel2_r = fraction_from_voltage(accel2_v, MIN_APPS2_VOLTS, MAX_APPS2_VOLTS);

        let zero = ElectricPotential::new::<volt>(0.0);
        let brake1_r = fraction_from_voltage(brake1_v, zero, MAX_VOLTS_UNSCALED);
        let brake2_r = fraction_from_voltage(brake2_v, zero, MAX_VOLTS_UNSCALED);

        Self {
            accel1_v,
            accel2_v,
            brake1_v,
            brake2_v,
            accel_r: (accel1_r + accel2_r) / 2.0f32,
            accel_diff_r: (accel1_r - accel2_r).abs(),
            brake_r: (brake1_r + brake2_r) / 2.0f32,
            brake1_p: pressure_from_voltage(brake1_v),
            brake2_p: pressure_from_voltage(brake2_v),
        }
    }
}
