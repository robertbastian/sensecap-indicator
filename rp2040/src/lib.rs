//! Board support for the SenseCAP Indicator D1's RP2040 co-processor: UART
//! link to the ESP32-S3, AHT20 / SCD41 / SGP40 sensors, buzzer, microSD card,
//! and Grove ADC.

#![no_std]

use embassy_rp::{Peri, peripherals};

pub mod buzzer;
pub mod esp32;
pub mod grove;
pub mod sd;
pub mod sensors;
pub mod usb;

pub use buzzer::Buzzer;
pub use esp32::Esp32;
pub use grove::GroveAdc;
pub use sd::SdCard;
pub use sensors::Sensors;
pub use usb::Usb;

/// The SoC peripherals and pins wired to on-board hardware, consumed by
/// [`init`]. Populate with [`take_resources!`].
pub struct Resources {
    pub uart0: Peri<'static, peripherals::UART0>,
    pub i2c0: Peri<'static, peripherals::I2C0>,
    pub spi1: Peri<'static, peripherals::SPI1>,
    pub pwm_slice1: Peri<'static, peripherals::PWM_SLICE1>,
    pub adc: Peri<'static, peripherals::ADC>,
    pub pin_10: Peri<'static, peripherals::PIN_10>,
    pub pin_11: Peri<'static, peripherals::PIN_11>,
    pub pin_12: Peri<'static, peripherals::PIN_12>,
    pub pin_13: Peri<'static, peripherals::PIN_13>,
    pub pin_16: Peri<'static, peripherals::PIN_16>,
    pub pin_17: Peri<'static, peripherals::PIN_17>,
    pub pin_18: Peri<'static, peripherals::PIN_18>,
    pub pin_19: Peri<'static, peripherals::PIN_19>,
    pub pin_20: Peri<'static, peripherals::PIN_20>,
    pub pin_21: Peri<'static, peripherals::PIN_21>,
    pub pin_26: Peri<'static, peripherals::PIN_26>,
    pub pin_27: Peri<'static, peripherals::PIN_27>,
}

/// Moves the peripherals wired to on-board hardware out of
/// `embassy_rp::Peripherals` into a [`Resources`] struct for [`init`], leaving
/// all other peripherals accessible.
#[macro_export]
macro_rules! take_resources {
    ($p:ident) => {
        $crate::Resources {
            uart0: $p.UART0,
            i2c0: $p.I2C0,
            spi1: $p.SPI1,
            pwm_slice1: $p.PWM_SLICE1,
            adc: $p.ADC,
            pin_10: $p.PIN_10,
            pin_11: $p.PIN_11,
            pin_12: $p.PIN_12,
            pin_13: $p.PIN_13,
            pin_16: $p.PIN_16,
            pin_17: $p.PIN_17,
            pin_18: $p.PIN_18,
            pin_19: $p.PIN_19,
            pin_20: $p.PIN_20,
            pin_21: $p.PIN_21,
            pin_26: $p.PIN_26,
            pin_27: $p.PIN_27,
        }
    };
    ($p:expr) => {{
        let p = $p;
        $crate::take_resources!(p)
    }};
}

/// The board's on-board peripherals, grouped by what drives them, so that the
/// firmware decides when each one starts.
pub struct Board {
    pub esp32: esp32::Peripherals,
    pub sensors: sensors::Peripherals,
    pub buzzer: buzzer::Peripherals,
    pub sd: sd::Peripherals,
    pub grove_adc: grove::Peripherals,
}

const _: fn() = || {
    fn assert_send<T: Send>() {}
    assert_send::<Board>();
};

/// Groups the board's peripherals for the individual drivers.
///
/// Call `embassy_rp::init` first, then pass [`take_resources!`].
pub fn init(r: Resources) -> Board {
    Board {
        esp32: esp32::Peripherals {
            uart: r.uart0,
            tx: r.pin_16,
            rx: r.pin_17,
        },
        sensors: sensors::Peripherals {
            power: r.pin_18,
            i2c: r.i2c0,
            sda: r.pin_20,
            scl: r.pin_21,
        },
        buzzer: buzzer::Peripherals {
            slice: r.pwm_slice1,
            pin: r.pin_19,
        },
        sd: sd::Peripherals {
            spi: r.spi1,
            sck: r.pin_10,
            mosi: r.pin_11,
            miso: r.pin_12,
            cs: r.pin_13,
        },
        grove_adc: grove::Peripherals {
            adc: r.adc,
            pin_a0: r.pin_26,
            pin_a1: r.pin_27,
        },
    }
}
