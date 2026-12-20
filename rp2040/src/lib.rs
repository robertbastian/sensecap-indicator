//! Board support for the SenseCAP Indicator D1's RP2040 co-processor: UART
//! link to the ESP32-S3, AHT20 / SCD41 / SGP40 sensors, buzzer, microSD card,
//! and Grove ADC.

#![no_std]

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

/// The board's peripherals, grouped by function.
pub struct Board {
    pub esp32: Esp32,
    pub sensors: Sensors,
    pub buzzer: Buzzer,
    pub sd: SdCard,
    pub grove_adc: GroveAdc,
    pub usb: Usb,
}

/// Initializes the RP2040 and returns the board's peripherals.
///
/// Panics if called more than once.
pub fn init() -> Board {
    let p = embassy_rp::init(Default::default());

    Board {
        esp32: Esp32::new(p.UART0, p.PIN_16, p.PIN_17),
        sensors: Sensors::new(p.PIN_18, p.I2C0, p.PIN_20, p.PIN_21),
        buzzer: Buzzer::new(p.PWM_SLICE1, p.PIN_19),
        sd: SdCard::new(p.SPI1, p.PIN_10, p.PIN_11, p.PIN_12, p.PIN_13),
        grove_adc: GroveAdc::new(p.ADC, p.PIN_26, p.PIN_27),
        usb: Usb::new(p.USB, p.FLASH),
    }
}
