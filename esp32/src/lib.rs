//! Board support for the SenseCAP Indicator D1: an ESP32-S3 with a 480×480
//! ST7701S panel, a PCA9555 port expander, and an RP2040 that reads the
//! sensors.

#![no_std]

extern crate alloc;

// Provides the `dram2_seg` linker script needed by `#[esp_hal::ram(reclaimed)]`.
use esp_bootloader_esp_idf as _;

use esp_hal::i2c::master::I2c;
use esp_hal::rtc_cntl::Rtc;
use esp_hal::xtensa_lx::singleton;

pub mod backlight;
mod button;
pub mod clock;
#[cfg(feature = "lcd")]
pub mod lcd;
pub mod rp2040;

pub use crate::rp2040::Rp2040;
pub use backlight::Backlight;
pub use button::Button;
pub use clock::Clock;
pub use esp_println::{print, println};
#[cfg(feature = "lcd")]
pub use lcd::Lcd;

type PortExpander = port_expander::Pca9555<
    core::cell::RefCell<port_expander::dev::pca9555::Driver<I2c<'static, esp_hal::Async>>>,
>;

type PxOutput = port_expander::Pin<
    'static,
    port_expander::mode::Output,
    core::cell::RefCell<port_expander::dev::pca9555::Driver<I2c<'static, esp_hal::Async>>>,
>;

/// The board's peripherals, grouped by what drives them, so that the
/// firmware decides when each one starts.
pub struct Board {
    /// For a scheduler, e.g. `esp_rtos::start`.
    pub timg0: esp_hal::peripherals::TIMG0<'static>,
    /// The crypto accelerators, e.g. for TLS.
    pub sha: esp_hal::peripherals::SHA<'static>,
    pub rsa: esp_hal::peripherals::RSA<'static>,
    pub aes: esp_hal::peripherals::AES<'static>,
    pub wifi: esp_hal::peripherals::WIFI<'static>,
    pub rp2040: Rp2040,
    #[cfg(feature = "lcd")]
    pub lcd: lcd::Peripherals,
    pub backlight: backlight::Peripherals,
    pub button: Button,
    pub clock: &'static Clock,
}

/// Sets up the heaps, and returns the board's
/// peripherals. Panics if called again, so that each of the board's parts
/// can only be started once.
pub fn init() -> Board {
    // esp-hal defaults to 80 MHz.
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));

    // Allocations go to the first heap with room, so PSRAM comes first: that
    // leaves the internal heap to what has to be there, like Wi-Fi's receive
    // buffers and thread stacks. The LCD's frame buffer is in PSRAM too, and the
    // panel is refreshed from it continuously, so it runs at the speed ESPHome
    // uses for this board.
    esp_alloc::psram_allocator!(
        peripherals.PSRAM,
        esp_hal::psram,
        esp_hal::psram::PsramConfig {
            mode: esp_hal::psram::PsramMode::OctalSpi,
            ram_frequency: esp_hal::psram::SpiRamFreq::Freq80m,
            ..Default::default()
        }
    );
    // Placed in RAM the bootloader used (exactly 64 KB fit, since
    // esp-bootloader-esp-idf 0.7), so that it doesn't take space from the main
    // stack, which gets whatever RAM is left after statics.
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);

    let px = singleton!(: PortExpander = port_expander::Pca9555::new(
        I2c::new(peripherals.I2C0, Default::default())
            .unwrap()
            .with_sda(peripherals.GPIO39)
            .with_scl(peripherals.GPIO40)
            .into_async(),
        false,
        false,
        false,
    ))
    .expect("called once");
    let px = px.split();

    Board {
        timg0: peripherals.TIMG0,
        sha: peripherals.SHA,
        rsa: peripherals.RSA,
        aes: peripherals.AES,
        wifi: peripherals.WIFI,
        rp2040: rp2040::Rp2040::new(
            px.io1_0.into_output().unwrap(),
            peripherals.UART1,
            peripherals.GPIO20,
            peripherals.GPIO19,
        ),
        #[cfg(feature = "lcd")]
        lcd: lcd::Peripherals {
            // CH0 used by network stack
            channel: peripherals.DMA_CH2,
            lcd_cam: peripherals.LCD_CAM,
            gpio0: peripherals.GPIO0,
            gpio1: peripherals.GPIO1,
            gpio2: peripherals.GPIO2,
            gpio3: peripherals.GPIO3,
            gpio4: peripherals.GPIO4,
            gpio5: peripherals.GPIO5,
            gpio6: peripherals.GPIO6,
            gpio7: peripherals.GPIO7,
            gpio8: peripherals.GPIO8,
            gpio9: peripherals.GPIO9,
            gpio10: peripherals.GPIO10,
            gpio11: peripherals.GPIO11,
            gpio12: peripherals.GPIO12,
            gpio13: peripherals.GPIO13,
            gpio14: peripherals.GPIO14,
            gpio15: peripherals.GPIO15,
            hsync: peripherals.GPIO16,
            vsync: peripherals.GPIO17,
            de: peripherals.GPIO18,
            pclk: peripherals.GPIO21,
            cs: px.io0_4.into_output().unwrap(),
            reset: px.io0_5.into_output().unwrap(),
            gpio41: peripherals.GPIO41,
            gpio48: peripherals.GPIO48,
            cpu_ctrl: peripherals.CPU_CTRL,
        },
        backlight: backlight::Peripherals {
            ledc: peripherals.LEDC,
            led: peripherals.GPIO45,
        },
        button: Button::new(peripherals.GPIO38),
        clock: singleton!(: Clock = Clock::new(Rtc::new(peripherals.RTC_TIMER)))
            .expect("called once"),
    }
}
