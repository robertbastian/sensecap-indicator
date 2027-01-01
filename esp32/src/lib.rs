//! Board support for the SenseCAP Indicator D1: an ESP32-S3 with a 480×480
//! ST7701S panel, a capacitive touchscreen, a PCA9555 port expander, and an
//! RP2040 that reads the sensors.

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
pub mod lcd;
pub mod rp2040;
pub mod touch;

pub use crate::rp2040::Rp2040;
pub use backlight::Backlight;
pub use button::Button;
pub use clock::Clock;
pub use esp_println::{print, println};
pub use lcd::Lcd;
pub use touch::Touch;

type PortExpanderPin<'a, 'b, M> = port_expander::Pin<
    'a,
    M,
    core::cell::RefCell<
        port_expander::dev::pca9555::Driver<&'b mut I2c<'static, esp_hal::Blocking>>,
    >,
>;

/// The board's peripherals, grouped by what drives them, so that the
/// firmware decides when each one starts.
pub struct Board {
    /// For a scheduler, e.g. `esp_rtos::start`.
    pub timg0: esp_hal::peripherals::TIMG0<'static>,
    /// The second CPU core, e.g. for driving [`Lcd`] on its own core.
    pub cpu_ctrl: esp_hal::peripherals::CPU_CTRL<'static>,
    /// The crypto accelerators, e.g. for TLS.
    pub sha: esp_hal::peripherals::SHA<'static>,
    pub rsa: esp_hal::peripherals::RSA<'static>,
    pub aes: esp_hal::peripherals::AES<'static>,
    pub wifi: esp_hal::peripherals::WIFI<'static>,
    pub rp2040: Rp2040,
    pub lcd: lcd::Peripherals,
    pub touch: touch::Peripherals,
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

    let mut i2c = I2c::new(
        peripherals.I2C0,
        esp_hal::i2c::master::Config::default().with_frequency(esp_hal::time::Rate::from_khz(400)),
    )
    .unwrap()
    .with_sda(peripherals.GPIO39)
    .with_scl(peripherals.GPIO40);

    let mut px = port_expander::Pca9555::new(&mut i2c, false, false, false);
    let px = px.split();

    let mut rp2040_reset = px.io1_0.into_output().unwrap();
    rp2040_reset.toggle().unwrap();

    let mut lcd_reset = px.io0_5.into_output().unwrap();
    lcd_reset.toggle().unwrap();

    let _ = px.io0_6.into_input().unwrap();

    let mut touch_reset = px.io0_7.into_output().unwrap();
    touch_reset.toggle().unwrap();

    // Touch and LCD boot.
    esp_hal::delay::Delay::new().delay_millis(200);

    Board {
        timg0: peripherals.TIMG0,
        cpu_ctrl: peripherals.CPU_CTRL,
        sha: peripherals.SHA,
        rsa: peripherals.RSA,
        aes: peripherals.AES,
        wifi: peripherals.WIFI,
        rp2040: rp2040::Rp2040::new(peripherals.UART1, peripherals.GPIO20, peripherals.GPIO19),
        lcd: lcd::Peripherals::new(
            // CH0 used by network stack
            peripherals.DMA_CH2,
            peripherals.LCD_CAM,
            peripherals.GPIO0,
            peripherals.GPIO1,
            peripherals.GPIO2,
            peripherals.GPIO3,
            peripherals.GPIO4,
            peripherals.GPIO5,
            peripherals.GPIO6,
            peripherals.GPIO7,
            peripherals.GPIO8,
            peripherals.GPIO9,
            peripherals.GPIO10,
            peripherals.GPIO11,
            peripherals.GPIO12,
            peripherals.GPIO13,
            peripherals.GPIO14,
            peripherals.GPIO15,
            peripherals.GPIO16,
            peripherals.GPIO17,
            peripherals.GPIO18,
            peripherals.GPIO21,
            px.io0_4,
            peripherals.GPIO41,
            peripherals.GPIO48,
        ),
        touch: touch::Peripherals {
            i2c,
            int: peripherals.GPIO42,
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
