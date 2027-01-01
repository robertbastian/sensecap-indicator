//! Board support for the SenseCAP Indicator D1: an ESP32-S3 with a 480×480
//! ST7701S panel, a capacitive touchscreen, a PCA9555 port expander, and an
//! RP2040 that reads the sensors.

#![no_std]
#![feature(maybe_uninit_fill)]

use core::mem::MaybeUninit;
use esp_hal::i2c::master::I2c;
use esp_hal::peripherals;

pub mod backlight;
mod button;
mod clock;
pub mod lcd;
pub mod rp2040;
pub mod touch;

pub use crate::rp2040::Rp2040;
pub use backlight::Backlight;
pub use button::Button;
pub use clock::Clock;
pub use lcd::Lcd;
pub use touch::Touch;

type PortExpanderPin<'a, 'b, M> = port_expander::Pin<
    'a,
    M,
    core::cell::RefCell<
        port_expander::dev::pca9555::Driver<&'b mut I2c<'static, esp_hal::Blocking>>,
    >,
>;

/// The SoC peripherals and pins wired to on-board hardware, consumed by
/// [`init`]. Populate with [`take_resources!`].
pub struct Resources {
    pub psram: peripherals::PSRAM<'static>,
    pub i2c0: peripherals::I2C0<'static>,
    pub uart1: peripherals::UART1<'static>,
    pub dma_ch2: peripherals::DMA_CH2<'static>,
    pub lcd_cam: peripherals::LCD_CAM<'static>,
    pub ledc: peripherals::LEDC<'static>,
    pub gpio0: peripherals::GPIO0<'static>,
    pub gpio1: peripherals::GPIO1<'static>,
    pub gpio2: peripherals::GPIO2<'static>,
    pub gpio3: peripherals::GPIO3<'static>,
    pub gpio4: peripherals::GPIO4<'static>,
    pub gpio5: peripherals::GPIO5<'static>,
    pub gpio6: peripherals::GPIO6<'static>,
    pub gpio7: peripherals::GPIO7<'static>,
    pub gpio8: peripherals::GPIO8<'static>,
    pub gpio9: peripherals::GPIO9<'static>,
    pub gpio10: peripherals::GPIO10<'static>,
    pub gpio11: peripherals::GPIO11<'static>,
    pub gpio12: peripherals::GPIO12<'static>,
    pub gpio13: peripherals::GPIO13<'static>,
    pub gpio14: peripherals::GPIO14<'static>,
    pub gpio15: peripherals::GPIO15<'static>,
    pub gpio16: peripherals::GPIO16<'static>,
    pub gpio17: peripherals::GPIO17<'static>,
    pub gpio18: peripherals::GPIO18<'static>,
    pub gpio19: peripherals::GPIO19<'static>,
    pub gpio20: peripherals::GPIO20<'static>,
    pub gpio21: peripherals::GPIO21<'static>,
    pub gpio38: peripherals::GPIO38<'static>,
    pub gpio39: peripherals::GPIO39<'static>,
    pub gpio40: peripherals::GPIO40<'static>,
    pub gpio41: peripherals::GPIO41<'static>,
    pub gpio42: peripherals::GPIO42<'static>,
    pub gpio45: peripherals::GPIO45<'static>,
    pub gpio48: peripherals::GPIO48<'static>,
}

/// Moves the peripherals wired to on-board hardware out of
/// `esp_hal::peripherals::Peripherals` into a [`Resources`] struct for
/// [`init`], leaving all other peripherals accessible.
#[macro_export]
macro_rules! take_resources {
    ($p:ident) => {
        $crate::Resources {
            psram: $p.PSRAM,
            i2c0: $p.I2C0,
            uart1: $p.UART1,
            dma_ch2: $p.DMA_CH2,
            lcd_cam: $p.LCD_CAM,
            ledc: $p.LEDC,
            gpio0: $p.GPIO0,
            gpio1: $p.GPIO1,
            gpio2: $p.GPIO2,
            gpio3: $p.GPIO3,
            gpio4: $p.GPIO4,
            gpio5: $p.GPIO5,
            gpio6: $p.GPIO6,
            gpio7: $p.GPIO7,
            gpio8: $p.GPIO8,
            gpio9: $p.GPIO9,
            gpio10: $p.GPIO10,
            gpio11: $p.GPIO11,
            gpio12: $p.GPIO12,
            gpio13: $p.GPIO13,
            gpio14: $p.GPIO14,
            gpio15: $p.GPIO15,
            gpio16: $p.GPIO16,
            gpio17: $p.GPIO17,
            gpio18: $p.GPIO18,
            gpio19: $p.GPIO19,
            gpio20: $p.GPIO20,
            gpio21: $p.GPIO21,
            gpio38: $p.GPIO38,
            gpio39: $p.GPIO39,
            gpio40: $p.GPIO40,
            gpio41: $p.GPIO41,
            gpio42: $p.GPIO42,
            gpio45: $p.GPIO45,
            gpio48: $p.GPIO48,
        }
    };
    ($p:expr) => {{
        let p = $p;
        $crate::take_resources!(p)
    }};
}

/// The board's on-board peripherals, grouped by what drives them, so that the
/// firmware decides when and on which core each one starts.
pub struct Board {
    /// `esp_alloc` heap region covering the 80 MHz Octal PSRAM left over after
    /// carving out [`Lcd`]'s frame buffer (~7.56 MB of 8 MB).
    pub psram: esp_alloc::HeapRegion,
    pub rp2040: rp2040::Peripherals,
    pub lcd: lcd::Peripherals,
    pub touch: touch::Peripherals,
    pub backlight: backlight::Peripherals,
    pub button: Button,
}

const _: fn() = || {
    fn assert_send<T: Send>() {}
    assert_send::<Board>();
};

/// Initializes the board's PSRAM, resets on-board chips via the PCA9555,
/// initializes the ST7701S panel, carves out the LCD frame buffer, and returns
/// the board's peripherals.
///
/// Call `esp_hal::init` first (recommended with
/// `esp_hal::clock::CpuClock::max()`), then pass [`take_resources!`].
pub fn init(r: Resources) -> Board {
    // The LCD's frame buffer lives in PSRAM and is refreshed continuously, so
    // PSRAM runs at the speed ESPHome uses for this board.
    let (psram_ptr, psram_len) = esp_hal::psram::Psram::new(
        r.psram,
        esp_hal::psram::PsramConfig {
            mode: esp_hal::psram::PsramMode::OctalSpi,
            ram_frequency: esp_hal::psram::SpiRamFreq::Freq80m,
            ..Default::default()
        },
    )
    .raw_parts();
    assert!(!psram_ptr.is_null(), "PSRAM failed to initialize");
    // SAFETY: This board has 8 MB of Octal SPI PSRAM and uses
    // `PsramSize::AutoDetect`, so `(psram_ptr, psram_len)` is a non-null,
    // mapped `'static` region matching the physical hardware. Consuming the
    // `PSRAM<'static>` singleton and dropping `Psram` immediately gives
    // exclusive access, and `MaybeUninit<u8>` requires no initialization.
    let psram =
        unsafe { core::slice::from_raw_parts_mut(psram_ptr.cast::<MaybeUninit<u8>>(), psram_len) };
    let (frame_bytes, psram) = psram
        .split_first_chunk_mut::<{ size_of::<lcd::Frame>() }>()
        .expect("PSRAM too small for LCD frame buffer");

    let frame_ptr = frame_bytes as *mut MaybeUninit<u8>
        as *mut [MaybeUninit<lcd::Line>; Lcd::DIMS.height as usize];

    assert!(
        frame_ptr.is_aligned(),
        "PSRAM not aligned for LCD frame buffer"
    );
    // SAFETY: `frame_ptr` is aligned, `frame_bytes` has size
    // `size_of::<lcd::Frame>()` and `'static` exclusive ownership, and
    // `MaybeUninit` needs no initialization.
    let frame_buffer = unsafe { &mut *frame_ptr };

    let psram = {
        let size = psram.len();
        let heap_bottom = psram.as_mut_ptr().cast::<u8>();
        // SAFETY: `region` is valid for `'static` and exclusively owned via
        // `&'static mut`, and `size` is read before `as_mut_ptr()`.
        unsafe {
            esp_alloc::HeapRegion::new(
                heap_bottom,
                size,
                esp_alloc::MemoryCapability::External.into(),
            )
        }
    };

    let mut i2c = I2c::new(
        r.i2c0,
        esp_hal::i2c::master::Config::default().with_frequency(esp_hal::time::Rate::from_khz(400)),
    )
    .unwrap()
    .with_sda(r.gpio39)
    .with_scl(r.gpio40);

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
        psram,
        rp2040: rp2040::Peripherals {
            uart: r.uart1,
            rx: r.gpio20,
            tx: r.gpio19,
        },
        lcd: lcd::Peripherals::new(
            frame_buffer, // CH0 used by network stack
            r.dma_ch2,
            r.lcd_cam,
            r.gpio0,
            r.gpio1,
            r.gpio2,
            r.gpio3,
            r.gpio4,
            r.gpio5,
            r.gpio6,
            r.gpio7,
            r.gpio8,
            r.gpio9,
            r.gpio10,
            r.gpio11,
            r.gpio12,
            r.gpio13,
            r.gpio14,
            r.gpio15,
            r.gpio16,
            r.gpio17,
            r.gpio18,
            r.gpio21,
            px.io0_4,
            r.gpio41,
            r.gpio48,
        ),
        touch: touch::Peripherals { i2c, int: r.gpio42 },
        backlight: backlight::Peripherals {
            ledc: r.ledc,
            led: r.gpio45,
        },
        button: Button::new(r.gpio38),
    }
}
