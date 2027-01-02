pub mod dpi_bounce;

use self::dpi_bounce::DpiBounceExt;
use crate::PortExpanderPin;
use crate::dma_bounce::{DmaBounceTransfer, dma_bounce_buffer, dma_bounce_source};
use core::cell::Cell;
use core::mem::MaybeUninit;
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::Rectangle;
use esp_hal::Blocking;
use esp_hal::gpio::{Level, NoPin, Output, OutputConfig};
use esp_hal::interrupt::Priority;
use esp_hal::lcd_cam::lcd::dpi::{Config as DpiConfig, Dpi, Format, FrameTiming};
use esp_hal::lcd_cam::lcd::{ClockMode, Phase, Polarity};
use esp_hal::lcd_cam::{LcdCam, LcdDmaTxChannel};
use esp_hal::peripherals;
use esp_hal::time::Rate;
use st7701::{St7701, UnwrapPin, sequences};

pub use esp_hal::lcd_cam::lcd::dpi::ConfigError;

// The LCD is refreshed from a frame buffer in PSRAM, which 64-byte cache lines
// read in fewer bus transactions (as ESP-IDF recommends for RGB panels).
const _: () = assert!(
    match option_env!("ESP_HAL_CONFIG_DATA_CACHE_LINE_SIZE") {
        Some(v) => matches!(v.as_bytes(), b"64B"),
        None => false,
    },
    "set ESP_HAL_CONFIG_DATA_CACHE_LINE_SIZE = \"64B\" in .cargo/config.toml"
);

/// Default pixel clock (~56 fps with the panel's porches), matching
/// ESPHome's `SEEED-INDICATOR-D1` configuration.
const DEFAULT_FREQUENCY: Rate = Rate::from_mhz(16);

/// Configuration for [`Lcd`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Config {
    frequency: Rate,
}

impl Default for Config {
    fn default() -> Self {
        Self::new()
    }
}

impl Config {
    /// Creates the default configuration (16 MHz pixel clock, ~56 fps).
    pub const fn new() -> Self {
        Self {
            frequency: DEFAULT_FREQUENCY,
        }
    }

    /// Sets the pixel clock frequency.
    ///
    /// Lower frequencies reduce PSRAM bandwidth and bounce-interrupt rate
    /// (fewer underruns under heavy drawing or PSRAM load) at the cost of a
    /// lower refresh rate and more risk of visible flicker.
    pub const fn with_frequency(mut self, frequency: Rate) -> Self {
        self.frequency = frequency;
        self
    }

    /// Returns the configured pixel clock frequency.
    pub const fn frequency(&self) -> Rate {
        self.frequency
    }
}

pub struct Peripherals {
    frame_buffer: &'static mut [MaybeUninit<Line>; HEIGHT],
    lcd_cam: peripherals::LCD_CAM<'static>,
    gpio0: peripherals::GPIO0<'static>,
    gpio1: peripherals::GPIO1<'static>,
    gpio2: peripherals::GPIO2<'static>,
    gpio3: peripherals::GPIO3<'static>,
    gpio4: peripherals::GPIO4<'static>,
    gpio5: peripherals::GPIO5<'static>,
    gpio6: peripherals::GPIO6<'static>,
    gpio7: peripherals::GPIO7<'static>,
    gpio8: peripherals::GPIO8<'static>,
    gpio9: peripherals::GPIO9<'static>,
    gpio10: peripherals::GPIO10<'static>,
    gpio11: peripherals::GPIO11<'static>,
    gpio12: peripherals::GPIO12<'static>,
    gpio13: peripherals::GPIO13<'static>,
    gpio14: peripherals::GPIO14<'static>,
    gpio15: peripherals::GPIO15<'static>,
    hsync: peripherals::GPIO16<'static>,
    vsync: Output<'static>,
    de: peripherals::GPIO18<'static>,
    pclk: peripherals::GPIO21<'static>,
}

pub struct Lcd {
    frame_buffer: &'static Frame,
    _transfer: DmaBounceTransfer<Dpi<'static, Blocking>, &'static Frame>,
}

impl Lcd {
    /// The panel's size in pixels.
    pub const DIMS: Size = Size::new_equal(480);
}

pub(crate) type Line = [Cell<u16>; WIDTH];
pub(crate) type Frame = [Line; HEIGHT];

const WIDTH: usize = Lcd::DIMS.width as usize;
const HEIGHT: usize = Lcd::DIMS.height as usize;

/// Lines per bounce half. The interrupt has as long as the panel takes to show
/// them (~0.7 ms) to refill the other half.
const BOUNCE_LINES: usize = 20;
const _: () = assert!(HEIGHT.is_multiple_of(BOUNCE_LINES));

impl Peripherals {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        frame_buffer: &'static mut [MaybeUninit<Line>; HEIGHT],
        lcd_cam: peripherals::LCD_CAM<'static>,
        gpio0: peripherals::GPIO0<'static>,
        gpio1: peripherals::GPIO1<'static>,
        gpio2: peripherals::GPIO2<'static>,
        gpio3: peripherals::GPIO3<'static>,
        gpio4: peripherals::GPIO4<'static>,
        gpio5: peripherals::GPIO5<'static>,
        gpio6: peripherals::GPIO6<'static>,
        gpio7: peripherals::GPIO7<'static>,
        gpio8: peripherals::GPIO8<'static>,
        gpio9: peripherals::GPIO9<'static>,
        gpio10: peripherals::GPIO10<'static>,
        gpio11: peripherals::GPIO11<'static>,
        gpio12: peripherals::GPIO12<'static>,
        gpio13: peripherals::GPIO13<'static>,
        gpio14: peripherals::GPIO14<'static>,
        gpio15: peripherals::GPIO15<'static>,
        gpio16: peripherals::GPIO16<'static>,
        gpio17: peripherals::GPIO17<'static>,
        gpio18: peripherals::GPIO18<'static>,
        gpio21: peripherals::GPIO21<'static>,
        io0_4: PortExpanderPin,
        gpio41: peripherals::GPIO41<'static>,
        gpio48: peripherals::GPIO48<'static>,
    ) -> Self {
        let vsync = Output::new(gpio17, Level::High, OutputConfig::default());

        St7701::new(
            Output::new(gpio41, Level::Low, OutputConfig::default()),
            Output::new(gpio48, Level::Low, OutputConfig::default()),
            UnwrapPin::new(
                io0_4.into_output_high().unwrap(),
                "ST7701 CS (PCA9555 io0_4)",
            ),
            // `lcd_reset` (`px.io0_5`) is already pulsed in `lib.rs` alongside the
            // other board resets.
            NoPin,
            esp_hal::delay::Delay::new(),
        )
        .run(sequences::SENSECAP_INDICATOR)
        .unwrap();

        Self {
            frame_buffer,
            lcd_cam,
            gpio0,
            gpio1,
            gpio2,
            gpio3,
            gpio4,
            gpio5,
            gpio6,
            gpio7,
            gpio8,
            gpio9,
            gpio10,
            gpio11,
            gpio12,
            gpio13,
            gpio14,
            gpio15,
            hsync: gpio16,
            vsync,
            de: gpio18,
            pclk: gpio21,
        }
    }
}

impl Lcd {
    /// Configures the DPI peripheral using `channel` and `config`, fills the
    /// PSRAM frame buffer carved out by [`crate::init`] with colour bars,
    /// starts continuous bounce-buffered DMA refresh, and binds the
    /// `Priority3` refresh interrupts on the **calling core**.
    ///
    /// `channel` may be any TX-capable GDMA channel (including just the TX
    /// half from `channel.split().1`).
    ///
    /// The returned `Lcd` is `!Send + !Sync` so it stays on that core. To keep
    /// panel refresh and drawing isolated from Core 0's tasks (such as network)
    /// and interrupts, move `board.lcd` onto the second core via
    /// `peripherals.CPU_CTRL` and call `Lcd::new` there.
    ///
    /// If Core 0 writes to on-board SPI flash while the second core is running
    /// (for example via `esp-storage`), enable
    /// `FlashStorage::multicore_auto_park`.
    pub fn new(
        p: Peripherals,
        channel: impl LcdDmaTxChannel<'static>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        // Timings from ESPHome's SEEED-INDICATOR-D1 model:
        // hsync: front porch 10, pulse 8, back porch 50
        // vsync: front porch 10, pulse 8, back porch 20
        // esp-hal's "blank front porch" is pulse + back porch.
        const HORIZONTAL_FRONT_PORCH: usize = 10;
        const HORIZONTAL_PULSE_WIDTH: usize = 8;
        const HORIZONTAL_BACK_PORCH: usize = 50;
        const VERTICAL_FRONT_PORCH: usize = 10;
        const VERTICAL_PULSE_WIDTH: usize = 8;
        const VERTICAL_BACK_PORCH: usize = 20;

        let dpi_config = DpiConfig::default()
            .with_frequency(config.frequency)
            // Equivalent of ESP-IDF's `pclk_active_neg = false`
            .with_clock_mode(ClockMode {
                polarity: Polarity::IdleHigh,
                phase: Phase::ShiftLow,
            })
            .with_format(Format {
                enable_2byte_mode: true,
                ..Default::default()
            })
            .with_timing(FrameTiming {
                horizontal_active_width: WIDTH,
                hsync_width: HORIZONTAL_PULSE_WIDTH,
                horizontal_blank_front_porch: HORIZONTAL_PULSE_WIDTH + HORIZONTAL_BACK_PORCH,
                horizontal_total_width: WIDTH
                    + HORIZONTAL_FRONT_PORCH
                    + HORIZONTAL_PULSE_WIDTH
                    + HORIZONTAL_BACK_PORCH,

                vertical_active_height: HEIGHT,
                vsync_width: VERTICAL_PULSE_WIDTH,
                vertical_blank_front_porch: VERTICAL_PULSE_WIDTH + VERTICAL_BACK_PORCH,
                vertical_total_height: HEIGHT
                    + VERTICAL_FRONT_PORCH
                    + VERTICAL_PULSE_WIDTH
                    + VERTICAL_BACK_PORCH,

                hsync_position: 0,
            })
            // Active-low sync pulses, active-high DE
            .with_vsync_idle_level(Level::High)
            .with_hsync_idle_level(Level::High)
            .with_de_idle_level(Level::Low);

        let dpi = Dpi::new(LcdCam::new(p.lcd_cam).lcd, channel, dpi_config)?
            .with_vsync(p.vsync)
            .with_hsync(p.hsync)
            .with_de(p.de)
            .with_pclk(p.pclk)
            // The board wires the bus in reverse: GPIO15 is the blue LSB and
            // GPIO0 the red MSB (see ESPHome's data_pins for this board).
            // Blue
            .with_data0(p.gpio15)
            .with_data1(p.gpio14)
            .with_data2(p.gpio13)
            .with_data3(p.gpio12)
            .with_data4(p.gpio11)
            // Green
            .with_data5(p.gpio10)
            .with_data6(p.gpio9)
            .with_data7(p.gpio8)
            .with_data8(p.gpio7)
            .with_data9(p.gpio6)
            .with_data10(p.gpio5)
            // Red
            .with_data11(p.gpio4)
            .with_data12(p.gpio3)
            .with_data13(p.gpio2)
            .with_data14(p.gpio1)
            .with_data15(p.gpio0);

        // EOF as soon as the DMA has read a bounce buffer, rather than once
        // the LCD has taken the data, so that the refill starts as early as
        // possible.
        const LCD_CAM_PERI_SEL: u8 = 5;
        let dma_ch = (0..5)
            .find(|&i| {
                peripherals::DMA::regs()
                    .ch(i)
                    .out_peri_sel()
                    .read()
                    .peri_out_sel()
                    .bits()
                    == LCD_CAM_PERI_SEL
            })
            .expect("no GDMA TX channel connected to LCD_CAM");
        peripherals::DMA::regs()
            .ch(dma_ch)
            .out_conf0()
            .modify(|_, w| w.out_eof_mode().clear_bit());

        // Colour bars until the first real redraw, so a working panel is
        // visible immediately.
        const BARS: [u16; 8] = [
            0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000,
        ];
        let test_line: Line = core::array::from_fn(|x| Cell::new(BARS[x * BARS.len() / WIDTH]));
        let lines: &'static mut [MaybeUninit<Line>] = p.frame_buffer;
        let lines: &'static [Line] = lines.write_filled(test_line);
        let frame_buffer: &'static Frame = lines.try_into().unwrap();

        let buf = dma_bounce_buffer!(2 * BOUNCE_LINES * size_of::<Line>());
        let source = dma_bounce_source!(
            Dpi<'static, Blocking>,
            Priority::Priority3,
            size_of::<Frame>(),
            frame_buffer,
            |frame_buffer: &mut &'static Frame, offset, dst| {
                let pixels = frame_buffer.as_flattened();
                let dst = dst.as_chunks_mut::<2>().0;
                let start = offset / 2;
                let src = pixels.get(start..).unwrap_or_default();

                for (dst_px, src_px) in dst.iter_mut().zip(src) {
                    *dst_px = src_px.get().to_ne_bytes();
                }

                // Pull the next bounce batch from PSRAM into DCache in the
                // background while the panel scans out the current bounce
                // (~0.7 ms), so the next interrupt's copy hits L1 cache.
                let next_start = (start + dst.len()) % pixels.len();
                let next_src = core::ptr::slice_from_raw_parts(
                    pixels.as_ptr().wrapping_add(next_start),
                    dst.len(),
                );
                unsafe {
                    unsafe extern "C" {
                        /// Starts loading `size` bytes from `addr` into the data
                        /// cache, in the background. `order` 0 loads them in
                        /// ascending order.
                        fn Cache_Start_DCache_Preload(addr: u32, size: u32, order: u32) -> u32;
                        /// Non-zero once the last preload has finished.
                        fn Cache_DCache_Preload_Done() -> u32;
                    }
                    if Cache_DCache_Preload_Done() != 0 {
                        Cache_Start_DCache_Preload(
                            next_src.cast::<u8>() as u32,
                            (next_src.len() * size_of::<u16>()) as u32,
                            0,
                        );
                    }
                }
            }
        );

        let _transfer = dpi.send_bounced(buf, source).map_err(|e| e.0).unwrap();

        Ok(Self {
            frame_buffer,
            _transfer,
        })
    }
}

impl OriginDimensions for Lcd {
    fn size(&self) -> Size {
        Self::DIMS
    }
}

impl DrawTarget for Lcd {
    type Color = Rgb565;
    type Error = ();

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        pixels
            .into_iter()
            .flat_map(|Pixel(point, color)| {
                self.frame_buffer
                    .get(point.y as usize)?
                    .get(point.x as usize)?
                    .set(u16::from_ne_bytes(color.to_ne_bytes()));
                Some(())
            })
            .last();
        Ok(())
    }

    fn fill_contiguous<I>(&mut self, area: &Rectangle, colors: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Self::Color>,
    {
        let clipped = area.intersection(&self.bounding_box());
        if clipped != *area || area.is_zero_sized() {
            return self.draw_iter(
                area.points()
                    .zip(colors)
                    .map(|(point, color)| Pixel(point, color)),
            );
        }
        let x0 = area.top_left.x as usize;
        let y0 = area.top_left.y as usize;
        let width = area.size.width as usize;
        let mut colors = colors.into_iter();
        for row in &self.frame_buffer[y0..y0 + area.size.height as usize] {
            for (px, color) in row[x0..x0 + width].iter().zip(&mut colors) {
                px.set(color.into_storage());
            }
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Self::Color) -> Result<(), Self::Error> {
        let area = area.intersection(&self.bounding_box());
        if area.is_zero_sized() {
            return Ok(());
        }
        let x0 = area.top_left.x as usize;
        let y0 = area.top_left.y as usize;
        let width = area.size.width as usize;
        let raw = color.into_storage();
        for row in &self.frame_buffer[y0..y0 + area.size.height as usize] {
            row[x0..x0 + width].iter().for_each(|p| p.set(raw));
        }
        Ok(())
    }
}
