use core::alloc::Layout;
use core::future::Future;
use core::mem;
use core::pin::pin;
use core::sync::atomic::{AtomicPtr, AtomicUsize, Ordering};
use core::task::{Context, Waker};
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::Rectangle;
use embedded_hal_async::delay::DelayNs;
use esp_hal::dma::{DmaChannel, DmaDescriptor, DmaTxBuffer, Owner, Preparation};
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::interrupt::Priority;
use esp_hal::lcd_cam::lcd::dpi::{Config as DpiConfig, Dpi, Format, FrameTiming};
use esp_hal::lcd_cam::lcd::{ClockMode, Phase, Polarity};
use esp_hal::lcd_cam::LcdCam;
use esp_hal::peripherals::{self, Interrupt};
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::Rate;
use esp_hal::xtensa_lx::singleton;
use esp_hal::{handler, ram};

// The LCD is refreshed from a frame buffer in PSRAM, which 64-byte cache lines
// read in fewer bus transactions (as ESP-IDF recommends for RGB panels).
const _: () = assert!(
    match option_env!("ESP_HAL_CONFIG_DATA_CACHE_LINE_SIZE") {
        Some(v) => matches!(v.as_bytes(), b"64B"),
        None => false,
    },
    "set ESP_HAL_CONFIG_DATA_CACHE_LINE_SIZE = \"64B\" in .cargo/config.toml"
);

/// Pixel clock. ~35 fps with the porches below. Lower means less PSRAM
/// bandwidth (fewer glitches under load) but more risk of visible flicker.
const PCLK_MHZ: Rate = Rate::from_mhz(10);

pub struct Peripherals {
    pub(crate) channel: peripherals::DMA_CH2<'static>,
    pub(crate) lcd_cam: peripherals::LCD_CAM<'static>,
    pub(crate) gpio0: peripherals::GPIO0<'static>,
    pub(crate) gpio1: peripherals::GPIO1<'static>,
    pub(crate) gpio2: peripherals::GPIO2<'static>,
    pub(crate) gpio3: peripherals::GPIO3<'static>,
    pub(crate) gpio4: peripherals::GPIO4<'static>,
    pub(crate) gpio5: peripherals::GPIO5<'static>,
    pub(crate) gpio6: peripherals::GPIO6<'static>,
    pub(crate) gpio7: peripherals::GPIO7<'static>,
    pub(crate) gpio8: peripherals::GPIO8<'static>,
    pub(crate) gpio9: peripherals::GPIO9<'static>,
    pub(crate) gpio10: peripherals::GPIO10<'static>,
    pub(crate) gpio11: peripherals::GPIO11<'static>,
    pub(crate) gpio12: peripherals::GPIO12<'static>,
    pub(crate) gpio13: peripherals::GPIO13<'static>,
    pub(crate) gpio14: peripherals::GPIO14<'static>,
    pub(crate) gpio15: peripherals::GPIO15<'static>,
    pub(crate) hsync: peripherals::GPIO16<'static>,
    pub(crate) vsync: peripherals::GPIO17<'static>,
    pub(crate) de: peripherals::GPIO18<'static>,
    pub(crate) pclk: peripherals::GPIO21<'static>,
    pub(crate) cs: crate::PxOutput,
    pub(crate) reset: crate::PxOutput,
    pub(crate) gpio41: peripherals::GPIO41<'static>,
    pub(crate) gpio48: peripherals::GPIO48<'static>,
    /// The second core, which refreshes the panel and draws on it.
    pub(crate) cpu_ctrl: peripherals::CPU_CTRL<'static>,
}

pub struct Lcd(&'static mut FrameBuffer);

impl Lcd {
    /// The panel's size in pixels.
    pub const DIMS: Size = Size::new_equal(480);
}

// Refresh
//
// The ST7701S has no frame memory in RGB mode, so the whole frame has to be
// sent continuously. The frame buffer is in PSRAM, which shares its bus with
// flash, and a DMA reading it directly competes with drawing and can fall
// behind. So, like ESP-IDF's RGB panel driver, the GDMA loops over two bounce
// buffers in internal RAM instead, and its EOF interrupt copies the next lines
// of the frame buffer into whichever one it has just finished. The interrupt
// reads the frame buffer through the same cache that drawing writes to, so
// drawing needs no write-back and never has to stop the panel. If the DMA
// falls behind anyway, the VSYNC interrupt restarts the LCD and the DMA from
// the top, so an underrun only corrupts a single frame.

type FrameBuffer = [[u16; WIDTH]; HEIGHT];

const WIDTH: usize = Lcd::DIMS.width as usize;
const HEIGHT: usize = Lcd::DIMS.height as usize;

/// Lines per bounce buffer. The interrupt has as long as the panel takes to
/// show them (~1.1 ms) to refill the other one.
const BOUNCE_LINES: usize = 20;
const BOUNCE_PIXELS: usize = BOUNCE_LINES * WIDTH;
/// Bounce buffers sent per frame, each ending with an EOF interrupt. Even, so
/// that every frame starts with the first bounce buffer.
const BOUNCES_PER_FRAME: usize = HEIGHT / BOUNCE_LINES;
const _: () = assert!(HEIGHT.is_multiple_of(BOUNCE_LINES) && BOUNCES_PER_FRAME.is_multiple_of(2));

/// Size of one DMA descriptor's chunk, at most 4095.
const DMA_CHUNK_SIZE: usize = 3200;
const CHUNKS_PER_BOUNCE: usize = BOUNCE_PIXELS * 2 / DMA_CHUNK_SIZE;
const _: () = assert!((BOUNCE_PIXELS * 2).is_multiple_of(DMA_CHUNK_SIZE));

/// GDMA channel used for the LCD (`DMA_CH2`).
const DMA_CH: usize = 2;

#[repr(C, align(4))]
struct BounceBuffer([u16; BOUNCE_PIXELS]);

static mut BOUNCE_BUFFERS: [BounceBuffer; 2] = [
    BounceBuffer([0; BOUNCE_PIXELS]),
    BounceBuffer([0; BOUNCE_PIXELS]),
];
/// Loops over both bounce buffers.
static mut RING_DESCRIPTORS: [DmaDescriptor; 2 * CHUNKS_PER_BOUNCE] =
    [DmaDescriptor::EMPTY; 2 * CHUNKS_PER_BOUNCE];

/// The frame buffer, for the interrupts.
static FRAME_BUFFER: AtomicPtr<u16> = AtomicPtr::new(core::ptr::null_mut());
/// The frame buffer line that the next refill copies from.
static NEXT_LINE: AtomicUsize = AtomicUsize::new(0);
/// EOF interrupts since the last VSYNC.
static EOFS: AtomicUsize = AtomicUsize::new(0);
/// Frames started over because the DMA didn't keep up.
static RESTARTS: AtomicUsize = AtomicUsize::new(0);

#[inline(always)]
fn ring() -> *mut DmaDescriptor {
    core::ptr::addr_of_mut!(RING_DESCRIPTORS) as *mut DmaDescriptor
}

#[inline(always)]
fn bounce_buffer(i: usize) -> *mut u16 {
    unsafe { core::ptr::addr_of_mut!(BOUNCE_BUFFERS[i].0) as *mut u16 }
}

/// Must only be called once, before the DMA uses the descriptors.
unsafe fn init_descriptors() {
    let ring = ring();
    let count = 2 * CHUNKS_PER_BOUNCE;
    for i in 0..count {
        unsafe {
            let d = &mut *ring.add(i);
            let chunk = i % CHUNKS_PER_BOUNCE;
            d.buffer =
                (bounce_buffer(i / CHUNKS_PER_BOUNCE) as *mut u8).add(chunk * DMA_CHUNK_SIZE);
            d.set_size(DMA_CHUNK_SIZE);
            d.set_length(DMA_CHUNK_SIZE);
            // The EOF interrupt marks the end of each bounce buffer.
            d.set_suc_eof(chunk == CHUNKS_PER_BOUNCE - 1);
            d.set_owner(Owner::Dma);
            d.next = ring.add((i + 1) % count);
        }
    }
}

/// The ring, for esp-hal to configure the DMA with.
struct BounceDma;

unsafe impl DmaTxBuffer for BounceDma {
    type View = Self;
    type Final = Self;

    fn prepare(&mut self) -> Preparation {
        Preparation {
            start: ring(),
            accesses_psram: false,
            burst_align: None,
            // The descriptors loop without resetting the owner bit, so the
            // DMA must not check it.
            check_owner: Some(false),
            auto_write_back: false,
        }
    }

    fn into_view(self) -> Self::View {
        self
    }

    fn from_view(view: Self::View) -> Self {
        view
    }
}

#[inline(always)]
fn spin(iterations: u32) {
    for _ in 0..iterations {
        core::hint::spin_loop();
    }
}

unsafe extern "C" {
    /// Starts loading `size` bytes from `addr` into the data cache, in the
    /// background. `order` 0 loads them in ascending order.
    fn Cache_Start_DCache_Preload(addr: u32, size: u32, order: u32) -> u32;
    /// Non-zero once the last preload has finished.
    fn Cache_DCache_Preload_Done() -> u32;
}

/// Copies the next lines of the frame buffer into bounce buffer `i`, then
/// has the cache load the lines after them while the panel shows these, so
/// that the next copy mostly reads from the cache (as ESP-IDF does).
#[inline(always)]
fn fill_bounce_buffer(i: usize) {
    let frame_buffer = FRAME_BUFFER.load(Ordering::Relaxed);
    let line = NEXT_LINE.load(Ordering::Relaxed);
    unsafe {
        core::ptr::copy_nonoverlapping(
            frame_buffer.add(line * WIDTH),
            bounce_buffer(i),
            BOUNCE_PIXELS,
        );
    }
    let next = (line + BOUNCE_LINES) % HEIGHT;
    NEXT_LINE.store(next, Ordering::Relaxed);
    unsafe {
        if Cache_DCache_Preload_Done() != 0 {
            Cache_Start_DCache_Preload(
                frame_buffer.add(next * WIDTH) as u32,
                (BOUNCE_PIXELS * 2) as u32,
                0,
            );
        }
    }
}

/// Starts sending frames continuously from the top of the frame buffer, in
/// the order ESP-IDF uses: reset the LCD, its FIFO and the DMA, fill both
/// bounce buffers, start the DMA, give it a moment to fill the LCD FIFO, then
/// start the LCD.
#[ram]
fn start() {
    let lcd = peripherals::LCD_CAM::regs();
    let ch = peripherals::DMA::regs().ch(DMA_CH);
    lcd.lcd_user().modify(|_, w| w.lcd_start().clear_bit());
    lcd.lcd_user().modify(|_, w| w.lcd_reset().set_bit());
    lcd.lcd_misc().modify(|_, w| w.lcd_afifo_reset().set_bit());

    // Stop and reset the DMA channel (keeps its configuration).
    ch.out_link().modify(|_, w| w.outlink_stop().set_bit());
    ch.out_conf0().modify(|_, w| w.out_rst().set_bit());
    ch.out_conf0().modify(|_, w| w.out_rst().clear_bit());

    NEXT_LINE.store(0, Ordering::Relaxed);
    EOFS.store(0, Ordering::Relaxed);
    fill_bounce_buffer(0);
    fill_bounce_buffer(1);

    ch.out_link()
        .modify(|_, w| unsafe { w.outlink_addr().bits(ring() as u32) });
    ch.out_link().modify(|_, w| w.outlink_start().set_bit());

    // ~1 µs for the DMA to pass data into the LCD FIFO.
    spin(240);

    lcd.lcd_misc()
        .modify(|_, w| w.lcd_next_frame_en().set_bit());
    lcd.lcd_user().modify(|_, w| {
        w.lcd_update().set_bit();
        w.lcd_start().set_bit()
    });
}

/// GDMA EOF interrupt: the DMA has read a bounce buffer, refill it.
#[handler(priority = Priority::Priority3)]
#[ram]
fn on_bounce_buffer_done() {
    peripherals::DMA::regs()
        .ch(DMA_CH)
        .out_int()
        .clr()
        .write(|w| w.out_eof().clear_bit_by_one());
    let eofs = EOFS.fetch_add(1, Ordering::Relaxed);
    fill_bounce_buffer(eofs % 2);
}

/// LCD VSYNC interrupt: if the DMA didn't keep up with the last frame, start
/// over from the top.
#[handler(priority = Priority::Priority3)]
#[ram]
fn on_vsync() {
    peripherals::LCD_CAM::regs()
        .lc_dma_int_clr()
        .write(|w| w.lcd_vsync_int_clr().set_bit());
    if EOFS.swap(0, Ordering::Relaxed) != BOUNCES_PER_FRAME {
        RESTARTS.fetch_add(1, Ordering::Relaxed);
        start();
    }
}

/// ST7701S 3-wire SPI (9-bit words: D/C bit + 8 data bits, MSB first, mode 3).
struct ThreeWireSpiBitBang<'a, D> {
    cs: crate::PxOutput,
    clk: Output<'static>,
    sdo: Output<'static>,
    delay: &'a mut D,
}

impl<D: DelayNs> ThreeWireSpiBitBang<'_, D> {
    async fn send_bit(&mut self, bit: bool) {
        self.sdo.set_level(Level::from(bit));
        // Panel samples on the rising edge
        self.clk.set_low();
        self.delay.delay_us(10).await;
        self.clk.set_high();
        self.delay.delay_us(10).await;
    }

    async fn send_word(&mut self, is_data: bool, byte: u8) {
        self.send_bit(is_data).await;
        for i in 0..8 {
            self.send_bit(byte & (0x80 >> i) != 0).await;
        }
    }

    /// Sends one command with its parameters, framed by CS so that a
    /// glitch can't desynchronise the 9-bit framing for the rest of the sequence.
    async fn write(&mut self, command: u8, data: &[u8]) {
        self.cs.set_low().unwrap();
        self.send_word(false, command).await;
        for &d in data {
            self.send_word(true, d).await;
        }
        self.cs.set_high().unwrap();
    }
}

#[derive(Copy, Clone)]
enum InitCmd {
    Cmd(u8, &'static [u8]),
    Delay(u32),
}

/// Init sequence for the SenseCAP Indicator panel, matching ESPHome's
/// `SEEED-INDICATOR-D1` model (mipi_rgb/models/st7701s.py).
const INIT: &[InitCmd] = &[
    // Command2 BK0
    InitCmd::Cmd(0xFF, &[0x77, 0x01, 0x00, 0x00, 0x10]),
    // Display line setting: (0x3B + 1) * 8 = 480 lines
    InitCmd::Cmd(0xC0, &[0x3B, 0x00]),
    // Porch control: VBP = 13, VFP = 2
    InitCmd::Cmd(0xC1, &[0x0D, 0x02]),
    // Inversion selection & frame rate
    InitCmd::Cmd(0xC2, &[0x31, 0x05]),
    // Positive voltage gamma control
    InitCmd::Cmd(
        0xB0,
        &[
            0x00, 0x11, 0x18, 0x0E, 0x11, 0x06, 0x07, 0x08, 0x07, 0x22, 0x04, 0x12, 0x0F, 0xAA,
            0x31, 0x18,
        ],
    ),
    // Negative voltage gamma control
    InitCmd::Cmd(
        0xB1,
        &[
            0x00, 0x11, 0x19, 0x0E, 0x12, 0x07, 0x08, 0x08, 0x08, 0x22, 0x04, 0x11, 0x11, 0xA9,
            0x32, 0x18,
        ],
    ),
    // Command2 BK1
    InitCmd::Cmd(0xFF, &[0x77, 0x01, 0x00, 0x00, 0x11]),
    // Vop amplitude
    InitCmd::Cmd(0xB0, &[0x60]),
    // VCOM amplitude
    InitCmd::Cmd(0xB1, &[0x32]),
    // VGH voltage
    InitCmd::Cmd(0xB2, &[0x07]),
    // TEST command
    InitCmd::Cmd(0xB3, &[0x80]),
    // VGL voltage
    InitCmd::Cmd(0xB5, &[0x49]),
    // Power control 1
    InitCmd::Cmd(0xB7, &[0x85]),
    // Power control 2
    InitCmd::Cmd(0xB8, &[0x21]),
    // Source pre_drive timing set1
    InitCmd::Cmd(0xC1, &[0x78]),
    // Source pre_drive timing set2
    InitCmd::Cmd(0xC2, &[0x78]),
    // GIP (gate driver timing). Without these the panel never scans.
    InitCmd::Cmd(0xE0, &[0x00, 0x1B, 0x02]),
    InitCmd::Cmd(
        0xE1,
        &[
            0x08, 0xA0, 0x00, 0x00, 0x07, 0xA0, 0x00, 0x00, 0x00, 0x44, 0x44,
        ],
    ),
    InitCmd::Cmd(
        0xE2,
        &[
            0x11, 0x11, 0x44, 0x44, 0xED, 0xA0, 0x00, 0x00, 0xEC, 0xA0, 0x00, 0x00,
        ],
    ),
    InitCmd::Cmd(0xE3, &[0x00, 0x00, 0x11, 0x11]),
    InitCmd::Cmd(0xE4, &[0x44, 0x44]),
    InitCmd::Cmd(
        0xE5,
        &[
            0x0A, 0xE9, 0xD8, 0xA0, 0x0C, 0xEB, 0xD8, 0xA0, 0x0E, 0xED, 0xD8, 0xA0, 0x10, 0xEF,
            0xD8, 0xA0,
        ],
    ),
    InitCmd::Cmd(0xE6, &[0x00, 0x00, 0x11, 0x11]),
    InitCmd::Cmd(0xE7, &[0x44, 0x44]),
    InitCmd::Cmd(
        0xE8,
        &[
            0x09, 0xE8, 0xD8, 0xA0, 0x0B, 0xEA, 0xD8, 0xA0, 0x0D, 0xEC, 0xD8, 0xA0, 0x0F, 0xEE,
            0xD8, 0xA0,
        ],
    ),
    InitCmd::Cmd(0xEB, &[0x02, 0x00, 0xE4, 0xE4, 0x88, 0x00, 0x40]),
    InitCmd::Cmd(0xEC, &[0x3C, 0x00]),
    InitCmd::Cmd(
        0xED,
        &[
            0xAB, 0x89, 0x76, 0x54, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x20, 0x45, 0x67,
            0x98, 0xBA,
        ],
    ),
    // Command2 BK3
    InitCmd::Cmd(0xFF, &[0x77, 0x01, 0x00, 0x00, 0x13]),
    InitCmd::Cmd(0xE5, &[0xE4]),
    // Command2 BK0
    InitCmd::Cmd(0xFF, &[0x77, 0x01, 0x00, 0x00, 0x10]),
    // Color control
    InitCmd::Cmd(0xCD, &[0x08]),
    // Source direction control: SS = 1 (mirror x)
    InitCmd::Cmd(0xC7, &[0x04]),
    // Command2 off
    InitCmd::Cmd(0xFF, &[0x77, 0x01, 0x00, 0x00, 0x00]),
    // Memory data access control: ML = 1 (mirror y), RGB order
    InitCmd::Cmd(0x36, &[0x10]),
    // Interface pixel format: VIPF = 110 => 18 bit, as ESPHome uses for this board
    // (the panel's colour LSBs aren't wired to the ESP32)
    InitCmd::Cmd(0x3A, &[0x60]),
    // Display inversion on
    InitCmd::Cmd(0x21, &[]),
    // Sleep out
    InitCmd::Cmd(0x11, &[]),
    InitCmd::Delay(120),
    // Display on
    InitCmd::Cmd(0x29, &[]),
    InitCmd::Delay(20),
];

impl Lcd {
    /// Initialises the panel, then starts the second core, which refreshes it
    /// and runs the future that `draw` returns for it. The panel shows colour
    /// bars until the first drawing.
    ///
    /// The second core handles the refresh interrupts, which preempt the
    /// drawing, so neither delays nor is delayed by the first core's tasks
    /// and interrupts. The drawing is all that runs on that core, so instead
    /// of an executor, it polls the future continuously: it should never
    /// sleep for long. Once the future completes, the core only handles the
    /// refresh interrupts.
    pub async fn start<F: Future<Output = !>>(
        p: Peripherals,
        delay: &mut impl DelayNs,
        draw: impl FnOnce(Lcd) -> F + Send + 'static,
    ) {
        let Peripherals {
            channel,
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
            hsync,
            mut vsync,
            de,
            pclk,
            mut cs,
            mut reset,
            gpio41,
            gpio48,
            cpu_ctrl,
        } = p;

        // Hardware reset: the panel ignores commands for 5 ms after reset is
        // released and needs 120 ms before Sleep Out.
        cs.set_high().unwrap();
        reset.set_low().unwrap();
        delay.delay_ms(10).await;
        reset.set_high().unwrap();
        delay.delay_ms(120).await;

        {
            let _vsync_must_be_high_during_setup =
                Output::new(vsync.reborrow(), Level::High, OutputConfig::default());

            let mut spi = ThreeWireSpiBitBang {
                cs,
                // SPI mode 3: clock idles high
                clk: Output::new(gpio41, Level::High, OutputConfig::default()),
                sdo: Output::new(gpio48, Level::Low, OutputConfig::default()),
                delay,
            };

            for cmd in INIT {
                match *cmd {
                    InitCmd::Cmd(cmd, data) => spi.write(cmd, data).await,
                    InitCmd::Delay(millis) => spi.delay.delay_ms(millis).await,
                }
            }
        }

        // The frame buffer is too big for internal RAM, so it ends up in PSRAM.
        let frame_buffer = unsafe {
            let ptr = alloc::alloc::alloc_zeroed(Layout::new::<FrameBuffer>());
            assert!(!ptr.is_null(), "Failed to allocate frame buffer");
            &mut *(ptr as *mut FrameBuffer)
        };

        // Colour bars until the first real redraw, so a working panel is
        // visible immediately, independent of WiFi/NTP/data.
        const BARS: [u16; 8] = [
            0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000,
        ];
        for row in frame_buffer.iter_mut() {
            for (x, px) in row.iter_mut().enumerate() {
                *px = BARS[x * BARS.len() / Self::DIMS.width as usize];
            }
        }

        FRAME_BUFFER.store(frame_buffer.as_mut_ptr() as *mut u16, Ordering::Relaxed);
        unsafe { init_descriptors() };

        // Timings from ESPHome's SEEED-INDICATOR-D1 model:
        // hsync: front porch 10, pulse 8, back porch 50
        // vsync: front porch 10, pulse 8, back porch 20
        // esp-hal's "blank front porch" is pulse + back porch.
        const H_FP: usize = 10;
        const H_PW: usize = 8;
        const H_BP: usize = 50;
        const V_FP: usize = 10;
        const V_PW: usize = 8;
        const V_BP: usize = 20;

        let config = DpiConfig::default()
            .with_frequency(PCLK_MHZ)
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
                horizontal_active_width: Self::DIMS.width as usize,
                hsync_width: H_PW,
                horizontal_blank_front_porch: H_PW + H_BP,
                horizontal_total_width: Self::DIMS.width as usize + H_FP + H_PW + H_BP,

                vertical_active_height: Self::DIMS.height as usize,
                vsync_width: V_PW,
                vertical_blank_front_porch: V_PW + V_BP,
                vertical_total_height: Self::DIMS.height as usize + V_FP + V_PW + V_BP,

                hsync_position: 0,
            })
            // Active-low sync pulses, active-high DE
            .with_vsync_idle_level(Level::High)
            .with_hsync_idle_level(Level::High)
            .with_de_idle_level(Level::Low);

        // The board wires the bus in reverse: GPIO15 is the blue LSB and
        // GPIO0 the red MSB (see ESPHome's data_pins for this board).
        let dpi = Dpi::new(LcdCam::new(lcd_cam).lcd, channel.split().1, config)
            .unwrap()
            .with_vsync(vsync)
            .with_hsync(hsync)
            .with_de(de)
            .with_pclk(pclk)
            // Blue
            .with_data0(gpio15)
            .with_data1(gpio14)
            .with_data2(gpio13)
            .with_data3(gpio12)
            .with_data4(gpio11)
            // Green
            .with_data5(gpio10)
            .with_data6(gpio9)
            .with_data7(gpio8)
            .with_data8(gpio7)
            .with_data9(gpio6)
            .with_data10(gpio5)
            // Red
            .with_data11(gpio4)
            .with_data12(gpio3)
            .with_data13(gpio2)
            .with_data14(gpio1)
            .with_data15(gpio0);

        // Let esp-hal configure the DMA channel and LCD by sending one frame,
        // then take over. The transfer is leaked so dropping it can't stop the
        // peripherals.
        let transfer = dpi.send(false, BounceDma).map_err(|e| e.0).unwrap();
        while !transfer.is_done() {
            delay.delay_ms(1).await;
        }
        mem::forget(transfer);

        // EOF as soon as the DMA has read a bounce buffer, rather than once
        // the LCD has taken the data, so that the refill starts as early as
        // possible.
        peripherals::DMA::regs()
            .ch(DMA_CH)
            .out_conf0()
            .modify(|_, w| w.out_eof_mode().clear_bit());

        let lcd = Self(frame_buffer);
        let stack = singleton!(: Stack<{ 16 * 1024 }> = Stack::new()).expect("called once");
        let second_core = CpuControl::new(cpu_ctrl)
            .start_app_core(stack, move || {
                // Interrupts are handled on the core that binds them.
                start_refresh();
                let mut drawing = pin!(draw(lcd));
                let mut cx = Context::from_waker(Waker::noop());
                loop {
                    let core::task::Poll::Pending = drawing.as_mut().poll(&mut cx);
                }
            })
            .unwrap();
        // Dropping the guard would park the second core.
        mem::forget(second_core);
    }

    /// How many frames were started over since boot, because refreshing the
    /// panel fell behind.
    pub fn restarts() -> usize {
        RESTARTS.load(Ordering::Relaxed)
    }
}

/// Starts refreshing the panel, with the refresh interrupts on the calling
/// core.
fn start_refresh() {
    esp_hal::interrupt::bind_handler(Interrupt::DMA_OUT_CH2, on_bounce_buffer_done);
    esp_hal::interrupt::bind_handler(Interrupt::LCD_CAM, on_vsync);
    start();
    // A refill missed between starting and enabling the interrupts only makes
    // the first VSYNC start over.
    let ch = peripherals::DMA::regs().ch(DMA_CH);
    ch.out_int().clr().write(|w| w.out_eof().clear_bit_by_one());
    ch.out_int().ena().modify(|_, w| w.out_eof().set_bit());
    let lcd = peripherals::LCD_CAM::regs();
    lcd.lc_dma_int_clr()
        .write(|w| w.lcd_vsync_int_clr().set_bit());
    lcd.lc_dma_int_ena()
        .modify(|_, w| w.lcd_vsync_int_ena().set_bit());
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
                *self
                    .0
                    .get_mut(point.y as usize)?
                    .get_mut(point.x as usize)? = u16::from_ne_bytes(color.to_ne_bytes());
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
        for row in &mut self.0[y0..y0 + area.size.height as usize] {
            for (px, color) in row[x0..x0 + width].iter_mut().zip(&mut colors) {
                *px = color.into_storage();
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
        for row in &mut self.0[y0..y0 + area.size.height as usize] {
            row[x0..x0 + width].fill(raw);
        }
        Ok(())
    }
}
