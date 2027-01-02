//! Continuous bounce-buffered refresh for the ST7701S RGB panel.
//!
//! The ST7701S has no frame memory in RGB mode, so the whole frame has to be
//! sent continuously. The frame buffer is in PSRAM, which shares its bus with
//! flash, and a DMA reading it directly competes with drawing and can fall
//! behind. Like ESP-IDF's RGB panel driver, [`DpiBounceTransfer`] loops over
//! two bounce buffers in internal RAM and copies the next lines from the PSRAM
//! frame buffer into whichever half just finished in its EOF interrupt. The
//! interrupt reads the frame buffer through the same cache that drawing writes
//! to, so drawing needs no write-back and never has to stop the panel, while
//! `Cache_Start_DCache_Preload` preloads the next batch in the background. If
//! the DMA falls behind anyway, the VSYNC handler restarts the transfer from
//! the top so an underrun only corrupts a single frame.

use super::{Frame, HEIGHT, Line, WIDTH};
use core::cell::UnsafeCell;
use core::marker::PhantomData;
use esp_hal::dma::aligned::{DmaAlignedMut, InternalMemory};
use esp_hal::dma::{
    CHUNK_SIZE, DmaAlignmentError, DmaBufError, DmaDescriptor, DmaError, DmaTxBuffer, Owner,
    Preparation,
};
use esp_hal::interrupt::{DEFAULT_INTERRUPT_HANDLER, InterruptHandler, Priority};
use esp_hal::lcd_cam::lcd::dpi::{Dpi, DpiInterrupt, DpiTransfer};
use esp_hal::peripherals;
use esp_hal::{Blocking, ram};

/// Lines per bounce half. The interrupt has as long as the panel takes to show
/// them (~0.7 ms) to refill the other half.
const BOUNCE_LINES: usize = 20;
const BOUNCES_PER_FRAME: usize = HEIGHT / BOUNCE_LINES;
const _: () = assert!(HEIGHT.is_multiple_of(BOUNCE_LINES));

/// `DmaPeripheral::LCD_CAM` selector value in `DMA.ch(i).out_peri_sel` on ESP32-S3.
const LCD_CAM_PERI_SEL: u8 = 5;
const DMA_OUT_INTERRUPTS: [peripherals::Interrupt; 5] = [
    peripherals::Interrupt::DMA_OUT_CH0,
    peripherals::Interrupt::DMA_OUT_CH1,
    peripherals::Interrupt::DMA_OUT_CH2,
    peripherals::Interrupt::DMA_OUT_CH3,
    peripherals::Interrupt::DMA_OUT_CH4,
];

/// DMA ping-pong bounce transmit buffer.
pub(super) struct DmaBounceBuf {
    descriptors: DmaAlignedMut<'static, [DmaDescriptor]>,
    buffer: DmaAlignedMut<'static, [u8]>,
}

impl DmaBounceBuf {
    fn new(
        mut descriptors: DmaAlignedMut<'static, [DmaDescriptor]>,
        mut buffer: DmaAlignedMut<'static, [u8]>,
    ) -> Result<Self, DmaBufError> {
        if buffer.len() < 2 {
            return Err(DmaBufError::BufferTooSmall);
        }
        if !buffer.len().is_multiple_of(2) {
            return Err(DmaAlignmentError::Size.into());
        }

        let half_len = buffer.len() / 2;
        let required_align = align_of::<InternalMemory<()>>();
        if !(buffer.as_ptr() as usize).is_multiple_of(required_align) {
            return Err(DmaAlignmentError::Address.into());
        }
        if !half_len.is_multiple_of(required_align) {
            return Err(DmaAlignmentError::Size.into());
        }

        let chunks_per_half = half_len.div_ceil(CHUNK_SIZE);
        let used_descriptors = 2 * chunks_per_half;
        if descriptors.len() < used_descriptors {
            return Err(DmaBufError::InsufficientDescriptors);
        }

        let (half0, half1) = buffer.split_at_mut(half_len);
        let ring = &mut descriptors[..used_descriptors];
        let (descs0, descs1) = ring.split_at_mut(chunks_per_half);
        for (descs, half) in [(descs0, half0), (descs1, half1)] {
            for (i, (desc, chunk)) in descs
                .iter_mut()
                .zip(half.chunks_mut(CHUNK_SIZE))
                .enumerate()
            {
                desc.buffer = chunk.as_mut_ptr();
                desc.set_size(chunk.len());
                desc.set_length(chunk.len());
                desc.set_suc_eof(i == chunks_per_half - 1);
                desc.set_owner(Owner::Dma);
            }
        }

        let base = ring.as_mut_ptr();
        for (i, desc) in ring.iter_mut().enumerate() {
            desc.next = base.wrapping_add((i + 1) % used_descriptors);
        }

        Ok(Self {
            descriptors,
            buffer,
        })
    }

    #[inline(always)]
    fn fill_with(&mut self, mut f: impl FnMut(&mut [u8])) {
        let half = self.buffer.len() / 2;
        let (first, second) = self.buffer.split_at_mut(half);
        f(first);
        f(second);
    }
}

unsafe impl DmaTxBuffer for DmaBounceBuf {
    type View = DmaBounceBufView;
    type Final = DmaBounceBuf;

    fn prepare(&mut self) -> Preparation {
        Preparation {
            start: self.descriptors.as_mut_ptr(),
            accesses_psram: false,
            burst_align: None,
            // The descriptors loop without resetting the owner bit, so the
            // DMA must not check it.
            check_owner: Some(false),
            auto_write_back: false,
        }
    }

    fn into_view(self) -> Self::View {
        DmaBounceBufView {
            buf: self,
            second_half: false,
            bounces: 0,
        }
    }

    fn from_view(view: Self::View) -> Self::Final {
        view.buf
    }
}

pub(super) struct DmaBounceBufView {
    buf: DmaBounceBuf,
    second_half: bool,
    bounces: usize,
}

impl DmaBounceBufView {
    #[inline(always)]
    fn take_bounces(&mut self) -> usize {
        core::mem::replace(&mut self.bounces, 0)
    }

    #[inline(always)]
    fn refill_with(&mut self, f: impl FnOnce(&mut [u8])) {
        let half_len = self.buf.buffer.len() / 2;
        let half = if self.second_half {
            &mut self.buf.buffer[half_len..]
        } else {
            &mut self.buf.buffer[..half_len]
        };
        f(half);
        self.second_half = !self.second_half;
        self.bounces = self.bounces.wrapping_add(1);
    }
}

struct BounceState {
    transfer: Option<DpiTransfer<'static, DmaBounceBuf, Blocking>>,
    frame_buffer: Option<&'static Frame>,
    next_bounce: usize,
    dma_ch: usize,
}

struct BounceStateCell(UnsafeCell<BounceState>);

// SAFETY: `BOUNCE_STATE` is populated only while no bounced transfer is active
// and accessed exclusively on the core that called `DpiBounceTransfer::start`.
// Both ISRs share the same `Priority` so they cannot preempt each other, setup
// and teardown mask interrupts via `xtensa_lx::interrupt::free`, and
// `DpiBounceTransfer` is `!Send + !Sync` so `Drop` always runs on that core.
unsafe impl Sync for BounceStateCell {}

static BOUNCE_STATE: BounceStateCell = BounceStateCell(UnsafeCell::new(BounceState {
    transfer: None,
    frame_buffer: None,
    next_bounce: 0,
    dma_ch: 0,
}));

#[ram]
fn fill_half(frame_buffer: &Frame, bounce_idx: usize, dst: &mut [u8]) {
    let src = frame_buffer[bounce_idx * BOUNCE_LINES..]
        .first_chunk::<BOUNCE_LINES>()
        .unwrap()
        .as_flattened();
    let dst: &mut [[u8; 2]; BOUNCE_LINES * WIDTH] = dst.as_chunks_mut::<2>().0.try_into().unwrap();

    for (dst_px, src_px) in dst.iter_mut().zip(src) {
        *dst_px = src_px.get().to_ne_bytes();
    }

    // Pull the next bounce batch from PSRAM into DCache in the background while
    // the panel scans out the current lines (~0.7 ms), so the next interrupt's
    // copy hits L1 cache.
    let next_idx = (bounce_idx + 1) % BOUNCES_PER_FRAME;
    let next_src = frame_buffer[next_idx * BOUNCE_LINES..]
        .first_chunk::<BOUNCE_LINES>()
        .unwrap();
    unsafe {
        unsafe extern "C" {
            /// Starts loading `size` bytes from `addr` into the data cache, in the
            /// background. `order` 0 loads them in ascending order.
            fn Cache_Start_DCache_Preload(addr: u32, size: u32, order: u32) -> u32;
            /// Non-zero once the last preload has finished.
            fn Cache_DCache_Preload_Done() -> u32;
        }
        if Cache_DCache_Preload_Done() != 0 {
            Cache_Start_DCache_Preload(next_src.as_ptr() as u32, size_of_val(next_src) as u32, 0);
        }
    }
}

#[ram]
extern "C" fn bounce_eof_isr() {
    // SAFETY: Same core-local priority exclusivity as described on `BounceStateCell`.
    let state = unsafe { &mut *BOUNCE_STATE.0.get() };
    let (Some(transfer), Some(frame_buffer)) = (state.transfer.as_mut(), state.frame_buffer) else {
        return;
    };
    peripherals::DMA::regs()
        .ch(state.dma_ch)
        .out_int()
        .clr()
        .write(|w| w.out_eof().clear_bit_by_one());
    let idx = state.next_bounce;
    transfer.refill_with(|half| fill_half(frame_buffer, idx, half));
    state.next_bounce = (idx + 1) % BOUNCES_PER_FRAME;
}

#[ram]
extern "C" fn bounce_vsync_isr() {
    // SAFETY: Same core-local priority exclusivity as described on `BounceStateCell`.
    let state = unsafe { &mut *BOUNCE_STATE.0.get() };
    let (Some(transfer), Some(frame_buffer)) = (state.transfer.as_mut(), state.frame_buffer) else {
        return;
    };
    transfer.clear_interrupts(DpiInterrupt::Vsync);
    if transfer.take_bounces() != BOUNCES_PER_FRAME {
        let (dpi, mut buf) = state.transfer.take().unwrap().stop();
        let mut next_bounce = 0;
        buf.fill_with(|half| {
            fill_half(frame_buffer, next_bounce, half);
            next_bounce = (next_bounce + 1) % BOUNCES_PER_FRAME;
        });
        state.next_bounce = next_bounce;
        let transfer = dpi.send(true, buf).map_err(|e| e.0).unwrap();
        state.transfer = Some(transfer);
    }
}

/// Active continuous bounce-buffered DPI transfer.
///
/// Dropping this handle stops the LCD and DMA and disables the refresh
/// interrupts. It is `!Send + !Sync` so teardown always runs on the core where
/// the interrupts were bound.
#[must_use = "dropping DpiBounceTransfer stops the continuous DPI refresh"]
pub(super) struct DpiBounceTransfer {
    _not_send_sync: PhantomData<*const ()>,
}

impl DpiBounceTransfer {
    /// Continuously streams `frame_buffer` through an internal-RAM bounce
    /// buffer, refilling one half in an IRAM interrupt handler at `priority` on
    /// each DMA TX `Eof`, and restarting from the top on `Vsync` if the DMA
    /// fell behind.
    pub(super) fn start(
        dpi: Dpi<'static, Blocking>,
        frame_buffer: &'static Frame,
        priority: Priority,
    ) -> Result<Self, (DmaError, Dpi<'static, Blocking>, DmaBounceBuf)> {
        let dma_ch = (0..DMA_OUT_INTERRUPTS.len())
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

        // Bind handlers outside `xtensa_lx::interrupt::free`, which saves and
        // restores `INTENABLE` and would undo CPU interrupt bits enabled inside
        // the closure.
        peripherals::LCD_CAM::regs()
            .lc_dma_int_ena()
            .modify(|_, w| w.lcd_vsync_int_ena().clear_bit());
        esp_hal::interrupt::bind_handler(
            DMA_OUT_INTERRUPTS[dma_ch],
            InterruptHandler::new(bounce_eof_isr, priority),
        );
        esp_hal::interrupt::bind_handler(
            peripherals::Interrupt::LCD_CAM,
            InterruptHandler::new(bounce_vsync_isr, priority),
        );

        let mut buf = {
            const SIZE: usize = 2 * BOUNCE_LINES * size_of::<Line>();
            const DESCS: usize = 2 * (SIZE / 2).div_ceil(CHUNK_SIZE);
            static mut DESCRIPTORS: InternalMemory<[DmaDescriptor; DESCS]> =
                InternalMemory::new([DmaDescriptor::EMPTY; DESCS]);
            static mut BUFFER: InternalMemory<[u8; SIZE]> = InternalMemory::new([0; SIZE]);
            // SAFETY: `start` is only called once (from `Lcd::new`, which consumes `LCD_CAM<'static>`).
            let (descriptors, buffer) = unsafe {
                (
                    (&mut *(&raw mut DESCRIPTORS)).get_mut().unsize(),
                    (&mut *(&raw mut BUFFER)).get_mut().unsize(),
                )
            };
            DmaBounceBuf::new(descriptors, buffer).unwrap()
        };
        let mut next_bounce = 0;
        buf.fill_with(|half| {
            fill_half(frame_buffer, next_bounce, half);
            next_bounce = (next_bounce + 1) % BOUNCES_PER_FRAME;
        });

        // EOF as soon as the DMA has read a bounce buffer, rather than once
        // the LCD has taken the data, so that the refill starts as early as
        // possible.
        let ch = peripherals::DMA::regs().ch(dma_ch);
        ch.out_conf0().modify(|_, w| w.out_eof_mode().clear_bit());

        let transfer = dpi.send(true, buf)?;

        esp_hal::xtensa_lx::interrupt::free(|| {
            // SAFETY: Interrupts are masked on this core and `BOUNCE_STATE` is empty.
            let state = unsafe { &mut *BOUNCE_STATE.0.get() };
            assert!(
                state.transfer.is_none(),
                "a bounced DPI transfer is already active"
            );
            state.frame_buffer = Some(frame_buffer);
            state.next_bounce = next_bounce;
            state.dma_ch = dma_ch;
            ch.out_int().clr().write(|w| w.out_eof().clear_bit_by_one());
            ch.out_int().ena().modify(|_, w| w.out_eof().set_bit());
            let lcd = peripherals::LCD_CAM::regs();
            lcd.lc_dma_int_clr()
                .write(|w| w.lcd_vsync_int_clr().set_bit());
            lcd.lc_dma_int_ena()
                .modify(|_, w| w.lcd_vsync_int_ena().set_bit());
            state.transfer = Some(transfer);
        });

        Ok(Self {
            _not_send_sync: PhantomData,
        })
    }
}

impl Drop for DpiBounceTransfer {
    fn drop(&mut self) {
        let (transfer, dma_ch) = esp_hal::xtensa_lx::interrupt::free(|| {
            // SAFETY: Interrupts are masked on this core and `DpiBounceTransfer` is `!Send + !Sync`.
            let state = unsafe { &mut *BOUNCE_STATE.0.get() };
            let transfer = state.transfer.take().unwrap();
            let dma_ch = state.dma_ch;
            peripherals::DMA::regs()
                .ch(dma_ch)
                .out_int()
                .ena()
                .modify(|_, w| w.out_eof().clear_bit());
            peripherals::LCD_CAM::regs()
                .lc_dma_int_ena()
                .modify(|_, w| w.lcd_vsync_int_ena().clear_bit());
            state.frame_buffer = None;
            (transfer, dma_ch)
        });
        drop(transfer.stop());
        esp_hal::interrupt::bind_handler(DMA_OUT_INTERRUPTS[dma_ch], DEFAULT_INTERRUPT_HANDLER);
        esp_hal::interrupt::bind_handler(
            peripherals::Interrupt::LCD_CAM,
            DEFAULT_INTERRUPT_HANDLER,
        );
    }
}
