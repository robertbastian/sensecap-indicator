//! Peripheral-agnostic continuous bounce-buffered DMA streaming.
//!
//! Loops over two internal-RAM bounce halves via [`DmaBounceBuf`], calling a
//! user-supplied refill closure from an IRAM interrupt handler on each DMA TX
//! `Eof` and optionally restarting from offset `0` when the target signals a
//! resync (for example, `Vsync` on DPI).
//!
//! Use [`dma_bounce_buffer!`] to statically allocate the bounce buffer and
//! descriptors, [`dma_bounce_source!`] to define the [`DmaBounceSource`] and
//! its IRAM refill callback, and a peripheral's `send_bounced` method (calling
//! [`DmaBounceTransfer::start`]) to begin streaming.

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::ops::DerefMut;
use core::sync::atomic::{AtomicBool, Ordering};
use esp_hal::dma::aligned::{DmaAlignedMut, InternalMemory};
use esp_hal::dma::{
    CHUNK_SIZE, DmaAlignmentError, DmaBufError, DmaDescriptor, DmaError, DmaTxBuffer, Owner,
    Preparation,
};
use esp_hal::interrupt::InterruptHandler;

/// DMA ping-pong bounce transmit buffer.
pub struct DmaBounceBuf {
    descriptors: DmaAlignedMut<'static, [DmaDescriptor]>,
    buffer: DmaAlignedMut<'static, [u8]>,
}

impl DmaBounceBuf {
    pub fn new(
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
    pub fn bounce_size(&self) -> usize {
        self.buffer.len() / 2
    }

    #[inline(always)]
    pub fn fill_with(&mut self, mut f: impl FnMut(&mut [u8])) {
        let half = self.bounce_size();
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

pub struct DmaBounceBufView {
    buf: DmaBounceBuf,
    second_half: bool,
    bounces: usize,
}

impl DmaBounceBufView {
    #[inline(always)]
    pub fn bounce_size(&self) -> usize {
        self.buf.bounce_size()
    }

    #[inline(always)]
    pub fn take_bounces(&mut self) -> usize {
        core::mem::replace(&mut self.bounces, 0)
    }

    #[inline(always)]
    pub fn refill_with(&mut self, f: impl FnOnce(&mut [u8])) {
        let half_len = self.bounce_size();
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

/// Statically allocates a [`DmaBounceBuf`] and its DMA descriptors in internal
/// RAM. Must only be executed once per call site.
macro_rules! dma_bounce_buffer {
    ($size:expr) => {{
        const SIZE: usize = $size;
        const DESCS: usize = 2 * (SIZE / 2).div_ceil(esp_hal::dma::CHUNK_SIZE);
        static mut DESCRIPTORS: esp_hal::dma::aligned::InternalMemory<
            [esp_hal::dma::DmaDescriptor; DESCS],
        > = esp_hal::dma::aligned::InternalMemory::new([esp_hal::dma::DmaDescriptor::EMPTY; DESCS]);
        static mut BUFFER: esp_hal::dma::aligned::InternalMemory<[u8; SIZE]> =
            esp_hal::dma::aligned::InternalMemory::new([0; SIZE]);
        // SAFETY: Each call site is expected to execute only once.
        let (descriptors, buffer) = unsafe {
            (
                (&mut *(&raw mut DESCRIPTORS)).get_mut().unsize(),
                (&mut *(&raw mut BUFFER)).get_mut().unsize(),
            )
        };
        $crate::dma_bounce::DmaBounceBuf::new(descriptors, buffer).unwrap()
    }};
}

pub(crate) use dma_bounce_buffer;

/// Peripheral-specific hooks for [`DmaBounceTransfer`].
#[doc(hidden)]
pub trait DmaBounceTarget: Sized + 'static {
    /// Active transfer handle wrapping the [`DmaBounceBufView`].
    type Transfer: DerefMut<Target = DmaBounceBufView>;

    /// Binds `handler` to the target's DMA (and optional resync) interrupts
    /// outside any critical section and starts streaming `buf`.
    fn start_bounce(
        self,
        buf: DmaBounceBuf,
        handler: InterruptHandler,
    ) -> Result<Self::Transfer, (DmaError, Self, DmaBounceBuf)>;

    /// Enables the target's DMA (and optional resync) interrupt sources.
    fn listen_bounce(transfer: &Self::Transfer);

    /// Disables the target's DMA (and optional resync) interrupt sources.
    fn unlisten_bounce(transfer: &Self::Transfer);

    /// Checks and clears the DMA TX `Eof` flag, returning `true` if asserted.
    fn poll_dma_eof(transfer: &Self::Transfer) -> bool;

    /// Checks and clears an optional peripheral resync interrupt, returning
    /// `true` if the transfer fell out of phase and must restart from offset `0`.
    #[inline(always)]
    fn poll_resync(transfer: &mut Self::Transfer, total_size: usize) -> bool {
        let _ = (transfer, total_size);
        false
    }

    /// Stops `transfer`, invokes `reprime` to refill both bounce halves from
    /// offset `0`, and restarts streaming.
    #[inline(always)]
    fn restart_bounce(
        transfer: Self::Transfer,
        reprime: impl FnOnce(&mut DmaBounceBuf),
    ) -> Self::Transfer {
        let _ = reprime;
        transfer
    }

    /// Stops `transfer`, restores default interrupt handlers, and returns the
    /// peripheral and bounce buffer.
    fn stop_bounce(transfer: Self::Transfer) -> (Self, DmaBounceBuf);
}

enum BounceInner<P: DmaBounceTarget, S> {
    Empty,
    Active {
        transfer: P::Transfer,
        user_state: S,
        total_size: usize,
        next_offset: usize,
    },
}

impl<P: DmaBounceTarget, S> Default for BounceInner<P, S> {
    fn default() -> Self {
        Self::Empty
    }
}

/// Static state backing a [`dma_bounce_source!`] call site.
#[doc(hidden)]
pub struct DmaBounceState<P: DmaBounceTarget, S> {
    in_use: AtomicBool,
    inner: UnsafeCell<BounceInner<P, S>>,
}

// SAFETY: `inner` starts as `BounceInner::Empty`, `in_use` prevents concurrent
// claims across cores, `DmaBounceTransfer<P, S>` is `!Send + !Sync` so
// `user_state` stays on the claiming core, `DmaBounceTransfer::start` binds the
// single `InterruptHandler` (at one `Priority`) on that core so `bounce_isr`
// cannot preempt itself and always executes there, and
// `DmaBounceTransfer::drop` stops any active transfer, unbinds the handlers,
// and resets `inner` to `BounceInner::Empty` before releasing `in_use`.
unsafe impl<P: DmaBounceTarget, S> Sync for DmaBounceState<P, S> {}

impl<P: DmaBounceTarget, S> DmaBounceState<P, S> {
    pub const fn new() -> Self {
        Self {
            in_use: AtomicBool::new(false),
            inner: UnsafeCell::new(BounceInner::Empty),
        }
    }

    /// Handles DMA TX `Eof` and optional target resync interrupts for this state.
    ///
    /// # Safety
    ///
    /// Must only be called from the single `InterruptHandler` bound by
    /// [`DmaBounceTransfer::start`] on the core owning the active transfer.
    #[inline(always)]
    pub unsafe fn handle_interrupt(&self, mut fill_half: impl FnMut(&mut S, usize, &mut [u8])) {
        // SAFETY: Guaranteed by caller (single priority on the owning core, and
        // non-ISR accesses while bound mask interrupts on that core).
        let inner = unsafe { &mut *self.inner.get() };
        let BounceInner::Active {
            ref mut transfer,
            ref mut user_state,
            total_size,
            ref mut next_offset,
        } = *inner
        else {
            return;
        };

        if P::poll_dma_eof(transfer) {
            transfer.refill_with(|half| {
                fill_half(user_state, *next_offset, half);
                *next_offset = (*next_offset + half.len()) % total_size;
            });
        }

        if P::poll_resync(transfer, total_size) {
            let BounceInner::Active {
                transfer,
                mut user_state,
                total_size,
                ..
            } = core::mem::take(inner)
            else {
                unreachable!();
            };
            let mut next_offset = 0;
            let transfer = P::restart_bounce(transfer, |buf| {
                buf.fill_with(|half| {
                    fill_half(&mut user_state, next_offset, half);
                    next_offset += half.len();
                });
            });
            *inner = BounceInner::Active {
                transfer,
                user_state,
                total_size,
                next_offset,
            };
        }
    }

    fn claim(&'static self) -> DmaBounceTransfer<P, S>
    where
        S: 'static,
    {
        assert!(
            !self.in_use.swap(true, Ordering::Acquire),
            "bounce state is already active"
        );
        DmaBounceTransfer {
            state: self,
            _not_send_sync: PhantomData,
        }
    }
}

/// Creates a [`DmaBounceSource`] for `$target_ty` that streams `$total_size`
/// bytes per cycle at interrupt priority `$priority`.
///
/// On each bounce, the callback is invoked as `|user_state, offset, dst|` to
/// fill `dst` with the bytes starting at `offset` (`0..$total_size`, wrapping
/// back to `0` at `$total_size`).
///
/// Both the interrupt handler and the callback body are placed in internal RAM
/// (`#[esp_hal::ram]`). Non-inlined calls from the callback will still jump to
/// flash unless those callees are also in RAM, so keep performance-sensitive
/// refill logic inline (or mark helpers `#[inline]` / `#[esp_hal::ram]`).
macro_rules! dma_bounce_source {
    (
        $target_ty:ty,
        $priority:expr,
        $total_size:expr,
        $user_state_expr:expr,
        |$user_state:ident: &mut $user_state_ty:ty, $offset:ident, $dst:ident| $body:expr $(,)?
    ) => {{
        #[esp_hal::ram]
        fn fill_half($user_state: &mut $user_state_ty, $offset: usize, $dst: &mut [u8]) {
            $body
        }

        static STATE: $crate::dma_bounce::DmaBounceState<$target_ty, $user_state_ty> =
            $crate::dma_bounce::DmaBounceState::new();

        #[esp_hal::ram]
        extern "C" fn bounce_isr() {
            // SAFETY: Bound exclusively via `DmaBounceTransfer::start` at a
            // single `Priority` on the core owning `DmaBounceTransfer`, and
            // non-ISR accesses while bound mask interrupts on that core.
            unsafe { STATE.handle_interrupt(fill_half) };
        }

        // SAFETY: `bounce_isr` calls `STATE.handle_interrupt` on this exact
        // `STATE` and is not bound anywhere else.
        unsafe {
            $crate::dma_bounce::DmaBounceSource::new(
                &STATE,
                $total_size,
                $user_state_expr,
                fill_half,
                esp_hal::interrupt::InterruptHandler::new(bounce_isr, $priority),
            )
        }
    }};
}

pub(crate) use dma_bounce_source;

/// Unstarted source configuration and state for a [`DmaBounceTransfer`].
pub struct DmaBounceSource<P: DmaBounceTarget, S: 'static> {
    state: &'static DmaBounceState<P, S>,
    user_state: S,
    fill_half: fn(&mut S, usize, &mut [u8]),
    handler: InterruptHandler,
    total_size: usize,
}

impl<P: DmaBounceTarget, S: 'static> DmaBounceSource<P, S> {
    /// Returns an unstarted [`DmaBounceSource`] bound to `state` to pass to
    /// [`DmaBounceTransfer::start`].
    ///
    /// # Safety
    ///
    /// `handler` must only call `state.handle_interrupt(...)` on the exact
    /// `state` passed here and must not be bound anywhere else.
    #[doc(hidden)]
    pub unsafe fn new(
        state: &'static DmaBounceState<P, S>,
        total_size: usize,
        user_state: S,
        fill_half: fn(&mut S, usize, &mut [u8]),
        handler: InterruptHandler,
    ) -> Self {
        assert!(total_size > 0, "total_size must be > 0");
        Self {
            state,
            user_state,
            fill_half,
            handler,
            total_size,
        }
    }
}

/// Active continuous bounce-buffered DMA transfer.
///
/// Dropping this handle stops the peripheral and DMA and disables the refresh
/// interrupts. It is `!Send + !Sync` so teardown always runs on the core where
/// the interrupts were bound.
#[must_use = "dropping DmaBounceTransfer stops the continuous DMA transfer"]
pub struct DmaBounceTransfer<P: DmaBounceTarget, S: 'static> {
    state: &'static DmaBounceState<P, S>,
    _not_send_sync: PhantomData<*const ()>,
}

impl<P: DmaBounceTarget, S: 'static> DmaBounceTransfer<P, S> {
    /// Validates `source` against `buf`, primes both halves, binds the
    /// handler via `P::start_bounce`, and enables interrupts.
    #[doc(hidden)]
    pub fn start(
        target: P,
        mut buf: DmaBounceBuf,
        source: DmaBounceSource<P, S>,
    ) -> Result<Self, (DmaError, P, DmaBounceBuf)> {
        let DmaBounceSource {
            state,
            mut user_state,
            fill_half,
            handler,
            total_size,
        } = source;
        assert!(
            total_size > 2 * buf.bounce_size(),
            "total_size must be > 2 * buf.bounce_size()"
        );
        assert!(
            total_size.is_multiple_of(buf.bounce_size()),
            "total_size must be a multiple of buf.bounce_size()"
        );
        let this = state.claim();

        let mut next_offset = 0;
        buf.fill_with(|half| {
            fill_half(&mut user_state, next_offset, half);
            next_offset += half.len();
        });

        // Bind handlers outside `xtensa_lx::interrupt::free`, which saves and
        // restores `INTENABLE` and would undo CPU interrupt bits enabled inside
        // the closure.
        let transfer = target.start_bounce(buf, handler)?;

        esp_hal::xtensa_lx::interrupt::free(|| {
            P::listen_bounce(&transfer);
            // SAFETY: Interrupts are masked on this core and `this` exclusively
            // owns `state` on this core.
            unsafe {
                *state.inner.get() = BounceInner::Active {
                    transfer,
                    user_state,
                    total_size,
                    next_offset,
                };
            }
        });

        Ok(this)
    }

    /// Stops the continuous DMA transfer, disables the refresh interrupts,
    /// and returns the peripheral, bounce buffer, and user state.
    pub fn stop(mut self) -> (P, DmaBounceBuf, S) {
        let result = self
            .stop_inner()
            .expect("DmaBounceTransfer is already stopped");
        core::mem::forget(self);
        result
    }

    fn stop_inner(&mut self) -> Option<(P, DmaBounceBuf, S)> {
        let inner = esp_hal::xtensa_lx::interrupt::free(|| {
            // SAFETY: Interrupts are masked on this core and `self`
            // (`!Send + !Sync`) exclusively owns `self.state` on this core.
            let inner = unsafe { core::mem::take(&mut *self.state.inner.get()) };
            if let BounceInner::Active { transfer, .. } = &inner {
                P::unlisten_bounce(transfer);
            }
            inner
        });
        let result = match inner {
            BounceInner::Active {
                transfer,
                user_state,
                ..
            } => {
                let (target, buf) = P::stop_bounce(transfer);
                Some((target, buf, user_state))
            }
            BounceInner::Empty => None,
        };
        self.state.in_use.store(false, Ordering::Release);
        result
    }
}

impl<P: DmaBounceTarget, S: 'static> Drop for DmaBounceTransfer<P, S> {
    fn drop(&mut self) {
        drop(self.stop_inner());
    }
}
