//! DPI-specific bounce target glue for [`crate::dma_bounce`].

use crate::dma_bounce::{DmaBounceSource, DmaBounceTarget, DmaBounceTransfer};
use esp_hal::Blocking;
use esp_hal::dma::{DmaBounceBuf, DmaError, DmaTxInterrupt};
use esp_hal::interrupt::{DEFAULT_INTERRUPT_HANDLER, InterruptHandler};
use esp_hal::lcd_cam::lcd::dpi::{Dpi, DpiInterrupt, DpiTransfer};

impl DmaBounceTarget for Dpi<'static, Blocking> {
    type Transfer = DpiTransfer<'static, DmaBounceBuf, Blocking>;

    fn start_bounce(
        mut self,
        buf: DmaBounceBuf,
        handler: InterruptHandler,
    ) -> Result<Self::Transfer, (DmaError, Self, DmaBounceBuf)> {
        self.unlisten(DpiInterrupt::Vsync);
        self.set_dma_interrupt_handler(handler);
        self.set_interrupt_handler(handler);

        self.send(true, buf).map_err(|(err, mut dpi, buf)| {
            dpi.set_dma_interrupt_handler(DEFAULT_INTERRUPT_HANDLER);
            dpi.set_interrupt_handler(DEFAULT_INTERRUPT_HANDLER);
            (err, dpi, buf)
        })
    }

    fn listen_bounce(transfer: &Self::Transfer) {
        transfer.listen_dma(DmaTxInterrupt::Eof);
        transfer.listen(DpiInterrupt::Vsync);
    }

    fn unlisten_bounce(transfer: &Self::Transfer) {
        transfer.unlisten_dma(DmaTxInterrupt::Eof);
        transfer.unlisten(DpiInterrupt::Vsync);
    }

    #[inline(always)]
    fn poll_dma_eof(transfer: &Self::Transfer) -> bool {
        if transfer.interrupts_dma().contains(DmaTxInterrupt::Eof) {
            transfer.clear_interrupts_dma(DmaTxInterrupt::Eof);
            true
        } else {
            false
        }
    }

    #[inline(always)]
    fn poll_resync(transfer: &mut Self::Transfer, total_size: usize) -> bool {
        if transfer.interrupts().contains(DpiInterrupt::Vsync) {
            transfer.clear_interrupts(DpiInterrupt::Vsync);
            transfer.take_bounces() * transfer.bounce_size() != total_size
        } else {
            false
        }
    }

    #[inline(always)]
    fn restart_bounce(
        transfer: Self::Transfer,
        reprime: impl FnOnce(&mut DmaBounceBuf),
    ) -> Self::Transfer {
        let (dpi, mut buf) = transfer.stop();
        reprime(&mut buf);
        dpi.send(true, buf).map_err(|e| e.0).unwrap()
    }

    fn stop_bounce(transfer: Self::Transfer) -> (Self, DmaBounceBuf) {
        let (mut dpi, buf) = transfer.stop();
        dpi.set_dma_interrupt_handler(DEFAULT_INTERRUPT_HANDLER);
        dpi.set_interrupt_handler(DEFAULT_INTERRUPT_HANDLER);
        (dpi, buf)
    }
}

/// Extension trait adding [`send_bounced`](Self::send_bounced) to [`Dpi`].
pub trait DpiBounceExt: DmaBounceTarget {
    /// Continuously streams bytes filled from `source` through `buf`, wrapping
    /// at the `total_size` configured in [`crate::dma_bounce::dma_bounce_source!`],
    /// refilling one half per DMA TX `Eof` via `source`'s interrupt handler,
    /// and restarting from offset `0` on `Vsync` if the DMA fell behind.
    fn send_bounced<S: 'static>(
        self,
        buf: DmaBounceBuf,
        source: DmaBounceSource<Self, S>,
    ) -> Result<DmaBounceTransfer<Self, S>, (DmaError, Self, DmaBounceBuf)>;
}

impl DpiBounceExt for Dpi<'static, Blocking> {
    fn send_bounced<S: 'static>(
        self,
        buf: DmaBounceBuf,
        source: DmaBounceSource<Self, S>,
    ) -> Result<DmaBounceTransfer<Self, S>, (DmaError, Self, DmaBounceBuf)> {
        DmaBounceTransfer::start(self, buf, source)
    }
}
