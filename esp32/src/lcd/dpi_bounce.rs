//! DPI-specific bounce target glue for [`crate::dma_bounce`].

use crate::dma_bounce::{
    DmaBounceBuf, DmaBounceBufView, DmaBounceSource, DmaBounceTarget, DmaBounceTransfer,
};
use core::ops::{Deref, DerefMut};
use esp_hal::Blocking;
use esp_hal::dma::DmaError;
use esp_hal::interrupt::{DEFAULT_INTERRUPT_HANDLER, InterruptHandler};
use esp_hal::lcd_cam::lcd::dpi::{Dpi, DpiInterrupt, DpiTransfer};
use esp_hal::peripherals;

/// `DmaPeripheral::LCD_CAM` selector value in `DMA.ch(i).out_peri_sel` on ESP32-S3.
const LCD_CAM_PERI_SEL: u8 = 5;
const DMA_OUT_INTERRUPTS: [peripherals::Interrupt; 5] = [
    peripherals::Interrupt::DMA_OUT_CH0,
    peripherals::Interrupt::DMA_OUT_CH1,
    peripherals::Interrupt::DMA_OUT_CH2,
    peripherals::Interrupt::DMA_OUT_CH3,
    peripherals::Interrupt::DMA_OUT_CH4,
];

/// Active DPI bounce transfer handle paired with its bound GDMA TX channel.
#[doc(hidden)]
pub struct DpiBounceHandle {
    transfer: DpiTransfer<'static, DmaBounceBuf, Blocking>,
    dma_ch: usize,
}

impl Deref for DpiBounceHandle {
    type Target = DmaBounceBufView;

    #[inline(always)]
    fn deref(&self) -> &Self::Target {
        &self.transfer
    }
}

impl DerefMut for DpiBounceHandle {
    #[inline(always)]
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.transfer
    }
}

impl DmaBounceTarget for Dpi<'static, Blocking> {
    type Transfer = DpiBounceHandle;

    fn start_bounce(
        self,
        buf: DmaBounceBuf,
        handler: InterruptHandler,
    ) -> Result<Self::Transfer, (DmaError, Self, DmaBounceBuf)> {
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

        let ch = peripherals::DMA::regs().ch(dma_ch);
        ch.out_int().ena().modify(|_, w| w.out_eof().clear_bit());
        peripherals::LCD_CAM::regs()
            .lc_dma_int_ena()
            .modify(|_, w| w.lcd_vsync_int_ena().clear_bit());
        esp_hal::interrupt::bind_handler(DMA_OUT_INTERRUPTS[dma_ch], handler);
        esp_hal::interrupt::bind_handler(peripherals::Interrupt::LCD_CAM, handler);

        let transfer = self.send(true, buf).inspect_err(|_| {
            esp_hal::interrupt::bind_handler(DMA_OUT_INTERRUPTS[dma_ch], DEFAULT_INTERRUPT_HANDLER);
            esp_hal::interrupt::bind_handler(
                peripherals::Interrupt::LCD_CAM,
                DEFAULT_INTERRUPT_HANDLER,
            );
        })?;

        Ok(DpiBounceHandle { transfer, dma_ch })
    }

    fn listen_bounce(transfer: &Self::Transfer) {
        let ch = peripherals::DMA::regs().ch(transfer.dma_ch);
        ch.out_int().clr().write(|w| w.out_eof().clear_bit_by_one());
        ch.out_int().ena().modify(|_, w| w.out_eof().set_bit());
        let lcd = peripherals::LCD_CAM::regs();
        lcd.lc_dma_int_clr()
            .write(|w| w.lcd_vsync_int_clr().set_bit());
        lcd.lc_dma_int_ena()
            .modify(|_, w| w.lcd_vsync_int_ena().set_bit());
    }

    fn unlisten_bounce(transfer: &Self::Transfer) {
        peripherals::DMA::regs()
            .ch(transfer.dma_ch)
            .out_int()
            .ena()
            .modify(|_, w| w.out_eof().clear_bit());
        peripherals::LCD_CAM::regs()
            .lc_dma_int_ena()
            .modify(|_, w| w.lcd_vsync_int_ena().clear_bit());
    }

    #[inline(always)]
    fn poll_dma_eof(transfer: &Self::Transfer) -> bool {
        let out_int = peripherals::DMA::regs().ch(transfer.dma_ch).out_int();
        if out_int.raw().read().out_eof().bit_is_set() {
            out_int.clr().write(|w| w.out_eof().clear_bit_by_one());
            true
        } else {
            false
        }
    }

    #[inline(always)]
    fn poll_resync(transfer: &mut Self::Transfer, total_size: usize) -> bool {
        if transfer.transfer.interrupts().contains(DpiInterrupt::Vsync) {
            transfer.transfer.clear_interrupts(DpiInterrupt::Vsync);
            transfer.transfer.take_bounces() * transfer.transfer.bounce_size() != total_size
        } else {
            false
        }
    }

    #[inline(always)]
    fn restart_bounce(
        transfer: Self::Transfer,
        reprime: impl FnOnce(&mut DmaBounceBuf),
    ) -> Self::Transfer {
        let dma_ch = transfer.dma_ch;
        let (dpi, mut buf) = transfer.transfer.stop();
        reprime(&mut buf);
        DpiBounceHandle {
            transfer: dpi.send(true, buf).map_err(|e| e.0).unwrap(),
            dma_ch,
        }
    }

    fn stop_bounce(transfer: Self::Transfer) -> (Self, DmaBounceBuf) {
        let dma_ch = transfer.dma_ch;
        let (dpi, buf) = transfer.transfer.stop();
        esp_hal::interrupt::bind_handler(DMA_OUT_INTERRUPTS[dma_ch], DEFAULT_INTERRUPT_HANDLER);
        esp_hal::interrupt::bind_handler(
            peripherals::Interrupt::LCD_CAM,
            DEFAULT_INTERRUPT_HANDLER,
        );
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
