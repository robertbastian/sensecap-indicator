use core::ops::{Deref, DerefMut};
use embassy_rp::Peri;
use embassy_rp::bind_interrupts;
use embassy_rp::peripherals::{PIN_16, PIN_17, UART0};
use embassy_rp::uart::{
    BufferedInterruptHandler, BufferedUart, BufferedUartRx, BufferedUartTx, Config,
};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    UART0_IRQ => BufferedInterruptHandler<UART0>;
});

/// Transmit half of [`Esp32`].
pub type Esp32Tx = BufferedUartTx;
/// Receive half of [`Esp32`].
pub type Esp32Rx = BufferedUartRx;

/// Peripherals required to communicate with the on-board ESP32-S3.
pub struct Peripherals {
    pub(crate) uart: Peri<'static, UART0>,
    pub(crate) tx: Peri<'static, PIN_16>,
    pub(crate) rx: Peri<'static, PIN_17>,
}

/// UART connection to the ESP32-S3 (115200 8N1 on TX=GPIO16, RX=GPIO17).
pub struct Esp32 {
    uart: BufferedUart,
}

impl Esp32 {
    /// Configures the buffered async UART link to the ESP32-S3 (115200 8N1).
    pub fn new(p: Peripherals) -> Self {
        static TX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
        static RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();

        let mut config = Config::default();
        config.baudrate = 115_200;

        let uart = BufferedUart::new(
            p.uart,
            p.tx,
            p.rx,
            Irqs,
            TX_BUF.init([0; 256]),
            RX_BUF.init([0; 256]),
            config,
        );
        Self { uart }
    }

    /// Splits the UART into independent transmit and receive halves.
    pub fn split(self) -> (Esp32Tx, Esp32Rx) {
        self.uart.split()
    }
}

impl Deref for Esp32 {
    type Target = BufferedUart;

    fn deref(&self) -> &Self::Target {
        &self.uart
    }
}

impl DerefMut for Esp32 {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.uart
    }
}
