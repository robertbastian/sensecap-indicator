use esp_hal::{
    peripherals,
    uart::{ClockSource, Config, DataBits, Parity, StopBits, Uart, UartRx, UartTx},
};

/// Transmit half of [`Rp2040`].
pub type Rp2040Tx = UartTx<'static, esp_hal::Async>;
/// Receive half of [`Rp2040`].
pub type Rp2040Rx = UartRx<'static, esp_hal::Async>;

/// Peripherals required to communicate with the on-board RP2040.
pub struct Peripherals {
    pub(crate) uart: peripherals::UART1<'static>,
    pub(crate) rx: peripherals::GPIO20<'static>,
    pub(crate) tx: peripherals::GPIO19<'static>,
}

/// The connection to the RP2040.
pub struct Rp2040 {
    uart: Uart<'static, esp_hal::Async>,
}

impl Rp2040 {
    /// Configures the UART link to the RP2040 (115200 8N1) and binds its async
    /// interrupt handler on the calling core.
    pub fn new(p: Peripherals) -> Self {
        let uart = Uart::new(
            p.uart,
            Config::default()
                .with_baudrate(115200)
                .with_data_bits(DataBits::_8)
                .with_parity(Parity::None)
                .with_stop_bits(StopBits::_1)
                .with_clock_source(ClockSource::Apb),
        )
        .unwrap()
        .with_rx(p.rx)
        .with_tx(p.tx)
        .into_async();

        Self { uart }
    }

    /// Splits the UART into independent transmit and receive halves.
    pub fn split(self) -> (Rp2040Tx, Rp2040Rx) {
        let (rx, tx) = self.uart.split();
        (tx, rx)
    }
}

impl core::ops::Deref for Rp2040 {
    type Target = Uart<'static, esp_hal::Async>;

    fn deref(&self) -> &Self::Target {
        &self.uart
    }
}

impl core::ops::DerefMut for Rp2040 {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.uart
    }
}
