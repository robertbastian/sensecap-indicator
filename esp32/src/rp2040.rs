use esp_hal::{
    peripherals,
    uart::{ClockSource, Config, DataBits, Parity, StopBits, Uart},
};

use super::PxOutput;

/// The connection to the RP2040.
pub struct Rp2040 {
    reset: PxOutput,
    uart: Uart<'static, esp_hal::Async>,
}

impl Rp2040 {
    pub fn new(
        reset: PxOutput,
        uart: peripherals::UART1<'static>,
        rx: peripherals::GPIO20<'static>,
        tx: peripherals::GPIO19<'static>,
    ) -> Self {
        let uart = Uart::new(
            uart,
            Config::default()
                .with_baudrate(115200)
                .with_data_bits(DataBits::_8)
                .with_parity(Parity::None)
                .with_stop_bits(StopBits::_1)
                .with_clock_source(ClockSource::Apb),
        )
        .unwrap()
        .with_rx(rx)
        .with_tx(tx)
        .into_async();

        let mut r = Self { reset, uart };
        r.reset();
        r
    }

    pub fn reset(&mut self) {
        self.reset.set_low().unwrap();
        self.reset.set_high().unwrap();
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
