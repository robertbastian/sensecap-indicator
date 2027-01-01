use embassy_rp::Peri;
use embassy_rp::adc::{Adc, Async, Channel, Config, Error, InterruptHandler};
use embassy_rp::bind_interrupts;
use embassy_rp::gpio::Pull;
use embassy_rp::peripherals::{ADC, PIN_26, PIN_27};

bind_interrupts!(struct Irqs {
    ADC_IRQ_FIFO => InterruptHandler;
});

/// Peripherals required to read the Grove ADC connector.
pub struct Peripherals {
    pub(crate) adc: Peri<'static, ADC>,
    pub(crate) pin_a0: Peri<'static, PIN_26>,
    pub(crate) pin_a1: Peri<'static, PIN_27>,
}

/// Analog inputs on the Grove ADC connector (GPIO26 = A0, GPIO27 = A1).
pub struct GroveAdc {
    adc: Adc<'static, Async>,
    a0: Channel<'static>,
    a1: Channel<'static>,
}

impl GroveAdc {
    /// Configures the ADC peripheral and channels for GPIO26 (A0) and GPIO27 (A1).
    pub fn new(p: Peripherals) -> Self {
        Self {
            adc: Adc::new(p.adc, Irqs, Config::default()),
            a0: Channel::new_pin(p.pin_a0, Pull::None),
            a1: Channel::new_pin(p.pin_a1, Pull::None),
        }
    }

    /// Reads 12-bit ADC channel 0 (GPIO26).
    pub async fn read_a0(&mut self) -> Result<u16, Error> {
        self.adc.read(&mut self.a0).await
    }

    /// Reads 12-bit ADC channel 1 (GPIO27).
    pub async fn read_a1(&mut self) -> Result<u16, Error> {
        self.adc.read(&mut self.a1).await
    }
}
