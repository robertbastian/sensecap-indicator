use embedded_hal::digital::{ErrorType, InputPin};
use embedded_hal_async::digital::Wait;
use esp_hal::gpio::{Input, InputConfig, Pull};
use esp_hal::peripherals;
use esp_hal::time::{Duration, Instant};

/// The user button. It's pulled up, so it reads low while pressed, and a
/// rising edge is its release. Implements embedded-hal's `InputPin` and
/// embedded-hal-async's `Wait`, whose edges are debounced: the contacts'
/// bounces within 200 ms of an edge are ignored.
pub struct Button {
    input: Input<'static>,
    last_edge: Option<Instant>,
}

impl Button {
    const BOUNCE: Duration = Duration::from_millis(200);

    pub(crate) fn new(pin: peripherals::GPIO38<'static>) -> Self {
        Self {
            input: Input::new(pin, InputConfig::default().with_pull(Pull::Up)),
            last_edge: None,
        }
    }

    /// Whether an edge now is a bounce. If it isn't, it's the last one
    /// reported from now on.
    fn bounced(&mut self) -> bool {
        let now = Instant::now();
        let bounced = self.last_edge.is_some_and(|last| now - last < Self::BOUNCE);
        if !bounced {
            self.last_edge = Some(now);
        }
        bounced
    }
}

impl ErrorType for Button {
    type Error = !;
}

impl InputPin for Button {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.input.is_high())
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(self.input.is_low())
    }
}

// `Input`'s own `wait_for_*` methods can't fail.
impl Wait for Button {
    async fn wait_for_high(&mut self) -> Result<(), Self::Error> {
        self.input.wait_for_high().await;
        Ok(())
    }

    async fn wait_for_low(&mut self) -> Result<(), Self::Error> {
        self.input.wait_for_low().await;
        Ok(())
    }

    async fn wait_for_rising_edge(&mut self) -> Result<(), Self::Error> {
        loop {
            self.input.wait_for_rising_edge().await;
            if !self.bounced() {
                return Ok(());
            }
        }
    }

    async fn wait_for_falling_edge(&mut self) -> Result<(), Self::Error> {
        loop {
            self.input.wait_for_falling_edge().await;
            if !self.bounced() {
                return Ok(());
            }
        }
    }

    async fn wait_for_any_edge(&mut self) -> Result<(), Self::Error> {
        loop {
            self.input.wait_for_any_edge().await;
            if !self.bounced() {
                return Ok(());
            }
        }
    }
}
