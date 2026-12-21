use core::ops::{Deref, DerefMut};
use embassy_rp::Peri;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{PIN_10, PIN_11, PIN_12, PIN_13, SPI1};
use embassy_rp::spi::{Blocking, Config, Spi};
use embassy_time::Delay;
use embedded_hal_bus::spi::ExclusiveDevice;

/// Concrete SPI device type backing the onboard microSD card slot.
pub type SdSpi = ExclusiveDevice<Spi<'static, SPI1, Blocking>, Output<'static>, Delay>;

/// Onboard microSD card slot on SPI1 (SCK=GPIO10, MOSI=GPIO11, MISO=GPIO12, CS=GPIO13).
pub struct SdCard {
    card: embedded_sdmmc::SdCard<SdSpi, Delay>,
}

impl SdCard {
    pub(crate) fn new(
        spi: Peri<'static, SPI1>,
        sck: Peri<'static, PIN_10>,
        mosi: Peri<'static, PIN_11>,
        miso: Peri<'static, PIN_12>,
        cs: Peri<'static, PIN_13>,
    ) -> Self {
        let mut config = Config::default();
        config.frequency = 1_000_000;
        let spi = Spi::new_blocking(spi, sck, mosi, miso, config);
        let cs = Output::new(cs, Level::High);
        let device = ExclusiveDevice::new(spi, cs, Delay).expect("infallible");
        Self {
            card: embedded_sdmmc::SdCard::new(device, Delay),
        }
    }

    /// Consumes the wrapper and returns the underlying `embedded_sdmmc::SdCard`
    /// for use with `embedded_sdmmc::VolumeManager`.
    pub fn into_inner(self) -> embedded_sdmmc::SdCard<SdSpi, Delay> {
        self.card
    }
}

impl Deref for SdCard {
    type Target = embedded_sdmmc::SdCard<SdSpi, Delay>;

    fn deref(&self) -> &Self::Target {
        &self.card
    }
}

impl DerefMut for SdCard {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.card
    }
}
