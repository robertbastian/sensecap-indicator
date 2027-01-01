use core::cell::RefCell;
use embassy_rp::Peri;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::i2c::{self, Blocking, Config, I2c};
use embassy_rp::peripherals::{I2C0, PIN_18, PIN_20, PIN_21};
use embassy_time::Delay;
use embedded_aht20::{Aht20, DEFAULT_I2C_ADDRESS as AHT20_ADDR};
use embedded_hal_bus::i2c::RefCellDevice;
use gas_index_algorithm::{AlgorithmType, GasIndexAlgorithm};
use scd4x::Scd4x;
use sgp40::Sgp40;
use static_cell::StaticCell;

type SharedI2c = RefCellDevice<'static, I2c<'static, I2C0, Blocking>>;

const SGP40_ADDR: u8 = 0x59;

/// Error returned by the AHT20 temperature/humidity sensor.
pub type Aht20Error = embedded_aht20::Error<i2c::Error>;
/// Error returned by the SCD41 CO₂ sensor.
pub type Scd41Error = scd4x::Error<i2c::Error>;
/// Error returned by the SGP40 TVOC sensor.
pub type Sgp40Error = sgp40::Error<i2c::Error>;

/// Temperature and relative humidity reading from the AHT20.
#[derive(Clone, Copy, Debug)]
pub struct Aht20Reading {
    /// Temperature in °C.
    pub temperature: f32,
    /// Relative humidity in % (0..=100).
    pub humidity: f32,
}

/// CO₂, temperature, and relative humidity reading from the SCD41.
#[derive(Clone, Copy, Debug)]
pub struct Scd41Reading {
    /// CO₂ concentration in ppm.
    pub co2_ppm: u16,
    /// Temperature in °C.
    pub temperature: f32,
    /// Relative humidity in %.
    pub humidity: f32,
}

/// Raw signal and processed VOC index from the SGP40.
#[derive(Clone, Copy, Debug)]
pub struct Sgp40Reading {
    /// Raw SRAW_VOC signal.
    pub raw: u16,
    /// Sensirion VOC gas index (0 during blackout, 1..=500 afterwards).
    pub voc_index: i32,
}

/// Peripherals required to drive the on-board environmental sensors.
pub struct Peripherals {
    pub(crate) power: Peri<'static, PIN_18>,
    pub(crate) i2c: Peri<'static, I2C0>,
    pub(crate) sda: Peri<'static, PIN_20>,
    pub(crate) scl: Peri<'static, PIN_21>,
}

/// Onboard environmental sensors sharing I2C0 (SDA=GPIO20, SCL=GPIO21) and
/// power switch GPIO18: AHT20, SCD41, and SGP40.
pub struct Sensors {
    power: Output<'static>,
    bus: &'static RefCell<I2c<'static, I2C0, Blocking>>,
    aht20: Option<Aht20<SharedI2c, Delay>>,
    scd41: Scd4x<SharedI2c, Delay>,
    sgp40: Sgp40<SharedI2c, Delay>,
    voc_algorithm: GasIndexAlgorithm,
}

impl Sensors {
    /// Powers on the sensor rail (GPIO18) and initializes the shared I2C0 bus.
    pub fn new(p: Peripherals) -> Self {
        static I2C_BUS: StaticCell<RefCell<I2c<'static, I2C0, Blocking>>> = StaticCell::new();

        let power = Output::new(p.power, Level::High);
        let bus = I2C_BUS.init(RefCell::new(I2c::new_blocking(
            p.i2c,
            p.scl,
            p.sda,
            Config::default(),
        )));

        Self {
            power,
            bus,
            aht20: None,
            scd41: Scd4x::new(RefCellDevice::new(bus), Delay),
            sgp40: Sgp40::new(RefCellDevice::new(bus), SGP40_ADDR, Delay),
            voc_algorithm: GasIndexAlgorithm::new(AlgorithmType::Voc, 1.0),
        }
    }

    /// Powers on the sensor rail (GPIO18 high).
    pub fn power_on(&mut self) {
        self.power.set_high();
    }

    /// Powers off the sensor rail (GPIO18 low) and clears cached sensor state.
    pub fn power_off(&mut self) {
        self.aht20 = None;
        self.power.set_low();
    }

    /// Reads temperature and relative humidity from the AHT20, initializing it
    /// on first use.
    pub fn read_aht20(&mut self) -> Result<Aht20Reading, Aht20Error> {
        if self.aht20.is_none() {
            let dev = Aht20::new(RefCellDevice::new(self.bus), AHT20_ADDR, Delay)?;
            self.aht20 = Some(dev);
        }
        let m = self.aht20.as_mut().expect("initialized").measure()?;
        Ok(Aht20Reading {
            temperature: m.temperature.0,
            humidity: m.relative_humidity.value(),
        })
    }

    /// Stops any in-progress periodic measurement on the SCD41 and starts a
    /// fresh periodic measurement cycle.
    pub fn start_scd41(&mut self) -> Result<(), Scd41Error> {
        let _ = self.scd41.stop_periodic_measurement();
        self.scd41.start_periodic_measurement()
    }

    /// Stops periodic measurements on the SCD41.
    pub fn stop_scd41(&mut self) -> Result<(), Scd41Error> {
        self.scd41.stop_periodic_measurement()
    }

    /// Returns whether a new SCD41 measurement is ready to be read.
    pub fn scd41_ready(&mut self) -> Result<bool, Scd41Error> {
        self.scd41.data_ready_status()
    }

    /// Reads the latest CO₂, temperature, and humidity measurement from the SCD41.
    pub fn read_scd41(&mut self) -> Result<Scd41Reading, Scd41Error> {
        let m = self.scd41.measurement()?;
        Ok(Scd41Reading {
            co2_ppm: m.co2,
            temperature: m.temperature,
            humidity: m.humidity,
        })
    }

    /// Runs the SGP40 self-test and initializes the VOC gas index algorithm for
    /// the given `sampling_interval_secs` (e.g. `1.0` or `30.0`).
    pub fn init_sgp40(&mut self, sampling_interval_secs: f32) -> Result<u64, Sgp40Error> {
        let serial = self.sgp40.serial()?;
        self.sgp40.self_test()?;
        self.voc_algorithm = GasIndexAlgorithm::new(AlgorithmType::Voc, sampling_interval_secs);
        Ok(serial)
    }

    /// Measures the SGP40 raw signal (optionally compensated with
    /// `(temperature_c, humidity_percent)`) and updates the VOC gas index.
    pub fn read_sgp40(
        &mut self,
        compensation: Option<(f32, f32)>,
    ) -> Result<Sgp40Reading, Sgp40Error> {
        let raw = match compensation {
            Some((temp_c, rh_pct)) => {
                // `sgp40::measure_raw_with_rht` takes milli-percent RH (u16) and milli-°C (i16).
                let rh = (rh_pct.clamp(0.0, 65.535) * 1000.0) as u16;
                let temp = (temp_c * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16;
                self.sgp40.measure_raw_with_rht(rh, temp)?
            }
            None => self.sgp40.measure_raw()?,
        };
        let voc_index = self.voc_algorithm.process(i32::from(raw));
        Ok(Sgp40Reading { raw, voc_index })
    }
}
