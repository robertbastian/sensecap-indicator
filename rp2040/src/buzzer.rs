use embassy_rp::Peri;
use embassy_rp::peripherals::{PIN_19, PWM_SLICE1};
use embassy_rp::pwm::{Config, Pwm, SetDutyCycle};
use embassy_time::{Duration, Timer};

/// Peripherals required to drive the passive piezo buzzer.
pub struct Peripherals {
    pub(crate) slice: Peri<'static, PWM_SLICE1>,
    pub(crate) pin: Peri<'static, PIN_19>,
}

/// Passive piezo buzzer on GPIO19 (PWM slice 1, channel B).
pub struct Buzzer {
    pwm: Pwm<'static>,
}

impl Buzzer {
    /// Configures the buzzer's PWM output (initially disabled).
    pub fn new(p: Peripherals) -> Self {
        let mut config = Config::default();
        config.enable = false;
        Self {
            pwm: Pwm::new_output_b(p.slice, p.pin, config),
        }
    }

    /// Starts sounding the buzzer at `freq_hz` (clamped to 16..=20_000 Hz).
    pub fn start(&mut self, freq_hz: u32) {
        let freq_hz = freq_hz.clamp(16, 20_000);
        // RP2040 default sys_clk is 125 MHz; dividing by 125 gives a 1 MHz tick.
        let top = (1_000_000 / freq_hz).saturating_sub(1).min(u16::MAX as u32) as u16;
        let mut config = Config::default();
        config.divider = 125u8.into();
        config.top = top;
        config.compare_b = top / 2;
        config.enable = true;
        self.pwm.set_config(&config);
    }

    /// Stops sounding the buzzer.
    pub fn stop(&mut self) {
        let _ = self.pwm.set_duty_cycle_fully_off();
        let mut config = Config::default();
        config.enable = false;
        self.pwm.set_config(&config);
    }

    /// Sounds the buzzer at `freq_hz` for `duration`, then stops.
    pub async fn beep(&mut self, freq_hz: u32, duration: Duration) {
        self.start(freq_hz);
        Timer::after(duration).await;
        self.stop();
    }
}
