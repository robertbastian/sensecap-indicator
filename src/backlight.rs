use esp_hal::ledc::channel::{self, ChannelIFace};
use esp_hal::ledc::timer::{self, TimerIFace};
use esp_hal::ledc::{LSGlobalClkSource, Ledc, LowSpeed};
use esp_hal::peripherals;
use esp_hal::time::Rate;
use esp_hal::xtensa_lx::singleton;

pub struct Peripherals {
    pub(crate) ledc: peripherals::LEDC<'static>,
    pub(crate) led: peripherals::GPIO45<'static>,
}

/// The panel's backlight, dimmed by PWM.
pub struct Backlight {
    channel: channel::Channel<'static, LowSpeed>,
    duty_pct: u8,
}

impl Backlight {
    /// Turns the backlight on at full brightness.
    pub fn new(p: Peripherals) -> Self {
        let mut pwm = Ledc::new(p.ledc);
        pwm.set_global_slow_clock(LSGlobalClkSource::APBClk);

        // The channel keeps a reference to its timer.
        let timer = singleton!(: timer::Timer<'static, LowSpeed> = pwm.timer::<LowSpeed>(timer::Number::Timer0))
            .expect("called once");
        timer
            .configure(timer::config::Config {
                duty: timer::config::Duty::Duty8Bit,
                clock_source: timer::LSClockSource::APBClk,
                frequency: Rate::from_khz(24),
            })
            .unwrap();

        let duty_pct = 100;
        let mut channel = pwm.channel(channel::Number::Channel0, p.led);
        channel
            .configure(channel::config::Config {
                timer,
                duty_pct,
                drive_mode: esp_hal::gpio::DriveMode::PushPull,
            })
            .unwrap();

        Self { channel, duty_pct }
    }

    /// Sets the brightness, from 0.0 (off) to 1.0 (full).
    pub fn set(&mut self, brightness: f32) {
        // Rounds to the nearest percent: the value isn't negative, so
        // truncating after adding 0.5 rounds. NaN becomes 0.
        let duty_pct = (brightness.clamp(0.0, 1.0) * 100.0 + 0.5) as u8;
        if duty_pct != self.duty_pct {
            self.channel.set_duty(duty_pct).unwrap();
            self.duty_pct = duty_pct;
        }
    }
}
