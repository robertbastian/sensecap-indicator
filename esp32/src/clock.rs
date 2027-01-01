use core::time::Duration;
use embedded_hal_async::delay::DelayNs;
use esp_hal::rtc_cntl::Rtc;
use esp_hal::time::Instant;
use portable_atomic::{AtomicU64, Ordering};

/// The wall clock: the system timer (which embassy-time counts with too) plus
/// the Unix time at boot, which has to be set, e.g. from NTP.
///
/// The time is also kept in the RTC, which keeps counting through resets
/// (but not power-up). After a reset, the clock starts from it. The RTC runs
/// on an RC oscillator, which is far less accurate than the system timer, so
/// the clock only uses it until the time is set again.
pub struct Clock {
    /// The boot time in µs since the Unix epoch, 0 until set.
    boot_time: AtomicU64,
    rtc: Rtc<'static>,
}

impl Clock {
    /// How far the system timer drifts, relative to the time elapsed, as
    /// measured on this board against NTP: `(drift, elapsed)` in the same
    /// unit, here around 10 ms per hour.
    pub const DRIFT: (u32, u32) = (10, 60 * 60 * 1000);

    /// The earliest time the RTC can plausibly hold: anything earlier is the
    /// time since power-up, i.e. the RTC wasn't set since then.
    const EARLIEST: Duration = Duration::from_secs(1_577_836_800); // 2020-01-01

    pub fn new(rtc: esp_hal::peripherals::RTC_TIMER<'static>) -> Self {
        let clock = Self {
            boot_time: AtomicU64::new(0),
            rtc: Rtc::new(rtc),
        };
        let rtc_time = Duration::from_micros(clock.rtc.current_time_us());
        if rtc_time >= Self::EARLIEST {
            clock.store_boot_time(rtc_time - since_boot());
        }
        clock
    }

    /// The time since the Unix epoch, or since boot until the boot time is
    /// set.
    pub fn unix_time(&self) -> Duration {
        self.boot_time() + since_boot()
    }

    /// The Unix time at boot.
    pub fn boot_time(&self) -> Duration {
        Duration::from_micros(self.boot_time.load(Ordering::Acquire))
    }

    /// Sets the Unix time at boot, and the RTC to match.
    pub fn set_boot_time(&self, boot_time: Duration) {
        self.store_boot_time(boot_time);
        self.rtc
            .set_current_time_us((boot_time + since_boot()).as_micros() as u64);
    }

    /// Waits until the boot time has been set, or restored from the RTC,
    /// checking every 500 ms.
    pub async fn wait_for_ntp(&self, delay: &mut impl DelayNs) {
        while self.boot_time.load(Ordering::Acquire) == 0 {
            delay.delay_ms(500).await;
        }
    }

    fn store_boot_time(&self, boot_time: Duration) {
        self.boot_time
            .store(boot_time.as_micros() as u64, Ordering::Release);
    }
}

/// The system timer.
fn since_boot() -> Duration {
    Duration::from_micros(Instant::now().duration_since_epoch().as_micros())
}
