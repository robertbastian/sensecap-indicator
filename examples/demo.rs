//! Demonstrates all SenseCAP Indicator D1 BSP features:
//! - LCD drawing (with `embedded-graphics` built-in mono font)
//! - Button clicks (cycling screen background color and backlight brightness)
//! - Backlight PWM control
//! - Clock (uptime / RTC)
//! - RP2040 UART sensor stream
//! - Wi-Fi + plain HTTP GET to `example.com` over raw TCP (when `WIFI_SSID` is set)
//!
//! Run with:
//! ```sh
//! WIFI_SSID=... WIFI_PASSWORD=... cargo espflash flash --example demo --features lcd,log --release --monitor -s 8mb
//! ```

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]

esp_bootloader_esp_idf::esp_app_desc!();

extern crate alloc;

use core::fmt::Write as _;
use core::sync::atomic::{AtomicUsize, Ordering};

use embassy_executor::Spawner;
use embassy_net::dns::DnsQueryType;
use embassy_net::tcp::TcpSocket;
use embassy_net::{Config as NetConfig, IpAddress, Runner, Stack, StackResources};
use embassy_time::{Delay, Duration, Timer};
use embedded_graphics::mono_font::ascii::FONT_10X20;
use embedded_graphics::mono_font::MonoTextStyle;
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::text::{Alignment, Text};
use embedded_hal_async::digital::Wait;
use embedded_io_async::{Read, Write};
use esp_hal::rng::Rng;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::xtensa_lx::singleton;
use esp_radio::wifi::sta::StationConfig;
use esp_radio::wifi::{
    AuthenticationMethodConfig, Config as WifiConfig, ControllerConfig, Interface, WifiController,
};
use sensecap_indicator_esp32::{Backlight, Button, Clock, Lcd, Rp2040};

static STEP: AtomicUsize = AtomicUsize::new(0);
const BRIGHTNESS: [f32; 4] = [1.0, 0.75, 0.5, 0.25];

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    esp_println::logger::init_logger(log::LevelFilter::Info);

    let board = sensecap_indicator_esp32::init();
    esp_rtos::start(TimerGroup::new(board.timg0).timer0);

    let backlight = Backlight::new(board.backlight);
    spawner.spawn(backlight_task(backlight).unwrap());
    spawner.spawn(rp2040_task(board.rp2040).unwrap());

    if let Some(ssid) = option_env!("WIFI_SSID") {
        let password = option_env!("WIFI_PASSWORD").unwrap_or("");
        let auth = if password.is_empty() {
            AuthenticationMethodConfig::Open
        } else {
            AuthenticationMethodConfig::Wpa2Personal(
                password.try_into().expect("WIFI_PASSWORD too long"),
            )
        };
        let controller = WifiController::new(
            board.wifi,
            ControllerConfig::default().with_initial_config(WifiConfig::Station(
                StationConfig::default()
                    .with_ssid(ssid.try_into().expect("WIFI_SSID too long"))
                    .with_authentication(auth),
            )),
        )
        .unwrap();

        let rng = Rng::new();
        let seed = ((rng.random() as u64) << 32) | rng.random() as u64;
        let resources = singleton!(: StackResources<3> = StackResources::new()).unwrap();
        let (stack, runner) = embassy_net::new(
            Interface::station(),
            NetConfig::dhcpv4(Default::default()),
            resources,
            seed,
        );
        spawner.spawn(wifi_task(controller).unwrap());
        spawner.spawn(net_task(runner).unwrap());
        spawner.spawn(fetch_example_task(stack).unwrap());
    } else {
        log::info!("WIFI_SSID not set; skipping Wi-Fi demo");
    }

    Lcd::start(board.lcd, &mut Delay, move |lcd| {
        ui_task(lcd, board.button, board.clock)
    })
    .await;
}

async fn ui_task(mut lcd: Lcd, mut button: Button, clock: &'static Clock) -> ! {
    const COLORS: [Rgb565; 4] = [
        Rgb565::CSS_NAVY,
        Rgb565::CSS_DARK_GREEN,
        Rgb565::CSS_MAROON,
        Rgb565::CSS_DARK_SLATE_GRAY,
    ];

    let style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);

    loop {
        let step = STEP.load(Ordering::Relaxed);
        let color = COLORS[step % COLORS.len()];
        let brightness = BRIGHTNESS[step % BRIGHTNESS.len()];

        let _ = lcd.clear(color);

        let mut msg = alloc::string::String::new();
        let _ = writeln!(msg, "SenseCAP Indicator D1");
        let _ = writeln!(msg, "Click #{step}  ({:.0}%)", brightness * 100.0);
        let _ = write!(msg, "Clock: {}s", clock.unix_time().as_secs());

        let _ = Text::with_alignment(
            &msg,
            Point::new(Lcd::DIMS.width as i32 / 2, Lcd::DIMS.height as i32 / 2),
            style,
            Alignment::Center,
        )
        .draw(&mut lcd);

        let _ = button.wait_for_rising_edge().await;
        let next = step.wrapping_add(1);
        STEP.store(next, Ordering::Relaxed);
        log::info!("Button clicked ({next})");
    }
}

#[embassy_executor::task]
async fn backlight_task(mut backlight: Backlight) {
    loop {
        let step = STEP.load(Ordering::Relaxed);
        backlight.set(BRIGHTNESS[step % BRIGHTNESS.len()]);
        Timer::after(Duration::from_millis(50)).await;
    }
}

#[embassy_executor::task]
async fn rp2040_task(mut rp2040: Rp2040) {
    let mut buf = [0u8; 32];
    loop {
        match Read::read(&mut *rp2040, &mut buf).await {
            Ok(n) if n > 0 => log::info!("RP2040: {} bytes {:02x?}", n, &buf[..n]),
            Ok(_) => {}
            Err(e) => {
                log::warn!("RP2040 UART error: {e:?}");
                Timer::after(Duration::from_secs(1)).await;
            }
        }
    }
}

#[embassy_executor::task]
async fn wifi_task(mut controller: WifiController<'static>) {
    loop {
        match controller.connect_async().await {
            Ok(_) => {
                log::info!("Wi-Fi connected");
                let _ = controller.wait_for_disconnect_async().await;
                log::info!("Wi-Fi disconnected");
            }
            Err(e) => log::error!("Wi-Fi connect failed: {e:?}"),
        }
        Timer::after(Duration::from_secs(5)).await;
    }
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await
}

#[embassy_executor::task]
async fn fetch_example_task(stack: Stack<'static>) {
    stack.wait_config_up().await;
    if let Some(cfg) = stack.config_v4() {
        log::info!("IP: {}", cfg.address);
    }

    let Ok(addrs) = stack.dns_query("example.com", DnsQueryType::A).await else {
        log::error!("DNS lookup for example.com failed");
        return;
    };
    let Some(IpAddress::Ipv4(ip)) = addrs.first().copied() else {
        log::error!("No IPv4 address for example.com");
        return;
    };

    let mut rx_buf = [0u8; 1024];
    let mut tx_buf = [0u8; 256];
    let mut socket = TcpSocket::new(stack, &mut rx_buf, &mut tx_buf);
    if let Err(e) = socket.connect((ip, 80)).await {
        log::error!("TCP connect to example.com failed: {e:?}");
        return;
    }

    if let Err(e) = socket
        .write_all(b"GET / HTTP/1.0\r\nHost: example.com\r\nConnection: close\r\n\r\n")
        .await
    {
        log::error!("HTTP write failed: {e:?}");
        return;
    }
    let _ = socket.flush().await;

    let mut response = [0u8; 512];
    match Read::read(&mut socket, &mut response).await {
        Ok(n) => {
            let text = core::str::from_utf8(&response[..n]).unwrap_or("<non-utf8>");
            let first_line = text.lines().next().unwrap_or("");
            log::info!("example.com ({n} bytes): {first_line}");
        }
        Err(e) => log::error!("HTTP read failed: {e:?}"),
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    esp_println::println!(
        "Panic at {}:{}:{}: {}\x04",
        info.location().map(|l| l.file()).unwrap_or_default(),
        info.location().map(|l| l.line()).unwrap_or_default(),
        info.location().map(|l| l.column()).unwrap_or_default(),
        info.message(),
    );
    esp_hal::system::software_reset()
}
