#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use embedded_io_async::Write;
use panic_halt as _;
use sensecap_indicator_rp2040::{Buzzer, Esp32, GroveAdc, SdCard, Sensors, Usb};

#[embassy_executor::task]
async fn usb_task(usb: Usb) -> ! {
    usb.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let board = sensecap_indicator_rp2040::init(sensecap_indicator_rp2040::take_resources!(p));
    spawner.spawn(usb_task(Usb::new(p.USB, p.FLASH)).unwrap());

    let mut esp32 = Esp32::new(board.esp32);
    let mut sensors = Sensors::new(board.sensors);
    let mut buzzer = Buzzer::new(board.buzzer);
    let sd = SdCard::new(board.sd);
    let mut grove_adc = GroveAdc::new(board.grove_adc);

    // Give the sensor rail time to stabilize after power-on.
    Timer::after_millis(100).await;

    let _ = sensors.start_scd41();
    let _ = sensors.init_sgp40(5.0);
    buzzer.beep(1000, Duration::from_millis(100)).await;

    let _ = sd.num_bytes();
    let _ = grove_adc.read_a0().await;

    loop {
        let comp = sensors
            .read_aht20()
            .ok()
            .map(|r| (r.temperature, r.humidity));
        let _ = sensors.read_sgp40(comp);
        if let Ok(true) = sensors.scd41_ready() {
            let _ = sensors.read_scd41();
        }
        let _ = esp32.write_all(b"ping\n").await;
        Timer::after_secs(5).await;
    }
}
