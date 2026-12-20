#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use embedded_io_async::Write;
use panic_halt as _;
use sensecap_indicator_rp2040::Usb;

#[embassy_executor::task]
async fn usb_task(usb: Usb) -> ! {
    usb.run().await
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut board = sensecap_indicator_rp2040::init();
    spawner.spawn(usb_task(board.usb).unwrap());

    // Give the sensor rail time to stabilize after power-on.
    Timer::after_millis(100).await;

    let _ = board.sensors.start_scd41();
    let _ = board.sensors.init_sgp40(5.0);
    board.buzzer.beep(1000, Duration::from_millis(100)).await;

    let _ = board.sd.num_bytes();
    let _ = board.grove_adc.read_a0().await;

    loop {
        let comp = board
            .sensors
            .read_aht20()
            .ok()
            .map(|r| (r.temperature, r.humidity));
        let _ = board.sensors.read_sgp40(comp);
        if let Ok(true) = board.sensors.scd41_ready() {
            let _ = board.sensors.read_scd41();
        }
        let _ = board.esp32.write_all(b"ping\n").await;
        Timer::after_secs(5).await;
    }
}
