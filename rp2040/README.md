# sensecap-indicator-rp2040

Board support crate for the Seeed Studio SenseCAP Indicator D1's RP2040 co-processor.

Provides high-level access to:
- **ESP32-S3 UART link** (`Esp32`, 115200 8N1 buffered async UART)
- **Environmental sensors** (`Sensors`: AHT20 temperature/humidity, SCD41 CO₂, SGP40 TVOC + VOC gas index, plus sensor rail power control)
- **Buzzer** (`Buzzer`, PWM-driven)
- **microSD card** (`SdCard`, `embedded-sdmmc`)
- **Grove ADC** (`GroveAdc`, A0/A1)
- **USB** (`Usb`, CDC serial port with 1200-baud touch and Pico SDK `picotool` bootloader reset)

## Building the demo

```sh
rustup target add thumbv6m-none-eabi
cargo build --example demo --release
```

## License

MIT
