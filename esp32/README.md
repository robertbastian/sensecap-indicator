# sensecap-indicator-esp32

Board support crate for the Seeed Studio SenseCAP Indicator D1 (ESP32-S3).

## Demo

![SenseCAP Indicator D1 running the demo example](https://raw.githubusercontent.com/robertbastian/sensecap-indicator/main/esp32/demo.jpg)

```sh
WIFI_SSID=… WIFI_PASSWORD=… cargo espflash flash --example demo --release --monitor -s 8mb
```

## Restoring the stock firmware

The original factory ESP32-S3 firmware (`Default_Factory_Firmware_ESP32-S3_v1.0.0.bin`) is hosted on Seeed's GitHub releases:

https://github.com/Seeed-Solution/SenseCAP_Indicator_ESP32/releases/download/v1.0.0/Default_Factory_Firmware_ESP32-S3_v1.0.0.bin

To flash it back:

```sh
espflash write-bin 0x0 Default_Factory_Firmware_ESP32-S3_v1.0.0.bin
```

## Configuration

The LCD frame buffer lives in PSRAM and `Lcd` enforces 64-byte cache lines at compile time. Downstream crates must set this in `.cargo/config.toml`:

```toml
[env]
ESP_HAL_CONFIG_DATA_CACHE_LINE_SIZE = "64B"
```

## License

MIT
