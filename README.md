# sensecap-indicator-esp32

Board support crate for the Seeed Studio SenseCAP Indicator D1 (ESP32-S3).

## Demo

![SenseCAP Indicator D1 running the demo example](demo.jpg)

```sh
WIFI_SSID=… WIFI_PASSWORD=… cargo espflash flash --example demo --features lcd,log --release --monitor -s 8mb
```

## Restoring the stock firmware

The original factory ESP32-S3 firmware (`Default_Factory_Firmware_ESP32-S3_v1.0.0.bin`) is hosted on Seeed's GitHub releases:

https://github.com/Seeed-Solution/SenseCAP_Indicator_ESP32/releases/download/v1.0.0/Default_Factory_Firmware_ESP32-S3_v1.0.0.bin

To flash it back:

```sh
espflash write-bin 0x0 Default_Factory_Firmware_ESP32-S3_v1.0.0.bin
```
