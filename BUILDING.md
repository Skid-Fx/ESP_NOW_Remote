# Building and flashing

## Hardware

- Waveshare ESP32-S3-Touch-AMOLED-1.75 (tested on the GPS "-G" variant; works
  without GPS)
- Optional LiPo battery (MX1.25 connector)

## Flashing a ready-made release

Download the `.merged.bin` file from [Releases](https://github.com/Skid-Fx/ESP_NOW_Remote/releases)
and flash it at address `0x0` with any ESP32 flasher, for example the esptool
web flasher (Chrome or Edge):

1. Connect the board over USB and pick its serial port.
2. Choose the `.bin` file, address `0x0`.
3. Leave flash mode, frequency and size on **keep**.
4. Program, then reset or replug the board.

## Building from source

Arduino IDE 2.x or arduino-cli, ESP32 Arduino core 3.x.

Board: **ESP32S3 Dev Module** with these settings:

| Setting | Value |
|---|---|
| USB CDC On Boot | Enabled |
| USB Mode | Hardware CDC and JTAG |
| Flash Size | 16MB |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |
| PSRAM | OPI PSRAM |
| Flash Mode | QIO 80MHz |

Libraries:

- [GFX Library for Arduino](https://github.com/moononournation/Arduino_GFX) 1.7.0
  (install it from the Library Manager)
- SensorLib 0.3.1 and XPowersLib 0.2.6 are **bundled in `src/`**, so nothing
  else needs installing and library updates cannot break the build.
  (SensorLib 0.5.x crashes this sketch at start-up.)

## Serial commands

115200 baud, one command per line:

| Command | Action |
|---|---|
| `SKIDFX_INFO` | Replies with product, hardware and firmware version (JSON) |
| `SKIDFX_UPDATE` | Shows the "Updating firmware" screen for the SkidFx updater |
| `h` | Lists the test commands |

## Third-party code

- Font data from the Adafruit GFX Library, BSD licence, © Adafruit Industries
- [SensorLib](https://github.com/lewisxhe/SensorLib) 0.3.1 and
  [XPowersLib](https://github.com/lewisxhe/XPowersLib) 0.2.6 by Lewis He,
  MIT licence, bundled in `src/` (include paths made relative; unused Bosch
  sensor firmware removed)
- Arduino_GFX is used as an installed library under its own licence
