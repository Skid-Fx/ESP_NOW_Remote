# SkidFx ESPNOW Remote

A battery-powered touchscreen remote for WLED lighting controllers, built on the
Waveshare ESP32-S3-Touch-AMOLED-1.75 round display.

It talks to stock WLED firmware over ESP-NOW using the same 13-byte button
message as a WiZmote remote, so the controller needs no custom firmware.

> Works with WLED controllers. This is an independent project and is not
> affiliated with or endorsed by the WLED project.

## Features

- Preset buttons in pages of 8, with tile colours matched to preset names
- **Sync:** reads the controller's presets and labels the buttons with their names
- **Generic mode:** works out of the box with presets 1–7 and on/off, no sync needed
- Lights on/off and brightness by drawing a circle on the screen
- **Start-up effect:** hold a preset for 5 seconds to make it the controller's
  boot preset; it is marked with a star, like in WLED
- **PIN support:** asks for the controller's settings PIN when it is locked
- **Screen lock:** swipe down from the top to pull a blind over the screen, swipe
  up to raise it; holding either button also unlocks
- Sends on every Wi-Fi channel, so it keeps working when the controller moves
  between your home network and a phone hotspot
- Each press is repeated over about half a second (same sequence number, so WLED
  acts once) for reliable control outdoors
- Dims, sleeps and powers down to save battery; GPS and other unused chips are
  switched off

## Hardware

- Waveshare ESP32-S3-Touch-AMOLED-1.75 (tested on the GPS "-G" variant; works
  without GPS)
- Optional LiPo battery (MX1.25 connector)

## Using it with WLED

In WLED, open **Config → WiFi Setup**, enable **ESP-NOW**, and enter the
remote's MAC address as a linked remote. The remote prints its MAC on the serial
port at boot, and shows it on the About screen.

## Flashing a ready-made release

Download the `.merged.bin` file from [Releases](https://github.com/Skid-Fx/ESP_NOW_Remote/releases) and flash it at address `0x0`
with any ESP32 flasher, for example the esptool web flasher (Chrome or Edge):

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

## Licence

This project is licensed under the **GNU General Public License v3.0 or later**.
See [LICENSE](LICENSE).

The **SkidFx** name, logo and Instagram artwork are not covered by this licence
and may not be used to brand or sell other products without permission.

### Third-party code

- Font data from the Adafruit GFX Library, BSD licence, © Adafruit Industries
- [SensorLib](https://github.com/lewisxhe/SensorLib) 0.3.1 and
  [XPowersLib](https://github.com/lewisxhe/XPowersLib) 0.2.6 by Lewis He,
  MIT licence, bundled in `src/` (include paths made relative; unused Bosch sensor firmware removed)
- Arduino_GFX is used as an installed library under its own licence

---

Follow [@skid_fx_](https://instagram.com/skid_fx_) on Instagram.
