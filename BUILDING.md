# Building and flashing

## Hardware

- Waveshare ESP32-S3-Touch-AMOLED-1.75 or 1.75-G (with GPS): hardware id `A175`
- Waveshare ESP32-S3-Touch-AMOLED-1.75C: hardware id `A175C` (1.3.0 and later)

One build runs on all of them: it finds out at start-up which board it is on.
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

115200 baud, one command per line. The remote sends nothing over USB until
it receives a line (any command, or just Enter); from then it logs what it
does until you send `bye` or it restarts. So the start-up log isn't shown:
send `i` for the info.

| Command | Action |
|---|---|
| `SKIDFX_INFO` | Replies with product, hardware and firmware version (JSON) |
| `SKIDFX_UPDATE` | Shows the "Updating firmware" screen for the SkidFx updater |
| `u` | Opens the Check for updates page |
| `U` | Installs the update found by the last check |
| `i` | Prints version, Wi-Fi, battery and presets |
| `bye` | Stops the log (send before you stop reading) |
| `h` | Lists the test commands |

The full USB protocol, including the SkidFx Studio commands (`SKIDFX_STATE`,
`SKIDFX_WIFI`, `SKIDFX_HOMEWIFI`, `SKIDFX_BUTTONS`, `SKIDFX_CLEAR`), is in
[USB_PROTOCOL.md](USB_PROTOCOL.md). In the Arduino Serial Monitor, set the line
ending to **Newline**.

## Publishing an OTA update

Remotes use **Check for updates** to read the latest release of this
repository and install it if its version is higher than their own.

1. Raise `FW_VERSION` in `ESP_NOW_Remote.ino` (`MAJOR.MINOR.PATCH`).
2. Build. The app image is `build/ESP_NOW_Remote.ino.bin`.
3. Create a GitHub release with tag `vX.Y.Z` (matching `FW_VERSION`), marked as
   the latest release, with these assets:
   - `ESP_NOW_Remote-A175.bin`: the app image. The name must be exactly
     `ESP_NOW_Remote-<hardware>.bin`, or remotes won't find it.
   - `ESP_NOW_Remote-A175C.bin`: the same file again, under the 1.75C's hardware id.
   - `ESP_NOW_Remote-A175.merged.bin` and `ESP_NOW_Remote-A175C.merged.bin`: full
     flash image for USB installs at `0x0` (the same file under both names).

The download uses HTTPS checked against the built-in root certificates, and the
file is checked against the SHA-256 that GitHub publishes for the asset before
the new firmware is allowed to boot. The previous firmware stays in the other
app slot, so an interrupted update is harmless.

## Third-party code

- Font data from the Adafruit GFX Library, BSD licence, © Adafruit Industries
- [SensorLib](https://github.com/lewisxhe/SensorLib) 0.3.1 and
  [XPowersLib](https://github.com/lewisxhe/XPowersLib) 0.2.6 by Lewis He,
  MIT licence, bundled in `src/` (include paths made relative; unused Bosch
  sensor firmware removed)
- Arduino_GFX is used as an installed library under its own licence
