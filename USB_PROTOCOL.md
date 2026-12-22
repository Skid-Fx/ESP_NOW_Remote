# SkidFx Remote USB protocol

Firmware 1.1.1. This is how a computer program (SkidFx Studio, the firmware updater, or a
serial terminal) talks to the remote over its USB cable.

## Connection

- USB serial (the ESP32-S3's built-in USB), 115200 baud. The baud rate does not matter on this
  port, but set it anyway for terminal programs.
- **Open the port with DTR and RTS both off.** On this chip those two lines drive reset and the
  boot-mode pin: turning them on (for example .NET `SerialPort` with `DtrEnable`/`RtsEnable`
  set to true) can restart the remote into its firmware-download mode. The screen then keeps its
  last picture and nothing responds until the remote is restarted (replug, or the flashing tool's
  hard reset). Firmware updaters use these lines on purpose; nothing else should.
- One command per line, ended by a line feed (`\n`). A carriage return before it (`\r\n`) is
  ignored. In the Arduino Serial Monitor set the line ending to **Newline**: with
  "No Line Ending" the remote never sees the end of the command and does not reply.
- Lines longer than 256 characters are dropped whole.
- **The remote is silent until it receives a line.** Any line (even an empty one) turns its
  output on; `bye` turns it off again. This keeps an unread port from slowing the remote.
- Every reply starts on a fresh line with the command name, so it can be found among the log
  lines, e.g. `\nSKIDFX_STATE {...}\n`.
- Errors are `<COMMAND> ERR <reason>`, with one word as the reason (listed below).
- **Passwords are never printed**, not in replies and not in the log; only their length.
- Commands are answered in every power state while the remote is on USB (it does not sleep on
  USB). If a command gets no reply, wait a second and send it again.

## Product commands

### `SKIDFX_INFO`

```
SKIDFX_INFO {"protocol":1,"product":"Remote","hardware":"A175","firmware":"1.1.1","mac":"84c7bb61cf78"}
```

`hardware` is `A175` (Waveshare 1.75 / 1.75-G) or, from 1.3.0, `A175C` (1.75C). Firmware before
1.3.0 does not work on the 1.75C (dark screen).

`mac` is the address the remote's button presses come from (ESP-NOW), the one a light
controller or SkidFx Sync links. A program can use `"firmware"` ≥ 1.1.0 to know the commands
below exist.

### `SKIDFX_UPDATE`

Reply `SKIDFX_UPDATE OK`. The screen shows "Updating" for up to 30 s while a firmware updater
flashes the remote over USB.

### `SKIDFX_STATE` (1.1.0)

What the remote holds, as one JSON line (it can be several KB with many buttons):

```
SKIDFX_STATE {"synced":true,"ctrl":"SkidFx Sync C3_2","ssid":"SkidFx_Sync","pass":true,"passLen":8,"homeSsid":"MyHome","homePassLen":12,"chan":6,"rjv":3,"boot":0,"usbRescues":0,"buttons":[[1,"Rotate 1",255],[3,"Aqua rotate",254],[4,"Fire",4]]}
```

| Field | Meaning |
|---|---|
| `synced` | `false` in generic mode (then `ctrl` is `""` and `buttons` is `[]`); `true` with `buttons` `[]` when the device has no effects (1.1.1) |
| `ctrl` | device name saved at the last sync |
| `ssid` | the network **Sync presets** joins (`""` if none) |
| `pass`, `passLen` | whether a password is saved for it, and its length in bytes (0 = open or none) |
| `homeSsid` | the network **Check for updates** joins, home Wi-Fi or a phone hotspot (`""` if none) |
| `homePassLen` | length in bytes of its password (0 = open or none) |
| `chan` | Wi-Fi channel the remote sends button presses on first |
| `rjv` | button code scheme saved with the last sync (3 = current since 1.2.0; below 3 the remote asks for a re-sync) |
| `boot` | start-up effect number (0 = none) |
| `usbRescues` | times the USB guard had to unstick the USB receive (see below) |
| `buttons` | `[number, name, code]` for each synced effect, sorted by number. `code` (1.2.0) is the button code the remote sends for it; 1.1.x sends `[number, name]` |

Text is JSON-escaped.

### `SKIDFX_WIFI {"s":"<ssid>","p":"<password>"}` (1.1.0)

Saves the network **Sync presets** joins, exactly as picking it and typing its password in
Settings. It does not connect or sync.

- `s`: 1–32 bytes. `p`: empty or left out (open network), or 8–63 printable ASCII characters.
  Values are JSON strings (`\"`, `\\`, `\uXXXX` allowed). Unknown keys are ignored.
- Reply `SKIDFX_WIFI OK`, or `SKIDFX_WIFI ERR badjson` / `ERR badssid` / `ERR badpass`.
  On an error nothing changes.

### `SKIDFX_HOMEWIFI {"s":"<ssid>","p":"<password>"}` (1.1.0)

Saves the network **Check for updates** joins (home Wi-Fi or a phone hotspot), the same one
that can be picked on the remote's update screen. It does not connect or check for updates.

- Same rules and replies as `SKIDFX_WIFI`, with `SKIDFX_HOMEWIFI` in place of `SKIDFX_WIFI`.
- `SKIDFX_HOMEWIFI -` clears it. Reply `SKIDFX_HOMEWIFI OK`.
- Read it back with `SKIDFX_STATE`: `homeSsid` and `homePassLen`, never the password.

### `SKIDFX_BUTTONS <bytes>` (1.1.0)

Writes the button list. The command line gives the byte count; exactly that many bytes of
UTF-8 JSON follow, with no line ending needed after them:

```
SKIDFX_BUTTONS 90
{"ctrl":"SkidFx Sync C3_2","chan":6,"boot":0,"buttons":[[1,"Rotate 1"],[3,"Aqua rotate"]]}
```

- `ctrl`: 1–32 bytes, shown as the device name.
- `chan`: 1–13, the channel button presses go out on first. At each power-on the remote looks
  for its saved Sync network and, if that network is on another channel, follows it.
- `boot`: start-up effect number, 0–250 (0 = none). Optional, default 0.
- `buttons`: 0–128 entries of `[number, "name"]`, numbers 1–250 with no duplicates, names
  1–32 bytes. Any order. An empty list (1.1.1; 1.1.0 rejects it with `badvalue`) means the
  device has no effects: the remote stays synced to it, greys out every button and shows
  "No effects".
- `<bytes>` is at most 16384; the body must arrive within 3 s.
- On success the remote saves and shows it exactly as after a successful Wi-Fi sync, wakes the
  screen and shows "Updated by SkidFx Studio" for 3 s. It does not join Wi-Fi or change anything
  on the light controllers: the program sending it does that side.
- Reply `SKIDFX_BUTTONS OK <count>`, or `SKIDFX_BUTTONS ERR size` (bad or too big byte count),
  `ERR timeout` (body too short or too slow), `ERR badjson`, `ERR badvalue`. On an error nothing
  changes.

### `SKIDFX_CLEAR` (1.1.0)

Back to generic mode, as Settings > Clear sync: forgets the buttons and device name, keeps the
saved networks. Reply `SKIDFX_CLEAR OK`.

### `bye`

Reply `bye`, then the remote is silent until the next line.

## Button codes

The codes the remote sends (WiZmote format over ESP-NOW) and the remote.json it writes on a
light controller. Scheme 3, firmware 1.2.0 and later (`rjv` 3).

**Stock codes.** The remote sends these only for their stock meaning and never puts them in
remote.json, so a WiZ remote linked to the same controller keeps working:

| Code | Stock meaning |
|---|---|
| 0 | (never sent) |
| 1, 2 | on, off |
| 3 | night |
| 8, 9 | dimmer, brighter |
| 16–22 | buttons 1–7 (effects 1–7); the remote uses these in generic mode |
| 100–103 | WiZ smart button: on, off, brighter, dimmer |

**Effect codes.** From the whole button list (effect numbers 1–250, at most 128):

1. An effect whose number is not a stock code uses its number as its code.
2. The effects whose number is a stock code (1, 2, 3, 8, 9, 16–22, 100–103), in ascending
   order, take codes one by one from 255, 254, 253, … counting down. Skip a code if it is a
   stock code or the number of any effect in the list.

Examples, for a list that has effects 1, 2, 3, 8, 9, 16, 17, 18, 19 and 250 and nothing else:
1 → 255, 2 → 254, 3 → 253, 8 → 252, 9 → 251, 16 → 249, 17 → 248, 18 → 247, 19 → 246,
250 → 250. Adding effects 247 and 249 to that list makes 16 → 248, 17 → 246, 18 → 245,
19 → 244, while 247 → 247 and 249 → 249.

The code of an effect whose number is not a stock code never changes. The code of an effect
whose number is a stock code can change when the list changes, so remote.json and the remote's
buttons must always be written from the same list.

**remote.json** (replaces the whole file):

```
{
  "255": {"label": "Rotate 1", "cmd": {"ps": 1}},
  "254": {"label": "Aqua rotate", "cmd": {"ps": 3}},
  "4": {"label": "Fire", "cmd": {"ps": 4}}
}
```

One entry per effect, in effect-number order: key = code as a decimal string, `label` = effect
name (`\` becomes `/`, `"` becomes `'`), `cmd.ps` = effect number. No other keys.

## Test commands

Single letters for bench testing; `h` lists them. Not for products: they may change without
notice.

| Command | Does |
|---|---|
| `h` | list the test commands |
| `i` | info: version, MAC, channel, networks, battery, USB rescue count, button list |
| `j` | print the remote.json for the current buttons |
| `p` | lights on / off |
| `n` | next page |
| `1`–`8` | press that button on the current page |
| `s` | run Sync presets (Wi-Fi) |
| `u` / `U` | check for an update / install it |
| `l` | lock / unlock the screen |
| `b` | battery simulation on / off |
| `g` / `G` | GPS wake / sleep (GPS boards only) |

## USB reliability

- **USB guard (1.0.9):** if bytes from the computer sit in the USB receive buffer for 200 ms
  without being read, the remote reads them itself and switches USB receive back on.
  `usbRescues` counts how often that happened.
- **Watchdog (1.1.0):** if the remote's program stops for 60 s, it restarts, and USB comes back
  with it.
- If the port still does not answer, unplug the remote and plug it back in.
