# SkidFx ESPNOW Remote

A wireless touchscreen remote for your SkidFx lights. Pick an effect with one
tap, from right beside the car.

Made for the Waveshare **ESP32-S3-Touch-AMOLED-1.75C**; the same firmware also
runs on the 1.75 and 1.75-G.

## What it does

- **Your effects on the screen:** buttons show your effect names and colours,
  eight to a page
- **Sync:** one tap in the menu pairs the remote with your SkidFx Controller
  and loads your effects. Hold **MENU** to cancel while it is still connecting
- **Studio icon:** effects made in SkidFx Studio get a small icon, if your
  controller supports it
- **Ready out of the box:** effects 1–7 and lights on/off work before you sync
- **Lights on/off:** hold the middle of the screen, or press the side button
- **Brightness:** draw a circle around the screen, clockwise for brighter
- **Start-up effect:** hold a preset for 5 seconds to make it the controller's
  boot preset; it is marked with a star.
- **Screen lock:** swipe down from the top to pull the blind over the screen;
  swipe up, or hold the **MENU** side button, to raise it. While locked,
  touches and button taps can't change anything
- **PIN support:** if your SkidFx Controller is protected by a PIN, the remote asks for it
- **OTA firmware updates:** get new features wirelessly over your home Wi-Fi or
  your phone's hotspot, straight from the menu; no computer needed
- **Up to 10 remotes per controller:** if all 10 slots are taken, Sync lets you
  choose which remote to replace
- **Works anywhere:** keeps working at home, at the track or on your phone's hotspot
- **Long battery life:** dims, turns the screen off and sleeps when not in use;
  once the screen has dimmed, press a button to wake it (touch can't wake it,
  so nothing gets pressed by accident in a pocket). Choose the times under
  **Screen & sleep** in the menu

## Getting started

1. Turn your SkidFx Controller on.
2. On the remote, hold the **MENU** side button to open the menu.
3. Tap **Wi-Fi** and choose your SkidFx Controller (its name starts with
   `SkidFx_`). The password controllers are delivered with is filled in: tap
   **OK**, or type your own if you changed it (recommended). Then tap
   **Sync presets**.
4. Your effects appear on the buttons. Tap one to play it.

## Updating the remote (OTA)

1. Hold the **MENU** side button to open the menu, scroll down and tap
   **Check for updates**.
2. The first time, tap **Wi-Fi** and choose a network with internet: your home
   Wi-Fi or your phone's hotspot. The remote remembers it.
3. Tap **Check**. If a new version is available, tap **Update**, or
   **Not now** to leave it for later.
4. The remote downloads the update, checks it and restarts. Keep it charged
   (at least 30%) or plugged in while it updates.

If an update is interrupted, the remote simply keeps its current version, so
you can try again. Every version is listed on the
[Releases](https://github.com/Skid-Fx/ESP_NOW_Remote/releases) page; to install
one over USB instead, see [BUILDING.md](BUILDING.md).

## Setting up over USB (SkidFx Studio)

Since version 1.1.0, SkidFx Studio can set up the remote through its USB
cable, with no typing on the round screen:

- **Load your effects** onto the buttons straight from your project; the
  remote shows "Updated by SkidFx Studio"
- **Check** whether the remote's buttons match your project
- **Set the Wi-Fi networks:** the one **Sync** uses in the car, and the home
  Wi-Fi or hotspot used for updates. Passwords are never shown, not even to
  Studio, only how long they are
- **Clear** the remote back to its out-of-the-box buttons

The remote's own **Sync** in the menu keeps working as before. If the remote
ever stops answering over USB it recovers by itself; if not, unplug it and plug
it back in.

The full USB command list, for makers writing their own tools, is in
[USB_PROTOCOL.md](USB_PROTOCOL.md).

## For makers

This project is open source. Build instructions, hardware details and credits
are in [BUILDING.md](BUILDING.md).

## Licence

The code is licensed under the **GNU General Public License v3.0 or later**
(see [LICENSE](LICENSE)). The **SkidFx** name, logo and artwork are not covered
by this licence and may not be used to brand or sell other products without
permission.

---

Follow [@skid_fx_](https://instagram.com/skid_fx_) on Instagram.
