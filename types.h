// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SkidFx
// Types used in function signatures. Kept in a header so the Arduino
// builder's auto-generated prototypes can see them.
#pragma once
#include <Arduino.h>

struct Rect {
  int x, y, w, h;
  bool hit(int px, int py) const { return px >= x && px < x + w && py >= y && py < y + h; }
};

// Vertical list inside a window (top..bottom), scrolled by dragging.
struct ScrollList {
  int top, bottom;      // visible window on screen
  int x, w, itemH, pitch;
  int count;
  int scroll;           // pixels scrolled
  int maxScroll() const { return max(0, (count - 1) * pitch + itemH - (bottom - top)); }
  Rect item(int i) const { return {x, top + i * pitch - scroll, w, itemH}; }
  int hit(int px, int py) const {
    if (py < top || py >= bottom) return -1;
    for (int i = 0; i < count; ++i) if (item(i).hit(px, py)) return i;
    return -1;
  }
  bool visible(int i) const { const Rect r = item(i); return r.y + r.h > top && r.y < bottom; }
  void clamp() { scroll = constrain(scroll, 0, maxScroll()); }
};

struct PresetEntry {
  int id;
  String name;
  bool studio = false;   // made in SkidFx Studio
};

struct NetInfo {
  String ssid;
  int rssi;
  bool open;
};

enum Screen { SCR_MAIN, SCR_MENU, SCR_NETS, SCR_KEYS, SCR_ABOUT, SCR_CONFIRM, SCR_POWEROFF, SCR_UPDATE, SCR_PIN, SCR_OTA, SCR_SLOTS, SCR_TIMES };
enum PinFor { PIN_FOR_SYNC, PIN_FOR_BOOT };
enum ConfirmWhat { CONFIRM_CLEAR, CONFIRM_RESET, CONFIRM_BOOT, CONFIRM_SLOT };
enum PowerState { PS_ACTIVE, PS_DIM, PS_OFF };

// Read position for the USB commands' small JSON reader.
struct JRead {
  const char *p, *e;
};
