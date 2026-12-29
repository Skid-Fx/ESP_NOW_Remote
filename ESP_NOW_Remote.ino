// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SkidFx
// ===========================================================================
// SkidFx ESPNOW Remote - Waveshare ESP32-S3-Touch-AMOLED-1.75
// ---------------------------------------------------------------------------
// Battery-powered ESP-NOW remote for stock WLED controllers (no WLED firmware
// changes). The remote sends the same 13-byte packet as a Philips WiZmote.
//
// GENERIC MODE (never synced / cleared): one page, buttons 1-7 load presets
// 1-7 through WLED's built-in WiZmote buttons (codes 16-22). Button 8 is
// greyed out. Works with any WLED that has this remote's MAC linked.
//
// SYNCED: Settings > Sync joins the controller's Wi-Fi (normally "WLED-AP"),
// reads its presets, uploads a remote.json that maps a code to each preset
// (scheme 3: never a stock WiZmote code, so WiZ remotes keep working),
// links this remote and turns ESP-NOW on if needed. Every button shows its
// real preset number; page P holds presets 8P+1..8P+8; empty numbers are
// greyed out and pages without presets are skipped.
//
// CONTROLS
//   Tap a button ............ load that preset
//   Centre tap / BOOT tap ... next page
//   Centre hold 0.7 s ....... lights on/off
//   PWR tap (< 0.5 s) ....... lights on/off
//   PWR hold 4 s ............ power the remote off (AXP2101 hardware)
//   BOOT hold 0.7 s ......... Settings (BOOT tap = back inside Settings)
//   BOOT ..................... wakes the remote from deep sleep
//
// POWER (battery life first)
//   30 s idle: screen dims, radio off.   1 min idle: screen off, light sleep.
//   5 min without touch or button (on battery): deep sleep. Times: Settings > Screen & sleep.
//   On USB there is no deep sleep and the screen shows charge status.
//
// WLED protocol notes (verified against wled00/remote.cpp, udp.cpp, cfg.cpp):
//   - Sender MAC must be in WLED's linked remotes (12 lowercase hex chars).
//   - data[0] 0x91 / 0x81 marks a WiZmote packet; length must be exactly 13.
//   - WLED drops a packet whose sequence equals the LAST accepted sequence.
//   - remote.json keys are decimal button codes, checked BEFORE the built-in
//     buttons, so remote.json must never hold a stock WiZmote code.
//   - The remote must be on the Wi-Fi channel WLED uses.
// ===========================================================================
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <NetworkClientSecure.h>
#include <Update.h>
#include <psa/crypto.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include <driver/rtc_io.h>
#include <esp_heap_caps.h>
#include <esp_flash.h>
#if ARDUINO_USB_MODE == 1
#include "hal/usb_serial_jtag_ll.h"
#define USB_RX_GUARD 1   // built-in USB serial: watch for a stalled receive
#endif
#include <vector>
#include <algorithm>
#include <Arduino_GFX_Library.h>
// SensorLib 0.3.1 and XPowersLib 0.2.6 are bundled in src/ (exact versions;
// SensorLib 0.5.x crashes this sketch at start-up).
#include "src/SensorLib/TouchDrvCSTXXX.hpp"
#include "src/SensorLib/SensorQMI8658.hpp"
#define XPOWERS_CHIP_AXP2101
#include "src/XPowersLib/XPowersLib.h"
#include "FreeSansBold9pt7b.h"
#include "FreeSansBold12pt7b.h"
#include "FreeSansBold18pt7b.h"
#include "types.h"
#include "skidfx_logo.h"
#include "instagram_qr.h"
#include "instagram_icon.h"
#include "studio_icon.h"

// USB log stays silent until the computer sends a line (any command, or just
// Enter): with nothing sent, an attached computer can't slow the remote down.
static bool logOn = false;
static uint32_t usbRescues = 0;   // times the USB guard had to drain the receive FIFO
class QuietLog : public Print {
 public:
  size_t write(uint8_t c) override { return logOn ? Serial.write(c) : 1; }
  size_t write(const uint8_t *b, size_t n) override { return logOn ? Serial.write(b, n) : n; }
};
static QuietLog Log;

// ============================ USER CONFIG ==================================
static const char *FW_VERSION = "1.3.0";     // MAJOR.MINOR.PATCH (SkidFx updater compares these)
// SkidFx firmware updater identity (protocol 1, same as RevLink). The hardware
// id is board->hardware, found at start-up: one build runs on every board.
static const char *PRODUCT_NAME = "Remote";
static constexpr uint32_t UPDATE_HOLD_MS = 30000;   // "Updating" screen timeout
static const char *DEFAULT_WLED_PASS = "wled1234";   // WLED's factory AP password
static constexpr uint8_t DEFAULT_CHANNEL = 1;

static constexpr uint8_t BRIGHTNESS = 150;           // 0-255, active screen
static constexpr uint8_t DIM_BRIGHTNESS = 20;        // dimmed screen
// Times on battery, set on the "Screen & sleep" page (setTimes).
static uint32_t DIM_AFTER_MS = 30000;       // idle -> dim + radio off: half the screen off time
static constexpr uint32_t DIM_AFTER_USB_MS = 60000;  // idle -> dim when on USB (never turns off)
static uint32_t OFF_AFTER_MS = 60000;       // idle -> screen off
static uint32_t SLEEP_AFTER_MS = 300000;    // no touch/button -> deep sleep
static constexpr uint32_t SPLASH_MS = 900;
static constexpr uint32_t CPU_ACTIVE_MHZ = 240;      // fast drawing while in use
static constexpr uint32_t CPU_IDLE_MHZ = 80;         // dimmed / screen off
// ===========================================================================

static constexpr int SCREEN = 466;
static constexpr int CX = SCREEN / 2, CY = SCREEN / 2;
static constexpr int PER_PAGE = 8;
static constexpr int MAX_PRESET_ID = 250;
static constexpr int MAX_PRESETS = 128;
static constexpr int GENERIC_ACTIVE = 7;             // WiZmote buttons 16-22
// Stock WiZmote / WiZ button codes (WLED remote.cpp). The remote only ever sends them
// for their stock meaning and never writes them into remote.json, so a WiZ remote
// linked to the same controller keeps working next to this one.
static constexpr uint8_t CODE_ON = 1, CODE_OFF = 2, CODE_BRI_DOWN = 8, CODE_BRI_UP = 9;
static bool isStockCode(int c) {
  return c == 0 || c == 1 || c == 2 || c == 3 || c == 8 || c == 9 ||   // on, off, night, dimmer, brighter
         (c >= 16 && c <= 22) ||                                       // buttons 1-7 (presets 1-7)
         (c >= 100 && c <= 103);                                       // WiZ smart button on/off/bri
}
static constexpr uint8_t REMOTE_JSON_VER = 3;   // bump when the code scheme changes

// ------------------------------- Hardware ----------------------------------
#define LCD_CS    12
#define LCD_SCK   38
#define LCD_D0     4
#define LCD_D1     5
#define LCD_D2     6
#define LCD_D3     7
#define I2C_SDA   15
#define I2C_SCL   14
#define TOUCH_IRQ 11
#define BOOT_BTN   0
// Pins that differ between the two boards; detectBoard() picks one at start-up.
struct BoardPins {
  const char *hardware;          // id for updates (file name) and SkidFx Studio
  int8_t lcdRst, touchRst;
  int8_t pwrBtn;                 // high while PWR is pressed; -1 = read through the IO expander
  float btnDeg;                  // PWR sits this far above 3 o'clock, BOOT the same below
};
static constexpr BoardPins BOARD_175  = {"A175", 39, 40, -1, 34.0f};   // 1.75 and 1.75-G (GPS)
static constexpr BoardPins BOARD_175C = {"A175C", 1, 2, 3, 39.0f};          // 1.75C
static const BoardPins *board = &BOARD_175;
static constexpr uint8_t EXPANDER_ADDR = 0x20;      // TCA9554 (1.75 / 1.75-G only)
static constexpr uint8_t EXPANDER_PWR_BIT = 4;      // P4 = SYS_OUT, high while PWR pressed

Arduino_DataBus *lcdBus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCK, LCD_D0, LCD_D1, LCD_D2, LCD_D3);
Arduino_CO5300 *panel = nullptr;   // made in setup() once the board is known

// Canvas whose framebuffer lives in PSRAM.
class PsramCanvas : public Arduino_Canvas {
public:
  PsramCanvas(int w, int h) : Arduino_Canvas(w, h, nullptr) {}
  bool begin(int32_t speed = GFX_NOT_DEFINED) override {
    (void)speed;
    if (!_framebuffer)
      _framebuffer = (uint16_t *)heap_caps_calloc(_width * _height, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return _framebuffer != nullptr;
  }
};
PsramCanvas *gfx = new PsramCanvas(SCREEN, SCREEN);
static uint16_t *sentFrame = nullptr;     // what the panel currently shows
static constexpr int TILE = 40;
static uint16_t tileBuf[TILE * TILE];

TouchDrvCST92xx touch;
SensorQMI8658 imu;
XPowersPMU pmu;
Preferences prefs;
static bool touchReady = false, imuReady = false, pmuReady = false;

// The touch chip sleeps whenever touch is ignored (screen off, or dimmed
// while unlocked) and is woken by a reset when it is needed again.
static bool touchAsleep = false;
static uint32_t touchWokeMs = 0;
static void touchSleep() {
  if (!touchReady || touchAsleep) return;
  touch.sleep();
  touchAsleep = true;
}
static void touchWake() {
  if (!touchReady || !touchAsleep) return;
  touch.wakeup();                          // reset pulse; the chip restarts awake
  pinMode(TOUCH_IRQ, INPUT_PULLUP);        // sleep() left it open-drain
  touchAsleep = false;
  touchWokeMs = millis();
}

// -------------------------------- Colours ----------------------------------
static constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
static constexpr uint16_t BLACK = 0x0000, WHITE = 0xFFFF;
static constexpr uint16_t GREY = rgb(120, 120, 120), DARKGREY = rgb(45, 45, 45);
static constexpr uint16_t PANEL_C = rgb(28, 28, 28), KEY_C = rgb(48, 48, 52);
static constexpr uint16_t GREEN = rgb(40, 220, 90), RED = rgb(230, 50, 50);
static constexpr uint16_t ACCENT = rgb(90, 200, 255), AMBER = rgb(255, 180, 40);
static constexpr uint16_t BRAND_C = rgb(85, 85, 85);
static const uint16_t PALETTE[8] = {
  rgb(90, 200, 255), rgb(255, 90, 200), rgb(255, 150, 40), rgb(60, 230, 140),
  rgb(170, 110, 255), rgb(255, 220, 70), rgb(255, 80, 80), rgb(80, 140, 255)};

static inline uint16_t blend565(uint16_t bg, uint16_t fg, float a) {
  if (a <= 0) return bg;
  if (a >= 1) return fg;
  const int ia = (int)(a * 256);
  const int r = (((fg >> 11) & 31) * ia + ((bg >> 11) & 31) * (256 - ia)) >> 8;
  const int g = (((fg >> 5) & 63) * ia + ((bg >> 5) & 63) * (256 - ia)) >> 8;
  const int b = ((fg & 31) * ia + (bg & 31) * (256 - ia)) >> 8;
  return (r << 11) | (g << 5) | b;
}

// ------------------------------- Display -----------------------------------
static void sampleSwipe();

static void presentFrame() {
  const uint16_t *frame = gfx->getFramebuffer();
  for (int y = 0; y < SCREEN; y += TILE) {
    sampleSwipe();
    for (int x = 0; x < SCREEN; x += TILE) {
      const int w = min(TILE, SCREEN - x), h = min(TILE, SCREEN - y);
      bool changed = false;
      for (int r = 0; r < h && !changed; ++r) {
        const int off = (y + r) * SCREEN + x;
        changed = memcmp(frame + off, sentFrame + off, w * 2) != 0;
      }
      if (!changed) continue;
      for (int r = 0; r < h; ++r) {
        const int off = (y + r) * SCREEN + x;
        memcpy(tileBuf + r * w, frame + off, w * 2);
        memcpy(sentFrame + off, frame + off, w * 2);
      }
      panel->draw16bitRGBBitmap(x, y, tileBuf, w, h);
    }
  }
}

// Forget what the panel shows so the next present resends every tile.
static void invalidatePanel() {
  if (sentFrame) memset(sentFrame, 0xA5, SCREEN * SCREEN * 2);
}

static void aaDisc(float cx, float cy, float r, uint16_t c) {
  uint16_t *f = gfx->getFramebuffer();
  const int x0 = max(0, (int)(cx - r - 1)), x1 = min(SCREEN - 1, (int)(cx + r + 1));
  const int y0 = max(0, (int)(cy - r - 1)), y1 = min(SCREEN - 1, (int)(cy + r + 1));
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float a = r + 0.5f - sqrtf((x - cx) * (x - cx) + (y - cy) * (y - cy));
      if (a > 0) f[y * SCREEN + x] = blend565(f[y * SCREEN + x], c, a);
    }
}

static void aaRing(float cx, float cy, float r, float w, uint16_t c) {
  uint16_t *f = gfx->getFramebuffer();
  const int x0 = max(0, (int)(cx - r - 1)), x1 = min(SCREEN - 1, (int)(cx + r + 1));
  const int y0 = max(0, (int)(cy - r - 1)), y1 = min(SCREEN - 1, (int)(cy + r + 1));
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float d = sqrtf((x - cx) * (x - cx) + (y - cy) * (y - cy));
      const float a = min(r + 0.5f - d, d - (r - w) + 0.5f);
      if (a > 0) f[y * SCREEN + x] = blend565(f[y * SCREEN + x], c, a);
    }
}

static uint16_t textWidth(const char *s, const GFXfont *font) {
  int16_t bx, by; uint16_t bw, bh;
  gfx->setFont(font);
  gfx->getTextBounds(s, 0, 0, &bx, &by, &bw, &bh);
  return bw;
}

// One line centred on (cx, cy) (cap-height centred), truncated to maxW.
static void drawLine(const char *s, int cx, int cy, uint16_t c, int maxW, const GFXfont *font) {
  char buf[48];
  strlcpy(buf, s, sizeof(buf));
  int16_t bx, by; uint16_t bw, bh;
  gfx->setFont(font);
  gfx->getTextBounds(buf, 0, 0, &bx, &by, &bw, &bh);
  while (bw > maxW && strlen(buf) > 1) {
    buf[strlen(buf) - 1] = 0;
    gfx->getTextBounds(buf, 0, 0, &bx, &by, &bw, &bh);
  }
  int16_t hx, hy; uint16_t hw, hh;
  gfx->getTextBounds("H", 0, 0, &hx, &hy, &hw, &hh);
  gfx->setTextColor(c);
  gfx->setCursor(cx - bw / 2 - bx, cy - hh / 2 - hy);
  gfx->print(buf);
}

// Up to two lines, split at the space that balances them. Big font first.
static void drawWrapped(const char *s, int cx, int cy, uint16_t c, int maxW,
                        const GFXfont *big, const GFXfont *small, int lineH) {
  const GFXfont *fonts[2] = {big, small};
  for (int f = 0; f < 2; ++f) {
    const GFXfont *font = fonts[f];
    if (!font) continue;
    if (textWidth(s, font) <= maxW) { drawLine(s, cx, cy, c, maxW, font); return; }
    int best = -1; uint16_t bestW = 0xFFFF;
    char a[48], b[48];
    const int n = strlen(s);
    for (int i = 1; i < n - 1; ++i) {
      if (s[i] != ' ') continue;
      strlcpy(a, s, min(i + 1, (int)sizeof(a)));
      strlcpy(b, s + i + 1, sizeof(b));
      const uint16_t w = max(textWidth(a, font), textWidth(b, font));
      if (w < bestW) { bestW = w; best = i; }
    }
    const bool last = (f == 1) || !small;
    if (best > 0 && (bestW <= maxW || last)) {
      strlcpy(a, s, min(best + 1, (int)sizeof(a)));
      strlcpy(b, s + best + 1, sizeof(b));
      drawLine(a, cx, cy - lineH / 2, c, maxW, font);
      drawLine(b, cx, cy + lineH / 2, c, maxW, font);
      return;
    }
    if (last) { drawLine(s, cx, cy, c, maxW, font); return; }
  }
}

static void pill(const Rect &r, uint16_t fill, uint16_t ring) {
  const int rad = min(14, r.h / 2);
  gfx->fillRoundRect(r.x, r.y, r.w, r.h, rad, fill);
  if (ring != fill) gfx->drawRoundRect(r.x, r.y, r.w, r.h, rad, ring);
}

static void button(const Rect &r, const char *label, uint16_t fill, uint16_t ring, uint16_t ink, bool pressed) {
  pill(r, pressed ? ring : fill, ring);
  drawLine(label, r.x + r.w / 2, r.y + r.h / 2, pressed ? BLACK : ink, r.w - 20, &FreeSansBold12pt7b);
}

static void drawLogo(int cx, int cy) {
  uint16_t *f = gfx->getFramebuffer();
  const int x0 = cx - SKIDFX_LOGO_W / 2, y0 = cy - SKIDFX_LOGO_H / 2;
  for (int y = 0; y < SKIDFX_LOGO_H; ++y)
    memcpy(f + (y0 + y) * SCREEN + x0, skidfxLogo + y * SKIDFX_LOGO_W, SKIDFX_LOGO_W * 2);
}

// ------------------------- Curved labels on the edge -----------------------
// Text is rendered once into a small canvas, then bent along the screen edge
// and cached as (pixel, alpha) pairs. Angles: 0 = 3 o'clock, 90 = 6 o'clock,
// -30 = 2 o'clock, +30 = 4 o'clock (screen y points down).
// Button positions differ per board (BoardPins.btnDeg).
static constexpr float BRAND_R = 226.0f;          // "SkidFx" centre line; caps span 219.5-232.5
static constexpr float LABEL_R = 224.0f;          // "ON/OFF" and "MENU": 2 px further in, clear of the edge
static constexpr float BRAND_DEG = 90.0f;         // "SkidFx", bottom centre
// PWR and BOOT: a short line along the edge at the button (-/+ board->btnDeg), with
// "ON/OFF" / "MENU" beside it, on the 3 o'clock side, clear of effect buttons 2 and 4.
static constexpr float MARK_R = 230.5f;           // centre line of the edge line, 3 px thick
static constexpr float MARK_HALF_DEG = 4.0f;
static constexpr float MARK_GAP_DEG = 1.5f;       // between the line and the word
struct BrandPx { int32_t idx; uint8_t a; };
static std::vector<BrandPx> brandPx;

// Lower half: letter tops point to the centre and the text reads left to
// right along the bottom. Upper half: letter tops point to the edge.
static void buildArcText(const char *txt, float centerDeg, float labelR) {
  const int TH = 20;
  int16_t bx, by; uint16_t bw, bh;
  gfx->setFont(&FreeSansBold9pt7b);
  gfx->getTextBounds(txt, 0, 0, &bx, &by, &bw, &bh);
  const int TW = bw + 8;
  PsramCanvas tmp(TW, TH);
  if (!tmp.begin()) return;
  tmp.fillScreen(BLACK);
  tmp.setFont(&FreeSansBold9pt7b);
  tmp.setTextColor(WHITE);
  int16_t hx, hy; uint16_t hw, hh;               // centre the cap height in the strip
  tmp.getTextBounds("H", 0, 0, &hx, &hy, &hw, &hh);
  tmp.setCursor((TW - bw) / 2 - bx, TH / 2 - hh / 2 - hy);
  tmp.print(txt);
  const uint16_t *src = tmp.getFramebuffer();
  const float c = centerDeg * DEG_TO_RAD;
  const bool lower = sinf(c) >= 0;
  const float rTop = labelR - TH / 2.0f;
  const float halfSpan = (TW / 2.0f + 2) / labelR;
  for (int y = 0; y < SCREEN; ++y)
    for (int x = 0; x < SCREEN; ++x) {
      const float dx = x - CX, dy = y - CY;
      const float r = sqrtf(dx * dx + dy * dy);
      if (r < rTop - 1 || r > rTop + TH + 1) continue;
      float d = atan2f(dy, dx) - c;               // angle from the label centre
      while (d > PI) d -= TWO_PI;
      while (d < -PI) d += TWO_PI;
      if (fabsf(d) > halfSpan) continue;
      const float sx = TW / 2.0f + (lower ? -d : d) * labelR;
      const float sy = lower ? r - rTop : rTop + TH - r;
      if (sx < 0 || sx >= TW - 1 || sy < 0 || sy >= TH - 1) continue;
      const int ix = (int)sx, iy = (int)sy;
      const float fx = sx - ix, fy = sy - iy;
      auto lum = [&](int px, int py) { return ((src[py * TW + px] >> 5) & 63) / 63.0f; };
      const float v = lum(ix, iy) * (1 - fx) * (1 - fy) + lum(ix + 1, iy) * fx * (1 - fy) +
                      lum(ix, iy + 1) * (1 - fx) * fy + lum(ix + 1, iy + 1) * fx * fy;
      if (v > 0.03f) brandPx.push_back({y * SCREEN + x, (uint8_t)(min(1.0f, v) * 255)});
    }
}

// The edge line at a side button and its word; side -1 = PWR (upper), +1 = BOOT (lower).
static void buildButtonLabel(const char *txt, int side) {
  const float c = side * board->btnDeg * DEG_TO_RAD, half = MARK_HALF_DEG * DEG_TO_RAD;
  for (int y = 0; y < SCREEN; ++y)
    for (int x = CX; x < SCREEN; ++x) {
      const float dx = x - CX, dy = y - CY;
      const float r = sqrtf(dx * dx + dy * dy);
      if (fabsf(r - MARK_R) > 3) continue;
      const float past = max(0.0f, fabsf(atan2f(dy, dx) - c) - half) * MARK_R;   // beyond the line's end
      const float v = 2.0f - hypotf(r - MARK_R, past);   // 1.5 px radius, soft edge, round ends
      if (v > 0.03f) brandPx.push_back({y * SCREEN + x, (uint8_t)(min(1.0f, v) * 255)});
    }
  const float wordHalf = textWidth(txt, &FreeSansBold9pt7b) / 2.0f / LABEL_R * RAD_TO_DEG;
  buildArcText(txt, side * (board->btnDeg - MARK_HALF_DEG - MARK_GAP_DEG - wordHalf), LABEL_R);
}

static void buildBrandArc() {
  brandPx.clear();
  buildArcText("SkidFx", BRAND_DEG, BRAND_R);
  buildButtonLabel("ON/OFF", -1);
  buildButtonLabel("MENU", 1);
}

static void drawBrandArc() {
  uint16_t *f = gfx->getFramebuffer();
  for (auto &p : brandPx) f[p.idx] = blend565(f[p.idx], BRAND_C, p.a / 255.0f);
}

// --------------------------------- State -----------------------------------
static std::vector<PresetEntry> presets;  // synced presets, sorted by id
static std::vector<int> pages;            // page numbers that hold presets
static bool synced = false;
static char ctrlName[33] = "";
static char wifiSsid[33] = "";
static char wifiPass[65] = "";
// Second network, with internet (home Wi-Fi or a phone hotspot), used only by
// "Check for updates".
static char otaSsid[33] = "";
static char otaPass[65] = "";
static bool netsForOta = false;    // network picker / keyboard are choosing the update network
static uint8_t espChannel = DEFAULT_CHANNEL;

static const PresetEntry *presetById(int id) {
  for (auto &p : presets) if (p.id == id) return &p;
  return nullptr;
}

// Code scheme 3 (see USB_PROTOCOL.md, "Button codes"). An effect whose number is not a
// stock code uses its number. Effects whose number is a stock code, in ascending order,
// take the next code from 255, 254, 253, ... down, skipping stock codes and every number
// that is itself an effect in the list. With at most 128 effects there is always room.
static uint8_t presetCode(int id) {
  if (!isStockCode(id)) return (uint8_t)id;
  int rank = 0;   // stock-numbered effects before this one
  for (auto &p : presets) { if (p.id == id) break; if (isStockCode(p.id)) ++rank; }
  for (int c = 255; c >= 1; --c) {
    if (isStockCode(c) || presetById(c)) continue;
    if (rank-- == 0) return (uint8_t)c;
  }
  return 0;   // unreachable with <= 128 effects
}

static bool idUsable(int id) {
  return synced ? presetById(id) != nullptr : (id >= 1 && id <= GENERIC_ACTIVE);
}

static void rebuildPages() {
  pages.clear();
  if (!synced) { pages.push_back(0); return; }
  for (auto &p : presets) {
    const int pg = (p.id - 1) / PER_PAGE;
    if (pages.empty() || pages.back() != pg) pages.push_back(pg);
  }
  if (pages.empty()) pages.push_back(0);
}

static bool needResync = false;   // synced with an older code scheme
// WLED settings PIN (4 digits). Asked for the first time the controller says
// it is locked, then sent with every settings change.
static char ctrlPin[5] = "";
static int bootId = 0;            // controller's start-up preset (0 = none/unknown)

// Choices on the "Screen & sleep" page, in seconds. Deep sleep always comes after screen off.
static const uint16_t SCREEN_TIMES[] = {30, 60, 120, 300}, SLEEP_TIMES[] = {180, 300, 600, 1800};
static uint16_t screenOffS = 60, sleepAfterS = 300;

static void setTimes(uint16_t offS, uint16_t sleepS) {
  screenOffS = 60; sleepAfterS = 300;                    // anything unknown: as delivered
  for (uint16_t t : SCREEN_TIMES) if (t == offS) screenOffS = t;
  for (uint16_t t : SLEEP_TIMES) if (t == sleepS) sleepAfterS = t;
  for (uint16_t t : SLEEP_TIMES) if (sleepAfterS <= screenOffS && t > screenOffS) sleepAfterS = t;
  OFF_AFTER_MS = screenOffS * 1000UL;
  DIM_AFTER_MS = OFF_AFTER_MS / 2;
  SLEEP_AFTER_MS = sleepAfterS * 1000UL;
}

static uint16_t nextTime(const uint16_t *list, uint16_t cur) {   // both lists have 4 choices
  for (int i = 0; i < 4; ++i) if (list[i] > cur) return list[i];
  return list[0];
}

static void loadSettings() {
  prefs.begin("wledremote", true);
  synced = prefs.getBool("synced", false);
  espChannel = prefs.getUChar("chan", DEFAULT_CHANNEL);
  prefs.getString("ssid", wifiSsid, sizeof(wifiSsid));
  prefs.getString("pass", wifiPass, sizeof(wifiPass));
  prefs.getString("ctrl", ctrlName, sizeof(ctrlName));
  prefs.getString("pin", ctrlPin, sizeof(ctrlPin));
  prefs.getString("ussid", otaSsid, sizeof(otaSsid));
  prefs.getString("upass", otaPass, sizeof(otaPass));
  bootId = prefs.getInt("boot", 0);
  setTimes(prefs.getUShort("tscreen", 60), prefs.getUShort("tsleep", 300));
  needResync = prefs.getUChar("rjv", 0) < REMOTE_JSON_VER;
  presets.clear();
  bool hasList = false;
  if (synced) {
    hasList = prefs.isKey("plist");
    String blob = prefs.getString("plist", "");
    int start = 0;
    while (start < (int)blob.length()) {
      int nl = blob.indexOf('\n', start);
      if (nl < 0) nl = blob.length();
      const String line = blob.substring(start, nl);
      const int tab = line.indexOf('\t');
      const int tab2 = line.indexOf('\t', tab + 1);   // third field, only at effects made in Studio
      if (tab > 0) presets.push_back({(int)line.substring(0, tab).toInt(),
                                      tab2 > 0 ? line.substring(tab + 1, tab2) : line.substring(tab + 1), tab2 > 0});
      start = nl + 1;
    }
  }
  prefs.end();
  if (espChannel < 1 || espChannel > 13) espChannel = DEFAULT_CHANNEL;
  // Synced with an empty list (the controller has no effects) stays synced; only a
  // sync saved without any list at all falls back to generic mode.
  if (synced && presets.empty() && !hasList) synced = false;
  rebuildPages();
}

static void saveWifi() {
  prefs.begin("wledremote", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.end();
}

static void saveOtaWifi() {
  prefs.begin("wledremote", false);
  prefs.putString("ussid", otaSsid);
  prefs.putString("upass", otaPass);
  prefs.end();
}

static void saveTimes() {
  prefs.begin("wledremote", false);
  prefs.putUShort("tscreen", screenOffS);
  prefs.putUShort("tsleep", sleepAfterS);
  prefs.end();
}

static void saveBoot() {
  prefs.begin("wledremote", false);
  prefs.putInt("boot", bootId);
  prefs.end();
}

static void savePin() {
  prefs.begin("wledremote", false);
  prefs.putString("pin", ctrlPin);
  prefs.end();
}

static void saveSync() {
  String blob;
  for (auto &p : presets) blob += String(p.id) + "\t" + p.name + (p.studio ? "\tS\n" : "\n");
  prefs.begin("wledremote", false);
  prefs.putBool("synced", synced);
  prefs.putUChar("chan", espChannel);
  prefs.putString("ctrl", ctrlName);
  prefs.putString("plist", blob);
  prefs.putUChar("rjv", REMOTE_JSON_VER);
  prefs.end();
  needResync = false;
}

static void clearSync() {
  synced = false;
  presets.clear();
  ctrlName[0] = 0;
  prefs.begin("wledremote", false);
  prefs.putBool("synced", false);
  prefs.remove("plist");
  prefs.remove("ctrl");
  prefs.end();
  rebuildPages();
}

// ---------------------------- Power helpers --------------------------------
static int batteryPct = -1;       // -1 = no battery
static bool onUsb = false, charging = false, chargeDone = false;

// Test switch (serial 'b'): behave as if on battery while on USB, so the
// dim / off / light sleep / deep sleep steps can be measured with a USB
// meter. Survives deep sleep; a power cycle clears it.
static RTC_DATA_ATTR bool simBattery = false;

// Power log, printed by "i": what woke or restarted the remote, and what sleep costs.
// Kept through deep sleep and restarts, lost when the power is cut.
struct PowerEvent { uint32_t t; uint16_t mv; char what; uint8_t info; };
static constexpr uint32_t POWER_LOG_MAGIC = 0x504C4F32;
static constexpr int POWER_LOG_N = 16;
static RTC_NOINIT_ATTR struct {
  uint32_t magic, count, pwrBlips, bootBlips;
  uint8_t chargerWas[3];                    // charge current, end current, voltage limit before we set them
  PowerEvent ev[POWER_LOG_N];
} powerLog;
static uint8_t audioOff = 0;                               // 1 = speaker chip, 2 = mic chip shut down
static uint8_t railsDc = 0, railsLdo = 0, railsLdo2 = 0;   // AXP2101 outputs found on at start-up

// what: R = start-up (info = reset reason, wake cause in the high half), O = screen off, S = deep sleep, B = BOOT woke
// the screen, P = PWR woke the screen, U / X = USB plugged in / unplugged.
static void notePower(char what, uint8_t info) {
  if (powerLog.magic != POWER_LOG_MAGIC) { memset(&powerLog, 0, sizeof(powerLog)); powerLog.magic = POWER_LOG_MAGIC; }
  powerLog.ev[powerLog.count++ % POWER_LOG_N] =
      {(uint32_t)time(nullptr), (uint16_t)(pmuReady ? pmu.getBattVoltage() : 0), what, info};
}

// The 1.75C's battery is a 4.2 V cell; the power chip's own limit is lower. The 1.75 keeps its default.
static void setupCharger() {
  if (powerLog.magic != POWER_LOG_MAGIC) {   // first start since the power was cut: the chip's own settings
    memset(&powerLog, 0, sizeof(powerLog));
    powerLog.magic = POWER_LOG_MAGIC;
    for (int i = 0; i < 3; ++i) powerLog.chargerWas[i] = pmu.readRegister(0x62 + i);
  }
  if (board == &BOARD_175C) pmu.setChargeTargetVoltage(XPOWERS_AXP2101_CHG_VOL_4V2);
}

static void printPowerLog() {
  if (pmuReady)
    Log.printf("Charger current/end/limit: was %02x %02x %02x, now %02x %02x %02x; gauge %02x %02x\n",
               powerLog.chargerWas[0], powerLog.chargerWas[1], powerLog.chargerWas[2], pmu.readRegister(0x62),
               pmu.readRegister(0x63), pmu.readRegister(0x64), pmu.readRegister(0x18), pmu.readRegister(0xA2));
  Log.printf("Power outputs at start: DC %02x, LDO %02x %02x; audio off %u\n", railsDc, railsLdo, railsLdo2, audioOff);
  if (powerLog.magic != POWER_LOG_MAGIC) return;
  Log.printf("Button blips ignored: PWR %lu, BOOT %lu\nPower log:\n",
             (unsigned long)powerLog.pwrBlips, (unsigned long)powerLog.bootBlips);
  const uint32_t now = time(nullptr);
  for (uint32_t i = powerLog.count > POWER_LOG_N ? powerLog.count - POWER_LOG_N : 0; i < powerLog.count; ++i) {
    const PowerEvent &e = powerLog.ev[i % POWER_LOG_N];
    const char *w = e.what == 'R' ? "start-up, reason" : e.what == 'O' ? "screen off" : e.what == 'S' ? "deep sleep"
                  : e.what == 'B' ? "woke by BOOT" : e.what == 'P' ? "woke by PWR" : e.what == 'U' ? "USB plugged in" : "USB unplugged";
    Log.printf("  %lu s ago, %u mV: %s", (unsigned long)(now - e.t), e.mv, w);
    if (e.what == 'R') Log.printf(" %u, wake cause %u", e.info & 15, e.info >> 4);   // cause 2 = BOOT, 3 = PWR, 4 = timer
    Log.println();
  }
}

static void readBattery() {
  if (!pmuReady) return;
  onUsb = pmu.isVbusIn() && !simBattery;
  charging = pmu.isCharging();
  chargeDone = pmu.getChargerStatus() == XPOWERS_AXP2101_CHG_DONE_STATE;
  batteryPct = pmu.isBatteryConnect() ? pmu.getBatteryPercent() : -1;
}

static int readExpander() {
  Wire.beginTransmission(EXPANDER_ADDR);
  Wire.write(0x00);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)EXPANDER_ADDR, 1) != 1) return -1;
  return Wire.read();
}

// The 1.75 and 1.75-G carry an IO expander that the 1.75C does not have. Asked
// before any reset pin is driven: on the other board those pins are SD or test pads.
static void detectBoard() {
  bool expander = false;
  for (int i = 0; i < 5 && !expander; ++i) {
    if (i) delay(10);
    expander = readExpander() >= 0;
  }
  board = expander ? &BOARD_175 : &BOARD_175C;
  if (board->pwrBtn >= 0) pinMode(board->pwrBtn, INPUT);   // pulled up on the board
}

static bool pwrPressed() {
  if (board->pwrBtn >= 0) return digitalRead(board->pwrBtn) == HIGH;
  const int v = readExpander();
  return v >= 0 && ((v >> EXPANDER_PWR_BIT) & 1);
}

// ------------------------------- ESP-NOW -----------------------------------
struct __attribute__((packed)) WizMotePacket {
  uint8_t program;   // 0x91 for ON, 0x81 for everything else
  uint8_t seq[4];    // sequence, LSB first
  uint8_t dt1;       // 0x20 button data type
  uint8_t button;    // button code
  uint8_t dt2;       // 0x01 battery data type
  uint8_t batLevel;  // 0-100
  uint8_t pad[4];
};
static_assert(sizeof(WizMotePacket) == 13, "WLED expects 13 bytes");

static const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static RTC_DATA_ATTR uint32_t txSeq = 0;   // survives deep sleep
static bool radioOn = false;
static char myMac[13] = "";

static void setChannelTo(uint8_t ch) {
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
}
static void setChannel() { setChannelTo(espChannel); }

// After the saved channel, also send once on every other channel (1-11).
// WLED follows whatever network it is joined to (home router, phone
// hotspot, its own AP), and while it hunts for a missing network it hops
// channels. Sweeping finds it wherever it is, for ~40 ms of radio time.
static constexpr bool SWEEP_ALL_CHANNELS = true;
static constexpr uint8_t SWEEP_MAX_CHANNEL = 11;

static constexpr uint32_t RADIO_WARM_MS = 30;   // settle time after the radio starts
static constexpr uint32_t RADIO_IDLE_OFF_MS = 3000;   // radio off this long after the last send
static uint32_t radioUpMs = 0, radioUsedMs = 0;
// Repeat schedule (ms after the press). Lights on/off gets a longer run.
static const uint16_t TX_NORMAL_MS[] = {0, 60, 150};
static const uint16_t TX_POWER_MS[] = {0, 70, 160, 300, 480};
static WizMotePacket txPkt;
static const uint16_t *txSchedule = TX_NORMAL_MS;
static uint8_t txIdx = 0, txLeft = 0;
static uint32_t txStartMs = 0;

static void radioUp() {
  if (radioOn) return;
  esp_wifi_start();
  setChannel();
  if (esp_now_init() != ESP_OK) { Log.println("ESP-NOW init failed"); return; }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = 0;
  peer.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&peer);
  radioOn = true;
  radioUpMs = radioUsedMs = millis();
}

static void radioDown() {
  if (!radioOn) return;
  txLeft = 0;
  esp_now_deinit();
  esp_wifi_stop();
  radioOn = false;
}

// One burst: two copies on the controller's channel, then one on each other channel.
static void sendBurst() {
  radioUp();
  if (!radioOn) return;
  const uint32_t up = millis() - radioUpMs;
  if (up < RADIO_WARM_MS) delay(RADIO_WARM_MS - up);   // freshly started radio drops early frames
  for (int i = 0; i < 2; ++i) {
    if (esp_now_send(BROADCAST, (const uint8_t *)&txPkt, sizeof(txPkt)) != ESP_OK) {
      delay(5);
      esp_now_send(BROADCAST, (const uint8_t *)&txPkt, sizeof(txPkt));
    }
    delay(6);
  }
  if (SWEEP_ALL_CHANNELS) {
    for (uint8_t ch = 1; ch <= SWEEP_MAX_CHANNEL; ++ch) {
      if (ch == espChannel) continue;
      setChannelTo(ch);
      esp_now_send(BROADCAST, (const uint8_t *)&txPkt, sizeof(txPkt));
      delay(3);   // let the frame leave before the next hop
    }
    setChannel();
  }
}

// Sends the next scheduled burst when it is due (called from loop()).
static void pollTx() {
  if (!txLeft || millis() - txStartMs < txSchedule[txIdx]) return;
  sendBurst();
  radioUsedMs = millis();
  ++txIdx;
  --txLeft;
}

// The radio is the biggest draw while awake: stop it soon after the last send.
static void radioIdleOff() {
  if (radioOn && !txLeft && millis() - radioUsedMs > RADIO_IDLE_OFF_MS) radioDown();
}

// Every copy carries the same sequence number, so WLED acts on it once no
// matter how many arrive. Bursts are spread out in time: a moment of
// interference or a busy controller can't swallow all of them.
static void sendCode(uint8_t code, bool isOn, bool important) {
  txPkt = {};
  ++txSeq;
  txPkt.program = isOn ? 0x91 : 0x81;
  for (int i = 0; i < 4; ++i) txPkt.seq[i] = (txSeq >> (8 * i)) & 0xFF;
  txPkt.dt1 = 0x20;
  txPkt.button = code;
  txPkt.dt2 = 0x01;
  txPkt.batLevel = batteryPct >= 0 ? batteryPct : 100;
  txSchedule = important ? TX_POWER_MS : TX_NORMAL_MS;
  txLeft = important ? sizeof(TX_POWER_MS) / sizeof(TX_POWER_MS[0])
                     : sizeof(TX_NORMAL_MS) / sizeof(TX_NORMAL_MS[0]);
  txIdx = 0;
  txStartMs = millis();
  pollTx();                     // first burst right away
  Log.printf("TX code %u seq %lu ch %u x%u bursts%s\n", code, (unsigned long)txSeq, espChannel,
                (unsigned)(txLeft + 1), SWEEP_ALL_CHANNELS ? " +sweep" : "");
}

// ------------------------------- UI state ----------------------------------
static Screen screen = SCR_MAIN;
static ConfirmWhat confirmWhat = CONFIRM_CLEAR;
static int pageIdx = 0;           // index into pages
static int activeId = -1;         // last preset loaded
static int flashId = -1;
static uint32_t flashUntil = 0;
static bool powerOn = true;       // assumed WLED state
static char statusText[40] = "";
static uint32_t statusUntil = 0;
static bool uiDirty = true;
static int pressedButton = -1;    // menu button under the finger (drawn highlighted)
static int pressedTile = -1;      // main-screen tile under the finger (acts on lift)
// Holding a preset for 5 s makes it the controller's start-up preset.
static constexpr uint32_t BOOT_HOLD_MS = 5000;
static constexpr uint32_t BOOT_RING_FROM_MS = 1000;   // ring appears after this
static float bootHold = 0;        // 0..1 while a tile is being held for start-up
static int bootPickId = -1;       // preset waiting for the start-up confirm

static PowerState pstate = PS_ACTIVE;
static uint32_t lastInputMs = 0;  // touch or button

static void setStatus(const char *s, uint32_t ms = 1500) {
  strlcpy(statusText, s, sizeof(statusText));
  statusUntil = millis() + ms;
  uiDirty = true;
}

static void goScreen(Screen s);
static void lockTouchUntilLift();

// ------------------------------ Main screen --------------------------------
static constexpr float RING_R = 162.0f;   // buttons reach radius 218
static constexpr float TILE_R = 56.0f;
static constexpr float CENTER_R = 90.0f;

static void tilePos(int i, float &x, float &y) {
  const float a = (-90.0f + i * 45.0f) * DEG_TO_RAD;
  x = CX + RING_R * cosf(a);
  y = CY + RING_R * sinf(a);
}

static void drawBolt(int x, int y, uint16_t c) {
  gfx->fillTriangle(x + 6, y, x, y + 14, x + 8, y + 14, c);
  gfx->fillTriangle(x + 8, y + 11, x + 3, y + 28, x + 14, y + 11, c);
}

// Tile colour: the first colour word in the preset name (BLUE -> blue,
// "Red White Blue" -> red); names without one keep the rotating palette.
struct NamedColor { const char *word; uint16_t col; };
static const NamedColor NAMED_COLORS[] = {
  {"red", rgb(255, 40, 40)},      {"orange", rgb(255, 130, 20)}, {"amber", rgb(255, 170, 0)},
  {"yellow", rgb(255, 230, 40)},  {"gold", rgb(255, 200, 40)},   {"lime", rgb(170, 255, 40)},
  {"green", rgb(40, 230, 70)},    {"teal", rgb(0, 200, 170)},    {"cyan", rgb(0, 230, 255)},
  {"aqua", rgb(0, 230, 230)},     {"blue", rgb(40, 90, 255)},    {"indigo", rgb(90, 60, 255)},
  {"purple", rgb(170, 60, 255)},  {"violet", rgb(190, 100, 255)},{"magenta", rgb(255, 40, 220)},
  {"pink", rgb(255, 110, 190)},   {"white", rgb(240, 240, 240)}, {"warm", rgb(255, 200, 130)},
};

static bool isLetter(char c) { return isalpha((unsigned char)c); }

static uint16_t tileColor(int id) {
  const uint16_t fallback = PALETTE[(id - 1) % 8];
  const PresetEntry *p = synced ? presetById(id) : nullptr;
  if (!p) return fallback;
  String n = p->name;
  n.toLowerCase();
  int best = -1, bestPos = 1 << 30;
  for (int k = 0; k < (int)(sizeof(NAMED_COLORS) / sizeof(NAMED_COLORS[0])); ++k) {
    const String w = NAMED_COLORS[k].word;
    for (int pos = n.indexOf(w); pos >= 0 && pos < bestPos; pos = n.indexOf(w, pos + 1)) {
      const bool startOk = pos == 0 || !isLetter(n[pos - 1]);
      const int end = pos + w.length();
      const bool endOk = end >= (int)n.length() || !isLetter(n[end]);
      if (startOk && endOk) { best = k; bestPos = pos; break; }   // whole word only
    }
  }
  return best >= 0 ? NAMED_COLORS[best].col : fallback;
}

// ------------------------------ Screen lock --------------------------------
// Swipe down from the top of the main screen to pull a "blind" over it: taps
// and short button presses are ignored. Swipe up from the bottom half to
// raise it. Holding BOOT or PWR also unlocks and does its normal job.
static RTC_DATA_ATTR bool screenLocked = false;   // survives deep sleep
static constexpr int BLIND_CLOSED = 424;          // y of the bottom rail when locked
static constexpr int LOCK_START_MAX_Y = 150;      // pull-down must start this high
static constexpr int LOCK_SWIPE_PX = 140;         // or a quick swipe this long locks
static constexpr int LOCK_PULL_PX = 230;          // blind pulled past here locks on release
static constexpr int UNLOCK_SWIPE_PX = 100;       // upward travel that unlocks
static constexpr uint32_t SWIPE_RELEASE_MS = 120; // a fast swipe can drop out briefly
static constexpr uint8_t SWIPE_RELEASE_MISSES = 3; // ...so a lift needs this many empty reads in a row
static constexpr float FLICK_PX_PER_MS = 0.6f;    // a flick this fast counts as a full swipe
static constexpr int FLICK_MIN_PX = 40;           // ...once it has moved at least this far
// Drawing is slow, so the blind only follows a slow finger. A fast flick is
// tracked without redrawing, and the blind then slides into place on release.
static constexpr float BLIND_FOLLOW_PX_PER_MS = 0.35f;   // slower than this: follow the finger
static constexpr uint32_t BLIND_ANIM_MS = 180;
static bool blindAnim = false;
static int blindFrom = 0, blindTo = 0;
static uint32_t blindAnimMs = 0;
static int blindY = 0;                          // bottom edge of the blind, 0 = up

static void drawBlind(int bottom) {
  const uint16_t slat = rgb(16, 16, 16), seam = rgb(34, 34, 34);
  gfx->fillRect(0, 0, SCREEN, bottom, slat);
  for (int y = bottom - 20; y > 0; y -= 22) gfx->fillRect(0, y, SCREEN, 2, seam);   // slats
  gfx->fillRoundRect(CX - 110, bottom - 14, 220, 14, 7, GREY);                     // bottom rail
  gfx->fillRoundRect(CX - 16, bottom - 2, 32, 8, 4, GREY);                          // pull tab
  if (screenLocked && bottom == BLIND_CLOSED) {
    gfx->fillRect(0, bottom + 7, SCREEN, SCREEN - bottom - 7, BLACK);
    // padlock
    gfx->fillRoundRect(CX - 20, CY - 34, 40, 32, 6, GREY);
    gfx->fillCircle(CX, CY - 22, 5, slat);
    gfx->fillRect(CX - 2, CY - 22, 5, 11, slat);
    for (int k = 0; k < 4; ++k) gfx->drawCircle(CX, CY - 40, 12 - k, GREY);
    gfx->fillRect(CX - 13, CY - 40, 27, 6, GREY);
    gfx->fillRect(CX - 8, CY - 40, 17, 6, slat);
    drawLine("Swipe up to unlock", CX, CY + 30, GREY, 300, &FreeSansBold9pt7b);
  }
}

static void animateBlind(int from, int to) {
  blindFrom = from; blindTo = to;
  blindAnimMs = millis();
  blindAnim = from != to;
  blindY = from;
  uiDirty = true;
}

static void stepBlindAnim() {
  if (!blindAnim) return;
  float t = (float)(millis() - blindAnimMs) / BLIND_ANIM_MS;
  if (t >= 1) { blindY = blindTo; blindAnim = false; }
  else { t = 1 - (1 - t) * (1 - t); blindY = blindFrom + (int)((blindTo - blindFrom) * t); }   // ease out
  uiDirty = true;
}

static void finishBlindAnim() {
  if (blindAnim) { blindY = blindTo; blindAnim = false; uiDirty = true; }
}

static void lockScreen() {
  screenLocked = true;
  blindAnim = false;
  blindY = BLIND_CLOSED;
  pressedTile = -1;
  bootHold = 0;
  uiDirty = true;
  Log.println("Screen locked");
}

static void unlockScreen() {
  if (!screenLocked && blindY == 0) return;
  screenLocked = false;
  blindAnim = false;
  blindY = 0;
  uiDirty = true;
  Log.println("Screen unlocked");
}

// Five-point outline star (2 px lines), centred on (cx, cy).
static void drawStarOutline(float cx, float cy, float r, uint16_t c) {
  float px[10], py[10];
  for (int k = 0; k < 10; ++k) {
    const float rr = (k & 1) ? r * 0.45f : r;
    const float t = (-90.0f + k * 36.0f) * DEG_TO_RAD;
    px[k] = cx + rr * cosf(t); py[k] = cy + rr * sinf(t);
  }
  for (int k = 0; k < 10; ++k) {
    const int n = (k + 1) % 10;
    gfx->drawLine((int)px[k], (int)py[k], (int)px[n], (int)py[n], c);
    gfx->drawLine((int)px[k] + 1, (int)py[k], (int)px[n] + 1, (int)py[n], c);
  }
}

// Icon at effects made in SkidFx Studio; one colour on a lit button.
static void drawStudioIcon(int x0, int y0, bool black) {
  uint16_t *f = gfx->getFramebuffer();
  for (int y = 0; y < STUDIO_ICON_SIZE; ++y)
    for (int x = 0; x < STUDIO_ICON_SIZE; ++x) {
      const uint32_t v = studioIcon[y * STUDIO_ICON_SIZE + x];
      uint16_t &d = f[(y0 + y) * SCREEN + x0 + x];
      d = blend565(d, black ? BLACK : rgb((v >> 16) & 255, (v >> 8) & 255, v & 255), (v >> 24) / 255.0f);
    }
}

static void drawMain() {
  gfx->fillScreen(BLACK);
  const int page = pages[pageIdx];
  for (int i = 0; i < PER_PAGE; ++i) {
    const int id = page * PER_PAGE + i + 1;
    float x, y; tilePos(i, x, y);
    const uint16_t col = tileColor(id);
    char num[5]; snprintf(num, sizeof(num), "%d", id);
    if (!idUsable(id)) {
      aaRing(x, y, TILE_R, 2.0f, DARKGREY);
      drawLine(num, (int)x, (int)y, DARKGREY, 70, &FreeSansBold12pt7b);
      continue;
    }
    const bool flash = (id == flashId && millis() < flashUntil);
    const bool active = (id == activeId);
    if (flash) aaDisc(x, y, TILE_R, WHITE);
    else if (active) aaDisc(x, y, TILE_R, col);
    else {
      aaDisc(x, y, TILE_R, blend565(BLACK, col, i == pressedTile ? 0.55f : 0.18f));
      aaRing(x, y, TILE_R, 3.0f, col);
    }
    if (i == pressedTile && bootHold > 0) {     // start-up hold progress
      const float r = TILE_R + 9;
      const int steps = (int)(bootHold * 120);
      for (int k = 0; k <= steps; ++k) {
        const float a = (-90.0f + k * 3.0f) * PI / 180.0f;
        gfx->fillCircle((int)(x + r * cosf(a)), (int)(y + r * sinf(a)), 3, WHITE);
      }
    }
    const bool solid = flash || active;
    const bool isBoot = id == bootId;       // start-up preset: outline star like WLED's list
    if (synced) {
      const PresetEntry *p = presetById(id);
      const bool studio = p && p->studio;
      const int nw = textWidth(num, &FreeSansBold9pt7b);   // star, Studio icon and number, centred together
      const int starW = isBoot ? 22 : 0, iconW = studio ? STUDIO_ICON_SIZE + 4 : 0;
      const float left = x - (starW + iconW + nw) / 2.0f;
      if (isBoot) drawStarOutline(left + 8, y - 27, 9, solid ? BLACK : WHITE);
      if (studio) drawStudioIcon((int)(left + starW), (int)y - 38, solid);
      drawLine(num, (int)(left + starW + iconW + nw / 2.0f), (int)y - 26, solid ? BLACK : col, 70, &FreeSansBold9pt7b);
      drawWrapped(p ? p->name.c_str() : "", (int)x, (int)y + 8, solid ? BLACK : WHITE,
                  (int)(TILE_R * 2 - 14), &FreeSansBold9pt7b, nullptr, 19);
    } else {
      drawLine(num, (int)x, (int)y, solid ? BLACK : WHITE, 70, &FreeSansBold18pt7b);
      if (isBoot) drawStarOutline(x, y - 34, 9, solid ? BLACK : WHITE);
    }
  }

  // Centre button.
  aaDisc(CX, CY, CENTER_R, rgb(18, 18, 18));
  aaRing(CX, CY, CENTER_R, 4.0f, powerOn ? GREEN : RED);
  drawLine(powerOn ? "ON" : "OFF", CX, CY - 56, powerOn ? GREEN : RED, 120, &FreeSansBold9pt7b);
  const bool showStatus = statusText[0] && millis() < statusUntil;
  const char *idle = (synced && presets.empty()) ? "No effects"   // controller has none: buttons greyed out
                   : (synced && ctrlName[0]) ? ctrlName : "Ready";
  const PresetEntry *ap = activeId > 0 ? presetById(activeId) : nullptr;
  char genericName[16];
  if (activeId > 0 && !synced) snprintf(genericName, sizeof(genericName), "Preset %d", activeId);
  const char *mainLine = showStatus ? statusText
                       : (ap ? ap->name.c_str() : (activeId > 0 && !synced ? genericName : idle));
  drawWrapped(mainLine, CX, CY - 14, WHITE, (int)(CENTER_R * 2 - 26),
              &FreeSansBold12pt7b, &FreeSansBold9pt7b, 26);

  // Battery line.
  if (batteryPct >= 0 || onUsb) {
    char b[24];
    uint16_t c = GREY;
    if (onUsb && chargeDone) { snprintf(b, sizeof(b), "Charged"); c = GREEN; }
    else if (onUsb && charging) { snprintf(b, sizeof(b), "%d%%", max(0, batteryPct)); c = GREEN; }
    else if (batteryPct >= 0) {
      snprintf(b, sizeof(b), "%d%%", batteryPct);
      c = batteryPct < 10 ? RED : (batteryPct < 25 ? AMBER : GREY);
    } else snprintf(b, sizeof(b), "USB");
    if (!onUsb && batteryPct >= 0 && batteryPct < 10) snprintf(b, sizeof(b), "Low %d%%", batteryPct);
    // Battery icon (fill = charge level, bolt while charging), then the text.
    const int bw = 40, bh = 20, nub = 4, gap = 7, cy = CY + 34;
    const GFXfont *font = &FreeSansBold12pt7b;
    if (bw + nub + gap + textWidth(b, font) > 144) font = &FreeSansBold9pt7b;   // "Charged": keep clear of the ring
    const int w = textWidth(b, font);
    const int bx = CX - (bw + nub + gap + w) / 2, by = cy - bh / 2;
    gfx->drawRoundRect(bx, by, bw, bh, 4, c);
    gfx->drawRoundRect(bx + 1, by + 1, bw - 2, bh - 2, 3, c);
    gfx->fillRect(bx + bw, by + 5, nub, bh - 10, c);              // terminal nub
    const int pct = batteryPct >= 0 ? batteryPct : (onUsb ? 100 : 0);
    const int fw = (bw - 8) * constrain(pct, 0, 100) / 100;
    if (onUsb && charging && !chargeDone) drawBolt(bx + bw / 2 - 7, by - 4, c);
    else if (fw > 0) gfx->fillRect(bx + 4, by + 4, max(fw, 2), bh - 8, c);
    drawLine(b, bx + bw + nub + gap + w / 2, cy, c, 150, font);
  }

  // Page dots (or "2/9" when there are many pages).
  const int np = pages.size();
  if (np > 1 && np <= 7) {
    for (int p = 0; p < np; ++p)
      aaDisc(CX - (np - 1) * 9 + p * 18, CY + 58, 4.5f, p == pageIdx ? WHITE : DARKGREY);
  } else if (np > 7) {
    char t[12]; snprintf(t, sizeof(t), "%d/%d", pageIdx + 1, np);
    drawLine(t, CX, CY + 58, GREY, 80, &FreeSansBold9pt7b);
  }
  if (blindY > 0) drawBlind(blindY);
  drawBrandArc();                               // edge labels (ON/OFF, MENU, SkidFx) stay on top of the blind
  presentFrame();
}

// ------------------------------ Scroll lists -------------------------------
// A vertical list inside a window (top..bottom). Drag a finger up or down
// to scroll; a tap only counts if the finger did not drag. (ScrollList is
// in types.h.)

// Black out everything outside the window, then draw a thin position bar.
static void finishList(const ScrollList &L) {
  gfx->fillRect(0, 0, SCREEN, L.top, BLACK);
  gfx->fillRect(0, L.bottom, SCREEN, SCREEN - L.bottom, BLACK);
  const int ms = L.maxScroll();
  if (ms <= 0) return;
  const int track = L.bottom - L.top - 20, view = L.bottom - L.top;
  const int barH = max(30, track * view / (view + ms));
  const int barY = L.top + 10 + (track - barH) * L.scroll / ms;
  const int bx = L.x + L.w + 14;
  gfx->fillRoundRect(bx, L.top + 10, 4, track, 2, rgb(40, 40, 40));
  gfx->fillRoundRect(bx, barY, 4, barH, 2, GREY);
}

// ------------------------------ Menu screen --------------------------------
// Factory reset sits last, away from the everyday buttons.
enum { MENU_SYNC, MENU_WIFI, MENU_CLEAR, MENU_BACK, MENU_TIMES, MENU_ABOUT, MENU_OTA, MENU_RESET, MENU_COUNT };
static const char *MENU_ITEMS[MENU_COUNT] = {"Sync presets", "Wi-Fi", "Clear sync", "Back", "Screen & sleep", "About",
                                             "Check for updates", "Factory reset"};
// Tall buttons for big fingers. Four fit (Back is the 4th); About peeks in and
// the rest are reached by scrolling down.
static ScrollList menuList = {84, 398, 83, 300, 62, 72, MENU_COUNT, 0};
static Rect menuRect(int i) { return menuList.item(i); }

static void drawMenu() {
  gfx->fillScreen(BLACK);
  for (int i = 0; i < MENU_COUNT; ++i) {
    if (!menuList.visible(i)) continue;
    char label[48];
    uint16_t ring = GREY, ink = WHITE, fill = PANEL_C;
    if (i == MENU_SYNC) { ring = wifiSsid[0] ? ACCENT : DARKGREY; ink = wifiSsid[0] ? WHITE : GREY; fill = wifiSsid[0] ? rgb(20, 70, 110) : PANEL_C; }
    if (i == MENU_CLEAR && !synced) { ring = DARKGREY; ink = GREY; }
    if (i == MENU_RESET) { ring = RED; ink = rgb(255, 140, 140); }
    if (i == MENU_WIFI) snprintf(label, sizeof(label), "Wi-Fi: %s", wifiSsid[0] ? wifiSsid : "choose");
    else strlcpy(label, MENU_ITEMS[i], sizeof(label));
    button(menuRect(i), label, fill, ring, ink, pressedButton == i);
  }
  finishList(menuList);
  drawLine("Settings", CX, 56, ACCENT, 300, &FreeSansBold12pt7b);
  char info[48];
  if (statusText[0] && millis() < statusUntil) drawLine(statusText, CX, 420, AMBER, 260, &FreeSansBold9pt7b);
  else {
    if (synced) snprintf(info, sizeof(info), "%s: %u presets", ctrlName[0] ? ctrlName : "Synced", (unsigned)presets.size());
    else snprintf(info, sizeof(info), "Not synced");
    drawLine(info, CX, 420, synced ? GREEN : AMBER, 260, &FreeSansBold9pt7b);
  }
  presentFrame();
}

// ------------------------------ About screen -------------------------------
static bool notYet = false;   // "NOT YET" popup while BOOT is held on About
static void drawAbout() {
  gfx->fillScreen(BLACK);
  drawLine("SkidFx", CX, 62, WHITE, 300, &FreeSansBold18pt7b);
  {  // Instagram icon + handle, centred together.
    const char *handle = "@skid_fx_";
    const int tw = textWidth(handle, &FreeSansBold12pt7b);
    const int gap = 8, total = IG_ICON_SIZE + gap + tw;
    const int ix = CX - total / 2, iy = 98 - IG_ICON_SIZE / 2;
    uint16_t *f = gfx->getFramebuffer();
    for (int y = 0; y < IG_ICON_SIZE; ++y)
      memcpy(f + (iy + y) * SCREEN + ix, igIcon + y * IG_ICON_SIZE, IG_ICON_SIZE * 2);
    drawLine(handle, ix + IG_ICON_SIZE + gap + tw / 2, 98, WHITE, 300, &FreeSansBold12pt7b);
  }
  {  // Supplied QR code (instagram.com/skid_fx_), black on white.
    const int mod = 5, quiet = 3;
    const int full = (IG_QR_SIZE + 2 * quiet) * mod;
    const int x0 = CX - full / 2, y0 = 122;
    gfx->fillRect(x0, y0, full, full, WHITE);
    for (int y = 0; y < IG_QR_SIZE; ++y)
      for (int x = 0; x < IG_QR_SIZE; ++x)
        if (igQr[y][x] == '#') gfx->fillRect(x0 + (x + quiet) * mod, y0 + (y + quiet) * mod, mod, mod, BLACK);
  }
  char t[48];
  snprintf(t, sizeof(t), "Remote v%s (%s)", FW_VERSION, board->hardware);
  drawLine(t, CX, 322, GREY, 390, &FreeSansBold12pt7b);
  char macUp[sizeof(myMac)];   // shown in capitals; myMac stays lowercase for WLED's linked list
  for (size_t i = 0; i < sizeof(myMac); ++i) macUp[i] = toupper((unsigned char)myMac[i]);
  snprintf(t, sizeof(t), "MAC %s  ch %u", macUp, espChannel);
  drawLine(t, CX, 353, GREY, 390, &FreeSansBold12pt7b);
  button({158, 380, 150, 44}, "Back", PANEL_C, GREY, WHITE, pressedButton == 0);
  if (notYet) {   // BOOT held on About (module)
    gfx->fillRoundRect(CX - 120, CY - 45, 240, 90, 24, PANEL_C);
    gfx->drawRoundRect(CX - 120, CY - 45, 240, 90, 24, AMBER);
    drawLine("NOT YET", CX, CY, AMBER, 220, &FreeSansBold18pt7b);
  }
  presentFrame();
}

// Remotes paired on a full controller (Sync fills it; see "pick a slot").
static std::vector<String> slotMacs;   // the controller's remotes, as read by Sync
static int slotPick = -1;             // slot tapped, waiting for confirm

// "84c7bb61cf78" -> "84:C7:BB:61:CF:78"
static void fmtMac(const String &m, char *out, size_t n) {
  if (m.length() != 12) { strlcpy(out, m.c_str(), n); return; }
  snprintf(out, n, "%c%c:%c%c:%c%c:%c%c:%c%c:%c%c",
           m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11]);
  for (char *c = out; *c; ++c) *c = toupper((unsigned char)*c);
}

// ----------------------------- Confirm screen ------------------------------
// Buttons sit near the TOP, far from the menu's bottom Factory reset button,
// so a double tap cannot confirm by accident.
static const Rect CONF_NO = {78, 92, 145, 50};
static const Rect CONF_YES = {243, 92, 145, 50};

// ------------------------------ Screen & sleep ------------------------------
static const Rect TIMES_BTNS[3] = {{73, 140, 320, 62}, {73, 214, 320, 62}, {158, 330, 150, 50}};

static void drawTimes() {
  gfx->fillScreen(BLACK);
  drawLine("Screen & sleep", CX, 80, ACCENT, 300, &FreeSansBold12pt7b);
  char t[32];
  if (screenOffS < 60) snprintf(t, sizeof(t), "Screen off: %u s", screenOffS);
  else snprintf(t, sizeof(t), "Screen off: %u min", screenOffS / 60);
  button(TIMES_BTNS[0], t, PANEL_C, GREY, WHITE, pressedButton == 0);
  snprintf(t, sizeof(t), "Deep sleep: %u min", sleepAfterS / 60);
  button(TIMES_BTNS[1], t, PANEL_C, GREY, WHITE, pressedButton == 1);
  drawLine("Tap to change", CX, 302, GREY, 300, &FreeSansBold9pt7b);
  button(TIMES_BTNS[2], "Back", PANEL_C, GREY, WHITE, pressedButton == 2);
  presentFrame();
}

static String presetLabel(int id) {
  const PresetEntry *p = synced ? presetById(id) : nullptr;
  return p ? p->name : ("Preset " + String(id));
}

static void drawConfirm() {
  gfx->fillScreen(BLACK);
  if (confirmWhat == CONFIRM_SLOT && slotPick >= 0 && slotPick < (int)slotMacs.size()) {
    char t[40], mac[24];
    snprintf(t, sizeof(t), "Replace remote %d?", slotPick + 1);
    drawLine(t, CX, 215, AMBER, 340, &FreeSansBold18pt7b);
    fmtMac(slotMacs[slotPick], mac, sizeof(mac));
    drawLine(mac, CX, 262, WHITE, 330, &FreeSansBold12pt7b);
    drawWrapped("That remote will stop working with this controller", CX, 310, GREY, 330,
                &FreeSansBold9pt7b, nullptr, 22);
    button(CONF_NO, "Cancel", PANEL_C, GREY, WHITE, pressedButton == 0);
    button(CONF_YES, "Replace", rgb(70, 45, 10), AMBER, WHITE, pressedButton == 1);
    presentFrame();
    return;
  }
  if (confirmWhat == CONFIRM_BOOT) {
    drawLine("Start-up effect?", CX, 215, ACCENT, 340, &FreeSansBold18pt7b);
    const String t = presetLabel(bootPickId) + " will play when the controller powers on";
    drawWrapped(t.c_str(), CX, 270, GREY, 330, &FreeSansBold9pt7b, nullptr, 22);
    button(CONF_NO, "Cancel", PANEL_C, GREY, WHITE, pressedButton == 0);
    button(CONF_YES, "Set", rgb(15, 55, 25), GREEN, WHITE, pressedButton == 1);
    presentFrame();
    return;
  }
  const bool reset = confirmWhat == CONFIRM_RESET;
  drawLine(reset ? "Factory reset?" : "Clear sync?", CX, 215, reset ? RED : AMBER, 340, &FreeSansBold18pt7b);
  drawWrapped(reset ? "Forgets Wi-Fi, presets and settings" : "Back to generic mode (presets 1-7)",
              CX, 270, GREY, 330, &FreeSansBold9pt7b, nullptr, 22);
  button(CONF_NO, "Cancel", PANEL_C, GREY, WHITE, pressedButton == 0);
  button(CONF_YES, reset ? "Reset" : "Clear", rgb(70, 20, 20), RED, WHITE, pressedButton == 1);
  presentFrame();
}

// ------------------------------- PIN pad -----------------------------------
static PinFor pinFor = PIN_FOR_SYNC;
static char pinEntry[5] = "";
static bool pinWasWrong = false;
static uint32_t pinTriedMs = 0;   // WLED ignores a new PIN for 3 s after a wrong one
static constexpr int PIN_DEL = 310, PIN_OK = 311, PIN_CANCEL = 312;

static Rect pinKey(int r, int c) { return {CX - 138 + c * 96, 158 + r * 62, 84, 54}; }
static const Rect PIN_CANCEL_R = {CX - 60, 412, 120, 38};

static void drawPinPad() {
  gfx->fillScreen(BLACK);
  drawLine(pinWasWrong ? "Wrong PIN, try again" : "Controller PIN", CX, 62,
           pinWasWrong ? RED : ACCENT, 300, &FreeSansBold12pt7b);
  const int n = strlen(pinEntry);
  for (int i = 0; i < 4; ++i) {          // four boxes, dots for typed digits
    const int bx = CX - 98 + i * 52;
    gfx->drawRoundRect(bx, 92, 40, 46, 8, i < n ? ACCENT : GREY);
    if (i < n) gfx->fillCircle(bx + 20, 115, 8, WHITE);
  }
  static const char *labels[4][3] = {{"1", "2", "3"}, {"4", "5", "6"}, {"7", "8", "9"}, {"Del", "0", "OK"}};
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 3; ++c) {
      const int id = (r == 3) ? (c == 0 ? PIN_DEL : c == 1 ? 300 : PIN_OK) : 300 + r * 3 + c + 1;
      const bool ok = id == PIN_OK;
      const bool ready = n == 4;
      button(pinKey(r, c), labels[r][c], ok && ready ? rgb(15, 55, 25) : PANEL_C,
             ok ? (ready ? GREEN : DARKGREY) : GREY, ok && !ready ? DARKGREY : WHITE, pressedButton == id);
    }
  button(PIN_CANCEL_R, "Cancel", BLACK, DARKGREY, GREY, pressedButton == PIN_CANCEL);
  presentFrame();
}

static void openPinPad(PinFor what, bool wrong) {
  pinFor = what;
  pinWasWrong = wrong;
  pinEntry[0] = 0;
  goScreen(SCR_PIN);
}

static void drawUpdating() {
  gfx->fillScreen(BLACK);
  drawLine("Updating", CX, CY - 40, ACCENT, 340, &FreeSansBold18pt7b);
  drawLine("firmware", CX, CY, ACCENT, 340, &FreeSansBold18pt7b);
  drawLine("Do not unplug", CX, CY + 50, AMBER, 340, &FreeSansBold12pt7b);
  presentFrame();
}

static void drawPowerOff() {
  gfx->fillScreen(BLACK);
  drawLine("Keep holding", CX, CY - 20, WHITE, 340, &FreeSansBold18pt7b);
  drawLine("to power off", CX, CY + 22, GREY, 340, &FreeSansBold12pt7b);
  presentFrame();
}

// ---------------------------- Network picker -------------------------------
static std::vector<NetInfo> nets;
static const Rect NET_RESCAN = {93, 392, 135, 50};
static const Rect NET_BACK = {238, 392, 135, 50};
static constexpr int NET_RESCAN_ID = 1000, NET_BACK_ID = 1001;   // never a list index
static ScrollList netList = {100, 382, 73, 320, 56, 64, 0, 0};

static void drawNets(const char *msg = nullptr) {
  gfx->fillScreen(BLACK);
  if (msg) {
    drawLine(msg, CX, CY, GREY, 300, &FreeSansBold12pt7b);
  } else if (nets.empty()) {
    drawLine("No networks found", CX, CY, GREY, 300, &FreeSansBold12pt7b);
  } else {
    netList.count = nets.size();
    for (int i = 0; i < (int)nets.size(); ++i) {
      if (!netList.visible(i)) continue;
      const Rect r = netList.item(i);
      const bool isWled = !netsForOta && nets[i].ssid.startsWith("WLED");   // controller networks stand out
      const bool current = nets[i].ssid == (netsForOta ? otaSsid : wifiSsid);
      const bool pr = pressedButton == i;
      pill(r, pr ? WHITE : (current ? rgb(20, 70, 110) : PANEL_C), isWled ? ACCENT : GREY);
      char line[48];
      snprintf(line, sizeof(line), "%s%s", nets[i].ssid.c_str(), nets[i].open ? "  (open)" : "");
      drawLine(line, CX, r.y + r.h / 2, pr ? BLACK : WHITE, r.w - 24, &FreeSansBold9pt7b);
    }
    finishList(netList);
  }
  drawLine(netsForOta ? "Wi-Fi for updates" : "Choose network", CX, 70, ACCENT, 320, &FreeSansBold12pt7b);
  if (!msg) {
    button(NET_RESCAN, "Rescan", PANEL_C, GREY, WHITE, pressedButton == NET_RESCAN_ID);
    button(NET_BACK, "Back", PANEL_C, GREY, WHITE, pressedButton == NET_BACK_ID);
  }
  presentFrame();
}

static void scanNets() {
  drawNets("Scanning...");
  radioDown();
  esp_wifi_start();
  const int n = WiFi.scanNetworks();
  nets.clear();
  for (int i = 0; i < n; ++i) {
    if (WiFi.SSID(i).isEmpty()) continue;
    bool dup = false;
    for (auto &e : nets) if (e.ssid == WiFi.SSID(i)) { dup = true; break; }
    if (!dup) nets.push_back({WiFi.SSID(i), WiFi.RSSI(i), WiFi.encryptionType(i) == WIFI_AUTH_OPEN});
  }
  WiFi.scanDelete();
  esp_wifi_stop();
  netList.count = nets.size();
  netList.scroll = 0;
  std::sort(nets.begin(), nets.end(), [](const NetInfo &a, const NetInfo &b) {
    const bool wa = a.ssid.startsWith("WLED"), wb = b.ssid.startsWith("WLED");
    if (wa != wb) return wa;
    return a.rssi > b.rssi;
  });
  uiDirty = true;
}

// ------------------------------- Keyboard ----------------------------------
static const char *KEY_ROWS[3][4] = {
  {"abcdefg", "hijklmn", "opqrstu", "vwxyz.-"},
  {"ABCDEFG", "HIJKLMN", "OPQRSTU", "VWXYZ_@"},
  {"1234567", "890!#$%", "&*()+=?", "/:;,'~^"}};
static int keyMode = 0;
static char keyText[65] = "";
static char keySsid[33] = "";
static const char *KEY_MODE_LABEL[3] = {"ABC", "123", "abc"};
static Rect keyRect(int row, int col) { return {70 + col * 47, 168 + row * 51, 44, 47}; }
static const Rect KEY_BTNS[4] = {{85, 374, 62, 42}, {152, 374, 92, 42}, {249, 374, 62, 42}, {316, 374, 66, 42}};

static void drawKeys() {
  gfx->fillScreen(BLACK);
  drawLine("Password for", CX, 62, GREY, 300, &FreeSansBold9pt7b);
  drawLine(keySsid, CX, 88, ACCENT, 300, &FreeSansBold12pt7b);
  pill({68, 112, 330, 44}, PANEL_C, GREY);
  const char *shown = keyText;
  while (*shown && textWidth(shown, &FreeSansBold12pt7b) > 300) ++shown;
  char field[70];
  snprintf(field, sizeof(field), "%s_", shown);
  drawLine(field, CX, 134, WHITE, 310, &FreeSansBold12pt7b);
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 7; ++c) {
      const Rect k = keyRect(r, c);
      const bool pr = pressedButton == 100 + r * 7 + c;
      gfx->fillRoundRect(k.x, k.y, k.w, k.h, 8, pr ? WHITE : KEY_C);
      char s[2] = {KEY_ROWS[keyMode][r][c], 0};
      drawLine(s, k.x + k.w / 2, k.y + k.h / 2, pr ? BLACK : WHITE, 40, &FreeSansBold12pt7b);
    }
  const char *lbl[4] = {KEY_MODE_LABEL[keyMode], "space", "del", "OK"};
  for (int i = 0; i < 4; ++i) {
    const bool pr = pressedButton == 200 + i;
    gfx->fillRoundRect(KEY_BTNS[i].x, KEY_BTNS[i].y, KEY_BTNS[i].w, KEY_BTNS[i].h, 10,
                       pr ? WHITE : (i == 3 ? rgb(20, 110, 60) : KEY_C));
    drawLine(lbl[i], KEY_BTNS[i].x + KEY_BTNS[i].w / 2, KEY_BTNS[i].y + KEY_BTNS[i].h / 2,
             pr ? BLACK : WHITE, KEY_BTNS[i].w - 6, &FreeSansBold9pt7b);
  }
  presentFrame();
}

static void openKeyboard(const String &ssid) {
  strlcpy(keySsid, ssid.c_str(), sizeof(keySsid));
  if (netsForOta) strlcpy(keyText, ssid == otaSsid ? otaPass : "", sizeof(keyText));
  else if (ssid == wifiSsid && wifiPass[0]) strlcpy(keyText, wifiPass, sizeof(keyText));
  else if (ssid.startsWith("WLED")) strlcpy(keyText, DEFAULT_WLED_PASS, sizeof(keyText));
  else keyText[0] = 0;
  keyMode = 0;
  goScreen(SCR_KEYS);
}

// --------------------------------- Sync ------------------------------------
static constexpr uint32_t HOLD_MS = 700;
static bool joining = false, joinCancelled = false;   // waiting for Wi-Fi: MENU held cancels
static const char *progTitle = "Syncing", *progDone = "Synced", *progFail = "Sync failed";

static void syncProgress(int pct, const char *err = nullptr) {
  feedLoopWDT();   // long jobs report progress often; each report keeps the watchdog quiet
  gfx->fillScreen(BLACK);
  if (err) {
    drawLine(progFail, CX, 150, RED, 320, &FreeSansBold18pt7b);
    drawWrapped(err, CX, CY, WHITE, 330, &FreeSansBold12pt7b, &FreeSansBold9pt7b, 28);
    drawLine("Tap to return", CX, 320, GREY, 300, &FreeSansBold9pt7b);
  } else {
    drawLine(pct >= 100 ? progDone : progTitle, CX, 165, pct >= 100 ? GREEN : ACCENT, 320, &FreeSansBold18pt7b);
    const int bx = 83, by = 215, bw = 300, bh = 22;
    gfx->fillRoundRect(bx, by, bw, bh, bh / 2, DARKGREY);
    const int fw = max(bh, bw * min(pct, 100) / 100);
    gfx->fillRoundRect(bx, by, fw, bh, bh / 2, pct >= 100 ? GREEN : ACCENT);
    char t[8]; snprintf(t, sizeof(t), "%d%%", min(pct, 100));
    drawLine(t, CX, 268, GREY, 100, &FreeSansBold12pt7b);
    if (joining) drawLine("Hold MENU to cancel", CX, 330, GREY, 300, &FreeSansBold12pt7b);
  }
  presentFrame();
}

// Joins a network while the bar runs to pctTo. False = not joined, or cancelled (joinCancelled).
static bool joinWifi(const char *ssid, const char *pass, uint32_t ms, uint32_t retryMs, int pctTo) {
  joinCancelled = false;
  joining = true;
  WiFi.begin(ssid, pass);
  const uint32_t t0 = millis();
  uint32_t heldMs = 0;
  int lastPct = -1;
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < ms) {
    if (millis() - t0 > retryMs && WiFi.status() == WL_CONNECT_FAILED) WiFi.begin(ssid, pass);
    const int pct = (millis() - t0) * pctTo / ms;
    if (pct != lastPct) { syncProgress(pct); lastPct = pct; }
    if (digitalRead(BOOT_BTN) == HIGH) heldMs = 0;
    else if (!heldMs) heldMs = millis();
    else if (millis() - heldMs >= HOLD_MS) { joinCancelled = true; break; }
    delay(100);
  }
  joining = false;
  if (joinCancelled) {
    Log.println("Wi-Fi: cancelled with MENU");
    gfx->fillScreen(BLACK);
    drawLine("Cancelled", CX, CY, AMBER, 320, &FreeSansBold18pt7b);
    presentFrame();
    while (digitalRead(BOOT_BTN) == LOW) { feedLoopWDT(); delay(20); }   // letting go must not press anything
  }
  return !joinCancelled && WiFi.status() == WL_CONNECTED;
}

// Streaming parse of presets.json: top-level id -> "n" inside that object.
static void parsePresets(const String &js, std::vector<PresetEntry> &out) {
  int depth = 0, curId = -1;
  bool nextIsName = false, nextIsKind = false;
  String curName, curKind;
  const int n = js.length();
  for (int i = 0; i < n; ++i) {
    const char ch = js[i];
    if (ch == '{' || ch == '[') {
      ++depth;
    } else if (ch == '}' || ch == ']') {
      if (depth == 2 && curId > 0 && curId <= MAX_PRESET_ID) {
        const bool studio = curKind == "studio";   // "k": sent by newer controllers only
        if (studio && curName.endsWith(".skfx")) curName.remove(curName.length() - 5);
        if (curName.isEmpty()) curName = "Preset " + String(curId);
        out.push_back({curId, curName, studio});
        curId = -1;
      }
      --depth;
    } else if (ch == ',') {
      nextIsName = nextIsKind = false;
    } else if (ch == '"') {
      String s;
      for (++i; i < n && js[i] != '"'; ++i) {
        if (js[i] == '\\' && i + 1 < n) {
          ++i;
          if (js[i] == 'u') { s += '?'; i += 4; }
          else if (js[i] == 'n' || js[i] == 't') s += ' ';
          else s += js[i];
        } else s += js[i];
      }
      int j = i + 1;
      while (j < n && isspace((unsigned char)js[j])) ++j;
      if (j < n && js[j] == ':') {
        if (depth == 1) { curId = s.toInt(); curName = ""; curKind = ""; }
        else if (depth == 2) { nextIsName = s == "n"; nextIsKind = s == "k"; }
      } else if (depth == 2 && nextIsName) {
        curName = s;
        nextIsName = false;
      } else if (depth == 2 && nextIsKind) {
        curKind = s;
        nextIsKind = false;
      }
    }
  }
}

static String jsonSafe(String s) {
  s.replace("\\", "/");
  s.replace("\"", "'");
  return s;
}

static String buildRemoteJson() {
  String js = "{\n";
  for (size_t i = 0; i < presets.size(); ++i) {
    const PresetEntry &p = presets[i];
    js += "  \"" + String(presetCode(p.id)) + "\": {\"label\": \"" + jsonSafe(p.name) + "\", \"cmd\": {\"ps\": " + String(p.id) + "}}";
    js += i + 1 < presets.size() ? ",\n" : "\n";
  }
  js += "}\n";   // no stock code ever appears here (scheme 3)
  return js;
}

// WLED's AP drops out for a few seconds whenever WLED retries a home
// network it cannot find, so every request waits for the link and retries.
static bool waitLink(uint32_t ms) {
  const uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < ms) { feedLoopWDT(); delay(100); }
  return WiFi.status() == WL_CONNECTED;
}

static constexpr int HTTP_TRIES = 4;

static int httpGet(const String &url, String &body) {
  int code = -1;
  for (int t = 0; t < HTTP_TRIES; ++t) {
    feedLoopWDT();
    if (t) { Log.printf("HTTP retry %d (%d) %s\n", t, code, url.c_str()); delay(600); }
    if (!waitLink(8000)) continue;
    HTTPClient http;
    http.setTimeout(5000);
    if (!http.begin(url)) continue;
    code = http.GET();
    if (code == 200) body = http.getString();
    http.end();
    if (code > 0 && code < 500 && (code != 200 || body.length())) break;
  }
  return code;
}

static int httpPost(const String &url, const String &type, const String &body) {
  int code = -1;   // every POST here is safe to repeat
  for (int t = 0; t < HTTP_TRIES; ++t) {
    feedLoopWDT();
    if (t) { Log.printf("HTTP retry %d (%d) %s\n", t, code, url.c_str()); delay(600); }
    if (!waitLink(8000)) continue;
    HTTPClient http;
    http.setTimeout(5000);
    if (!http.begin(url)) continue;
    http.addHeader("Content-Type", type);
    code = http.POST(body);
    http.end();
    if (code > 0 && code < 500) break;
  }
  return code;
}

static void waitTapOrBoot(uint32_t ms) {
  const uint32_t t0 = millis();
  touchWake();
  int16_t xs[5], ys[5];
  while (touchReady && touch.getPoint(xs, ys, 1)) delay(20);   // let go first
  while (millis() - t0 < ms) {
    if (digitalRead(BOOT_BTN) == LOW || (touchReady && touch.getPoint(xs, ys, 1))) break;
    feedLoopWDT();
    delay(30);
  }
  while (digitalRead(BOOT_BTN) == LOW) delay(10);
  // Wait for the finger to come off, so the tap that closes this screen
  // cannot land on a button of the next one (Factory reset sits there).
  uint32_t liftMs = millis();
  const uint32_t w0 = millis();
  while (millis() - liftMs < 150 && millis() - w0 < 5000) {
    if (touchReady && touch.getPoint(xs, ys, 1)) liftMs = millis();
    delay(20);
  }
  lockTouchUntilLift();
}

// Reads WLED's linked remote MACs from cfg JSON: a list (newer) or one string (0.15).
static void parseLinked(const String &cfg, std::vector<String> &linked) {
  const int a = cfg.indexOf("\"linked_remote\":");
  if (a < 0) return;
  int v = a + 16;
  while (v < (int)cfg.length() && isspace((unsigned char)cfg[v])) ++v;
  if (v < (int)cfg.length() && cfg[v] == '[') {
    const int le = cfg.indexOf(']', v);
    for (int p = cfg.indexOf('"', v); p >= 0 && p < le;) {
      const int e = cfg.indexOf('"', p + 1);
      if (e < 0) break;
      linked.push_back(cfg.substring(p + 1, e));
      p = cfg.indexOf('"', e + 1);
    }
  } else if (v < (int)cfg.length() && cfg[v] == '"') {
    linked.push_back(cfg.substring(v + 1, cfg.indexOf('"', v + 1)));
  }
}

// "nw":{...} with ESP-NOW on and the linked list, this remote added if addMe.
static String nwLinkJson(const std::vector<String> &linked, bool addMe) {
  String s = "\"nw\":{\"espnow\":true,\"linked_remote\":[";
  bool first = true, mine = false;
  for (auto &m : linked) {
    if (m.length() != 12) continue;
    if (m.equalsIgnoreCase(myMac)) mine = true;
    if (!first) s += ",";
    s += "\"" + m + "\"";
    first = false;
  }
  if (!mine && addMe) { if (!first) s += ","; s += "\"" + String(myMac) + "\""; }
  return s + "]}";
}

// ------------------------- Full controller: pick a slot ----------------------
// The controller's own settings page keeps 10 remotes (more would be dropped
// the next time someone saves it), so when all 10 are taken Sync asks which
// one this remote replaces, or cancel.
static constexpr int MAX_LINKED_REMOTES = 10;
static int replaceSlot = -1;           // chosen slot for the next Sync, -1 none
static ScrollList slotList = {100, 382, 73, 320, 56, 64, 0, 0};
static const Rect SLOT_CANCEL = {CX - 70, 392, 140, 50};
static constexpr int SLOT_CANCEL_ID = 1000;

static void drawSlots() {
  gfx->fillScreen(BLACK);
  slotList.count = slotMacs.size();
  for (int i = 0; i < (int)slotMacs.size(); ++i) {
    if (!slotList.visible(i)) continue;
    const Rect r = slotList.item(i);
    const bool pr = pressedButton == i;
    pill(r, pr ? WHITE : PANEL_C, GREY);
    char mac[24], line[40];
    fmtMac(slotMacs[i], mac, sizeof(mac));
    snprintf(line, sizeof(line), "%d   %s", i + 1, mac);
    drawLine(line, CX, r.y + r.h / 2, pr ? BLACK : WHITE, r.w - 24, &FreeSansBold9pt7b);
  }
  finishList(slotList);
  drawLine("Controller is full", CX, 48, ACCENT, 320, &FreeSansBold12pt7b);
  drawLine("Tap a remote to replace", CX, 78, GREY, 320, &FreeSansBold9pt7b);
  button(SLOT_CANCEL, "Cancel", PANEL_C, GREY, WHITE, pressedButton == SLOT_CANCEL_ID);
  presentFrame();
}

static int slotHit(int x, int y) {
  if (SLOT_CANCEL.hit(x, y)) return SLOT_CANCEL_ID;
  return slotList.hit(x, y);
}

static bool runSync() {
  if (!wifiSsid[0]) { setStatus("Choose Wi-Fi first"); return false; }
  progTitle = "Syncing"; progDone = "Synced"; progFail = "Sync failed";
  Log.printf("SYNC: joining \"%s\"\n", wifiSsid);
  syncProgress(0);
  radioDown();
  setCpuFrequencyMhz(160);
  esp_wifi_start();
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);    // WLED's AP blinks out while it hunts for its home network
  const bool joined = joinWifi(wifiSsid, wifiPass, 25000, 12000, 35);

  bool ok = false, pinNeeded = false, slotsNeeded = false;
  char err[64] = "";
  std::vector<PresetEntry> list;
  char newName[33] = "";
  uint8_t newChannel = espChannel;
  int newBoot = bootId;

  if (!joined) {
    snprintf(err, sizeof(err), "Could not join %s. Check the password.", wifiSsid);
  } else {
    const String host = "http://" + WiFi.gatewayIP().toString();
    newChannel = WiFi.channel();
    Log.printf("SYNC: connected, WLED at %s, channel %u\n", host.c_str(), newChannel);
    syncProgress(40);

    String body;
    const bool infoOk = httpGet(host + "/json/info", body) == 200;
    if (infoOk) {
      const int a = body.indexOf("\"name\":\"");
      if (a >= 0) {
        const int e = body.indexOf('"', a + 8);
        strlcpy(newName, body.substring(a + 8, e).c_str(), sizeof(newName));
      }
    }
    body = String();
    int code = httpGet(host + "/presets.json", body);
    if (code == 200) parsePresets(body, list);
    else if (code == 404 && infoOk) code = 200;   // a controller that never had effects has no file: same as none
    body = String();
    std::sort(list.begin(), list.end(), [](const PresetEntry &a, const PresetEntry &b) { return a.id < b.id; });
    if ((int)list.size() > MAX_PRESETS) list.resize(MAX_PRESETS);
    Log.printf("SYNC: \"%s\", presets HTTP %d, %u presets\n", newName, code, (unsigned)list.size());
    syncProgress(55);

    if (code != 200) {
      snprintf(err, sizeof(err), "No SkidFx Controller found on %s", wifiSsid);
    } else {   // no effects is valid too: the remote links, its buttons grey out and it shows "No effects"
      if (ctrlPin[0])   // unlock settings first (stays unlocked 15 min)
        httpPost(host + "/json/state", "application/json", "{\"pin\":\"" + String(ctrlPin) + "\"}");
      const std::vector<PresetEntry> old = presets;
      presets = list;  // buildRemoteJson uses the new list
      const String boundary = "----skidfxremote7d1";
      const String form = "--" + boundary + "\r\n"
                          "Content-Disposition: form-data; name=\"data\"; filename=\"remote.json\"\r\n"
                          "Content-Type: application/json\r\n\r\n" +
                          buildRemoteJson() + "\r\n--" + boundary + "--\r\n";
      code = httpPost(host + "/upload", "multipart/form-data; boundary=" + boundary, form);
      Log.printf("SYNC: upload HTTP %d\n", code);
      syncProgress(75);
      if (code == 401) {
        snprintf(err, sizeof(err), "Controller settings are PIN locked");
        pinNeeded = true;
        presets = old;
      } else if (code != 200) {
        snprintf(err, sizeof(err), "Controller did not accept the setup (%d)", code);
        presets = old;
      } else {
        // Link this remote and enable ESP-NOW if needed.
        String cfg;
        bool needReboot = false, linkOk = true;
        if (httpGet(host + "/json/cfg", cfg) == 200) {
          const bool espnowOn = cfg.indexOf("\"espnow\":true") >= 0;
          std::vector<String> linked;
          parseLinked(cfg, linked);
          const int d = cfg.indexOf("\"def\":{");
          const int ps = d >= 0 ? cfg.indexOf("\"ps\":", d) : -1;
          if (ps >= 0) newBoot = cfg.substring(ps + 5).toInt();
          Log.printf("SYNC: start-up preset %d\n", newBoot);
          bool mine = false;
          for (auto &m : linked) if (m.equalsIgnoreCase(myMac)) mine = true;
          Log.printf("SYNC: espnow=%d linked=%u mine=%d\n", espnowOn, (unsigned)linked.size(), mine);
          if (!mine && (int)linked.size() >= MAX_LINKED_REMOTES) {
            if (replaceSlot >= 0 && replaceSlot < (int)linked.size()) {
              Log.printf("SYNC: replacing remote %d (%s)\n", replaceSlot + 1, linked[replaceSlot].c_str());
              linked[replaceSlot] = myMac;
            } else {
              slotsNeeded = true;           // ask which one to replace
              slotMacs = linked;
            }
          }
          if (!slotsNeeded && (!mine || !espnowOn)) {
            const String req = "{" + nwLinkJson(linked, true) + "}";
            code = httpPost(host + "/json/cfg", "application/json", req);
            Log.printf("SYNC: link HTTP %d: %s\n", code, req.c_str());
            linkOk = code == 200;
            needReboot = !espnowOn;
          }
        }
        syncProgress(90);
        if (slotsNeeded) {
          snprintf(err, sizeof(err), "All remote slots are in use");
          presets = old;
        } else if (!linkOk) {
          snprintf(err, sizeof(err), "Presets saved, but pairing failed");
          presets = old;
        } else {
          if (needReboot) { delay(500); httpPost(host + "/json/state", "application/json", "{\"rb\":true}"); }
          ok = true;
        }
      }
    }
  }

  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, true);
  delay(50);
  esp_wifi_stop();
  if (ok) {
    synced = true;
    espChannel = newChannel;
    strlcpy(ctrlName, newName, sizeof(ctrlName));
    saveSync();
    bootId = newBoot;
    saveBoot();
    rebuildPages();
    pageIdx = 0;
    activeId = -1;
    syncProgress(100);
    delay(900);
    goScreen(SCR_MAIN);
  } else {
    Log.printf("SYNC FAILED: %s\n", err);
    loadSettings();
    if (slotsNeeded) {
      slotList.scroll = 0;
      lockTouchUntilLift();
      goScreen(SCR_SLOTS);
    } else if (pinNeeded) {
      const bool wrong = ctrlPin[0] != 0;
      if (wrong) pinTriedMs = millis();
      openPinPad(PIN_FOR_SYNC, wrong);
    } else if (joinCancelled) {
      setStatus("Sync cancelled");
      goScreen(SCR_MENU);
    } else {
      syncProgress(0, err);
      waitTapOrBoot(8000);
      goScreen(SCR_MENU);
    }
  }
  replaceSlot = -1;
  setCpuFrequencyMhz(CPU_ACTIVE_MHZ);
  lastInputMs = millis();
  return ok;
}

// Joins the controller's Wi-Fi (same network as Sync) and saves the preset as
// WLED's "apply preset at boot" with lights on at boot.
static bool setBootPreset(int id) {
  if (!wifiSsid[0]) { setStatus("Choose Wi-Fi first"); goScreen(SCR_MAIN); return false; }
  progTitle = "Setting start-up"; progDone = "Start-up set"; progFail = "Not set";
  bool pinNeeded = false;
  Log.printf("BOOT: preset %d via \"%s\"\n", id, wifiSsid);
  syncProgress(0);
  radioDown();
  setCpuFrequencyMhz(160);
  esp_wifi_start();
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  const bool joined = joinWifi(wifiSsid, wifiPass, 25000, 12000, 50);
  bool ok = false;
  char err[64] = "";
  if (!joined) {
    snprintf(err, sizeof(err), "Could not join %s. Check the password.", wifiSsid);
  } else {
    const String host = "http://" + WiFi.gatewayIP().toString();
    syncProgress(55);
    // Newer WLED empties its linked-remote list on any settings save that
    // leaves out "nw", so send the list (with this remote in it) every time.
    std::vector<String> linked;
    String cur;
    String unlock = ctrlPin[0] ? "{\"pin\":\"" + String(ctrlPin) + "\"}" : "";
    if (unlock.length()) httpPost(host + "/json/state", "application/json", unlock);
    if (httpGet(host + "/json/cfg", cur) == 200) parseLinked(cur, linked);
    Log.printf("BOOT: %u linked remote(s) kept\n", (unsigned)linked.size());
    syncProgress(65);
    bool mine = false;
    for (auto &m : linked) if (m.equalsIgnoreCase(myMac)) mine = true;
    String req = "{" + nwLinkJson(linked, mine || (int)linked.size() < MAX_LINKED_REMOTES) +
                 ",\"def\":{\"ps\":" + String(id) + ",\"on\":true}";
    if (ctrlPin[0]) req += ",\"pin\":\"" + String(ctrlPin) + "\"";
    req += "}";
    int code = httpPost(host + "/json/cfg", "application/json", req);
    Log.printf("BOOT: cfg HTTP %d\n", code);
    if (code == 401) { snprintf(err, sizeof(err), "Controller settings are PIN locked"); pinNeeded = true; }
    else if (code != 200) snprintf(err, sizeof(err), "No SkidFx Controller found on %s", wifiSsid);
    else {
      syncProgress(80);
      String cfg;   // read it back to be sure it stuck
      if (httpGet(host + "/json/cfg", cfg) == 200) {
        const int d = cfg.indexOf("\"def\":{");
        const int ps = d >= 0 ? cfg.indexOf("\"ps\":", d) : -1;
        ok = ps >= 0 && cfg.substring(ps + 5).toInt() == id;
        Log.printf("BOOT: read back %s\n", ok ? "OK" : "mismatch");
      }
      if (!ok) snprintf(err, sizeof(err), "Controller did not keep the setting");
    }
  }
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, true);
  delay(50);
  esp_wifi_stop();
  if (ok) {
    bootId = id;
    saveBoot();
    syncProgress(100);
    delay(900);
    setStatus("Start-up effect set", 3000);
  } else {
    Log.printf("BOOT FAILED: %s\n", err);
    if (pinNeeded) {
      const bool wrong = ctrlPin[0] != 0;
      if (wrong) pinTriedMs = millis();
      openPinPad(PIN_FOR_BOOT, wrong);
      setCpuFrequencyMhz(CPU_ACTIVE_MHZ);
      lastInputMs = millis();
      return false;
    }
    if (!joinCancelled) {
      syncProgress(0, err);
      waitTapOrBoot(8000);
    }
  }
  goScreen(SCR_MAIN);
  setCpuFrequencyMhz(CPU_ACTIVE_MHZ);
  lastInputMs = millis();
  return ok;
}

// --------------------------- Check for updates ------------------------------
// Joins the update network (home Wi-Fi or a phone hotspot), asks GitHub for
// the latest release of this project and, if it is newer, offers to install
// its "ESP_NOW_Remote-<hardware>.bin". The download is checked against
// GitHub's root certificates and the release's SHA-256 before the new
// firmware is allowed to boot; the old firmware stays in the other slot.
static const char *OTA_RELEASE_API = "https://api.github.com/repos/Skid-Fx/ESP_NOW_Remote/releases/latest";
static constexpr int OTA_MIN_BATTERY = 30;   // % needed on battery to start an install
enum OtaState { OTA_IDLE, OTA_NO_WIFI, OTA_UPTODATE, OTA_AVAILABLE, OTA_ERROR };
static OtaState otaState = OTA_IDLE;
static char otaNewVer[16] = "";
static char otaMsg[64] = "";
static char otaSha[65] = "";       // expected SHA-256 (hex), empty if GitHub gave none
static String otaUrl;
static int otaSize = 0;
static const Rect OTA_WIFI_R = {83, 128, 300, 54};
static const Rect OTA_LEFT_R = {78, 330, 145, 50};
static const Rect OTA_RIGHT_R = {243, 330, 145, 50};

extern const uint8_t x509_crt_bundle_start[] asm("_binary_x509_crt_bundle_start");
extern const uint8_t x509_crt_bundle_end[] asm("_binary_x509_crt_bundle_end");

static void drawOta() {
  gfx->fillScreen(BLACK);
  drawLine("Updates", CX, 62, ACCENT, 300, &FreeSansBold12pt7b);
  char t[48];
  snprintf(t, sizeof(t), "This remote: v%s", FW_VERSION);
  drawLine(t, CX, 98, GREY, 300, &FreeSansBold9pt7b);
  snprintf(t, sizeof(t), "Wi-Fi: %s", otaSsid[0] ? otaSsid : "choose");
  button(OTA_WIFI_R, t, PANEL_C, otaSsid[0] ? GREY : ACCENT, WHITE, pressedButton == 0);
  switch (otaState) {
    case OTA_NO_WIFI:
      drawWrapped("Choose a Wi-Fi with internet:", CX, 228, WHITE, 330, &FreeSansBold12pt7b, &FreeSansBold9pt7b, 26);
      drawWrapped("home Wi-Fi or a phone hotspot", CX, 262, GREY, 330, &FreeSansBold9pt7b, nullptr, 22);
      break;
    case OTA_IDLE:
      drawWrapped("Tap Check to look for updates", CX, 246, GREY, 330, &FreeSansBold12pt7b, &FreeSansBold9pt7b, 28);
      break;
    case OTA_UPTODATE:
      drawLine("Up to date", CX, 236, GREEN, 340, &FreeSansBold18pt7b);
      break;
    case OTA_AVAILABLE:
      drawLine("Update available", CX, 226, ACCENT, 340, &FreeSansBold18pt7b);
      snprintf(t, sizeof(t), "Version %s", otaNewVer);
      drawLine(t, CX, 270, WHITE, 300, &FreeSansBold12pt7b);
      break;
    case OTA_ERROR:
      drawWrapped(otaMsg, CX, 246, RED, 330, &FreeSansBold12pt7b, &FreeSansBold9pt7b, 28);
      break;
    default:
      break;
  }
  if (otaState == OTA_AVAILABLE) {
    button(OTA_LEFT_R, "Not now", PANEL_C, GREY, WHITE, pressedButton == 1);
    button(OTA_RIGHT_R, "Update", rgb(15, 55, 25), GREEN, WHITE, pressedButton == 2);
  } else {
    button(OTA_LEFT_R, "Back", PANEL_C, GREY, WHITE, pressedButton == 1);
    if (otaSsid[0]) button(OTA_RIGHT_R, "Check", rgb(20, 70, 110), ACCENT, WHITE, pressedButton == 2);
  }
  if (!onUsb && batteryPct >= 0 && batteryPct < OTA_MIN_BATTERY)
    drawLine("Charge to 30% to update", CX, 410, AMBER, 300, &FreeSansBold9pt7b);
  presentFrame();
}

static int otaHit(int x, int y) {
  if (OTA_WIFI_R.hit(x, y)) return 0;
  if (OTA_LEFT_R.hit(x, y)) return 1;
  if (OTA_RIGHT_R.hit(x, y) && (otaState == OTA_AVAILABLE || otaSsid[0])) return 2;
  return -1;
}

// Tiny JSON helpers for GitHub's reply: the value of "key" after index from.
static int jsonValueAt(const String &js, const char *key, int from) {
  const String k = String("\"") + key + "\"";
  int i = js.indexOf(k, from);
  if (i < 0) return -1;
  i += k.length();
  while (i < (int)js.length() && isspace((unsigned char)js[i])) ++i;
  if (i >= (int)js.length() || js[i] != ':') return -1;
  ++i;
  while (i < (int)js.length() && isspace((unsigned char)js[i])) ++i;
  return i < (int)js.length() ? i : -1;
}
static String jsonStr(const String &js, const char *key, int from) {
  const int i = jsonValueAt(js, key, from);
  if (i < 0 || js[i] != '"') return "";
  const int e = js.indexOf('"', i + 1);
  return e > i ? js.substring(i + 1, e) : "";
}
static long jsonNum(const String &js, const char *key, int from) {
  const int i = jsonValueAt(js, key, from);
  return i < 0 ? -1 : js.substring(i, i + 12).toInt();
}

// "v2.1.0" or "2.1.0" -> {2, 1, 0}
static void parseVer(const char *s, int v[3]) {
  v[0] = v[1] = v[2] = 0;
  if (*s == 'v' || *s == 'V') ++s;
  sscanf(s, "%d.%d.%d", &v[0], &v[1], &v[2]);
}
static bool verNewer(const char *a, const char *b) {
  int x[3], y[3];
  parseVer(a, x); parseVer(b, y);
  for (int i = 0; i < 3; ++i) if (x[i] != y[i]) return x[i] > y[i];
  return false;
}

static void otaSecure(NetworkClientSecure &c) {
  c.setCACertBundle(x509_crt_bundle_start, x509_crt_bundle_end - x509_crt_bundle_start);
  c.setTimeout(20);
}

static bool otaJoin(int pctTo) {
  radioDown();
  setCpuFrequencyMhz(CPU_ACTIVE_MHZ);
  esp_wifi_start();
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  const bool joined = joinWifi(otaSsid, otaPass, 20000, 10000, pctTo);
  WiFi.setSleep(false);          // no Wi-Fi power saving: downloads are several times faster
  Log.printf("OTA: Wi-Fi \"%s\" %s\n", otaSsid, joined ? "joined" : "failed");
  return joined;
}

static void otaLeave() {
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, true);
  delay(50);
  esp_wifi_stop();
  setCpuFrequencyMhz(CPU_ACTIVE_MHZ);
  lastInputMs = millis();
  lockTouchUntilLift();
  goScreen(SCR_OTA);
}

static void otaFail(const char *msg) {
  Log.printf("OTA: %s\n", msg);
  strlcpy(otaMsg, msg, sizeof(otaMsg));
  otaState = OTA_ERROR;
  otaLeave();
}

static void otaCheck() {
  feedLoopWDT();
  if (!otaSsid[0]) { otaState = OTA_NO_WIFI; goScreen(SCR_OTA); return; }
  progTitle = "Checking"; progDone = "Checked"; progFail = "Check failed";
  syncProgress(0);
  if (!otaJoin(50)) {
    if (joinCancelled) { otaLeave(); goScreen(SCR_MENU); return; }
    char m[64]; snprintf(m, sizeof(m), "Could not join %s", otaSsid);
    otaFail(m);
    return;
  }
  syncProgress(60);
  String js;
  int code;
  {
    NetworkClientSecure client;
    otaSecure(client);
    HTTPClient http;
    http.setTimeout(15000);
    http.setUserAgent(String("SkidFx-Remote/") + FW_VERSION);
    if (!http.begin(client, OTA_RELEASE_API)) { otaFail("Could not reach SkidFx updates"); return; }
    http.addHeader("Accept", "application/vnd.github+json");
    code = http.GET();
    if (code == 200) js = http.getString();
    http.end();
  }
  Log.printf("OTA: release check HTTP %d, %u bytes\n", code, (unsigned)js.length());
  syncProgress(85);
  if (code == 404) { otaFail("No updates published yet"); return; }
  if (code != 200 || !js.length()) { otaFail("Could not reach SkidFx updates. Check the internet."); return; }
  const String tag = jsonStr(js, "tag_name", 0);
  if (!tag.length()) { otaFail("Could not read the update"); return; }
  int v[3]; parseVer(tag.c_str(), v);
  snprintf(otaNewVer, sizeof(otaNewVer), "%d.%d.%d", v[0], v[1], v[2]);
  if (!verNewer(otaNewVer, FW_VERSION)) {
    Log.printf("OTA: latest %s, this %s: up to date\n", otaNewVer, FW_VERSION);
    otaState = OTA_UPTODATE;
    otaLeave();
    return;
  }
  const String want = String("\"ESP_NOW_Remote-") + board->hardware + ".bin\"";
  const int a = js.indexOf(want);
  if (a < 0) { otaFail("No update for this remote model yet"); return; }
  otaUrl = jsonStr(js, "browser_download_url", a);
  otaSize = jsonNum(js, "size", a);
  const String dg = jsonStr(js, "digest", a);
  if (dg.startsWith("sha256:") && dg.length() == 71 && js.indexOf(want, a + 1) < 0) strlcpy(otaSha, dg.c_str() + 7, sizeof(otaSha));
  else otaSha[0] = 0;
  Log.printf("OTA: %s available, %d bytes, sha %s\n  %s\n", otaNewVer, otaSize, otaSha[0] ? otaSha : "-", otaUrl.c_str());
  if (!otaUrl.startsWith("https://")) { otaFail("Could not read the update"); return; }
  otaState = OTA_AVAILABLE;
  otaLeave();
}

static void otaInstall() {
  feedLoopWDT();
  if (!onUsb && batteryPct >= 0 && batteryPct < OTA_MIN_BATTERY) { otaFail("Charge the remote to 30% first"); return; }
  progTitle = "Updating"; progDone = "Updated"; progFail = "Update failed";
  syncProgress(0);
  if (!otaJoin(8)) {
    if (joinCancelled) { otaLeave(); goScreen(SCR_MENU); return; }
    char m[64]; snprintf(m, sizeof(m), "Could not join %s", otaSsid);
    otaFail(m);
    return;
  }
  NetworkClientSecure client;
  otaSecure(client);
  HTTPClient http;
  http.setTimeout(20000);
  http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);   // GitHub hands the file out from its storage host
  http.setUserAgent(String("SkidFx-Remote/") + FW_VERSION);
  if (!http.begin(client, otaUrl)) { otaFail("Could not reach SkidFx updates"); return; }
  const int code = http.GET();
  int len = http.getSize();
  Log.printf("OTA: download HTTP %d, %d bytes\n", code, len);
  if (code != 200) { http.end(); otaFail("Download failed. Try again."); return; }
  if (len <= 0) len = otaSize;
  if (len <= 0 || (otaSize > 0 && len != otaSize)) { http.end(); otaFail("Download failed. Try again."); return; }
  if (!Update.begin(len)) { http.end(); otaFail("Update does not fit this remote"); return; }
  psa_crypto_init();
  psa_hash_operation_t sha = PSA_HASH_OPERATION_INIT;
  psa_hash_setup(&sha, PSA_ALG_SHA_256);
  static constexpr int OTA_BUF = 16384;
  uint8_t *buf = (uint8_t *)malloc(OTA_BUF);
  NetworkClient *s = http.getStreamPtr();
  int done = 0, lastPct = -1;
  uint32_t lastData = millis();
  bool ok = buf != nullptr;
  while (ok && done < len) {
    feedLoopWDT();
    const int avail = s->available();
    if (avail > 0) {
      const int n = s->readBytes(buf, min(avail, OTA_BUF));
      if (n <= 0) continue;
      if ((int)Update.write(buf, n) != n) { ok = false; break; }
      psa_hash_update(&sha, buf, n);
      done += n;
      lastData = millis();
      const int pct = 10 + (int)((int64_t)done * 85 / len);
      if (pct != lastPct) { syncProgress(pct); lastPct = pct; }
    } else if (!http.connected() || millis() - lastData > 20000) {
      ok = false;
    } else {
      delay(1);
    }
  }
  free(buf);
  http.end();
  uint8_t digest[32] = {};
  size_t dlen = 0;
  if (psa_hash_finish(&sha, digest, sizeof(digest), &dlen) != PSA_SUCCESS) psa_hash_abort(&sha);
  char hex[65];
  for (int i = 0; i < 32; ++i) snprintf(hex + i * 2, 3, "%02x", digest[i]);
  Log.printf("OTA: received %d of %d bytes, sha %s\n", done, len, hex);
  if (!ok || done != len) { Update.abort(); otaFail("Download interrupted. Try again."); return; }
  if (otaSha[0] && strcasecmp(hex, otaSha) != 0) { Update.abort(); otaFail("Download was damaged. Try again."); return; }
  if (!Update.end(true)) {
    Log.printf("OTA: Update.end error %u\n", Update.getError());
    otaFail("Update could not be installed");
    return;
  }
  syncProgress(100);
  drawLine("Restarting...", CX, 320, GREY, 300, &FreeSansBold12pt7b);
  presentFrame();
  Log.println("OTA: done, restarting");
  WiFi.disconnect(false, true);
  delay(1500);
  ESP.restart();
}

// Opens the page only: nothing connects until Check is tapped, so the Wi-Fi
// can be changed first (e.g. to a phone hotspot when away from home).
static void openUpdates() {
  otaState = otaSsid[0] ? OTA_IDLE : OTA_NO_WIFI;
  goScreen(SCR_OTA);
}

// ------------------------------- Actions -----------------------------------
static void triggerPreset(int id) {
  if (!idUsable(id)) { setStatus(synced ? "Empty" : "Sync to use"); return; }
  activeId = id;
  powerOn = true;
  flashId = id;
  flashUntil = millis() + 140;
  if (screen == SCR_MAIN && pstate != PS_OFF) drawMain();   // show the press first, then send
  sendCode(synced ? presetCode(id) : 15 + id, false, false);   // generic: preset N = WiZmote 16..22
  uiDirty = true;
  const PresetEntry *p = presetById(id);
  Log.printf("Preset %d %s\n", id, p ? p->name.c_str() : "");
}

static void toggleLights() {
  powerOn = !powerOn;
  sendCode(powerOn ? CODE_ON : CODE_OFF, powerOn, true);
  setStatus(powerOn ? "Lights on" : "Lights off");
}

// One WLED brightness step (6, 9, 14, 22, 33, 50, 75, 113, 170, 255).
static void stepBrightness(bool up) {
  sendCode(up ? CODE_BRI_UP : CODE_BRI_DOWN, false, false);
  if (up) powerOn = true;
  setStatus(up ? "Brighter" : "Dimmer", 900);
}

static void nextPage() {
  pageIdx = (pageIdx + 1) % pages.size();
  uiDirty = true;
}

static void factoryReset() {
  prefs.begin("wledremote", false);
  prefs.clear();
  prefs.end();
  gfx->fillScreen(BLACK);
  drawLine("Reset done", CX, CY, WHITE, 300, &FreeSansBold18pt7b);
  presentFrame();
  delay(800);
  ESP.restart();
}

static void moduleInfo();   // optional local module (defined further down)
static void printInfo() {
  Log.printf("SkidFx ESPNOW Remote v%s (%s)\n", FW_VERSION, board->hardware);
  uint32_t flashSize = 0;
  esp_flash_get_physical_size(nullptr, &flashSize);
  Log.printf("Board %s, flash %lu MB, touch %d, pmu %d, imu %d\n", board->hardware, (unsigned long)(flashSize >> 20),
             touchReady, pmuReady, imuReady);
  moduleInfo();
  Log.printf("Remote MAC %s, channel %u, Wi-Fi \"%s\", %s\n", myMac, espChannel, wifiSsid,
                synced ? "synced" : "generic");
  Log.printf("Battery %d%%, USB %d, charging %d, done %d, usb rescues %lu\n", batteryPct, onUsb, charging, chargeDone,
             (unsigned long)usbRescues);
  if (pmuReady) Log.printf("Battery %u mV, charger state %d\n", pmu.getBattVoltage(), (int)pmu.getChargerStatus());
  printPowerLog();
  Log.printf("Screen off after %u s, deep sleep after %u s\n", screenOffS, sleepAfterS);
  Log.printf("Internal RAM free %u, lowest %u; last restart reason %d\n",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             (int)esp_reset_reason());
  for (auto &p : presets) Log.printf("  preset %3d  %s%s\n", p.id, p.name.c_str(), p.studio ? "  (Studio)" : "");
}

// ----------------------------- Power states --------------------------------
static void setPowerState(PowerState s) {
  if (s == pstate) return;
  Log.printf("Power state %d -> %d\n", pstate, s);
  if (s == PS_ACTIVE) {
    setCpuFrequencyMhz(CPU_ACTIVE_MHZ);
    if (pstate == PS_OFF) { panel->displayOn(); invalidatePanel(); uiDirty = true; }
    panel->setBrightness(BRIGHTNESS);
  } else if (s == PS_DIM) {
    if (pstate == PS_OFF) { panel->displayOn(); invalidatePanel(); uiDirty = true; }
    panel->setBrightness(DIM_BRIGHTNESS);
    radioDown();
    setCpuFrequencyMhz(CPU_IDLE_MHZ);
  } else {
    radioDown();
    setCpuFrequencyMhz(CPU_IDLE_MHZ);
    panel->setBrightness(0);
    panel->displayOff();
    notePower('O', 0);
    if (screen != SCR_MAIN) { screen = SCR_MAIN; uiDirty = true; }
  }
  pstate = s;
}

// Display and touch reset stay high in deep sleep; loose, they could restart the chips.
// Only pins that can hold through deep sleep: the 1.75C's (the 1.75's are not RTC pins).
static void holdResets(bool on) {
  for (const int8_t pin : {board->lcdRst, board->touchRst}) {
    const gpio_num_t g = (gpio_num_t)pin;
    if (!rtc_gpio_is_valid_gpio(g)) continue;
    if (on) {
      gpio_set_level(g, 1);
      gpio_set_direction(g, GPIO_MODE_OUTPUT);   // the touch driver lets go of its reset when it sleeps
      gpio_hold_en(g);
    } else gpio_hold_dis(g);
  }
}

static void goDeepSleep() {
  Log.println("Deep sleep");
  if (logOn) Serial.flush();
  radioDown();
  panel->setBrightness(0);
  panel->displayOff();
  lcdBus->beginWrite(); lcdBus->writeC8D8(0x4F, 0x01); lcdBus->endWrite();   // CO5300 deep standby (left by reset at wake)
  touchSleep();
  if (imuReady) imu.powerDown();
  notePower('S', 0);
  // PWR wakes too where it has its own pin (1.75C; pulled up on the board, high while pressed)
  const bool pwrWakes = board->pwrBtn >= 0 && rtc_gpio_is_valid_gpio((gpio_num_t)board->pwrBtn);
  while (digitalRead(BOOT_BTN) == LOW || (pwrWakes && pwrPressed())) delay(10);
  holdResets(true);
  rtc_gpio_pullup_en(GPIO_NUM_0);
  rtc_gpio_pulldown_dis(GPIO_NUM_0);
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);   // lightNap()'s 250 ms timer would end this sleep too
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0);
  if (pwrWakes) esp_sleep_enable_ext1_wakeup(1ULL << board->pwrBtn, ESP_EXT1_WAKEUP_ANY_HIGH);
  esp_deep_sleep_start();
}

// Light sleep while the screen is off on battery: wake on BOOT or a 250 ms
// timer for PWR polling. Touch does not wake it (pockets).
static void lightNap() {
  esp_sleep_enable_timer_wakeup(250000);
  gpio_wakeup_enable(GPIO_NUM_0, GPIO_INTR_LOW_LEVEL);
  esp_sleep_enable_gpio_wakeup();
  esp_light_sleep_start();
  gpio_wakeup_disable(GPIO_NUM_0);
}

// --------------------------------- Input -----------------------------------
static constexpr uint32_t TOUCH_POLL_MS = 20;
static constexpr uint32_t SWIPE_POLL_MS = 10;   // read faster while a swipe may be under way
static constexpr uint32_t RELEASE_DEBOUNCE_MS = 80;
static constexpr uint32_t ABOUT_HOLD_MS = 2000;   // About: a longer hold (module)

// Circling a finger around the screen: clockwise = brighter.
static constexpr float BRI_STEP_DEG = 36.0f;    // ~1 turn covers WLED's 10 steps
static constexpr int ROTARY_START_PX = 28;      // movement before a touch counts as circling
static constexpr int ROTARY_MIN_R = 60;         // too near the centre: angle is unreliable
static bool rotary = false;
static float rotLastDeg = 0, rotAccum = 0;
static bool rotHaveAngle = false;

static constexpr int DRAG_START_PX = 12;       // vertical movement before a touch scrolls a list
static bool listDrag = false;
static int dragStartScroll = 0;

static ScrollList *activeList() {
  if (screen == SCR_MENU) return &menuList;
  if (screen == SCR_NETS && !nets.empty()) return &netList;
  if (screen == SCR_SLOTS && !slotMacs.empty()) return &slotList;
  return nullptr;
}

static bool fingerDown = false, touchLocked = false, holdFired = false;
static uint32_t lastSeenMs = 0, pressMs = 0;
static int downX = 0, downY = 0;
static int downTarget = -2;        // main screen: -1 centre, 0..7 tile
static bool lockCandidate = false, pulling = false, unlockSwipe = false;
static int lastTouchY = 0;
static uint32_t lastMoveMs = 0;    // when lastTouchY was read
static float swipeVel = 0;         // px/ms, + = down (smoothed)
static uint8_t touchMisses = 0;    // empty reads in a row while the finger is down

static void noteTouchY(int y, uint32_t now) {
  const uint32_t dt = now - lastMoveMs;
  if (dt == 0) return;
  const float v = (float)(y - lastTouchY) / dt;
  swipeVel = dt > 150 ? v : 0.5f * swipeVel + 0.5f * v;
  lastTouchY = y;
  lastMoveMs = now;
}

// Redraws can take a while; during a swipe, keep reading the finger between
// display tiles so a fast swipe isn't seen as two far-apart points (or a lift).
static void sampleSwipe() {
  if (!touchReady || !fingerDown || touchLocked) return;
  if (!(pulling || unlockSwipe || lockCandidate)) return;
  static uint32_t last = 0;
  const uint32_t now = millis();
  if (now - last < SWIPE_POLL_MS) return;
  last = now;
  int16_t xs[5], ys[5];
  if (touch.getPoint(xs, ys, 1) > 0 && xs[0] >= 0 && ys[0] >= 0) {
    lastSeenMs = now;
    touchMisses = 0;
    noteTouchY(ys[0], now);
  }
}

// Ignore the finger until it is lifted (used after blocking screens).
static void lockTouchUntilLift() {
  fingerDown = true;
  touchLocked = true;
  pressedButton = -1;
  lastSeenMs = millis();
}

static void goScreen(Screen s) {
  if (s == SCR_MENU && screen == SCR_MAIN) menuList.scroll = 0;
  screen = s;
  pressedButton = -1;
  if (fingerDown) touchLocked = true;   // finger must lift before the new screen reacts
  uiDirty = true;
}

static int hitTestMain(int x, int y) {
  if (hypotf(x - CX, y - CY) <= CENTER_R + 6) return -1;
  for (int i = 0; i < PER_PAGE; ++i) {
    float tx, ty; tilePos(i, tx, ty);
    if (hypotf(x - tx, y - ty) <= TILE_R + 6) return i;
  }
  return -2;
}

// Which button of the current (non-main) screen is at (x, y); -1 none.
static int hitTestScreen(int x, int y) {
  switch (screen) {
    case SCR_MENU:
      return menuList.hit(x, y);
    case SCR_ABOUT:
      return Rect{158, 380, 150, 44}.hit(x, y) ? 0 : -1;
    case SCR_TIMES:
      for (int i = 0; i < 3; ++i) if (TIMES_BTNS[i].hit(x, y)) return i;
      return -1;
    case SCR_OTA:
      return otaHit(x, y);
    case SCR_SLOTS:
      return slotHit(x, y);
    case SCR_CONFIRM:
      return CONF_NO.hit(x, y) ? 0 : (CONF_YES.hit(x, y) ? 1 : -1);
    case SCR_NETS:
      if (NET_RESCAN.hit(x, y)) return NET_RESCAN_ID;
      if (NET_BACK.hit(x, y)) return NET_BACK_ID;
      return netList.hit(x, y);
    case SCR_PIN:
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 3; ++c)
          if (pinKey(r, c).hit(x, y)) return (r == 3) ? (c == 0 ? PIN_DEL : c == 1 ? 300 : PIN_OK) : 300 + r * 3 + c + 1;
      return PIN_CANCEL_R.hit(x, y) ? PIN_CANCEL : -1;
    case SCR_KEYS:
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 7; ++c) if (keyRect(r, c).hit(x, y)) return 100 + r * 7 + c;
      for (int i = 0; i < 4; ++i) if (KEY_BTNS[i].hit(x, y)) return 200 + i;
      return -1;
    default:
      return -1;
  }
}

// A button on a menu-type screen was tapped (finger lifted on it).
static void activate(int b) {
  switch (screen) {
    case SCR_MENU:
      if (b == MENU_SYNC) { if (wifiSsid[0]) runSync(); else setStatus("Choose Wi-Fi first"); }
      else if (b == MENU_WIFI) { netsForOta = false; goScreen(SCR_NETS); scanNets(); }
      else if (b == MENU_OTA) openUpdates();
      else if (b == MENU_CLEAR) { if (synced) { confirmWhat = CONFIRM_CLEAR; goScreen(SCR_CONFIRM); } }
      else if (b == MENU_TIMES) goScreen(SCR_TIMES);
      else if (b == MENU_ABOUT) goScreen(SCR_ABOUT);
      else if (b == MENU_RESET) { confirmWhat = CONFIRM_RESET; goScreen(SCR_CONFIRM); }
      else if (b == MENU_BACK) goScreen(SCR_MAIN);
      break;
    case SCR_TIMES:
      if (b == 2) { goScreen(SCR_MENU); break; }
      if (b == 0) setTimes(nextTime(SCREEN_TIMES, screenOffS), sleepAfterS);
      else if (b == 1) setTimes(screenOffS, nextTime(SLEEP_TIMES, sleepAfterS));
      saveTimes();
      uiDirty = true;
      break;
    case SCR_ABOUT:
      goScreen(SCR_MENU);
      break;
    case SCR_SLOTS:
      if (b == SLOT_CANCEL_ID) { replaceSlot = -1; setStatus("Sync cancelled"); goScreen(SCR_MENU); }
      else if (b >= 0 && b < (int)slotMacs.size()) { slotPick = b; confirmWhat = CONFIRM_SLOT; goScreen(SCR_CONFIRM); }
      break;
    case SCR_OTA:
      if (b == 0) { netsForOta = true; goScreen(SCR_NETS); scanNets(); }
      else if (b == 1) goScreen(SCR_MENU);              // Back / Not now: just close
      else if (b == 2) { if (otaState == OTA_AVAILABLE) otaInstall(); else otaCheck(); }
      break;
    case SCR_CONFIRM:
      if (confirmWhat == CONFIRM_SLOT) {
        if (b == 1) { replaceSlot = slotPick; runSync(); }
        else goScreen(SCR_SLOTS);                 // back to the list
        break;
      }
      if (confirmWhat == CONFIRM_BOOT) {
        if (b == 1) setBootPreset(bootPickId); else goScreen(SCR_MAIN);
        break;
      }
      if (b == 1) {
        if (confirmWhat == CONFIRM_RESET) factoryReset();
        clearSync();
        pageIdx = 0; activeId = -1;
        setStatus("Sync cleared");
      }
      goScreen(SCR_MENU);
      break;
    case SCR_NETS:
      if (b == NET_RESCAN_ID) { scanNets(); break; }
      if (b == NET_BACK_ID) { goScreen(netsForOta ? SCR_OTA : SCR_MENU); netsForOta = false; break; }
      if (b >= 0 && b < (int)nets.size()) {
        if (nets[b].open && netsForOta) {
          strlcpy(otaSsid, nets[b].ssid.c_str(), sizeof(otaSsid));
          otaPass[0] = 0;
          saveOtaWifi();
          netsForOta = false;
          goScreen(SCR_OTA);
          otaCheck();
        } else if (nets[b].open) {
          strlcpy(wifiSsid, nets[b].ssid.c_str(), sizeof(wifiSsid));
          wifiPass[0] = 0;
          saveWifi();
          setStatus("Wi-Fi saved");
          goScreen(SCR_MENU);
        } else {
          openKeyboard(nets[b].ssid);
        }
      }
      break;
    case SCR_PIN: {
      const size_t n = strlen(pinEntry);
      if (b >= 300 && b <= 309) { if (n < 4) { pinEntry[n] = '0' + (b - 300); pinEntry[n + 1] = 0; } }
      else if (b == PIN_DEL) { if (n) pinEntry[n - 1] = 0; }
      else if (b == PIN_CANCEL) { goScreen(pinFor == PIN_FOR_SYNC ? SCR_MENU : SCR_MAIN); break; }
      else if (b == PIN_OK && n == 4) {
        strlcpy(ctrlPin, pinEntry, sizeof(ctrlPin));
        savePin();
        while (pinTriedMs && millis() - pinTriedMs < 3300) delay(50);   // WLED's retry cooldown
        if (pinFor == PIN_FOR_SYNC) runSync(); else setBootPreset(bootPickId);
        break;
      }
      uiDirty = true;
      break;
    }
    case SCR_KEYS:
      if (b >= 100 && b < 200) {
        const int r = (b - 100) / 7, c = (b - 100) % 7;
        const size_t len = strlen(keyText);
        if (len < sizeof(keyText) - 1) { keyText[len] = KEY_ROWS[keyMode][r][c]; keyText[len + 1] = 0; }
      } else if (b == 200) keyMode = (keyMode + 1) % 3;
      else if (b == 201) { const size_t len = strlen(keyText); if (len < sizeof(keyText) - 1) { keyText[len] = ' '; keyText[len + 1] = 0; } }
      else if (b == 202) { const size_t len = strlen(keyText); if (len) keyText[len - 1] = 0; }
      else if (b == 203 && netsForOta) {
        strlcpy(otaSsid, keySsid, sizeof(otaSsid));
        strlcpy(otaPass, keyText, sizeof(otaPass));
        saveOtaWifi();
        netsForOta = false;
        goScreen(SCR_OTA);
        otaCheck();
        break;
      }
      else if (b == 203) {
        strlcpy(wifiSsid, keySsid, sizeof(wifiSsid));
        strlcpy(wifiPass, keyText, sizeof(wifiPass));
        saveWifi();
        setStatus("Wi-Fi saved");
        goScreen(SCR_MENU);
      }
      uiDirty = true;
      break;
    default:
      break;
  }
}

// Mark user activity; returns true if this input only woke the screen (the
// press does nothing else). Locked: touches are not activity, so a locked
// remote dims and sleeps on time; a swipe up unlocks it while lit or
// dimmed. A button tap lights a dimmed or off locked screen (still locked)
// and does nothing while it is lit; holding the menu button unlocks and
// opens the menu (pollBootButton).
static bool wakeFromInput(bool button) {
  if (screenLocked) {
    if (!button) return false;
    if (pstate != PS_ACTIVE) { lastInputMs = millis(); setPowerState(PS_ACTIVE); }
    return true;
  }
  lastInputMs = millis();
  if (pstate != PS_ACTIVE) {             // the waking press does nothing else,
    setPowerState(PS_ACTIVE);             // (the radio starts with the first send)
    return true;
  }
  return false;
}

static void pollTouch() {
  static uint32_t lastPoll = 0;
  const uint32_t now = millis();
  const bool swipeWatch = fingerDown && (pulling || unlockSwipe || lockCandidate);
  if (!touchReady || now - lastPoll < (swipeWatch ? SWIPE_POLL_MS : TOUCH_POLL_MS)) return;
  lastPoll = now;
  // Screen dimmed or off: touch is ignored (a pocket can't wake it or press
  // tiles); only BOOT or PWR wake the screen, so it is always the same action.
  // Locked and dimmed: a swipe up still unlocks.
  if (pstate == PS_OFF || (pstate != PS_ACTIVE && !screenLocked)) {
    fingerDown = touchLocked = false;
    lockCandidate = pulling = unlockSwipe = false;
    touchSleep();
    return;
  }
  touchWake();
  if (millis() - touchWokeMs < 80) return;   // let it finish starting up

  int16_t xs[5], ys[5];
  const uint8_t n = touch.getPoint(xs, ys, 1);
  if (n > 0 && xs[0] >= 0 && ys[0] >= 0) {
    lastSeenMs = now;
    touchMisses = 0;
    if (!fingerDown) {                        // finger down
      fingerDown = true;
      pressMs = now;
      holdFired = false;
      downX = xs[0]; downY = ys[0];
      lastTouchY = downY;
      lastMoveMs = now; swipeVel = 0;
      finishBlindAnim();
      lockCandidate = pulling = unlockSwipe = false;
      if (wakeFromInput(false)) { touchLocked = true; return; }
      if (touchLocked) return;
      if (screenLocked) {                     // only a swipe up from the lower half counts
        unlockSwipe = downY >= CY - 60;
        return;
      }
      Log.printf("Touch %d,%d (screen %d)\n", downX, downY, screen);
      if (screen == SCR_MAIN) {
        lockCandidate = downY <= LOCK_START_MAX_Y;
        downTarget = hitTestMain(downX, downY);
        rotary = false; rotAccum = 0; rotHaveAngle = false;
        if (downTarget >= 0) { pressedTile = downTarget; uiDirty = true; }
      } else if (screen != SCR_POWEROFF && screen != SCR_UPDATE) {
        pressedButton = hitTestScreen(downX, downY);
        if (pressedButton >= 0) uiDirty = true;
        listDrag = false;
        if (ScrollList *L = activeList()) dragStartScroll = L->scroll;
      }
    } else if (!touchLocked && screenLocked) {
      noteTouchY(ys[0], now);
      if (unlockSwipe && fabsf(swipeVel) < BLIND_FOLLOW_PX_PER_MS) {   // slow: raise the blind with the finger
        const int up = max(0, downY - (int)ys[0]);
        const int nb = max(0, BLIND_CLOSED - up);
        if (abs(nb - blindY) >= 6) { blindY = nb; uiDirty = true; }
      }
    } else if (!touchLocked && screen == SCR_MAIN && lockCandidate && !holdFired &&
               (pulling || (!rotary && hypotf(xs[0] - downX, ys[0] - downY) >= 12))) {
      const int dx = xs[0] - downX, dy = ys[0] - downY;
      noteTouchY(ys[0], now);
      if (!pulling && dy >= 14 && abs(dx) < dy) {
        pulling = true;                       // pulling the blind down: no tap, no circle
        pressedTile = -1; bootHold = 0;
      } else if (!pulling && (abs(dx) >= ROTARY_START_PX || dy <= -ROTARY_START_PX)) {
        lockCandidate = false;                // something else: let the circle code have it
      }
      if (pulling && fabsf(swipeVel) < BLIND_FOLLOW_PX_PER_MS) {   // slow: the blind follows the finger
        const int nb = constrain((int)ys[0], 0, BLIND_CLOSED);
        if (abs(nb - blindY) >= 6) { blindY = nb; uiDirty = true; }
        lastInputMs = now;
      }
    } else if (!touchLocked && screen != SCR_MAIN && activeList()) {
      ScrollList *L = activeList();
      const int dy = ys[0] - downY;
      if (!listDrag && abs(dy) >= DRAG_START_PX && downY >= L->top && downY < L->bottom) {
        listDrag = true;                      // a drag, not a tap
        pressedButton = -1;
      }
      if (listDrag) {
        const int old = L->scroll;
        L->scroll = dragStartScroll - dy;     // content follows the finger
        L->clamp();
        if (L->scroll != old) uiDirty = true;
        lastInputMs = now;
      }
    } else if (!touchLocked && screen == SCR_MAIN && !holdFired) {
      const int x = xs[0], y = ys[0];
      if (!rotary && hypotf(x - downX, y - downY) >= ROTARY_START_PX) {
        rotary = true;                        // a tap becomes a circle: cancel it
        bootHold = 0;
        if (pressedTile >= 0) { pressedTile = -1; uiDirty = true; }
      }
      if (rotary) {
        if (hypotf(x - CX, y - CY) >= ROTARY_MIN_R) {
          const float deg = atan2f(y - CY, x - CX) * 180.0f / PI;   // screen y is down: + = clockwise
          if (rotHaveAngle) {
            float d = deg - rotLastDeg;
            if (d > 180) d -= 360;
            if (d < -180) d += 360;
            if (fabsf(d) < 90) rotAccum += d;      // ignore jumps across the middle
          }
          rotLastDeg = deg; rotHaveAngle = true;
          if (fabsf(rotAccum) >= BRI_STEP_DEG) {
            const bool up = rotAccum > 0;
            rotAccum += up ? -BRI_STEP_DEG : BRI_STEP_DEG;
            lastInputMs = now;
            stepBrightness(up);
          }
        } else rotHaveAngle = false;
      } else if (downTarget == -1 && now - pressMs >= HOLD_MS) {
      holdFired = true;                       // centre hold
      lastInputMs = now;
      toggleLights();
      } else if (downTarget >= 0 && now - pressMs >= BOOT_RING_FROM_MS) {
        const int id = pages[pageIdx] * PER_PAGE + downTarget + 1;
        lastInputMs = now;                    // no dimming mid-hold
        if (!idUsable(id)) {
          // empty tile: nothing to set
        } else if (now - pressMs >= BOOT_HOLD_MS) {
          holdFired = true;                   // 5 s: ask to make it the start-up preset
          bootHold = 0;
          pressedTile = -1;
          bootPickId = id;
          confirmWhat = CONFIRM_BOOT;
          goScreen(SCR_CONFIRM);
        } else {
          const float h = (float)(now - pressMs - BOOT_RING_FROM_MS) / (BOOT_HOLD_MS - BOOT_RING_FROM_MS);
          if (h - bootHold >= 0.02f) { bootHold = h; uiDirty = true; }
          if (statusText[0] == 0 || millis() >= statusUntil) setStatus("Hold for start-up", 1500);
        }
      }
    }
  } else if (fingerDown) {
    if (touchMisses < 255) touchMisses++;
    const bool swiping = pulling || unlockSwipe || lockCandidate;
    const bool lifted = swiping
        ? (now - lastSeenMs >= SWIPE_RELEASE_MS && touchMisses >= SWIPE_RELEASE_MISSES)
        : (now - lastSeenMs >= RELEASE_DEBOUNCE_MS);
    if (!lifted) return;
    fingerDown = false;                       // finger lifted
    if (!screenLocked) lastInputMs = now;     // locked: touches don't keep it awake
    if (touchLocked) { touchLocked = false; return; }
    // A flick that was still moving fast when it left the glass counts in full.
    const int travelDown = lastTouchY - downY;
    const bool flickDown = swipeVel >= FLICK_PX_PER_MS && travelDown >= FLICK_MIN_PX;
    const bool flickUp = -swipeVel >= FLICK_PX_PER_MS && -travelDown >= FLICK_MIN_PX;
    // Too quick for the pull to have started: judge the whole swipe now.
    if (lockCandidate && !pulling && !rotary && !holdFired && screen == SCR_MAIN &&
        travelDown >= 60) {
      pulling = true;
      pressedTile = -1; bootHold = 0;
    }
    if (screenLocked) {
      if (unlockSwipe && (-travelDown >= UNLOCK_SWIPE_PX || flickUp)) {
        const int from = blindY;
        unlockScreen();
        lastInputMs = now;
        setPowerState(PS_ACTIVE);
        animateBlind(from, 0);                // slide up
      } else if (blindY != BLIND_CLOSED) animateBlind(blindY, BLIND_CLOSED);   // drop back down
      unlockSwipe = false;
      return;
    }
    if (pulling) {
      pulling = lockCandidate = false;
      const int from = blindY;
      if (blindY >= LOCK_PULL_PX || travelDown >= LOCK_SWIPE_PX || flickDown) {
        lockScreen();
        animateBlind(from, BLIND_CLOSED);     // slide down
      } else animateBlind(from, 0);           // roll back up
      rotary = false;
      downTarget = -2;
      return;
    }
    lockCandidate = false;
    if (screen == SCR_MAIN) {
      if (!rotary && !holdFired) {
        if (downTarget == -1) nextPage();
        else if (downTarget >= 0) triggerPreset(pages[pageIdx] * PER_PAGE + downTarget + 1);
      }
      if (pressedTile >= 0) { pressedTile = -1; uiDirty = true; }
      if (bootHold > 0) { bootHold = 0; uiDirty = true; }
      rotary = false;
      downTarget = -2;
    } else if (listDrag) {
      listDrag = false;                       // end of a scroll: no tap
      uiDirty = true;
    } else if (pressedButton >= 0) {
      const int b = pressedButton;
      pressedButton = -1;
      uiDirty = true;
      if (hitTestScreen(downX, downY) == b) activate(b);   // acts on lift, only if the finger went down on it
    }
  }
}

// Optional local module, not part of this repository.
#if __has_include("src/local/module.h")
#include "src/local/module.h"
#else
static bool moduleOpen() { return false; }
static bool moduleRun() { return false; }
static void moduleInfo() {}
#endif

// The press that ended deep sleep may still be held when the loop starts: letting go must do nothing else.
static bool bootWoke = false, pwrWoke = false;

// A press must read as pressed for 50 ms, so a blip on the pin can't wake the remote or do anything.
static bool steadyPress(bool boot) {
  for (int i = 0; i < 5; ++i) {
    delay(10);
    if (boot ? digitalRead(BOOT_BTN) == LOW : pwrPressed()) continue;
    if (powerLog.magic == POWER_LOG_MAGIC) ++(boot ? powerLog.bootBlips : powerLog.pwrBlips);
    return false;
  }
  if (pstate == PS_OFF) notePower(boot ? 'B' : 'P', 0);
  return true;
}

static void pollBootButton() {
  static bool down = false, held = false, wakeOnly = false;
  static uint32_t downMs = 0;
  const bool pressed = digitalRead(BOOT_BTN) == LOW;
  const uint32_t now = millis();
  if (!pressed) bootWoke = false;
  if (pressed && !down && now - downMs > 40) {
    if (!steadyPress(true)) return;
    down = true; held = false; downMs = now;
    wakeOnly = wakeFromInput(true) || bootWoke;
  } else if (pressed && down && !held &&
             now - downMs >= (screen == SCR_ABOUT && !screenLocked ? ABOUT_HOLD_MS : HOLD_MS)) {
    held = true;                              // hold: Settings, or back to main (also right after waking)
    lastInputMs = now;
    if (screen == SCR_ABOUT && !screenLocked) {   // hold on About: module, or "NOT YET" until let go
      if (!moduleOpen()) { notYet = true; uiDirty = true; }
      return;
    }
    if (screenLocked) { unlockScreen(); setPowerState(PS_ACTIVE); }
    goScreen(screen == SCR_MAIN ? SCR_MENU : SCR_MAIN);
  } else if (!pressed && down && now - downMs > 40) {
    down = false;
    lastInputMs = now;
    if (notYet) { notYet = false; uiDirty = true; }
    if (!held && !wakeOnly && !screenLocked && now - downMs < HOLD_MS) {   // tap (ignored while locked; a short-of-2 s About hold does nothing)
      if (screen == SCR_MAIN) nextPage();
      else if (screen == SCR_MENU) goScreen(SCR_MAIN);
      else goScreen(SCR_MENU);
    }
  }
}

static void pollPwrButton() {
  static bool down = false, wakeOnly = false, wasLocked = false;
  static PowerState wasState = PS_ACTIVE;
  static uint32_t downMs = 0, lastPoll = 0;
  const uint32_t now = millis();
  if (now - lastPoll < 25) return;
  lastPoll = now;
  const bool pressed = pwrPressed();
  if (!pressed) pwrWoke = false;
  if (pressed && !down) {
    if (!steadyPress(false)) return;
    down = true; downMs = now;
    wasLocked = screenLocked; wasState = pstate;   // to put back if the power off is let go
    wakeOnly = wakeFromInput(true) || pwrWoke;
  } else if (pressed && down && now - downMs >= 1000 && screen != SCR_POWEROFF) {
    if (pstate != PS_ACTIVE) setPowerState(PS_ACTIVE);
    screenLocked = false; blindY = 0;         // show the power off screen (lock put back on release)
    goScreen(SCR_POWEROFF);                   // AXP2101 cuts power at 4 s
  } else if (!pressed && down) {
    down = false;
    lastInputMs = now;
    if (screen == SCR_POWEROFF) {             // let go in time: back to how it was
      goScreen(SCR_MAIN);
      if (wasLocked) lockScreen();
      if (wasState == PS_DIM) {
        lastInputMs = now - DIM_AFTER_MS;
        setPowerState(PS_DIM);
      } else if (wasState == PS_OFF) {
        lastInputMs = now - OFF_AFTER_MS;
        setPowerState(PS_OFF);
      }
    } else if (!wakeOnly && !screenLocked && now - downMs < 500) toggleLights();
  }
}

// ------------------------- SkidFx Studio USB commands ------------------------
// SKIDFX_STATE, SKIDFX_WIFI, SKIDFX_HOMEWIFI, SKIDFX_BUTTONS, SKIDFX_CLEAR.
// Full description: USB_PROTOCOL.md. Passwords are never printed, only their length.

static void usbRxGuard();
static int serialAvail();
static int serialRead();

// Replies can be several KB; prints never wait (setTxTimeoutMs(0)), so write
// in pieces as the USB buffer empties, giving up after 2 s with no progress.
static void usbWriteAll(const String &s) {
  if (!logOn) return;
  const uint8_t *p = (const uint8_t *)s.c_str();
  size_t left = s.length();
  uint32_t lastMove = millis();
  while (left) {
    const int room = Serial.availableForWrite();
    if (room > 0) {
      const size_t n = Serial.write(p, min(left, (size_t)room));
      p += n; left -= n;
      if (n) lastMove = millis();
    } else {
      if (millis() - lastMove > 2000) return;   // nobody is reading
      delay(1);
    }
  }
}

static String jsonEsc(const char *s) {
  String o;
  for (; *s; ++s) {
    const uint8_t c = *s;
    if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
    else if (c < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", c); o += b; }
    else o += (char)c;
  }
  return o;
}

// Small strict JSON reader for these commands: one object, string / integer
// values and (for buttons) an array of [number, "name"] pairs.
// JRead (types.h): read position and end of the text being parsed.
static void jWs(JRead &j) { while (j.p < j.e && (*j.p == ' ' || *j.p == '\t' || *j.p == '\r' || *j.p == '\n')) ++j.p; }
static bool jCh(JRead &j, char c) { jWs(j); if (j.p < j.e && *j.p == c) { ++j.p; return true; } return false; }
static bool jStr(JRead &j, String &out) {
  jWs(j);
  if (j.p >= j.e || *j.p != '"') return false;
  ++j.p;
  out = "";
  while (j.p < j.e) {
    const uint8_t c = *j.p++;
    if (c == '"') return true;
    if (c < 0x20) return false;
    if (out.length() > 128) return false;
    if (c != '\\') { out += (char)c; continue; }
    if (j.p >= j.e) return false;
    const char x = *j.p++;
    if (x == '"' || x == '\\' || x == '/') out += x;
    else if (x == 'b') out += '\b';
    else if (x == 'f') out += '\f';
    else if (x == 'n') out += '\n';
    else if (x == 'r') out += '\r';
    else if (x == 't') out += '\t';
    else if (x == 'u') {
      if (j.e - j.p < 4) return false;
      uint32_t u = 0;
      for (int i = 0; i < 4; ++i) {
        const char h = *j.p++;
        u <<= 4;
        if (h >= '0' && h <= '9') u |= h - '0';
        else if (h >= 'a' && h <= 'f') u |= h - 'a' + 10;
        else if (h >= 'A' && h <= 'F') u |= h - 'A' + 10;
        else return false;
      }
      if (u == 0 || (u >= 0xD800 && u <= 0xDFFF)) return false;
      if (u < 0x80) out += (char)u;
      else if (u < 0x800) { out += (char)(0xC0 | (u >> 6)); out += (char)(0x80 | (u & 0x3F)); }
      else { out += (char)(0xE0 | (u >> 12)); out += (char)(0x80 | ((u >> 6) & 0x3F)); out += (char)(0x80 | (u & 0x3F)); }
    } else return false;
  }
  return false;
}
static bool jInt(JRead &j, long &v) {
  jWs(j);
  bool neg = false;
  if (j.p < j.e && *j.p == '-') { neg = true; ++j.p; }
  if (j.p >= j.e || *j.p < '0' || *j.p > '9') return false;
  long x = 0;
  while (j.p < j.e && *j.p >= '0' && *j.p <= '9') { x = x * 10 + (*j.p++ - '0'); if (x > 100000) return false; }
  v = neg ? -x : x;
  return true;
}
// Skips a value of a key this firmware does not know (string, number, true/false/null).
static bool jSkip(JRead &j) {
  jWs(j);
  if (j.p >= j.e) return false;
  if (*j.p == '"') { String s; return jStr(j, s); }
  if (*j.p == '-' || (*j.p >= '0' && *j.p <= '9')) {
    long v; if (!jInt(j, v)) return false;
    while (j.p < j.e && (*j.p == '.' || *j.p == 'e' || *j.p == 'E' || *j.p == '+' || *j.p == '-' || (*j.p >= '0' && *j.p <= '9'))) ++j.p;
    return true;
  }
  for (const char *w : {"true", "false", "null"}) {
    const size_t n = strlen(w);
    if ((size_t)(j.e - j.p) >= n && strncmp(j.p, w, n) == 0) { j.p += n; return true; }
  }
  return false;
}
static bool jEnd(JRead &j) { jWs(j); return j.p == j.e; }

// Text that goes into fixed buffers and onto the screen: 1-max bytes, no control characters.
static bool textOk(const String &s, size_t maxLen) {
  if (!s.length() || s.length() > maxLen) return false;
  for (size_t i = 0; i < s.length(); ++i) if ((uint8_t)s[i] < 0x20 || (uint8_t)s[i] == 0x7f) return false;
  return true;
}
// Wi-Fi passwords: empty (open network) or 8-63 printable ASCII characters.
static bool passOk(const String &p) {
  if (!p.length()) return true;
  if (p.length() < 8 || p.length() > 63) return false;
  for (size_t i = 0; i < p.length(); ++i) if ((uint8_t)p[i] < 0x20 || (uint8_t)p[i] > 0x7e) return false;
  return true;
}

static void usbState() {
  prefs.begin("wledremote", true);
  const uint8_t rjv = prefs.getUChar("rjv", 0);
  prefs.end();
  String o = "\nSKIDFX_STATE {\"synced\":";
  o += synced ? "true" : "false";
  o += ",\"ctrl\":\"" + jsonEsc(synced ? ctrlName : "") + "\"";
  o += ",\"ssid\":\"" + jsonEsc(wifiSsid) + "\"";
  o += ",\"pass\":"; o += wifiPass[0] ? "true" : "false";
  o += ",\"passLen\":" + String(strlen(wifiPass));
  o += ",\"homeSsid\":\"" + jsonEsc(otaSsid) + "\"";
  o += ",\"homePassLen\":" + String(strlen(otaPass));
  o += ",\"chan\":" + String(espChannel);
  o += ",\"rjv\":" + String(rjv);
  o += ",\"boot\":" + String(bootId);
  o += ",\"usbRescues\":" + String(usbRescues);
  o += ",\"buttons\":[";
  if (synced) {
    bool first = true;
    for (auto &p : presets) {
      if (!first) o += ',';
      first = false;
      o += "[" + String(p.id) + ",\"" + jsonEsc(p.name.c_str()) + "\"," + String(presetCode(p.id)) + "]";
    }
  }
  o += "]}\n";
  usbWriteAll(o);
}

// SKIDFX_WIFI / SKIDFX_HOMEWIFI: {"s":"<ssid>","p":"<password>"}; "p" may be left out (open).
static void usbWifi(const char *name, const char *arg, bool home) {
  char r[64];
  if (home && strcmp(arg, "-") == 0) {
    otaSsid[0] = 0; otaPass[0] = 0;
    saveOtaWifi();
    otaState = OTA_NO_WIFI;
    uiDirty = true;
    snprintf(r, sizeof(r), "\n%s OK\n", name); usbWriteAll(r);
    return;
  }
  JRead j{arg, arg + strlen(arg)};
  String s, p, key;
  bool haveS = false, ok = jCh(j, '{');
  if (ok && !jCh(j, '}')) {
    do {
      if (!jStr(j, key) || !jCh(j, ':')) { ok = false; break; }
      if (key == "s") { if (!jStr(j, s)) { ok = false; break; } haveS = true; }
      else if (key == "p") { if (!jStr(j, p)) { ok = false; break; } }
      else if (!jSkip(j)) { ok = false; break; }
    } while (jCh(j, ','));
    ok = ok && jCh(j, '}');
  }
  ok = ok && jEnd(j) && haveS;
  const char *err = !ok ? "badjson" : !textOk(s, 32) ? "badssid" : !passOk(p) ? "badpass" : nullptr;
  if (err) { snprintf(r, sizeof(r), "\n%s ERR %s\n", name, err); usbWriteAll(r); return; }
  if (home) {
    strlcpy(otaSsid, s.c_str(), sizeof(otaSsid)); strlcpy(otaPass, p.c_str(), sizeof(otaPass));
    saveOtaWifi();
    if (otaState == OTA_NO_WIFI) otaState = OTA_IDLE;
  } else {
    strlcpy(wifiSsid, s.c_str(), sizeof(wifiSsid)); strlcpy(wifiPass, p.c_str(), sizeof(wifiPass));
    saveWifi();
  }
  uiDirty = true;
  snprintf(r, sizeof(r), "\n%s OK\n", name); usbWriteAll(r);
}

static bool parseButtons(const char *js, size_t n, String &ctrl, long &chan, long &boot, std::vector<PresetEntry> &out,
                         bool &badValue) {
  JRead j{js, js + n};
  bool haveCtrl = false, haveChan = false, haveButtons = false;
  boot = 0;
  badValue = false;
  String key;
  if (!jCh(j, '{')) return false;
  if (jCh(j, '}')) return false;
  do {
    if (!jStr(j, key) || !jCh(j, ':')) return false;
    if (key == "ctrl") { if (!jStr(j, ctrl)) return false; haveCtrl = true; }
    else if (key == "chan") { if (!jInt(j, chan)) return false; haveChan = true; }
    else if (key == "boot") { if (!jInt(j, boot)) return false; }
    else if (key == "buttons") {
      if (!jCh(j, '[')) return false;
      out.clear();
      haveButtons = true;
      if (!jCh(j, ']')) {
        do {
          long id; String name;
          if (!jCh(j, '[') || !jInt(j, id) || !jCh(j, ',') || !jStr(j, name) || !jCh(j, ']')) return false;
          if (out.size() >= 128) { badValue = true; continue; }
          out.push_back({(int)id, name});
        } while (jCh(j, ','));
        if (!jCh(j, ']')) return false;
      }
    } else if (!jSkip(j)) return false;
  } while (jCh(j, ','));
  if (!jCh(j, '}') || !jEnd(j)) return false;
  if (!haveCtrl || !haveChan || !haveButtons) return false;
  // Values: nothing is applied unless all of them are good.
  if (!textOk(ctrl, 32) || chan < 1 || chan > 13 || boot < 0 || boot > 250) badValue = true;   // an empty list = no effects
  for (size_t a = 0; a < out.size() && !badValue; ++a) {
    if (out[a].id < 1 || out[a].id > 250 || !textOk(out[a].name, 32)) badValue = true;
    for (size_t b = a + 1; b < out.size() && !badValue; ++b) if (out[a].id == out[b].id) badValue = true;
  }
  return true;
}

// SKIDFX_BUTTONS <bytes>, then exactly <bytes> bytes of JSON (no line end needed).
static void usbButtons(const char *arg) {
  char r[64];
  char *end = nullptr;
  const long n = strtol(arg, &end, 10);
  if (!arg[0] || *end || n <= 0 || n > 16384) { usbWriteAll("\nSKIDFX_BUTTONS ERR size\n"); return; }
  char *buf = (char *)malloc(n + 1);
  if (!buf) { usbWriteAll("\nSKIDFX_BUTTONS ERR size\n"); return; }
  long got = 0;
  const uint32_t t0 = millis();
  while (got < n && millis() - t0 < 3000) {
    usbRxGuard();
    while (got < n && serialAvail()) buf[got++] = (char)serialRead();
    if (got < n) delay(1);
  }
  if (got < n) {
    free(buf);
    snprintf(r, sizeof(r), "\nSKIDFX_BUTTONS ERR timeout\n");
    usbWriteAll(r);
    return;
  }
  buf[n] = 0;
  String ctrl; long chan = 0, boot = 0; bool badValue = false;
  std::vector<PresetEntry> list;
  const bool parsed = memchr(buf, 0, n) == nullptr && parseButtons(buf, n, ctrl, chan, boot, list, badValue);
  free(buf);
  if (!parsed || badValue) {
    snprintf(r, sizeof(r), "\nSKIDFX_BUTTONS ERR %s\n", parsed ? "badvalue" : "badjson");
    usbWriteAll(r);
    return;
  }
  // Same as the end of a good Wi-Fi sync (runSync), minus everything on the controller side.
  std::sort(list.begin(), list.end(), [](const PresetEntry &a, const PresetEntry &b) { return a.id < b.id; });
  presets = list;
  synced = true;
  espChannel = (uint8_t)chan;
  strlcpy(ctrlName, ctrl.c_str(), sizeof(ctrlName));
  saveSync();
  bootId = (int)boot;
  saveBoot();
  rebuildPages();
  pageIdx = 0;
  activeId = -1;
  lastInputMs = millis();
  if (pstate != PS_ACTIVE) setPowerState(PS_ACTIVE);
  if (screen != SCR_MAIN) goScreen(SCR_MAIN);
  setStatus("Updated by SkidFx Studio", 3000);
  uiDirty = true;
  snprintf(r, sizeof(r), "\nSKIDFX_BUTTONS OK %u\n", (unsigned)presets.size());
  usbWriteAll(r);
}

static void usbClear() {
  clearSync();
  pageIdx = 0;
  activeId = -1;
  uiDirty = true;
  usbWriteAll("\nSKIDFX_CLEAR OK\n");
}

// Serial is line based: each command ends with LF or CRLF.
// Nothing is sent until a line arrives (hello: any line, even empty); "bye" makes
// it silent again. Replies to the line that turned it on are sent as usual.
//   bye           -> bye, then silent until the next line
//   SKIDFX_INFO   -> SKIDFX_INFO {"protocol":1,"product":"Remote","hardware":"A175","firmware":"2.0.0","mac":"84c7bb61cf78"}
//   SKIDFX_UPDATE -> SKIDFX_UPDATE OK, and the screen shows "Updating" for up to 30 s
//   SKIDFX_STATE, SKIDFX_WIFI, SKIDFX_HOMEWIFI, SKIDFX_BUTTONS, SKIDFX_CLEAR: see USB_PROTOCOL.md
// Single-letter lines are bench/test commands (h lists them).
static uint32_t updateShownAt = 0;

static void handleCommand(const char *cmd) {
  if (strcmp(cmd, "SKIDFX_INFO") == 0) {
    // "mac" is the STA MAC: the address ESP-NOW presses come from, which controllers link.
    Log.printf("\nSKIDFX_INFO {\"protocol\":1,\"product\":\"%s\",\"hardware\":\"%s\",\"firmware\":\"%s\",\"mac\":\"%s\"}\n",
                  PRODUCT_NAME, board->hardware, FW_VERSION, myMac);
    return;
  }
  if (strcmp(cmd, "bye") == 0) {   // computer stops reading: silent again until the next line
    Log.println("bye");
    logOn = false;
    return;
  }
  if (strcmp(cmd, "SKIDFX_UPDATE") == 0) {
    radioDown();
    lastInputMs = millis();
    if (pstate != PS_ACTIVE) setPowerState(PS_ACTIVE);
    updateShownAt = millis();
    goScreen(SCR_UPDATE);
    if (pstate == PS_ACTIVE) drawUpdating();   // show it before the programmer resets the chip
    Log.print("\nSKIDFX_UPDATE OK\n");
    return;
  }
  if (strcmp(cmd, "SKIDFX_STATE") == 0) { usbState(); return; }
  if (strcmp(cmd, "SKIDFX_CLEAR") == 0) { usbClear(); return; }
  if (strncmp(cmd, "SKIDFX_WIFI ", 12) == 0) { usbWifi("SKIDFX_WIFI", cmd + 12, false); return; }
  if (strncmp(cmd, "SKIDFX_HOMEWIFI ", 16) == 0) { usbWifi("SKIDFX_HOMEWIFI", cmd + 16, true); return; }
  if (strncmp(cmd, "SKIDFX_BUTTONS ", 15) == 0) { usbButtons(cmd + 15); return; }
  if (!cmd[0] || cmd[1]) return;   // only single-letter test commands below
  const char c = cmd[0];
  if (c == 'j') Log.print(buildRemoteJson());
  else if (c == 'i') printInfo();
  else if (c == 'p') toggleLights();
  else if (c == 's') runSync();
  else if (c == 'n') nextPage();
  else if (c >= '1' && c <= '8') triggerPreset(pages[pageIdx] * PER_PAGE + (c - '0'));
  else if (c == 'g') gpsWake();          // power tests
  else if (c == 'G') gpsToBackup();
  else if (c == 'b') {
    simBattery = !simBattery;
    readBattery();
    lastInputMs = millis();
    Log.printf("TEST: battery simulation %s\n", simBattery ? "ON (USB serial drops when it sleeps; BOOT wakes)" : "OFF");
    setStatus(simBattery ? "Test: battery mode" : "Test: USB mode", 3000);
  }
  else if (c == 'l') { if (screenLocked) unlockScreen(); else lockScreen(); }
  else if (c == 'u') openUpdates();
  else if (c == 'U') { if (otaState == OTA_AVAILABLE) otaInstall(); else Log.println("OTA: no update waiting (run u first)"); }
  else if (c == 'h') Log.println("u=check updates  U=install update  l=lock  i=info  j=remote.json  p=lights  n=page  1-8=preset  s=sync  g/G=GPS wake/sleep  b=battery sim  bye=stop logging");
}

// USB guard (same as SkidFx Sync). Seen on the remote: after a program opened
// and closed the port, the computer's writes time out because nothing drains the
// USB receive FIFO any more, and only a replug helped. If bytes sit in the FIFO
// while the driver's queue stays empty, read them here and switch the receive
// interrupt back on.
#if USB_RX_GUARD
static uint8_t rescueBuf[64];
static int rescueLen = 0, rescuePos = 0;
static void usbRxGuard() {
  static uint32_t pendingSince = 0;
  if (rescuePos < rescueLen) return;
  if (!usb_serial_jtag_ll_rxfifo_data_available() || Serial.available()) { pendingSince = 0; return; }
  if (!pendingSince) { pendingSince = millis() | 1; return; }
  if (millis() - pendingSince < 200) return;   // the interrupt normally drains it within microseconds
  pendingSince = 0;
  portDISABLE_INTERRUPTS();
  rescueLen = usb_serial_jtag_ll_read_rxfifo(rescueBuf, sizeof(rescueBuf));
  usb_serial_jtag_ll_clr_intsts_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
  usb_serial_jtag_ll_ena_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
  portENABLE_INTERRUPTS();
  rescuePos = 0;
  ++usbRescues;
}
static int serialAvail() { return (rescueLen - rescuePos) + Serial.available(); }
static int serialRead() { return rescuePos < rescueLen ? rescueBuf[rescuePos++] : Serial.read(); }
#else
static void usbRxGuard() {}
static int serialAvail() { return Serial.available(); }
static int serialRead() { return Serial.read(); }
#endif

static void pollSerial() {
  static char line[257];   // SKIDFX_WIFI / SKIDFX_HOMEWIFI need up to about 220
  static uint8_t used = 0;
  static bool overflow = false;
  usbRxGuard();
  while (serialAvail()) {
    const char c = serialRead();
    logOn = true;   // any line turns the log on (until "bye" or a restart; i = info)
    if (c == '\n') {
      if (!overflow) { line[used] = 0; handleCommand(line); }
      used = 0; overflow = false;
    } else if (c == '\r') {
      // CRLF: wait for the LF
    } else if (c >= 32 && c <= 126 && used < sizeof(line) - 1) {
      line[used++] = c;
    } else {
      overflow = true;   // junk or too long: drop this line
    }
  }
  if (screen == SCR_UPDATE && millis() - updateShownAt > UPDATE_HOLD_MS) goScreen(SCR_MAIN);
}

// ---------------------------- Power trimming -------------------------------
// The AXP2101 ships with DCDC1 (3.3 V main rail) and ALDO1 on; every other
// output is not connected and switched off here if it is on. ALDO1 is not on the schematic but the touch chip
// fails without it (tested), so both stay on. An earlier build switched
// ALDO1 off, and the AXP2101 remembers that while it has power, so turn it
// back on explicitly.
static void trimPmuRails() {
  const int dc = i2cRead8(AXP2101_SLAVE_ADDRESS, 0x80), ldo = i2cRead8(AXP2101_SLAVE_ADDRESS, 0x90),
            ldo2 = i2cRead8(AXP2101_SLAVE_ADDRESS, 0x91);
  if (dc >= 0 && ldo >= 0 && ldo2 >= 0) {
    railsDc = dc; railsLdo = ldo; railsLdo2 = ldo2;
    if ((dc & 0x01) && (dc & 0x1E)) i2cWrite8(AXP2101_SLAVE_ADDRESS, 0x80, dc & ~0x1E);   // DCDC2-5
    if (ldo & 0xFE) i2cWrite8(AXP2101_SLAVE_ADDRESS, 0x90, ldo & 0x01);                   // all but ALDO1
    if (ldo2 & 0x01) i2cWrite8(AXP2101_SLAVE_ADDRESS, 0x91, ldo2 & ~0x01);                // DLDO2
  }
  if (!pmu.isEnableALDO1()) { pmu.enableALDO1(); delay(20); Log.println("ALDO1 restored"); }
}

static bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static int i2cRead8(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

// Quectel LC76G I2C: commands to 0x50, reads from 0x54, payload to 0x58,
// 32-bit words little-endian, at least 10 ms between transfers.
//   1. write {0xAA510004, 4} to 0x50, read 4 bytes at 0x54 = free space
//   2. write {0xAA531000, n} to 0x50, then the n bytes to 0x58
static constexpr uint8_t GPS_CR = 0x50, GPS_R = 0x54, GPS_W = 0x58;

static bool gpsPresent() { Wire.beginTransmission(GPS_CR); return Wire.endTransmission() == 0; }

static bool gpsWord(uint32_t word, uint32_t len) {
  const uint8_t b[8] = {(uint8_t)word, (uint8_t)(word >> 8), (uint8_t)(word >> 16), (uint8_t)(word >> 24),
                        (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16), (uint8_t)(len >> 24)};
  delay(12);
  Wire.beginTransmission(GPS_CR); Wire.write(b, 8);
  return Wire.endTransmission() == 0;
}

static bool gpsSend(const char *sentence) {
  const uint32_t n = strlen(sentence);
  for (int t = 0; t < 5; ++t) {          // bounded: at most ~0.3 s
    if (!gpsWord(0xAA510004, 4)) continue;
    delay(12);
    if (Wire.requestFrom(GPS_R, (uint8_t)4) != 4) continue;
    uint32_t freeSpace = 0;
    for (int i = 0; i < 4; ++i) freeSpace |= (uint32_t)Wire.read() << (8 * i);
    if (freeSpace < n) continue;
    if (!gpsWord(0xAA531000, n)) continue;
    delay(12);
    Wire.beginTransmission(GPS_W); Wire.write((const uint8_t *)sentence, n);
    if (Wire.endTransmission() == 0) return true;
  }
  return false;
}

static bool i2cAck(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

// Never blocks or fails boot: no GPS (e.g. the C board) = return at once.
static void gpsToBackup() {
  if (!gpsPresent()) return;   // no GPS fitted, or already asleep
  // A memory chip at 0x50 usually also answers 0x52/0x53; the GPS does not.
  // Don't write GPS commands into something that isn't one.
  if (i2cAck(0x52) || i2cAck(0x53)) { Log.println("GPS: device at 0x50 is not the GPS, skipped"); return; }
  Wire.setClock(100000);       // the module's I2C example runs at 100 kHz
  bool sent = false;
  for (int t = 0; t < 3 && gpsPresent(); ++t) {
    sent |= gpsSend("$PAIR650,0*25\r\n");   // enter Backup mode
    delay(300);
  }
  Wire.setClock(400000);
  Log.printf("GPS: backup command %s, module %s\n", sent ? "sent" : "NOT sent",
                gpsPresent() ? "still awake" : "asleep");
}

// Test only (serial 'g'): wake the GPS from Backup mode by pulsing its
// reset line, TCA9554 P7 (GPS_RST, low = reset).
static void gpsWake() {
  const int cfg = i2cRead8(EXPANDER_ADDR, 0x03), out = i2cRead8(EXPANDER_ADDR, 0x01);
  if (cfg < 0 || out < 0) { Log.println("GPS: IO expander not found"); return; }
  i2cWrite8(EXPANDER_ADDR, 0x01, out & ~0x80);   // P7 low
  i2cWrite8(EXPANDER_ADDR, 0x03, cfg & ~0x80);   // P7 as output
  delay(50);
  i2cWrite8(EXPANDER_ADDR, 0x01, out | 0x80);    // release reset
  delay(10);
  i2cWrite8(EXPANDER_ADDR, 0x03, cfg | 0x80);    // back to input
  const uint32_t t0 = millis();
  while (!gpsPresent() && millis() - t0 < 3000) delay(50);
  Log.printf("GPS: %s\n", gpsPresent() ? "awake (read the meter now)" : "did not answer after reset");
}

// Chips this remote does not use.
static void quietIdleChips() {
  // PCF85063 RTC: stop its 32 kHz CLKOUT pin (COF = 111 in Control_2).
  const int c2 = i2cRead8(0x51, 0x01);
  if (c2 >= 0) i2cWrite8(0x51, 0x01, c2 | 0x07);
  // Speaker amp: PA_CTRL low = amp off (also pulled low on the board).
  pinMode(46, OUTPUT); digitalWrite(46, LOW);
  // Audio chips, never used: Espressif's suspend / stop sequences (esp_codec_dev).
  static const uint8_t DAC_OFF[][2] = {{0x32, 0x00}, {0x17, 0x00}, {0x0E, 0xFF}, {0x12, 0x02}, {0x14, 0x00},
                                       {0x0D, 0xFA}, {0x15, 0x00}, {0x02, 0x10}, {0x00, 0x00}, {0x00, 0x1F},
                                       {0x01, 0x30}, {0x01, 0x00}, {0x45, 0x00}, {0x0D, 0xFC}, {0x02, 0x00}};
  static const uint8_t MIC_OFF[][2] = {{0x47, 0xFF}, {0x48, 0xFF}, {0x49, 0xFF}, {0x4A, 0xFF}, {0x4B, 0xFF},
                                       {0x4C, 0xFF}, {0x40, 0xC0}, {0x01, 0x7F}, {0x06, 0x07}};
  bool dacOff = true, micOff = true;
  for (auto &w : DAC_OFF) dacOff = dacOff && i2cWrite8(0x18, w[0], w[1]);   // ES8311
  for (auto &w : MIC_OFF) micOff = micOff && i2cWrite8(0x40, w[0], w[1]);   // ES7210
  audioOff = (dacOff ? 1 : 0) | (micOff ? 2 : 0);
  // GPS module (-G board only): put it in Backup (RTC) mode. It stays there
  // until the board loses power, so later boots find nothing at 0x50.
  gpsToBackup();
  Log.printf("RTC CLKOUT %s\n", c2 >= 0 ? "off" : "not found");
}

// --------------------------------- Setup -----------------------------------
void setup() {
  const esp_sleep_wakeup_cause_t wakeCause = esp_sleep_get_wakeup_cause();
  const bool fromSleep = wakeCause == ESP_SLEEP_WAKEUP_EXT0 || wakeCause == ESP_SLEEP_WAKEUP_EXT1;
  bootWoke = wakeCause == ESP_SLEEP_WAKEUP_EXT0;
  pwrWoke = wakeCause == ESP_SLEEP_WAKEUP_EXT1;
  Serial.setTxBufferSize(4096);   // room for the start-up log, since prints never wait
  Serial.setRxBufferSize(17 * 1024);   // SKIDFX_BUTTONS sends up to 16 KB in one go; a full queue drops bytes
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);   // never wait on USB: a port left open but unread would stall each print
  // Loop watchdog: a program stuck for 60 s restarts the remote (USB comes back
  // with it). Long jobs (Wi-Fi sync, updates) feed it as they go.
  const esp_task_wdt_config_t wdt = {.timeout_ms = 60000, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&wdt);
  enableLoopWDT();
  if (!fromSleep) delay(300);
  Log.printf("\n=== SkidFx ESPNOW Remote v%s (%s) ===\n", FW_VERSION, fromSleep ? "wake" : "power on");
  pinMode(BOOT_BTN, INPUT_PULLUP);
  setCpuFrequencyMhz(CPU_ACTIVE_MHZ);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  detectBoard();
  holdResets(false);
  panel = new Arduino_CO5300(lcdBus, board->lcdRst, 0, SCREEN, SCREEN, 6, 0, 0, 0);
  if (!panel->begin()) { Log.println("ERROR: CO5300 init failed"); return; }
  panel->setBrightness(0);
  // The panel's memory holds random pixels at power-on. presentFrame() only
  // sends tiles that changed, so clear the panel to match the black shadow.
  panel->fillScreen(BLACK);
  if (!gfx->begin()) { Log.println("ERROR: PSRAM canvas failed (enable OPI PSRAM)"); return; }
  sentFrame = (uint16_t *)heap_caps_calloc(SCREEN * SCREEN, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!sentFrame) { Log.println("ERROR: PSRAM shadow failed"); return; }
  gfx->setTextWrap(false);

  // Splash.
  const uint32_t splashStart = millis();
  gfx->fillScreen(BLACK);
  drawLogo(CX, CY);
  presentFrame();
  panel->setBrightness(BRIGHTNESS);

  if (pmu.begin(Wire, AXP2101_SLAVE_ADDRESS, I2C_SDA, I2C_SCL)) trimPmuRails();
  touch.setPins(board->touchRst, TOUCH_IRQ);
  touchReady = touch.begin(Wire, CST92XX_SLAVE_ADDRESS, I2C_SDA, I2C_SCL);
  if (touchReady) {
    touch.setMaxCoordinates(SCREEN, SCREEN);
    touch.setMirrorXY(true, true);
  }
  Wire.setClock(400000);
  pinMode(TOUCH_IRQ, INPUT_PULLUP);

  pmuReady = pmu.begin(Wire, AXP2101_SLAVE_ADDRESS, I2C_SDA, I2C_SCL);
  if (pmuReady) {
    pmu.enableBattDetection();
    pmu.enableBattVoltageMeasure();
    pmu.enableGauge();
    // Measurements the remote never reads: off (USB is the VBUS status bit).
    // TS = battery thermistor input; the battery has none.
    pmu.disableVbusVoltageMeasure();
    pmu.disableSystemVoltageMeasure();
    pmu.disableTemperatureMeasure();
    pmu.disableTSPinMeasure();
    pmu.setPowerKeyPressOffTime(XPOWERS_POWEROFF_4S);
    pmu.disableIRQ(XPOWERS_AXP2101_ALL_IRQ);   // its alert pin is not read; held low it wastes current
    pmu.clearIrqStatus();
    setupCharger();
    notePower('R', (uint8_t)(esp_reset_reason() | esp_sleep_get_wakeup_cause() << 4));
    readBattery();
  }
  Wire.setClock(400000);

  imuReady = imu.begin(Wire, QMI8658_L_SLAVE_ADDRESS, I2C_SDA, I2C_SCL);
  if (imuReady) imu.powerDown();               // motion sensor not used: keep it asleep
  Wire.setClock(400000);
  quietIdleChips();
  Log.printf("touch %d, pmu %d, imu %d\n", touchReady, pmuReady, imuReady);
  moduleInfo();

  loadSettings();
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  uint8_t mac[6];
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  snprintf(myMac, sizeof(myMac), "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  // On a cold start, follow the controller if its channel changed.
  if (!fromSleep && wifiSsid[0]) {
    const int n = WiFi.scanNetworks();
    for (int i = 0; i < n; ++i)
      if (WiFi.SSID(i) == wifiSsid && WiFi.channel(i) != espChannel) {
        Log.printf("Channel moved %u -> %ld\n", espChannel, (long)WiFi.channel(i));
        espChannel = WiFi.channel(i);
        prefs.begin("wledremote", false);
        prefs.putUChar("chan", espChannel);
        prefs.end();
        break;
      }
    WiFi.scanDelete();
  }
  esp_wifi_stop();
  if (txSeq == 0 || !fromSleep) txSeq = esp_random();  // never repeat WLED's last sequence

  buildBrandArc();
  printInfo();
  if (synced && needResync) setStatus("Please re-sync", 8000);
  while (millis() - splashStart < SPLASH_MS) delay(10);
  while (digitalRead(BOOT_BTN) == LOW) delay(10);   // the wake press does nothing else
  lastInputMs = millis();
  pstate = PS_ACTIVE;
  if (!fromSleep) screenLocked = false;
  if (screenLocked) blindY = BLIND_CLOSED;     // woke by a press: show the locked screen, lit
  uiDirty = true;
}

void loop() {
  if (moduleRun()) return;   // module
  pollTx();
  radioIdleOff();
  pollTouch();
  pollBootButton();
  pollPwrButton();
  pollSerial();

  const uint32_t now = millis();
  static uint32_t lastBatt = 0, lastCable = 0;
  static bool wasUsb = onUsb;
  // Cable in or out: twice a second, and before every nap (USB stops during a nap,
  // so a computer could not connect).
  bool cableMoved = false;
  if (pmuReady && !simBattery && (pstate == PS_OFF || now - lastCable >= 500)) {
    lastCable = now;
    cableMoved = pmu.isVbusIn() != onUsb;
  }
  if (cableMoved || now - lastBatt > 10000) {
    lastBatt = now;
    const int oldPct = batteryPct; const bool oldUsb = onUsb, oldChg = charging, oldDone = chargeDone;
    readBattery();
    if (oldPct != batteryPct || oldUsb != onUsb || oldChg != charging || oldDone != chargeDone) uiDirty = true;
  }
  if (onUsb != wasUsb) {                      // screen on at full brightness, idle time starts over
    wasUsb = onUsb;
    notePower(onUsb ? 'U' : 'X', 0);
    lastBatt = now - 8000;                    // the charger needs a moment: read it again in 2 s
    lastInputMs = now;
    setPowerState(PS_ACTIVE);
  }

  // Power state machine.
  const uint32_t idle = now - lastInputMs;
  if (pstate == PS_ACTIVE && idle > (onUsb ? DIM_AFTER_USB_MS : DIM_AFTER_MS)) setPowerState(PS_DIM);
  if (pstate == PS_DIM && idle > OFF_AFTER_MS && !onUsb) setPowerState(PS_OFF);   // on USB: stay dimmed
  const uint32_t still = now - lastInputMs;
  if (pstate == PS_OFF && !onUsb && still > SLEEP_AFTER_MS) goDeepSleep();

  static bool timedOn = false;
  const bool timed = now < flashUntil || now < statusUntil;
  if (timedOn && !timed) uiDirty = true;
  timedOn = timed;

  stepBlindAnim();
  // Lit and nothing to draw: idle slowly; full speed only while drawing (and
  // for the whole blind animation). OTA / update screens keep their speed.
  // Waits 0.5 s after the last draw so steady redraws (hold ring) don't flip it.
  static uint32_t lastDrawMs = 0;
  const bool keepSpeed = screen == SCR_OTA || screen == SCR_UPDATE;
  if (uiDirty && pstate != PS_OFF) {
    if (pstate == PS_ACTIVE && getCpuFrequencyMhz() != CPU_ACTIVE_MHZ) setCpuFrequencyMhz(CPU_ACTIVE_MHZ);
    lastDrawMs = now;
    uiDirty = false;
    switch (screen) {
      case SCR_MAIN: drawMain(); break;
      case SCR_MENU: drawMenu(); break;
      case SCR_NETS: drawNets(); break;
      case SCR_KEYS: drawKeys(); break;
      case SCR_PIN: drawPinPad(); break;
      case SCR_ABOUT: drawAbout(); break;
      case SCR_TIMES: drawTimes(); break;
      case SCR_CONFIRM: drawConfirm(); break;
      case SCR_POWEROFF: drawPowerOff(); break;
      case SCR_UPDATE: drawUpdating(); break;
      case SCR_OTA: drawOta(); break;
      case SCR_SLOTS: drawSlots(); break;
    }
  }
  if (pstate == PS_ACTIVE && !uiDirty && !blindAnim && !keepSpeed && now - lastDrawMs > 500 &&
      getCpuFrequencyMhz() != CPU_IDLE_MHZ)
    setCpuFrequencyMhz(CPU_IDLE_MHZ);

  if (pstate == PS_OFF && !onUsb && !fingerDown) lightNap();
  else delay(pstate == PS_ACTIVE ? 2 : 20);
}
