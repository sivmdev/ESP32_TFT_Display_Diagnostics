/*
 * ESP32 + LVGL v8.3.x Display, Touch & CPU Diagnostic Suite
 * Resolution: 320 x 240 (2.8" TFT 240x320xRGB v1.1 + HR2046/XPT2046 Touch)
 *
 * Pin Plan (Shared VSPI Bus, Separate CS Pins):
 *   Display_CS     = GPIO 5
 *   Display_DC/DS  = GPIO 2
 *   Display_RST    = GPIO 4
 *   Touch_CS       = GPIO 27
 *   Backlight_Disp = GPIO 25
 *   MOSI           = GPIO 23
 *   MISO           = GPIO 19
 *   SCK            = GPIO 18
 *
 * Required libraries:
 *   1. LVGL v8.3.11
 *   2. Adafruit GFX Library
 *   3. Adafruit ILI9341
 *   4. XPT2046_Touchscreen (Paul Stoffregen)
 *
 * This corrected sketch is intentionally configured for Adafruit_ILI9341.
 */
#define USE_ADAFRUIT_DRIVER 1
#define ADAFRUIT_SPI_HZ     8000000   // Start conservatively; increase after stable testing

#include <Arduino.h>
#include <SPI.h>
#include <lvgl.h>
#include <XPT2046_Touchscreen.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#if USE_ADAFRUIT_DRIVER
  #include <Adafruit_GFX.h>
  #include <Adafruit_ILI9341.h>
  // This particular TFT displays RGB565 values with R/B exchanged.
  // These values are used only for direct Adafruit drawing operations.
  #define COL_BLACK   0x0000
  #define COL_RED     0x001F
  #define COL_GREEN   0x07E0
  #define COL_BLUE    0xF800
  #define COL_YELLOW  0x07FF
  #define COL_CYAN    0xFFE0
  #define COL_WHITE   0xFFFF
#else
  #include <TFT_eSPI.h>
  #define COL_BLACK   TFT_BLACK
  #define COL_RED     TFT_RED
  #define COL_GREEN   TFT_GREEN
  #define COL_BLUE    TFT_BLUE
  #define COL_YELLOW  TFT_YELLOW
  #define COL_CYAN    TFT_CYAN
  #define COL_WHITE   TFT_WHITE
#endif

// ---------------- Pin Definitions ----------------
#define DISPLAY_CS     5
#define DISPLAY_DC     2
#define DISPLAY_RST    4
#define TOUCH_CS       27
#define BACKLIGHT_PIN  25

#define SPI_MOSI       23
#define SPI_MISO       19
#define SPI_SCK        18

// ---------------- Display & Touch Config ----------------
#define SCREEN_W       320
#define SCREEN_H       240
#define TFT_ROTATION   0      // Adafruit ILI9341: rotation 1 = landscape 320x240
#define TOUCH_ROTATION 1      // Keep touch rotation aligned with TFT_ROTATION
#define TOUCH_Z_MIN    300    // Start near the XPT2046 library's pressure threshold

#if LV_COLOR_DEPTH != 16
  #error "This sketch requires LV_COLOR_DEPTH == 16 (RGB565) in lv_conf.h"
#endif

// ---------------- User's BGR565 Color Table (Reference) ----------------
#define BGR_BLACK       0x0000
#define BGR_NAVY        0x7800
#define BGR_DARKGREEN   0x03E0
#define BGR_DARKCYAN    0x7BE0
#define BGR_MAROON      0x000F
#define BGR_PURPLE      0x780F
#define BGR_OLIVE       0x03EF
#define BGR_LIGHTGREY   0xC618
#define BGR_DARKGREY    0x7BEF
#define BGR_BLUE        0xF800
#define BGR_GREEN       0x07E0
#define BGR_CYAN        0xFFE0
#define BGR_RED         0x001F
#define BGR_MAGENTA     0xF81F
#define BGR_YELLOW      0x07FF
#define BGR_WHITE       0xFFFF
#define BGR_ORANGE      0x053F
#define BGR_GREENYELLOW 0x2FF5
#define BGR_PINK        0xC41F

// ---------------- App / Screen State Machine ----------------
enum ScreenId : int8_t {
  SCR_NONE = -1,
  SCR_MENU = 0,
  SCR_GRID,
  SCR_COLORS,
  SCR_GUI,
  SCR_FPS,
  SCR_CPU,
  SCR_TOUCH_PAD
};

// Convert user's BGR565 constant to standard RGB565 for LVGL color objects
static inline lv_color_t lvFromBgr565(uint16_t bgr) {
  uint16_t rgb = ((bgr & 0x001F) << 11) | (bgr & 0x07E0) | ((bgr & 0xF800) >> 11);
  lv_color_t c;
  c.full = rgb;
  return c;
}

// ---------------- Drivers & LVGL Buffers ----------------
#if USE_ADAFRUIT_DRIVER
  Adafruit_ILI9341 tft = Adafruit_ILI9341(DISPLAY_CS, DISPLAY_DC, DISPLAY_RST);
#else
  TFT_eSPI tft = TFT_eSPI();
#endif
XPT2046_Touchscreen ts(TOUCH_CS);

#define DRAW_BUF_LINES 20
#define DRAW_BUF_PIXELS (SCREEN_W * DRAW_BUF_LINES)

static lv_disp_draw_buf_t drawBuf;
static lv_color_t lvBuf[DRAW_BUF_PIXELS];
// Separate transmit buffer: do NOT modify LVGL's own draw buffer in-place.
static uint16_t spiPixelBuf[DRAW_BUF_PIXELS];
static lv_disp_drv_t dispDrv;
static lv_indev_drv_t indevDrv;

static ScreenId currentScreen = SCR_MENU;
static ScreenId pendingScreen = SCR_NONE;
static lv_timer_t* activeTimer = nullptr;

// Runtime color diagnostics flags
// With Adafruit_ILI9341 on this BGR panel, swap R<->B so LVGL RGB565 colors render accurately
static bool swapRedBlueInFlush = (USE_ADAFRUIT_DRIVER == 1);
static bool displayInverted    = false;

// Live touch calibration (2-point linear interpolation)
// This panel reports both raw axes in the opposite direction to screen X/Y.
// These are starting estimates only; run Option 6 -> Calib for accurate endpoints.
// Top-left raw point is high; bottom-right raw point is low.
static int32_t calRawX1 = 3800, calRawY1 = 3750;
static int32_t calRawX2 = 300,  calRawY2 = 320;
static constexpr int16_t CAL_X1 = 20,  CAL_Y1 = 20;
static constexpr int16_t CAL_X2 = 300, CAL_Y2 = 220;

// Touch telemetry
static int32_t  lastRawX = 0, lastRawY = 0, lastRawZ = 0;
static int16_t  lastMapX = 0, lastMapY = 0;
static uint32_t lastTouchSampleMs = 0;
static uint32_t lastTouchDtMs     = 0;
static bool     touchActiveNow    = false;

// Flush timing telemetry (for FPS screen)
static uint32_t flushCountWindow  = 0;
static uint32_t flushTimeUsWindow = 0;
static uint32_t flushBytesWindow  = 0;

// ---------------- Grid Test State (8x6 = 48 Squares) ----------------
static constexpr uint8_t GRID_COLS = 8;
static constexpr uint8_t GRID_ROWS = 6;
static constexpr uint8_t GRID_TOTAL = GRID_COLS * GRID_ROWS;
static lv_obj_t* gridTiles[GRID_ROWS][GRID_COLS];
static bool      gridFilled[GRID_ROWS][GRID_COLS];
static uint8_t   gridDoneCount = 0;
static lv_obj_t* gridStatusLbl = nullptr;
static lv_obj_t* gridCompleteBanner = nullptr;

// ---------------- GUI Test Widgets ----------------
static lv_obj_t* guiArc = nullptr;
static lv_obj_t* guiBar = nullptr;
static lv_obj_t* guiValLbl = nullptr;
static lv_obj_t* guiSwitchLbl = nullptr;

// ---------------- FPS Test Widgets ----------------
static lv_obj_t* fpsMoveBox   = nullptr;
static lv_obj_t* fpsArc       = nullptr;
static lv_obj_t* fpsStatsLbl  = nullptr;
static lv_obj_t* fpsFillLbl   = nullptr;
static int16_t   fpsBoxX      = 10;
static int8_t    fpsBoxDir    = 5;
static uint16_t  fpsArcVal    = 0;
static uint32_t  fpsFrameCnt  = 0;
static uint32_t  fpsLastMs    = 0;

// ---------------- CPU Test Widgets ----------------
static lv_obj_t* cpuInfoLbl   = nullptr;
static lv_obj_t* cpuResultLbl = nullptr;

// ---------------- Touch Pad Test Widgets ----------------
static lv_obj_t* padAreaObj   = nullptr;
static lv_obj_t* padInfoLbl   = nullptr;
static int16_t   padPrevX     = -1;
static int16_t   padPrevY     = -1;
static constexpr int16_t PAD_X = 8;
static constexpr int16_t PAD_Y = 34;
static constexpr int16_t PAD_W = 304;
static constexpr int16_t PAD_H = 148;

// ---------------- Touch Filtering & Mapping ----------------
static int16_t median3(int16_t a, int16_t b, int16_t c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

static void mapRawToScreen(int32_t rx, int32_t ry, int16_t& sx, int16_t& sy) {
  // dx/dy may be negative: that is valid and correct for mirrored raw axes.
  int32_t dx = calRawX2 - calRawX1;
  int32_t dy = calRawY2 - calRawY1;
  if (dx == 0) dx = 1;
  if (dy == 0) dy = 1;

  int32_t mx = CAL_X1 + ((rx - calRawX1) * (CAL_X2 - CAL_X1)) / dx;
  int32_t my = CAL_Y1 + ((ry - calRawY1) * (CAL_Y2 - CAL_Y1)) / dy;

  sx = (int16_t)constrain(mx, 0, SCREEN_W - 1);
  sy = (int16_t)constrain(my, 0, SCREEN_H - 1);
}

static bool readFilteredTouch(TS_Point& out) {
  if (!ts.touched()) return false;

  int16_t xs[3], ys[3], zs[3];
  uint8_t valid = 0;
  for (uint8_t i = 0; i < 3; i++) {
    TS_Point p = ts.getPoint();
    if (p.z >= TOUCH_Z_MIN) {
      xs[valid] = p.x;
      ys[valid] = p.y;
      zs[valid] = p.z;
      valid++;
    }
    // XPT2046_Touchscreen caches samples for ~3 ms; wait longer to obtain
    // genuinely new samples instead of reading the same cached point.
    if (i < 2) delay(4);
  }
  if (valid < 2) return false;

  if (valid == 2) {
    out.x = (xs[0] + xs[1]) / 2;
    out.y = (ys[0] + ys[1]) / 2;
    out.z = (zs[0] + zs[1]) / 2;
  } else {
    out.x = median3(xs[0], xs[1], xs[2]);
    out.y = median3(ys[0], ys[1], ys[2]);
    out.z = median3(zs[0], zs[1], zs[2]);
  }
  return true;
}

// ---------------- LVGL Display & Touch Callbacks ----------------
void my_disp_flush(lv_disp_drv_t* disp, const lv_area_t* area, lv_color_t* color_p) {
  // LVGL v8.3 calls this with a rectangular region packed linearly in color_p.
  const int32_t w = (int32_t)area->x2 - (int32_t)area->x1 + 1;
  const int32_t h = (int32_t)area->y2 - (int32_t)area->y1 + 1;

  if (w <= 0 || h <= 0 ||
      area->x1 < 0 || area->y1 < 0 ||
      area->x2 >= SCREEN_W || area->y2 >= SCREEN_H) {
    lv_disp_flush_ready(disp);
    return;
  }

  const uint32_t count = (uint32_t)w * (uint32_t)h;
  if (count > DRAW_BUF_PIXELS) {
    Serial.printf("LVGL flush too large: %lu pixels\n", (unsigned long)count);
    lv_disp_flush_ready(disp);
    return;
  }

  const uint32_t t0 = micros();

  // Convert LVGL RGB565 to this panel's required BGR565 in a separate buffer.
  // lv_color_t is 16-bit here because LV_COLOR_DEPTH is checked above.
  for (uint32_t i = 0; i < count; i++) {
    uint16_t c = color_p[i].full;
    if (swapRedBlueInFlush) {
      c = (uint16_t)(((c & 0x001F) << 11) |
                     (c & 0x07E0)       |
                     ((c & 0xF800) >> 11));
    }
    spiPixelBuf[i] = c;
  }

  tft.startWrite();
  tft.setAddrWindow((int16_t)area->x1, (int16_t)area->y1,
                    (uint16_t)w, (uint16_t)h);
#if USE_ADAFRUIT_DRIVER
  // bigEndian=false: input is a native-endian uint16_t RGB565/BGR565 array.
  tft.writePixels(spiPixelBuf, count, true, false);
#else
  tft.pushColors(spiPixelBuf, count, true);
#endif
  tft.endWrite();

  const uint32_t dtUs = micros() - t0;
  flushCountWindow++;
  flushTimeUsWindow += dtUs;
  flushBytesWindow += count * 2U;

  // This sketch uses blocking SPI writes, so the buffer is free now.
  lv_disp_flush_ready(disp);
}

void my_touchpad_read(lv_indev_drv_t* indev_driver, lv_indev_data_t* data) {
  (void)indev_driver;
  TS_Point p;
  uint32_t nowMs = millis();
  data->continue_reading = false;
  data->point.x = lastMapX;
  data->point.y = lastMapY;

  if (readFilteredTouch(p)) {
    int16_t sx = 0, sy = 0;
    mapRawToScreen(p.x, p.y, sx, sy);

    lastRawX = p.x;
    lastRawY = p.y;
    lastRawZ = p.z;
    lastMapX = sx;
    lastMapY = sy;

    if (touchActiveNow) {
      lastTouchDtMs = nowMs - lastTouchSampleMs;
    } else {
      lastTouchDtMs = 0;
    }
    lastTouchSampleMs = nowMs;
    touchActiveNow = true;

    data->point.x = sx;
    data->point.y = sy;
    data->state   = LV_INDEV_STATE_PR;
  } else {
    touchActiveNow = false;
    data->state = LV_INDEV_STATE_REL;
  }
}

// ---------------- Navigation Helper ----------------
static void requestScreen(ScreenId scr) {
  pendingScreen = scr;
}

static void onBackBtn(lv_event_t* e) {
  (void)e;
  requestScreen(SCR_MENU);
}

static lv_obj_t* createTopBar(lv_obj_t* parent, const char* title, bool showBack) {
  lv_obj_t* bar = lv_obj_create(parent);
  lv_obj_set_size(bar, SCREEN_W, 28);
  lv_obj_set_pos(bar, 0, 0);
  lv_obj_set_style_radius(bar, 0, 0);
  lv_obj_set_style_pad_all(bar, 2, 0);
  lv_obj_set_style_border_width(bar, 0, 0);
  lv_obj_set_style_bg_color(bar, lv_color_hex(0x162238), 0);
  lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* lbl = lv_label_create(bar);
  lv_label_set_text(lbl, title);
  lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
  lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 6, 0);

  if (showBack) {
    lv_obj_t* btn = lv_btn_create(bar);
    lv_obj_set_size(btn, 58, 22);
    lv_obj_align(btn, LV_ALIGN_RIGHT_MID, -4, 0);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0xC0392B), 0);
    lv_obj_add_event_cb(btn, onBackBtn, LV_EVENT_CLICKED, nullptr);

    lv_obj_t* bl = lv_label_create(btn);
    lv_label_set_text(bl, "< Menu");
    lv_obj_center(bl);
  }
  return bar;
}

// =====================================================================
// SCREEN 0: MAIN MENU (6 Diagnostic Options)
// =====================================================================
static void onMenuBtnClick(lv_event_t* e) {
  ScreenId target = (ScreenId)(intptr_t)lv_event_get_user_data(e);
  requestScreen(target);
}

static void buildMenuScreen() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x0E1117), 0);

  createTopBar(scr, "ESP32 LVGL Diagnostics", false);

  struct MenuItem {
    const char* title;
    const char* sub;
    ScreenId    id;
    uint32_t    color;
  };

  const MenuItem items[6] = {
    { "1. Yellow->Blue", "48-Tile Touch Grid", SCR_GRID,      0xD4A017 },
    { "2. Colors & BGR", "19 Colors + Grads",  SCR_COLORS,    0x1F6FEB },
    { "3. GUI Widgets",  "Arc/Slider/Spinner", SCR_GUI,       0x2EA043 },
    { "4. FPS & Refresh","LVGL + SPI Speed",   SCR_FPS,       0x8957E5 },
    { "5. ESP32 CPU",    "MHz / Heap / Bench", SCR_CPU,       0xDA3633 },
    { "6. Touch & Cal",  "Draw Pad + 2-Pt",    SCR_TOUCH_PAD, 0x0E8A9D }
  };

  const int16_t colW = 148;
  const int16_t rowH = 60;
  const int16_t gapX = 8;
  const int16_t gapY = 7;
  const int16_t startX = 8;
  const int16_t startY = 34;

  for (uint8_t i = 0; i < 6; i++) {
    uint8_t col = i % 2;
    uint8_t row = i / 2;

    lv_obj_t* btn = lv_btn_create(scr);
    lv_obj_set_size(btn, colW, rowH);
    lv_obj_set_pos(btn, startX + col * (colW + gapX), startY + row * (rowH + gapY));
    lv_obj_set_style_bg_color(btn, lv_color_hex(items[i].color), 0);
    lv_obj_set_style_radius(btn, 8, 0);
    lv_obj_add_event_cb(btn, onMenuBtnClick, LV_EVENT_CLICKED, (void*)(intptr_t)items[i].id);

    lv_obj_t* tLbl = lv_label_create(btn);
    lv_label_set_text(tLbl, items[i].title);
    lv_obj_set_style_text_color(tLbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(tLbl, LV_ALIGN_TOP_LEFT, 2, 4);

    lv_obj_t* sLbl = lv_label_create(btn);
    lv_label_set_text(sLbl, items[i].sub);
    lv_obj_set_style_text_color(sLbl, lv_color_hex(0xEAECEE), 0);
    lv_obj_align(sLbl, LV_ALIGN_BOTTOM_LEFT, 2, -2);
  }
}

// =====================================================================
// OPTION 1: YELLOW -> BLUE TOUCH GRID (Fills Screen Blue When Complete)
// =====================================================================
static void resetGridState() {
  gridDoneCount = 0;
  for (uint8_t r = 0; r < GRID_ROWS; r++) {
    for (uint8_t c = 0; c < GRID_COLS; c++) {
      gridFilled[r][c] = false;
      lv_obj_set_style_bg_color(gridTiles[r][c], lv_color_hex(0xFFD700), 0); // Yellow
      lv_obj_set_style_border_width(gridTiles[r][c], 1, 0);
    }
  }
  if (gridCompleteBanner) {
    lv_obj_add_flag(gridCompleteBanner, LV_OBJ_FLAG_HIDDEN);
  }
  if (gridStatusLbl) {
    lv_label_set_text_fmt(gridStatusLbl, "Yellow->Blue: 0/%d", GRID_TOTAL);
  }
}

static void onGridResetClick(lv_event_t* e) {
  (void)e;
  resetGridState();
}

static void onGridContainerTouch(lv_event_t* e) {
  lv_obj_t* cont = lv_event_get_target(e);
  lv_indev_t* indev = lv_indev_get_act();
  if (!indev) return;

  lv_point_t pt;
  lv_indev_get_point(indev, &pt);

  lv_area_t coords;
  lv_obj_get_coords(cont, &coords);

  int32_t relX = pt.x - coords.x1;
  int32_t relY = pt.y - coords.y1;
  int32_t contW = coords.x2 - coords.x1 + 1;
  int32_t contH = coords.y2 - coords.y1 + 1;

  if (relX < 0 || relX >= contW || relY < 0 || relY >= contH) return;

  int32_t col = (relX * GRID_COLS) / contW;
  int32_t row = (relY * GRID_ROWS) / contH;
  if (col < 0 || col >= GRID_COLS || row < 0 || row >= GRID_ROWS) return;

  if (!gridFilled[row][col]) {
    gridFilled[row][col] = true;
    gridDoneCount++;
    lv_obj_set_style_bg_color(gridTiles[row][col], lv_color_hex(0x0066FF), 0); // Blue

    if (gridDoneCount >= GRID_TOTAL) {
      // Remove borders so the entire grid fills solidly with blue
      for (uint8_t r = 0; r < GRID_ROWS; r++) {
        for (uint8_t c = 0; c < GRID_COLS; c++) {
          lv_obj_set_style_border_width(gridTiles[r][c], 0, 0);
        }
      }
      lv_label_set_text_fmt(gridStatusLbl, "ALL %d/%d BLUE!", GRID_TOTAL, GRID_TOTAL);
      lv_obj_clear_flag(gridCompleteBanner, LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_label_set_text_fmt(gridStatusLbl, "Yellow->Blue: %d/%d", gridDoneCount, GRID_TOTAL);
    }
  }
}

static void buildGridScreen() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), 0);

  lv_obj_t* bar = createTopBar(scr, "", true);
  gridStatusLbl = lv_label_create(bar);
  lv_obj_set_style_text_color(gridStatusLbl, lv_color_hex(0xFFD700), 0);
  lv_obj_align(gridStatusLbl, LV_ALIGN_LEFT_MID, 4, 0);

  lv_obj_t* rstBtn = lv_btn_create(bar);
  lv_obj_set_size(rstBtn, 56, 22);
  lv_obj_align(rstBtn, LV_ALIGN_RIGHT_MID, -68, 0);
  lv_obj_set_style_bg_color(rstBtn, lv_color_hex(0x2E86C1), 0);
  lv_obj_add_event_cb(rstBtn, onGridResetClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* rl = lv_label_create(rstBtn);
  lv_label_set_text(rl, "Reset");
  lv_obj_center(rl);

  // Full grid area below top bar (320 x 212)
  lv_obj_t* cont = lv_obj_create(scr);
  lv_obj_set_size(cont, SCREEN_W, SCREEN_H - 28);
  lv_obj_set_pos(cont, 0, 28);
  lv_obj_set_style_pad_all(cont, 0, 0);
  lv_obj_set_style_border_width(cont, 0, 0);
  lv_obj_set_style_radius(cont, 0, 0);
  lv_obj_set_style_bg_color(cont, lv_color_hex(0x0066FF), 0);
  lv_obj_clear_flag(cont, LV_OBJ_FLAG_SCROLLABLE);

  // Single event handler on container allows smooth dragging across squares!
  lv_obj_add_event_cb(cont, onGridContainerTouch, LV_EVENT_PRESSED, nullptr);
  lv_obj_add_event_cb(cont, onGridContainerTouch, LV_EVENT_PRESSING, nullptr);

  int16_t cellW = SCREEN_W / GRID_COLS;         // 320 / 8 = 40 px
  int16_t cellH = (SCREEN_H - 28) / GRID_ROWS;  // 212 / 6 = 35 px

  for (uint8_t r = 0; r < GRID_ROWS; r++) {
    int16_t y = r * cellH;
    int16_t h = (r == GRID_ROWS - 1) ? ((SCREEN_H - 28) - y) : cellH;
    for (uint8_t c = 0; c < GRID_COLS; c++) {
      int16_t x = c * cellW;
      int16_t w = (c == GRID_COLS - 1) ? (SCREEN_W - x) : cellW;

      lv_obj_t* tile = lv_obj_create(cont);
      lv_obj_set_size(tile, w, h);
      lv_obj_set_pos(tile, x, y);
      lv_obj_set_style_radius(tile, 0, 0);
      lv_obj_set_style_border_color(tile, lv_color_hex(0x1B2631), 0);
      lv_obj_set_style_border_width(tile, 1, 0);
      lv_obj_set_style_bg_color(tile, lv_color_hex(0xFFD700), 0);
      lv_obj_clear_flag(tile, LV_OBJ_FLAG_CLICKABLE); // Let parent container track drags
      lv_obj_clear_flag(tile, LV_OBJ_FLAG_SCROLLABLE);
      gridTiles[r][c] = tile;
    }
  }

  // Completion banner (hidden until all 48 squares are blue)
  gridCompleteBanner = lv_obj_create(cont);
  lv_obj_set_size(gridCompleteBanner, 220, 74);
  lv_obj_center(gridCompleteBanner);
  lv_obj_set_style_bg_color(gridCompleteBanner, lv_color_hex(0x0B2545), 0);
  lv_obj_set_style_border_color(gridCompleteBanner, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_style_border_width(gridCompleteBanner, 2, 0);

  lv_obj_t* doneLbl = lv_label_create(gridCompleteBanner);
  lv_label_set_text(doneLbl, "100% SCREEN BLUE!\nTap Reset to test again");
  lv_obj_set_style_text_align(doneLbl, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_color(doneLbl, lv_color_hex(0xFFFFFF), 0);
  lv_obj_center(doneLbl);

  resetGridState();
}

// =====================================================================
// OPTION 2: DISPLAY COLORS, GRADIENTS & BGR ORDER CHECK
// =====================================================================
static void onSwapRBClick(lv_event_t* e) {
  (void)e;
  swapRedBlueInFlush = !swapRedBlueInFlush;
  lv_obj_invalidate(lv_scr_act());
}

static void onInvertClick(lv_event_t* e) {
  (void)e;
  displayInverted = !displayInverted;
  tft.invertDisplay(displayInverted);
}

static void buildColorsScreen() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x111111), 0);

  lv_obj_t* bar = createTopBar(scr, "Colors & Gradients", true);

  lv_obj_t* rbBtn = lv_btn_create(bar);
  lv_obj_set_size(rbBtn, 56, 22);
  lv_obj_align(rbBtn, LV_ALIGN_RIGHT_MID, -124, 0);
  lv_obj_set_style_bg_color(rbBtn, lv_color_hex(0x1F6FEB), 0);
  lv_obj_add_event_cb(rbBtn, onSwapRBClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* rbl = lv_label_create(rbBtn);
  lv_label_set_text(rbl, "R<->B");
  lv_obj_center(rbl);

  lv_obj_t* invBtn = lv_btn_create(bar);
  lv_obj_set_size(invBtn, 52, 22);
  lv_obj_align(invBtn, LV_ALIGN_RIGHT_MID, -68, 0);
  lv_obj_set_style_bg_color(invBtn, lv_color_hex(0x6E7681), 0);
  lv_obj_add_event_cb(invBtn, onInvertClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* invl = lv_label_create(invBtn);
  lv_label_set_text(invl, "Invrt");
  lv_obj_center(invl);

  struct ColorSwatch {
    const char* name;
    uint16_t    bgr565;
    bool        darkText;
  };

  // All 19 colors from user's exact #define table
  const ColorSwatch swatches[19] = {
    { "BLACK",   BGR_BLACK,       false },
    { "NAVY",    BGR_NAVY,        false },
    { "DKGRN",   BGR_DARKGREEN,   false },
    { "DKCYN",   BGR_DARKCYAN,    false },
    { "MAROON",  BGR_MAROON,      false },
    { "PURPLE",  BGR_PURPLE,      false },
    { "OLIVE",   BGR_OLIVE,       false },
    { "LTGRY",   BGR_LIGHTGREY,   true  },
    { "DKGRY",   BGR_DARKGREY,    false },
    { "BLUE",    BGR_BLUE,        false },
    { "GREEN",   BGR_GREEN,       true  },
    { "CYAN",    BGR_CYAN,        true  },
    { "RED",     BGR_RED,         false },
    { "MAGENTA", BGR_MAGENTA,     false },
    { "YELLOW",  BGR_YELLOW,      true  },
    { "WHITE",   BGR_WHITE,       true  },
    { "ORANGE",  BGR_ORANGE,      true  },
    { "GRNYEL",  BGR_GREENYELLOW, true  },
    { "PINK",    BGR_PINK,        true  }
  };

  // 5 columns x 4 rows for the 19 swatches
  const int16_t swW = 60;
  const int16_t swH = 30;
  for (uint8_t i = 0; i < 19; i++) {
    uint8_t c = i % 5;
    uint8_t r = i / 5;
    lv_obj_t* box = lv_obj_create(scr);
    lv_obj_set_size(box, swW, swH);
    lv_obj_set_pos(box, 6 + c * 62, 34 + r * 33);
    lv_obj_set_style_radius(box, 4, 0);
    lv_obj_set_style_border_width(box, 1, 0);
    lv_obj_set_style_border_color(box, lv_color_hex(0x444444), 0);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_set_style_bg_color(box, lvFromBgr565(swatches[i].bgr565), 0);
    lv_obj_clear_flag(box, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* lbl = lv_label_create(box);
    lv_label_set_text(lbl, swatches[i].name);
    lv_obj_set_style_text_color(lbl, swatches[i].darkText ? lv_color_hex(0x000000) : lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(lbl);
  }

  // RGB & Grayscale gradient bars at bottom to test 16-bit banding
  const uint32_t gradEnd[4] = { 0xFF0000, 0x00FF00, 0x0000FF, 0xFFFFFF };
  for (uint8_t g = 0; g < 4; g++) {
    lv_obj_t* barObj = lv_obj_create(scr);
    lv_obj_set_size(barObj, 308, 15);
    lv_obj_set_pos(barObj, 6, 170 + g * 17);
    lv_obj_set_style_radius(barObj, 2, 0);
    lv_obj_set_style_border_width(barObj, 0, 0);
    lv_obj_set_style_bg_color(barObj, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_grad_color(barObj, lv_color_hex(gradEnd[g]), 0);
    lv_obj_set_style_bg_grad_dir(barObj, LV_GRAD_DIR_HOR, 0);
  }
}

// =====================================================================
// OPTION 3: LVGL GUI RENDERING & WIDGET SHOWCASE
// =====================================================================
static void onGuiSliderChanged(lv_event_t* e) {
  lv_obj_t* slider = lv_event_get_target(e);
  int32_t val = lv_slider_get_value(slider);
  lv_arc_set_value(guiArc, val);
  lv_bar_set_value(guiBar, val, LV_ANIM_OFF);
  lv_label_set_text_fmt(guiValLbl, "Vol: %ld%%", (long)val);
}

static void onGuiSwitchChanged(lv_event_t* e) {
  lv_obj_t* sw = lv_event_get_target(e);
  bool on = lv_obj_has_state(sw, LV_STATE_CHECKED);
  lv_label_set_text(guiSwitchLbl, on ? "EQ: ON" : "EQ: OFF");
}

static void buildGuiScreen() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x101820), 0);

  createTopBar(scr, "LVGL GUI Rendering", true);

  // Arc Gauge (left)
  guiArc = lv_arc_create(scr);
  lv_obj_set_size(guiArc, 108, 108);
  lv_obj_set_pos(guiArc, 14, 38);
  lv_arc_set_range(guiArc, 0, 100);
  lv_arc_set_value(guiArc, 65);
  lv_obj_clear_flag(guiArc, LV_OBJ_FLAG_CLICKABLE);

  guiValLbl = lv_label_create(guiArc);
  lv_label_set_text(guiValLbl, "Vol: 65%");
  lv_obj_set_style_text_color(guiValLbl, lv_color_hex(0xFFFFFF), 0);
  lv_obj_center(guiValLbl);

  // Spinner (top right) - smooth curved anti-aliased animation
  lv_obj_t* spinner = lv_spinner_create(scr, 1200, 60);
  lv_obj_set_size(spinner, 54, 54);
  lv_obj_set_pos(spinner, 250, 38);

  // Switch + Checkbox (middle right)
  lv_obj_t* sw = lv_switch_create(scr);
  lv_obj_set_pos(sw, 140, 42);
  lv_obj_add_state(sw, LV_STATE_CHECKED);
  lv_obj_add_event_cb(sw, onGuiSwitchChanged, LV_EVENT_VALUE_CHANGED, nullptr);

  guiSwitchLbl = lv_label_create(scr);
  lv_label_set_text(guiSwitchLbl, "EQ: ON");
  lv_obj_set_style_text_color(guiSwitchLbl, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_pos(guiSwitchLbl, 140, 76);

  lv_obj_t* cb = lv_checkbox_create(scr);
  lv_checkbox_set_text(cb, "Bass Boost");
  lv_obj_set_style_text_color(cb, lv_color_hex(0xEAECEE), 0);
  lv_obj_set_pos(cb, 138, 104);

  // Dropdown (bottom right)
  lv_obj_t* dd = lv_dropdown_create(scr);
  lv_dropdown_set_options(dd, "Flat\nPop\nRock\nJazz\nBass+");
  lv_obj_set_size(dd, 162, 34);
  lv_obj_set_pos(dd, 142, 138);

  // Slider & Progress Bar (bottom)
  lv_obj_t* slider = lv_slider_create(scr);
  lv_obj_set_size(slider, 288, 16);
  lv_obj_set_pos(slider, 16, 184);
  lv_slider_set_range(slider, 0, 100);
  lv_slider_set_value(slider, 65, LV_ANIM_OFF);
  lv_obj_add_event_cb(slider, onGuiSliderChanged, LV_EVENT_VALUE_CHANGED, nullptr);

  guiBar = lv_bar_create(scr);
  lv_obj_set_size(guiBar, 288, 14);
  lv_obj_set_pos(guiBar, 16, 214);
  lv_bar_set_range(guiBar, 0, 100);
  lv_bar_set_value(guiBar, 65, LV_ANIM_OFF);
}

// =====================================================================
// OPTION 4: REFRESH RATE (FPS) & SPI THROUGHPUT BENCHMARK
// =====================================================================
static void fpsTimerCb(lv_timer_t* t) {
  (void)t;
  if (currentScreen != SCR_FPS || !fpsMoveBox) return;

  fpsBoxX += fpsBoxDir;
  if (fpsBoxX >= 250) { fpsBoxX = 250; fpsBoxDir = -6; }
  if (fpsBoxX <= 12)  { fpsBoxX = 12;  fpsBoxDir =  6; }
  lv_obj_set_x(fpsMoveBox, fpsBoxX);

  fpsArcVal = (fpsArcVal + 7) % 100;
  lv_arc_set_value(fpsArc, fpsArcVal);

  fpsFrameCnt++;
  uint32_t nowMs = millis();
  uint32_t elapsedMs = nowMs - fpsLastMs;
  if (elapsedMs >= 1000) {
    float fps = (fpsFrameCnt * 1000.0f) / elapsedMs;
    float avgFlushMs = (flushCountWindow > 0) ? (flushTimeUsWindow / 1000.0f) / flushCountWindow : 0.0f;
    float spiKBps = (flushTimeUsWindow > 0) ? (flushBytesWindow / 1024.0f) / (flushTimeUsWindow / 1000000.0f) : 0.0f;

    char buf[96];
    snprintf(buf, sizeof(buf), "LVGL: %.1f FPS | Flushes: %lu\nAvg Flush: %.2f ms | SPI: %.0f KB/s",
             fps, (unsigned long)flushCountWindow, avgFlushMs, spiKBps);
    lv_label_set_text(fpsStatsLbl, buf);

    fpsFrameCnt = 0;
    fpsLastMs = nowMs;
    flushCountWindow = 0;
    flushTimeUsWindow = 0;
    flushBytesWindow = 0;
  }
}

static void onRunFillBenchClick(lv_event_t* e) {
  (void)e;
  const uint16_t cols[5] = { COL_RED, COL_GREEN, COL_BLUE, COL_YELLOW, COL_CYAN };
  uint32_t t0 = micros();
  for (uint8_t i = 0; i < 10; i++) {
    tft.fillScreen(cols[i % 5]);
  }
  uint32_t totalUs = micros() - t0;

  float msPerFrame = (totalUs / 1000.0f) / 10.0f;
  float maxFps     = 1000.0f / msPerFrame;
  // 320 * 240 * 2 bytes = 153,600 bytes per full screen
  float mbPerSec   = (10.0f * 153600.0f) / totalUs; // bytes/us == MB/s

  // Force LVGL to redraw entire screen cleanly after raw fillScreen test
  lv_obj_invalidate(lv_scr_act());

  char buf[80];
  snprintf(buf, sizeof(buf), "10x Full Fill: %.1f ms/frm (%.1f FPS, %.2f MB/s)",
           msPerFrame, maxFps, mbPerSec);
  lv_label_set_text(fpsFillLbl, buf);
}

static void buildFpsScreen() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x0D1117), 0);

  createTopBar(scr, "Refresh Rate & SPI Test", true);

  fpsMoveBox = lv_obj_create(scr);
  lv_obj_set_size(fpsMoveBox, 56, 36);
  lv_obj_set_pos(fpsMoveBox, 12, 38);
  lv_obj_set_style_bg_color(fpsMoveBox, lv_color_hex(0x00D2FF), 0);
  lv_obj_set_style_radius(fpsMoveBox, 6, 0);

  fpsArc = lv_arc_create(scr);
  lv_obj_set_size(fpsArc, 64, 64);
  lv_obj_set_pos(fpsArc, 244, 78);
  lv_arc_set_range(fpsArc, 0, 100);
  lv_obj_clear_flag(fpsArc, LV_OBJ_FLAG_CLICKABLE);

  fpsStatsLbl = lv_label_create(scr);
  lv_label_set_text(fpsStatsLbl, "Measuring LVGL FPS...");
  lv_obj_set_style_text_color(fpsStatsLbl, lv_color_hex(0x58A6FF), 0);
  lv_obj_set_pos(fpsStatsLbl, 10, 86);

  lv_obj_t* fillBtn = lv_btn_create(scr);
  lv_obj_set_size(fillBtn, 200, 38);
  lv_obj_set_pos(fillBtn, 10, 142);
  lv_obj_set_style_bg_color(fillBtn, lv_color_hex(0x8957E5), 0);
  lv_obj_add_event_cb(fillBtn, onRunFillBenchClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* bl = lv_label_create(fillBtn);
  lv_label_set_text(bl, "Run 10x Full-Screen Fill");
  lv_obj_center(bl);

  fpsFillLbl = lv_label_create(scr);
  lv_label_set_text(fpsFillLbl, "Tap above to measure raw SPI fill speed");
  lv_obj_set_style_text_color(fpsFillLbl, lv_color_hex(0xF0F6FC), 0);
  lv_obj_set_pos(fpsFillLbl, 10, 194);

  fpsFrameCnt = 0;
  fpsLastMs = millis();
  flushCountWindow = 0;
  flushTimeUsWindow = 0;
  flushBytesWindow = 0;
  activeTimer = lv_timer_create(fpsTimerCb, 16, nullptr); // ~60 Hz animation target
}

// =====================================================================
// OPTION 5: ESP32 CPU, MEMORY & COMPUTE SPEED BENCHMARK
// =====================================================================
static void updateCpuTelemetry() {
  char buf[220];
  snprintf(buf, sizeof(buf),
           "Chip: %s (Rev %d, %d Cores)\n"
           "CPU Freq : %u MHz | Flash: %u MB\n"
           "Free Heap: %u KB (Min: %u KB)\n"
           "LVGL Ver : %d.%d.%d | SPI Bus: VSPI",
           ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(),
           (unsigned)ESP.getCpuFreqMHz(), (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)),
           (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getMinFreeHeap() / 1024),
           LVGL_VERSION_MAJOR, LVGL_VERSION_MINOR, LVGL_VERSION_PATCH);
  lv_label_set_text(cpuInfoLbl, buf);
}

static void onRunCpuBenchClick(lv_event_t* e) {
  (void)e;
  // 1) Integer Prime Sieve up to 5000
  uint32_t t0 = micros();
  uint16_t primes = 0;
  for (uint16_t n = 2; n <= 5000; n++) {
    bool isP = true;
    for (uint16_t d = 2; d * d <= n; d++) {
      if (n % d == 0) { isP = false; break; }
    }
    if (isP) primes++;
  }
  uint32_t intUs = micros() - t0;

  // 2) Floating-point DSP/Math loop (10,000 sinf/sqrtf ops)
  t0 = micros();
  volatile float acc = 0.0f;
  for (int i = 1; i <= 10000; i++) {
    acc += sqrtf((float)i) * 0.5f;
  }
  uint32_t fpUs = micros() - t0;

  // 3) RAM memcpy throughput (12.8 KB x 500 passes = 6.4 MB)
  t0 = micros();
  static uint8_t tmpDst[4096];
  static uint8_t tmpSrc[4096];
  for (int p = 0; p < 1000; p++) {
    memcpy(tmpDst, tmpSrc, sizeof(tmpDst));
  }
  uint32_t memUs = micros() - t0;
  float memMBs = (memUs > 0U) ? ((1000.0f * sizeof(tmpDst)) / (float)memUs) : 0.0f;

  char res[128];
  snprintf(res, sizeof(res),
           "Primes(5k=%u): %.2f ms\n"
           "Float(10k sqrt): %.2f ms\n"
           "RAM memcpy: %.1f MB/s",
           primes, intUs / 1000.0f, fpUs / 1000.0f, memMBs);
  lv_label_set_text(cpuResultLbl, res);
  updateCpuTelemetry();
}

static void buildCpuScreen() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x141418), 0);

  createTopBar(scr, "ESP32 CPU & RAM Info", true);

  cpuInfoLbl = lv_label_create(scr);
  lv_obj_set_style_text_color(cpuInfoLbl, lv_color_hex(0x79C0FF), 0);
  lv_obj_set_pos(cpuInfoLbl, 10, 36);
  updateCpuTelemetry();

  lv_obj_t* benchBtn = lv_btn_create(scr);
  lv_obj_set_size(benchBtn, 200, 36);
  lv_obj_set_pos(benchBtn, 10, 118);
  lv_obj_set_style_bg_color(benchBtn, lv_color_hex(0xDA3633), 0);
  lv_obj_add_event_cb(benchBtn, onRunCpuBenchClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* bl = lv_label_create(benchBtn);
  lv_label_set_text(bl, "Run ESP32 Speed Bench");
  lv_obj_center(bl);

  cpuResultLbl = lv_label_create(scr);
  lv_label_set_text(cpuResultLbl, "Tap button to run integer,\nfloat & RAM benchmarks.");
  lv_obj_set_style_text_color(cpuResultLbl, lv_color_hex(0x3FB950), 0);
  lv_obj_set_pos(cpuResultLbl, 10, 166);
}

// =====================================================================
// OPTION 6: TOUCH DRAW PAD & 2-POINT CALIBRATION
// =====================================================================
static bool waitTouchReleaseBlocking(uint32_t timeoutMs = 2500) {
  const uint32_t startMs = millis();
  while (ts.touched() && (millis() - startMs < timeoutMs)) {
    delay(10);
  }
  delay(60);
  return !ts.touched();
}

static bool captureCalTarget(int16_t tx, int16_t ty, const char* msg,
                             int32_t& rx, int32_t& ry,
                             uint32_t timeoutMs = 20000) {
  tft.fillScreen(COL_BLACK);
  tft.setTextColor(COL_YELLOW, COL_BLACK);
  tft.setTextSize(2);
  tft.setCursor(44, 92);
  tft.print("TOUCH CALIBRATION");
  tft.setTextSize(1);
  tft.setTextColor(COL_WHITE, COL_BLACK);
  tft.setCursor(70, 122);
  tft.print(msg);

  tft.drawCircle(tx, ty, 10, COL_RED);
  tft.drawFastHLine(tx - 14, ty, 29, COL_WHITE);
  tft.drawFastVLine(tx, ty - 14, 29, COL_WHITE);

  if (!waitTouchReleaseBlocking()) return false;

  const uint32_t startMs = millis();
  while (millis() - startMs < timeoutMs) {
    if (ts.touched()) {
      int64_t sx = 0, sy = 0;
      uint8_t n = 0;
      for (uint8_t i = 0; i < 8; i++) {
        if (ts.touched()) {
          TS_Point p = ts.getPoint();
          if (p.z >= TOUCH_Z_MIN) { sx += p.x; sy += p.y; n++; }
        }
        delay(8);
      }
      if (n >= 4) {
        rx = (int32_t)(sx / n);
        ry = (int32_t)(sy / n);
        tft.fillCircle(tx, ty, 6, COL_GREEN);
        delay(220);
        return true;
      }
    }
    delay(10);
  }

  Serial.println(F("Touch calibration timed out; keeping previous calibration."));
  return false;
}

static void onCalibrateClick(lv_event_t* e) {
  (void)e;
  int32_t rx1 = 0, ry1 = 0, rx2 = 0, ry2 = 0;

  // This is a simple blocking calibration wizard. Each target has a timeout;
  // do not leave the device waiting forever if no touch is detected.
  const bool firstOk = captureCalTarget(CAL_X1, CAL_Y1,
                                        "Tap TOP-LEFT crosshair", rx1, ry1);
  const bool secondOk = firstOk && captureCalTarget(CAL_X2, CAL_Y2,
                                        "Tap BOTTOM-RIGHT crosshair", rx2, ry2);

  if (secondOk && rx1 != rx2 && ry1 != ry2) {
    calRawX1 = rx1; calRawY1 = ry1;
    calRawX2 = rx2; calRawY2 = ry2;
    Serial.printf("Touch calibration: (%ld,%ld) -> (%ld,%ld)\n",
                  (long)calRawX1, (long)calRawY1,
                  (long)calRawX2, (long)calRawY2);
  }

  waitTouchReleaseBlocking(1000);
  lv_obj_invalidate(lv_scr_act());
}

static void onPadClearClick(lv_event_t* e) {
  (void)e;
  padPrevX = -1;
  padPrevY = -1;
  lv_obj_invalidate(padAreaObj);
}

static void padTimerCb(lv_timer_t* t) {
  (void)t;
  if (currentScreen != SCR_TOUCH_PAD || !padInfoLbl) return;

  char buf[72];
  snprintf(buf, sizeof(buf), "RAW(%ld,%ld,Z=%ld) MAP(%d,%d) dt:%lums %s",
           (long)lastRawX, (long)lastRawY, (long)lastRawZ,
           lastMapX, lastMapY, (unsigned long)lastTouchDtMs,
           touchActiveNow ? "[PRESS]" : "[IDLE]");
  lv_label_set_text(padInfoLbl, buf);

  if (touchActiveNow &&
      lastMapX > PAD_X + 3 && lastMapX < PAD_X + PAD_W - 3 &&
      lastMapY > PAD_Y + 3 && lastMapY < PAD_Y + PAD_H - 3) {
    if (padPrevX >= 0 && padPrevY >= 0 &&
        abs(lastMapX - padPrevX) <= 45 && abs(lastMapY - padPrevY) <= 45) {
      tft.drawLine(padPrevX, padPrevY, lastMapX, lastMapY, COL_CYAN);
    }
    tft.fillCircle(lastMapX, lastMapY, 2, COL_YELLOW);
    padPrevX = lastMapX;
    padPrevY = lastMapY;
  } else if (!touchActiveNow) {
    padPrevX = -1;
    padPrevY = -1;
  }
}

static void buildTouchPadScreen() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x090D12), 0);

  lv_obj_t* bar = createTopBar(scr, "Touch Pad", true);

  lv_obj_t* calBtn = lv_btn_create(bar);
  lv_obj_set_size(calBtn, 56, 22);
  lv_obj_align(calBtn, LV_ALIGN_RIGHT_MID, -124, 0);
  lv_obj_set_style_bg_color(calBtn, lv_color_hex(0xD4A017), 0);
  lv_obj_add_event_cb(calBtn, onCalibrateClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* cl = lv_label_create(calBtn);
  lv_label_set_text(cl, "Calib");
  lv_obj_center(cl);

  lv_obj_t* clrBtn = lv_btn_create(bar);
  lv_obj_set_size(clrBtn, 52, 22);
  lv_obj_align(clrBtn, LV_ALIGN_RIGHT_MID, -68, 0);
  lv_obj_set_style_bg_color(clrBtn, lv_color_hex(0x2E86C1), 0);
  lv_obj_add_event_cb(clrBtn, onPadClearClick, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* clrl = lv_label_create(clrBtn);
  lv_label_set_text(clrl, "Clear");
  lv_obj_center(clrl);

  padAreaObj = lv_obj_create(scr);
  lv_obj_set_size(padAreaObj, PAD_W, PAD_H);
  lv_obj_set_pos(padAreaObj, PAD_X, PAD_Y);
  lv_obj_set_style_bg_color(padAreaObj, lv_color_hex(0x000000), 0);
  lv_obj_set_style_border_color(padAreaObj, lv_color_hex(0x00CED1), 0);
  lv_obj_set_style_border_width(padAreaObj, 2, 0);
  lv_obj_set_style_radius(padAreaObj, 4, 0);
  lv_obj_clear_flag(padAreaObj, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* hint = lv_label_create(padAreaObj);
  lv_label_set_text(hint, "Drag finger here to test accuracy");
  lv_obj_set_style_text_color(hint, lv_color_hex(0x555555), 0);
  lv_obj_center(hint);

  padInfoLbl = lv_label_create(scr);
  lv_obj_set_width(padInfoLbl, 304);
  lv_label_set_text(padInfoLbl, "Touch anywhere for live RAW/MAP info");
  lv_obj_set_style_text_color(padInfoLbl, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_pos(padInfoLbl, 8, 192);

  padPrevX = -1;
  padPrevY = -1;
  activeTimer = lv_timer_create(padTimerCb, 15, nullptr);
}

// ---------------- Screen Switcher (Safe Outside Callbacks) ----------------
static void loadScreenNow(ScreenId scr) {
  if (activeTimer) {
    lv_timer_del(activeTimer);
    activeTimer = nullptr;
  }
  lv_obj_clean(lv_scr_act());
  currentScreen = scr;

  switch (scr) {
    case SCR_MENU:      buildMenuScreen();     break;
    case SCR_GRID:      buildGridScreen();     break;
    case SCR_COLORS:    buildColorsScreen();   break;
    case SCR_GUI:       buildGuiScreen();      break;
    case SCR_FPS:       buildFpsScreen();      break;
    case SCR_CPU:       buildCpuScreen();      break;
    case SCR_TOUCH_PAD: buildTouchPadScreen(); break;
    default:            buildMenuScreen();     break;
  }
}
// void touchRawDiagnostic()
// {
//     static uint32_t previous = 0;

//     if (millis() - previous < 150)
//         return;

//     previous = millis();

//     if (ts.touched())
//     {
//         TS_Point p = ts.getPoint();

//         Serial.printf(
//             "RAW X=%d | Y=%d | Z=%d\n",
//             p.x, p.y, p.z
//         );
//     }
// }
// ---------------- Setup & Main Loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500); // Stabilize display power rail on cold boot
  Serial.println(F("ESP32 LVGL v8 Display Diagnostic Starting..."));

  // Turn on Backlight (GPIO 25 -> Q1)
  pinMode(BACKLIGHT_PIN, OUTPUT);
  digitalWrite(BACKLIGHT_PIN, HIGH);

  // Deselect both SPI CS lines before bus init
  pinMode(DISPLAY_CS, OUTPUT);
  digitalWrite(DISPLAY_CS, HIGH);
  pinMode(TOUCH_CS, OUTPUT);
  digitalWrite(TOUCH_CS, HIGH);

#if USE_ADAFRUIT_DRIVER
  Serial.printf("Driver: Adafruit_ILI9341 (%ld Hz)\n", (long)ADAFRUIT_SPI_HZ);
  // Explicitly bind the ESP32 VSPI pins. The Adafruit driver uses global SPI.
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI, DISPLAY_CS);
  tft.begin(ADAFRUIT_SPI_HZ);  // Adafruit driver performs its own reset sequence
#else
  Serial.println(F("Driver: TFT_eSPI"));
  #ifdef TFT_CS
  Serial.printf("TFT_eSPI User_Setup -> CS:%d DC:%d RST:%d",
                (int)TFT_CS, (int)TFT_DC, (int)TFT_RST);
  #else
  Serial.print(F("TFT_eSPI User_Setup -> TFT_CS NOT DEFINED!"));
  #endif
  #ifdef TFT_SCLK
  Serial.printf(" SCLK:%d MOSI:%d", (int)TFT_SCLK, (int)TFT_MOSI);
  #endif
  #ifdef SPI_FREQUENCY
  Serial.printf(" FREQ:%ld", (long)SPI_FREQUENCY);
  #endif
  Serial.println();
  #if defined(TFT_CS) && defined(TFT_DC) && defined(TFT_RST)
  if (TFT_CS != DISPLAY_CS || TFT_DC != DISPLAY_DC || TFT_RST != DISPLAY_RST) {
    Serial.println(F("ERROR: TFT_eSPI User_Setup.h pins do NOT match (CS=5, DC=2, RST=4)!"));
    Serial.println(F("Edit TFT_eSPI/User_Setup.h OR set #define USE_ADAFRUIT_DRIVER 1 at line 23."));
  }
  #endif
  tft.init();
#endif

  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(COL_BLACK);
  tft.setTextColor(COL_GREEN, COL_BLACK);
  tft.setTextSize(2);
  tft.setCursor(20, 100);
  tft.print(F("Display OK -> LVGL..."));
  delay(300);

  // Share the same SPI bus for HR2046/XPT2046 Touch on TOUCH_CS = 27
  ts.begin(SPI);
  ts.setRotation(TOUCH_ROTATION);

  // Initialize LVGL core and display/input drivers
  lv_init();
  lv_disp_draw_buf_init(&drawBuf, lvBuf, nullptr, DRAW_BUF_PIXELS);

  lv_disp_drv_init(&dispDrv);
  dispDrv.hor_res  = SCREEN_W;
  dispDrv.ver_res  = SCREEN_H;
  dispDrv.flush_cb = my_disp_flush;
  dispDrv.draw_buf = &drawBuf;
  if (lv_disp_drv_register(&dispDrv) == nullptr) {
    Serial.println(F("FATAL: LVGL display registration failed."));
    while (true) delay(1000);
  }

  lv_indev_drv_init(&indevDrv);
  indevDrv.type    = LV_INDEV_TYPE_POINTER;
  indevDrv.read_cb = my_touchpad_read;
  if (lv_indev_drv_register(&indevDrv) == nullptr) {
    Serial.println(F("FATAL: LVGL input registration failed."));
    while (true) delay(1000);
  }

  loadScreenNow(SCR_MENU);
  lv_timer_handler(); // Flush initial main menu immediately
  Serial.printf("LVGL %d.%d.%d | color depth %d | heap %u bytes\n",
                LVGL_VERSION_MAJOR, LVGL_VERSION_MINOR, LVGL_VERSION_PATCH,
                LV_COLOR_DEPTH, (unsigned)ESP.getFreeHeap());
  Serial.println(F("LVGL Diagnostics Ready."));
}

void loop() {
#if !LV_TICK_CUSTOM
  static uint32_t lastTickMs = millis();
  uint32_t nowMs = millis();
  lv_tick_inc(nowMs - lastTickMs);
  lastTickMs = nowMs;
#endif

  lv_timer_handler();

  if (pendingScreen != SCR_NONE) {
    ScreenId next = pendingScreen;
    pendingScreen = SCR_NONE;
    loadScreenNow(next);
  }

  delay(5);
}
