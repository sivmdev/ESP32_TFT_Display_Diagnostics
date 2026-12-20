# ESP32 TFT Display Diagnostics

A practical display, touch and performance diagnostic sketch for an **ESP32 Arduino** target with an **ILI9341 TFT** and an **XPT2046/HR2046-compatible resistive touch controller**.

The project uses **LVGL 8.3.x** for its diagnostic interface and the Adafruit display stack for TFT output. It is intended to help bring up a display module, inspect touch-coordinate behaviour, verify colour handling and get a first indication of rendering and MCU performance.

> **Current release scope:** this is an ESP32 Arduino implementation. It is not yet a hardware-independent diagnostic framework and is not a drop-in STM32 HAL project. The display and touch libraries, ESP32 APIs, pin assignments and LVGL port are configured in the supplied sketch.

## Features

| Screen | What it exercises |
|---|---|
| 48-tile touch grid | Touch position mapping and drag tracking across an 8 × 6 grid. Each tile changes from yellow to blue when touched. |
| Colours and gradients | RGB565/BGR565 colour handling, 19 colour swatches, gradient rendering, red/blue swap and display inversion controls. |
| LVGL widgets | Arc, spinner, switch, checkbox, dropdown, slider and progress-bar rendering and interaction. |
| Refresh and SPI test | LVGL timer-driven animation, display-flush timing/byte counters and a ten-pass full-screen fill measurement. |
| ESP32 CPU and RAM | ESP32 chip/clock/flash/heap telemetry plus integer, floating-point and memory-copy workloads. |
| Touch pad and calibration | Raw and mapped touch telemetry, drawing pad, and a two-point calibration routine. |

## Hardware used by this sketch

The pin definitions correspond to an ESP32 board using the VSPI-style pin assignment below, connected to a 2.8-inch ILI9341 display/touch module.

| Signal | ESP32 GPIO | Connected device |
|---|---:|---|
| TFT chip select (CS) | 5 | ILI9341 |
| TFT data/command (DC) | 2 | ILI9341 |
| TFT reset (RST) | 4 | ILI9341 |
| Touch chip select (T_CS) | 27 | XPT2046 / HR2046 |
| Display backlight | 25 | Backlight control |
| SPI MOSI | 23 | TFT and touch SPI bus |
| SPI MISO | 19 | TFT/touch SPI bus as supported by the module |
| SPI clock (SCK) | 18 | TFT and touch SPI bus |

The TFT and touch controller share the SPI bus and use separate chip-select signals. Confirm the module's pin labels and electrical requirements before wiring; some display boards label the touch pins differently.

### Display settings in the sketch

The supplied sketch defines:

- Resolution constants: `SCREEN_W = 320`, `SCREEN_H = 240`
- `TFT_ROTATION = 0`
- `TOUCH_ROTATION = 1`
- Adafruit display SPI clock: `ADAFRUIT_SPI_HZ = 8000000`
- LVGL draw-buffer height: `DRAW_BUF_LINES = 20`

**Rotation needs to match the actual panel orientation.** The source currently has `TFT_ROTATION` set to `0`, while its inline comment describes rotation `1` as landscape. Adafruit ILI9341 rotation values change the logical width/height. Before relying on the touch grid or calibration, verify that `tft.width()`/`tft.height()` match the configured 320 × 240 geometry and update the TFT/touch rotation values together for your specific module. The source has been retained as supplied; this repository release does not silently change that hardware-specific setting.

## Software requirements

Install these libraries in the Arduino environment:

1. **LVGL 8.3.11** (the sketch uses the LVGL v8 display/input-driver API; LVGL 9 is not a drop-in replacement).
2. **Adafruit GFX Library**.
3. **Adafruit ILI9341**.
4. **XPT2046_Touchscreen** by Paul Stoffregen.

Use an ESP32 board package that provides the Arduino ESP32 APIs used by the sketch, including `SPI`, `ESP.getChipModel()`, `ESP.getFreeHeap()` and related telemetry calls.

### LVGL configuration

Configure the LVGL 8 `lv_conf.h` for 16-bit colour:

```c
#define LV_COLOR_DEPTH 16
```

The sketch has a compile-time check and stops compilation if `LV_COLOR_DEPTH` is not 16. Make sure the LVGL configuration file is enabled and is the one actually picked up by the library build. Keep the LVGL library and configuration from the same major version family.

## Build and upload

1. Clone or download this repository.
2. Open `ESP32_TFT_Display_Diagnostics.ino` in Arduino IDE.
3. Install the four libraries listed above and configure `lv_conf.h` as described.
4. Select the ESP32 board variant that matches your hardware.
5. Confirm the pin mapping and display/touch rotation near the beginning of the sketch.
6. Connect the board over USB and upload the sketch.
7. Open Serial Monitor at **115200 baud**.
8. After startup, use the touch screen to open each diagnostic screen.

The default driver selection is:

```cpp
#define USE_ADAFRUIT_DRIVER 1
#define ADAFRUIT_SPI_HZ     8000000
```

The source contains an alternate `TFT_eSPI` conditional branch, but the documented/default path for this release is **Adafruit ILI9341**. The alternate branch is not claimed as validated by this repository release.

## Suggested bring-up sequence

1. **Power and backlight:** confirm the display powers safely and the backlight is controlled as expected.
2. **Display orientation:** verify that the logical panel geometry is 320 × 240 before testing touch alignment.
3. **Colour screen:** inspect colour order and gradients; use the red/blue swap and inversion controls only as diagnostic toggles.
4. **Touch grid:** touch all corners and the centre, then drag across tile boundaries. Confirm that the tile under the finger changes.
5. **Touch calibration:** open the touch pad and run the two-point calibration. The routine waits for two target touches and has a timeout.
6. **LVGL widgets:** exercise the slider, switch, dropdown and animated spinner.
7. **Performance screens:** run the fill and CPU/RAM workloads only after basic display and touch operation is stable.

## Understanding the performance numbers

The values shown are **on-device diagnostic measurements**, not standardized benchmarks.

- The FPS value is derived from the sketch's nominal 16 ms LVGL timer callback/update count. It is not a measurement of the TFT panel's physical refresh rate or a guaranteed count of unique frames presented to the display.
- Flush timing and calculated throughput are measured around the sketch's LVGL flush path, including colour conversion and the Adafruit write transaction. They are not a standalone oscilloscope measurement of SPI wire throughput.
- The full-screen-fill test performs ten direct `fillScreen()` operations. It temporarily bypasses LVGL drawing and then invalidates the active LVGL screen to request a redraw.
- The CPU tests are fixed workloads. Results depend on ESP32 variant, clock, compiler settings, cache state and build configuration; compare results only under controlled conditions.
- The RAM test copies a 4 KiB buffer 1,000 times (approximately 4.096 MB of copied data). It is a simple memcpy workload, not a complete memory subsystem characterization.

## Important implementation notes and limitations

- This release targets the ESP32 Arduino environment. The `ESP.*` telemetry calls and Arduino GPIO/SPI APIs are platform-specific.
- The sketch uses LVGL v8 callback types such as `lv_disp_drv_t` and `lv_indev_drv_t`.
- The display flush is synchronous/blocking: the code calls `lv_disp_flush_ready()` after the Adafruit SPI write completes.
- Touch filtering reads multiple samples and uses short delays. The two-point calibration and benchmark button handlers also perform blocking work. Avoid treating this sketch as a real-time application or as a reference for non-blocking production UI scheduling.
- Touch calibration values are held in RAM and are not saved to non-volatile storage. They return to the source defaults after reset.
- Touch behaviour depends on module orientation, controller variant, panel mechanics and calibration. Verify all screen regions on your particular hardware.
- The code assumes a 16-bit RGB565 LVGL colour configuration and uses a pair of fixed-size draw/transfer buffers. Check available RAM on smaller ESP32 variants before adapting it.
- No STM32 HAL port or generic display-controller driver is included in this release.

## Repository layout

```text
ESP32_TFT_Display_Diagnostics/
├── ESP32_TFT_Display_Diagnostics.ino
├── README.md
├── .gitignore
└── docs/
    ├── PORTING_NOTES.md
    └── VALIDATION_CHECKLIST.md
```

## Porting to another MCU (future work)

A port to STM32 or another MCU would keep the diagnostic concepts and much of the LVGL screen logic, but would need a platform-specific integration layer:

- a display-controller driver (or an existing compatible library),
- an LVGL display flush callback,
- an LVGL touch/input read callback,
- SPI/GPIO and timing integration,
- platform-specific CPU, memory and clock diagnostics.

For STM32 HAL, the low-level implementation would use STM32 HAL or LL APIs rather than ESP32 Arduino functions. This repository does not claim that port exists yet.

## Contributions and issue reports

When reporting a problem, include:

- ESP32 board/module name and Arduino ESP32 core version,
- display module/controller and touch controller markings,
- wiring and TFT/touch rotation settings,
- LVGL and display/touch library versions,
- serial startup log,
- a description or photo/video of the incorrect screen/touch behaviour.

## License

No project license is currently included. Unless the repository owner adds a license, reuse and redistribution of this project's code are not granted by an open-source license. The third-party libraries retain their own licenses and terms.
