# Porting notes

This document describes the boundaries to keep in mind when moving the diagnostic application beyond its current ESP32 Arduino target. It does not claim that a second platform is already implemented.

## Keep these responsibilities separate

| Responsibility | Current implementation | What another platform must provide |
|---|---|---|
| Diagnostic screens and navigation | LVGL v8 objects, events and timers in the sketch | Keep/rework the application layer against the selected LVGL version |
| Display output | Adafruit ILI9341 object and `my_disp_flush()` | Controller driver and LVGL flush callback |
| Touch input | XPT2046_Touchscreen and `my_touchpad_read()` | Touch-controller driver and LVGL input read callback |
| Bus and pins | ESP32 Arduino `SPI`, `pinMode()`, `digitalWrite()` | Target-specific SPI/GPIO implementation |
| MCU telemetry | ESP32 `ESP.*` APIs | Platform-specific CPU/clock/flash/RAM information |
| Timing | Arduino `millis()`, `micros()`, `delay()` | Monotonic tick and timing services |

## LVGL integration points

The current sketch uses LVGL 8 display and input driver registration:

- `my_disp_flush()` transfers an LVGL-rendered area to the TFT.
- `my_touchpad_read()` reports pressed/released state and mapped coordinates.
- `lv_tick_inc()` advances LVGL's time base when `LV_TICK_CUSTOM` is not enabled.
- `lv_timer_handler()` services LVGL timers and drawing work.

A port must implement equivalent services for its LVGL version and target. The exact LVGL integration API can change between major versions.

## Suggested order for a future STM32 HAL port

1. Bring up the TFT controller with a minimal colour-bar/fill test, independently of LVGL.
2. Bring up the touch controller and verify raw X/Y/Z readings.
3. Add the LVGL flush callback and validate small-area and full-screen redraws.
4. Add the LVGL input callback and coordinate mapping/calibration.
5. Bring across the diagnostic UI screens.
6. Replace ESP32-only CPU/RAM telemetry and benchmark code with STM32-specific implementations.
7. Measure stack/heap/static-buffer usage and check blocking operations against the application's timing requirements.

## Important portability warning

Adafruit ILI9341, XPT2046_Touchscreen and Arduino `SPI` APIs are not universal MCU interfaces. Their availability on a non-ESP32 board depends on the selected framework and core. An STM32CubeIDE/HAL project will normally need a compatible STM32 driver or a dedicated port. LVGL's portability does not make the hardware drivers portable by itself.
