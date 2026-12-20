# Hardware validation checklist

Use this checklist on the actual board/module before describing a test as validated.

- [ ] Confirm display power, backlight and reset behaviour.
- [ ] Confirm that the selected ESP32 GPIO pins are available on the chosen board.
- [ ] Confirm TFT and touch share the intended SPI bus and each has a separate CS.
- [ ] Confirm `tft.width()` and `tft.height()` match the configured 320 × 240 geometry after `setRotation()`.
- [ ] Confirm the menu is fully visible and no objects are clipped.
- [ ] Inspect all colour swatches and gradients; record whether RGB/BGR swapping is required.
- [ ] Check all four touch corners and the centre.
- [ ] Drag continuously across all 48 grid tiles and check for missed or mirrored regions.
- [ ] Run touch calibration and verify that the raw-to-screen mapping is repeatable after several touches.
- [ ] Check touch release detection and idle behaviour.
- [ ] Exercise every LVGL widget.
- [ ] Run the full-screen-fill test and verify the LVGL screen redraws afterwards.
- [ ] Run CPU/RAM workloads and record the ESP32 variant, clock and build configuration with the results.
- [ ] Check for resets, watchdog events, heap loss or instability during repeated screen changes.

Record the tested board, display/touch module, library versions, rotation values and date in the repository README or release notes.
