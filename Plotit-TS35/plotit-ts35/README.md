# Plotit touch UI for MKS DLC32 + TS35-R

Official FluidNC v4.1.1 plus one extra module that drives the TS35-R touchscreen.
Screens: boot splash "PLOTIT", HOME (progress %, X/Y/Z, bar, PAUSE/RESUME, STOP, CANCEL, REPRINT),
FILES (SD card list, tap a file, confirm, plot), WIFI (mode, SSID, IP, app/web info), TOOLS
(unlock, home, set origin, pen up/down, go to origin). STOP and CANCEL need two taps.

## Build (cloud, no installs)
1. Create a GitHub repo, upload this whole folder (keep `.github/`).
2. Actions tab -> "Build Plotit firmware" -> Run workflow. Wait ~10 min.
3. Download artifact `plotit-firmware` -> `plotit-firmware.bin`.

## Flash (keeps your config.yaml and files)
FluidNC web UI -> Firmware update -> choose `plotit-firmware.bin`. Do not use a merged/full-flash image.
To go back, flash the official v4.1.1 firmware.bin the same way.

## Enable
Append `config-ts35-section.yaml` to config.yaml, save, restart.

## First boot
The screen asks you to tap two crosses (touch calibration, saved). Hold a finger on the screen
while powering up to redo it.

## If something is off (hardware parts are untested by me)
| Symptom | Try in `ts35:` |
|---|---|
| Black, backlight off | `backlight_on_level: false` |
| White / garbage | `st7796: true`, or lower `spi_hz: 10000000` |
| Colours inverted | `invert: true` |
| Red/blue swapped | `bgr: false` |
| Mirrored / upside down | `rotation: 3`, `mirror_x`, `mirror_y` |
| Touch wrong place | hold finger at power-up to recalibrate |
Check the FluidNC log for lines starting `TS35:`.

## Layout
`fluidnc/esp32/Ts35Ui.h` logic, `Ts35Plotit.cpp` driver+module, `tools/host_test.cpp` PC tests.
