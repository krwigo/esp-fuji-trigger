# AGENTS.md

## Hardware

```text
Detecting chip type... ESP32-C3
Chip is ESP32-C3 (QFN32) (revision v0.4)
Features: WiFi, BLE, Embedded Flash 4MB (XMC)
Crystal is 40MHz
USB mode: USB-Serial/JTAG
MAC: 58:8c:81:9f:5a:88
Uploading stub...
Running stub...
Stub running...
Manufacturer: 20
Device: 4016
Detected flash size: 4MB
```

## Software

```text
$ idf.py --version
ESP-IDF v5.5.1-dirty
```

NimBLE must be used.

## Hardware Controls

- Previous switch wiring on `GPIO21` `GPIO10` `GPIO0` `GPIO2` are unpopulated and should be ignored by the firmware.
- The active hardware button is now a single push switch connected between `GPIO1` and `GPIO3`.
- `GPIO1` and `GPIO3` should use complementary internal pulls to help detect state changes reliably.
- Configure `GPIO1` as pull-up and `GPIO3` as pull-down.
- Deep-sleep wake and button detection should be based on the `GPIO1` / `GPIO3` switch only.
- Inverted blue LED: `GPIO8`

## References

- [`furble/`](/proj/esp-fuji-trigger/furble) is a Bluetooth ESP32 project for triggering a camera.
- It implements additional features that are out of scope here, such as a screen-based UI.
- Use `furble/` for reference only.

## Project Description

- The purpose of this project is to trigger a Fuji X-T2 camera.
- Power is supplied by one CR2032 3V battery.
- The battery budget is borderline, so the firmware should enter deep sleep whenever possible.
- The ESP32-C3FH4 used in this project supports deep sleep only; there is no light sleep.
- The device should wake from the `GPIO1` / `GPIO3` switch only.
- Firmware mode `pairing`: this is the unpaired mode. When no paired camera data is saved and the device wakes from the `GPIO1` / `GPIO3` switch, it enters pairing mode and scans for the camera. The LED should use a distinctive pairing blink pattern. If pairing does not complete within 60 seconds, the device powers off and waits for GPIO wake.
- Firmware mode `paired`: this is the normal mode when paired camera data is present.
- In `paired` mode, a GPIO wake must be classified into one of three actions:
- Action `trigger now`: a short press triggers immediately. The LED should have a distinct `trigger now selected` indication before release, and then be solid while transmitting.
- Action `trigger delay`: a longer hold selects delayed trigger, then the firmware returns to deep sleep for 5 seconds and wakes by timer to transmit. The LED should have a distinct `trigger delay selected` indication before release, and then be solid while transmitting after the timer wake.
- Action `clear paired data`: holding the button for 30 seconds clears the saved Bluetooth pairing and reboots the device.
- Boot handling must distinguish a real GPIO wake from a cold boot, reset, or freshly flashed firmware image. A non-wake boot must not be treated as an immediate trigger request.
- LED patterns must make the current mode obvious enough to distinguish at least: `cold/reset boot`, `pairing`, `trigger now selected`, `trigger delay selected`, and `transmitting`.

## Furble Review Findings

- `furble/` already uses ESP-IDF and NimBLE, but it is built as a PlatformIO project and currently targets ESP-IDF `5.4.2` in [`dependencies.lock`](/proj/esp-fuji-trigger/furble/dependencies.lock).
- The reusable camera protocol code is mostly in [`furble/lib/furble`](/proj/esp-fuji-trigger/furble/lib/furble). The M5Stack UI, LVGL, GPS, intervalometer, and board-specific behavior are mostly in [`furble/src`](/proj/esp-fuji-trigger/furble/src).
- `furble` depends on `esp-nimble-cpp`, `lvgl`, `M5GFX`, and `M5Unified`; this project should reuse only the NimBLE/camera ideas, not the screen/UI stack.
- `furble` enables light sleep in [`main.cpp`](/proj/esp-fuji-trigger/furble/src/main.cpp), which does not apply here because this ESP32-C3FH4 design uses deep sleep only.
- Device setup in `furble` initializes NimBLE security, uses a stable controller name derived from efuse MAC, and enables bonding plus RPA addressing. That is a useful reference for this project.
- Scan flow in `furble`: entering scan clears the camera list, starts active BLE scan, and matches advertisements into a runtime camera list. Selecting a scanned device marks it active and starts connection.
- Successful connections started from scan are saved to NVS so they can be reconnected later without scanning first.
- `furble` stores serialized camera records in NVS and deletes the NimBLE bond when a saved camera is removed. For this project, the equivalent behavior should be a single saved Fuji pairing that can be cleared by the 30-second hold action.
- The generic camera architecture in `furble` uses a control task plus per-camera worker tasks. That is more than this project needs, but the separation between scan, pairing data, connect, and trigger is still a good reference.
- Fujifilm support is split into `FujifilmBasic` and `FujifilmSecure`.
- `FujifilmBasic` appears to be the likely path for an older Fuji X-T2. This is an inference from the code comments: `FujifilmSecure` is described as being for newer secured firmware from around July 2025 onward.
- `FujifilmBasic` matching uses Fujifilm manufacturer data plus a 4-byte token present in the advertisement.
- `FujifilmBasic` connect flow is: connect to the advertised address, write the 4-byte token to the pair characteristic, write the controller identifier string, subscribe to configuration and geotag-related characteristics, then fetch the shutter characteristic.
- Fujifilm shutter control in `furble` is implemented as two writes to the shutter characteristic: first a command packet, then a parameter packet. The predefined payloads cover shutter release, shutter press, and focus press.
- `FujifilmSecure` is substantially more complex: it scans for the paired camera again, calls `secureConnection()`, reads and acknowledges a status value, identifies the controller, subscribes to many notification/indication characteristics, and then acquires the same shutter characteristic.
- `furble` applies a patch to NimBLE `ble_gap.c` during build to retry peer security lookup with the opposite address type before starting pairing. That patch may matter only for secured/bonded reconnect edge cases.
- `furble/lib/furble` is not packaged as a normal ESP-IDF component in this repository layout; PlatformIO is doing part of the build integration. For this project, any reused code should be moved into a normal IDF component or rewritten cleanly for the smaller firmware.
- Features from `furble` that are out of scope here and should not be carried over: LVGL UI, M5 button/input handling, GPS, intervalometer, multi-connect, FauxNY test device, theme settings, brightness settings, and light-sleep behavior.
- The adaptation target for this project should be a much smaller single-camera firmware: pair once, save pairing data, wake on GPIO, trigger immediately or after a 5-second delayed deep sleep, indicate status with the blue LED, and return to deep sleep whenever possible.
