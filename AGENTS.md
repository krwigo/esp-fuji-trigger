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
- Power is supplied by two USB-rechargeable AAA cells in series, for an approximately 3V supply with more current capacity and more usable energy than a CR2032.
- The firmware should still enter deep sleep whenever possible. The battery budget is no longer as marginal as a CR2032 design, but leaving BLE up indefinitely is still wasteful.
- The ESP32-C3FH4 used in this project supports deep sleep only; there is no light sleep.
- The device should wake from the `GPIO1` / `GPIO3` switch only.
- Firmware mode `pairing`: this is the unpaired mode. When no paired camera data is saved and the device wakes from the `GPIO1` / `GPIO3` switch, it enters pairing mode and scans for the camera. The LED should use a distinctive pairing blink pattern. If pairing does not complete within 60 seconds, the device powers off and waits for GPIO wake.
- Firmware mode `paired`: this is the normal mode when paired camera data is present.
- In `paired` mode, a GPIO wake must be classified into one of three actions:
- Action `trigger now`: a short press triggers immediately. The LED should have a distinct `trigger now selected` indication before release, and then be solid while transmitting.
- Action `trigger delay`: a longer hold selects delayed trigger, then the firmware waits internally for 5 seconds before calling the capture routine. The LED should have a distinct `trigger delay selected` indication before release, and then be solid while transmitting.
- Action `clear paired data`: holding the button for 30 seconds clears the saved Bluetooth pairing and reboots the device.
- Boot handling must distinguish a real GPIO wake from a cold boot, reset, or freshly flashed firmware image. A non-wake boot must not be treated as an immediate trigger request.
- The firmware should sample the switch state as early as possible during boot and use that latched startup state as a stronger signal than the ESP wake reason when deciding whether a wake press occurred.
- LED patterns must make the current mode obvious enough to distinguish at least: `cold/reset boot`, `pairing`, `trigger now selected`, `trigger delay selected`, and `transmitting`.
- For paired operation, the desired user experience is: first shot after sleep reconnects to the camera, repeated shots within a short burst stay fast by reusing the active BLE session, and the device returns to deep sleep after an idle timeout of about 60 seconds.

## Design Notes

- The current camera path is the Fujifilm basic BLE protocol, not Fujifilm secure.
- Pairing works by connecting to the advertised camera address, writing the 4-byte Fuji token to the pair characteristic, writing the controller identifier string, subscribing to the Fuji config characteristics, then discovering the shutter characteristic.
- The controller name is stable and derived from efuse MAC in the format `fuji-xxxxx`.
- BLE pairing data is stored in NVS as a single saved Fuji camera record. Clearing pairing also clears the cached handle data.
- Characteristic handle caching is implemented and persisted in NVS. The cached data includes the pair, identify, config, and shutter value handles for the paired camera.
- UUIDs are not the expensive part; discovering current GATT handles is. Caching handles materially reduces reconnect time.
- On reconnect, the firmware should try cached Fuji handles first and only fall back to full rediscovery if the cached path fails.
- The Fuji config subscriptions do not require descriptor discovery in this project. Direct CCCD writes to `value_handle + 1` are used because that matches the observed working behavior on the X-T2.
- A connected live Fuji session is much faster than a reconnect. Reusing the active session avoids the reconnect and GATT setup path and allows repeated captures by writing only the shutter characteristic.
- Deep sleep always destroys the BLE connection and prepared session state. After wake, the firmware must reconnect, but the saved pairing and cached handles still allow a faster cached reconnect path.
- The current firmware keeps the BLE session alive during an active burst and then enters deep sleep after about 60 seconds of inactivity.
- Keeping the session alive for repeated shots dramatically improves latency. Hardware testing showed:
- First shot after reconnect is about `1s` to `2s` depending on BLE link timing.
- Reused live-session shots are about `0.4s` to `0.6s`.
- Knowing the camera MAC address avoids scan, but it does not avoid the BLE link establishment latency. Connect time is still dominated by when the camera is advertising and ready to accept the connection.
- Aggressive BLE connection parameters improved performance on the X-T2 in testing:
- `itvl_min = 6`
- `itvl_max = 6`
- `latency = 0`
- Reducing the post-connect settle delay also improved latency:
- `CONNECT_SETTLE_MS = 50`
- Fuji shutter control is implemented as command/parameter writes to the shutter characteristic.
- The current trigger sequence uses:
- focus press
- a short focus-settle delay
- shutter press
- a short press hold
- release
- The reason for the explicit focus stage is hardware testing: a plain shutter press/release sequence could focus without reliably taking the picture, especially on the first shot after reconnect.
- The startup switch state is latched immediately after GPIO initialization and should be treated as more trustworthy than the ESP wake reason for detecting a wake press.
- In debug and bring-up work, `ESP_SLEEP_WAKEUP_GPIO` reporting proved less useful than directly latching the switch state at boot.
- For power measurements on a USB-powered dev setup, measured input power was about `0.209W` while active and effectively `0W` in deep sleep. This confirmed that deep sleep after idle is still the right policy even though the project is no longer constrained to a CR2032.
- With a two-AAA power source, the design has significantly more energy margin than a CR2032, but deep sleep is still required for sensible trip-length battery life.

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
- The adaptation target for this project should be a much smaller single-camera firmware: pair once, save pairing data, wake on GPIO, trigger immediately or after a 5-second delayed internal wait, indicate status with the blue LED, keep an active BLE session around briefly for repeated shots, and return to deep sleep whenever possible.
