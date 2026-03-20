# ESP Fuji Trigger

A small ESP32-C3 BLE remote for a Fujifilm X-T2.

This firmware pairs once, reconnects quickly using cached GATT handles, reuses a live BLE session for fast repeated shots, and returns to deep sleep after an idle timeout to preserve battery life.

## Status

This project is working on:

- `ESP32-C3`
- `ESP-IDF v5.5.1`
- `NimBLE`
- `Fujifilm X-T2`

## Hardware

- MCU: `ESP32-C3FH4`
- Button: between `GPIO1` and `GPIO3`
- `GPIO1`: internal pull-up
- `GPIO3`: internal pull-down
- LED: inverted blue LED on `GPIO8`
- Power: `2x USB-rechargeable AAA` cells in series, about `3V`

## Behavior

- Unpaired wake: enters pairing mode and scans for the camera
- Short press: capture now
- Longer hold: delayed capture, then a 5 second internal wait before capture
- 30 second hold: clear saved pairing and reboot
- Repeated shots while awake: reuse the active BLE session for much faster capture
- Idle timeout: enter deep sleep after about `60s`

## BLE Notes

- The firmware uses the Fujifilm basic BLE protocol
- Pairing writes the Fuji advertisement token and controller identifier, subscribes to required config characteristics, and discovers the shutter characteristic
- Characteristic handles are cached in NVS after a successful setup
- Reconnects try cached handles first and fall back to full rediscovery if needed
- Repeated shots while the session is still open skip reconnect and write only the shutter path
- Triggering uses an explicit focus stage before shutter press/release for better reliability

## Observed Performance

From hardware testing on the X-T2:

- First shot after sleep and reconnect: roughly `1s` to `2s`
- Reused live-session shots: roughly `0.4s` to `0.6s`

Deep sleep matters. Keeping BLE alive indefinitely is faster, but wastes too much power for a battery-powered remote.

## Build

```bash
idf.py build
```

## Flash

```bash
idf.py -p /dev/ttyACM0 flash
```

## Monitor

```bash
idf.py monitor
```

## Repository Layout

- [`src/main.c`](src/main.c): firmware
- [`AGENTS.md`](AGENTS.md): design notes, hardware notes, and protocol findings

![ESP Fuji Trigger](./091ecec3ecf4cfb992c35b814dbe6f00.jpg)
