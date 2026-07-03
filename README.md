# ESP32 Insta360 BLE Remote

Control an **Insta360 X5** with a cheap **Yeelight YLK01L** BLE remote (the little round remote sold for smart ceiling lights) using an **ESP32** as a bridge.

The ESP32 pretends to be an official *Insta360 GPS Remote*. The camera connects to it over BLE just like the real accessory. Meanwhile the ESP32 quietly listens for the Yeelight remote's Bluetooth advertisements — no pairing needed — and forwards each button press to the camera as the matching Insta360 command.

```
[ Yeelight YLK01L remote ]  --BLE adv-->  [ ESP32 ]  --BLE GATT-->  [ Insta360 X5 ]
```

## Why

Official Insta360 remotes are expensive. A Yeelight ceiling-light remote costs a few dollars, runs for months on a coin cell, and broadcasts a unique packet per button — which is all you need to drive the camera through an ESP32.

## Hardware

- ESP32 board (developed on a **LOLIN32**)
- Yeelight **YLK01L** BLE remote
- Insta360 **X5** camera
- Optional: an LED on GPIO 5 (blinks on each command sent)

## Button mapping

| Yeelight button (byte) | Camera action |
|------------------------|---------------|
| `0x00`                 | Shutter / record |
| `0x04`                 | Switch mode |
| `0x02`                 | Screen on/off |
| `0x01`                 | Sleep / power off |

While the camera is **disconnected**, any button press makes the ESP32 broadcast a 3-second iBeacon "wake" packet to wake the camera, which then reconnects.

## Configuration

Edit the defines near the top of [`src/main.cpp`](src/main.cpp):

```cpp
#define YEELIGHT_MAC  "xx:xx:xx:xx:xx:xx"  // your remote's BLE MAC
#define CAMERA_NAME   "X5 XXXXXX"          // your camera's name (last 6 chars = wake payload)
#define LED_PIN       5                    // status LED GPIO
```

Find your remote's MAC with any BLE scanner app (e.g. nRF Connect) — press a button and note the address of the device sending `50 30 ...` service data. Your camera name is shown in the Insta360 app / on the camera screen.

## Build & flash

Requires [PlatformIO](https://platformio.org/).

```bash
pio run              # build
pio run -t upload    # flash
pio device monitor   # serial log @ 115200
```

## Usage

1. Flash the firmware to the ESP32.
2. On the Insta360 X5, open **Settings → Remote / Bluetooth** and connect to **"Insta360 GPS Remote"**.
3. Press buttons on the Yeelight remote — they now control the camera.

## Credits

Based on prior reverse-engineering of the Insta360 BLE protocol:

- [pchwalek/insta360_ble_esp32](https://github.com/pchwalek/insta360_ble_esp32)
- [insta360_m5StickC_remote](https://github.com/drelliK-dine/insta360_m5StickC_remote)

## License

MIT — see [LICENSE](LICENSE).
