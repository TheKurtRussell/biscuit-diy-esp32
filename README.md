# Biscuit Manager scanner for the original ESP32

Lets an ESP32-D0WD / WROOM-32 / WROOM-32U board connect straight to the Biscuit Manager app and wardrive. No Biscuit Pro or Ultra needed. 2.4 GHz WiFi and BLE, listening only.

**Status: experimental.** Works on an ESP32-D0WD-V3. Unofficial; not made or endorsed by Biscuit Shop.

## Publish the flasher
1. Make this repo public (Settings > General > Danger Zone).
2. Settings > Pages > Source: **GitHub Actions**.
3. Actions > Build and publish web flasher > Run workflow. Its page link is the web flasher.

## Use
1. Make sure no other Biscuit-compatible board is on nearby: they all show up as "Biscuit".
2. Open Biscuit Manager, connect, and start a wardrive. The phone supplies the location.

| LED (GPIO 2) | Meaning |
| --- | --- |
| Fast blink | Waiting for the app |
| Slow blink | Connected |
| Solid | Scanning |

Serial log: 115200 baud.

## What works
- `wardriveall`, `wardrive`, `btwardrive`, `scanap`, `scanall` (access points only), `sniffbt` (all devices)
- Everything else answers `unsupported`: 5 GHz, Flock, attacks, Evil Portal and firmware updates

Do not update this board from the app. Those files are for the ESP32-C5.

The board reports itself as `Biscuit DIY` `v1.17.0`, because the app keeps reconnecting without those details.

## Cardputer ADV manager
`BiscuitManagerADV` takes the place of the phone app on an M5Stack Cardputer ADV with the Cap LoRa-1262. It connects to the bridge (or one board), adds the GPS position and saves WiGLE 1.6 files to `biscuit/` on the SD card. **Status: scanning and saving work on hardware; uploads are new.**
- Keys: ENTER start, ENTER twice stop, P pair, U upload, S setup, A start by itself, B dim.
- S opens a setup page on the Cardputer's own WiFi for your home WiFi, WDGWars key and optional WiGLE token. Filling in `biscuit/config.txt` works too: it is moved off the card at the next start. The details are kept in the Cardputer's memory, not encrypted.
- Home is where it last joined that WiFi with a GPS position. Within 200 m of it, drives are sent 15 seconds after you stop, or when the bridge has been off for 90 seconds. Three failures pause this until the next drive.
- A device is saved when new, and again when at least 6 dB stronger. Nothing is saved without a GPS fix.
- The bridge talks to one app at a time, so close Biscuit Manager on the phone.
- The LoRa radio is not used. Its chip select (GPIO 5) is held high because it shares the SD card's wires.

## Screen version
`BiscuitDIYESP32OLED` is the same scanner for the ideaspark ESP32 OLED-0.96 V3.0 (SSD1306, SDA 21, SCL 22, address 0x3C). It shows the state, devices found and scan time. Counts are of different addresses, so phones that change theirs count more than once. Tap BOOT to turn the picture; hold it for 1 second to switch the screen off or on.

## Bridge (XIAO ESP32-C5)
`BiscuitBridgeC5` joins two boards into one for the app. It connects to them over Bluetooth, the same way the phone would, so they need no changes. Pairing with two nodes works on hardware; long runs are not proven yet.

- Works with this repo's ESP32 firmware and PURE-WARDRIVER with Cluster on
- In a full wardrive node 1 scans 2.4 GHz WiFi, node 2 BLE and the bridge 5 GHz. If one node drops out the other does both; with no node the bridge scans everything
- Repeats heard by both nodes are sent to the app once
- Needs NimBLE-Arduino 2.3.9 or newer: older versions crash while scanning on the C5
- At most two nodes: the Bluetooth library allows three links and the phone uses one
- Only boards very close by can be added, and only in the first two minutes after power-up while a slot is free. Hold BOOT for 3 seconds to start over

## Credits
- Protocol: [Biscuit Wiki, 3rd-Party Integration](https://codehedge.github.io/Biscuit-Wiki/3rd-party-integration/)
- Device details the app expects: [PURE-WARDRIVER](https://github.com/RocketDevil/PURE-WARDRIVER) by RocketDevil (MIT)
