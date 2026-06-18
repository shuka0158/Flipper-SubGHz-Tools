# [ Don't forget to star the repo. (Thanks.) ]

# flipper-subghz-tools

Two original SubGHz FAP apps for Flipper Zero — not found anywhere else.

## RF Tracker

Lock onto a SubGHz frequency and use RSSI as a hot/cold proximity meter to physically locate a transmitter.

- Preset frequencies: 303 / 315 / 418 / 433.92 / 868.35 / 915 MHz
- Custom frequency input via number pad (300–928 MHz)
- Live RSSI bar (dBm) with signal label: NO SIGNAL → WEAK → FAIR → STRONG → VERY STRONG
- Beep cadence speeds up with signal strength
- 64-sample rolling RSSI sparkline graph — press OK to toggle

**Use cases:** finding a lost remote, locating a hidden RF transmitter, field-testing antenna placement.

## RF Surgeon

Capture a raw SubGHz signal, edit individual pulse durations, and replay it on the same frequency.

- Async ISR capture — auto-stops on 80ms silence, or press OK to stop manually
- Scrollable pulse editor: Up/Down to scroll, Left/Right ±50µs (hold = ±500µs)
- Long-press OK in editor deletes the selected pulse
- Save capture as `.sub` file compatible with the stock SubGHz app
- Load previously saved `.sub` files from SD card (`SD:/subghz/rf_surgeon/`)
- Configurable repeat TX: 1–10 passes with configurable inter-pass gap

**Use cases:** security research, protocol analysis, testing how receivers respond to modified signals.

## Build

Requires [ufbt](https://github.com/flipperdevices/flipperzero-ufbt).

```bash
# RF Tracker
cd rf_tracker && ufbt build

# RF Surgeon
cd rf_surgeon && ufbt build
```

Built against Flipper SDK API 87.1 (ARF firmware).

## Install

Copy the `.fap` files to `SD:/apps/Sub-GHz/` on your Flipper, or use `ufbt launch` with the Flipper connected via USB.

Pre-built FAPs are attached to each [release](../../releases) (built automatically via GitHub Actions).

## Author

[shuka0158](https://github.com/shuka0158)
