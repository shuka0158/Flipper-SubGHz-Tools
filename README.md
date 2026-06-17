# [ Don't forget to star the repo. (Thanks.) ]

# flipper-subghz-tools

Two original SubGHz FAP apps for Flipper Zero — not found anywhere else.

## RF Tracker

Lock onto a SubGHz frequency and use RSSI as a hot/cold proximity meter to physically locate a transmitter.

- Select from 315 / 433.92 / 868.35 / 915 MHz
- Live RSSI bar (dBm) fills as you approach the source
- Beep cadence speeds up with signal strength
- Shows signal label: NO SIGNAL → WEAK → FAIR → STRONG → VERY STRONG

**Use cases:** finding a lost remote, locating a hidden RF transmitter, field-testing antenna placement.

## RF Surgeon

Capture a raw SubGHz signal, edit individual pulse durations, and replay it on the same frequency.

- Async ISR capture — auto-stops on silence, or press OK to stop manually
- Scrollable pulse editor: Up/Down to scroll, Left/Right to adjust ±50µs (hold = ±500µs)
- Each pulse shows index, HIGH/LOW, and duration in µs
- Replay with TX progress bar and completion sound
- Region lock respected — shows warning if TX not allowed

**Use cases:** security research, protocol analysis, testing how receivers respond to modified signals.

## Build

Requires [ufbt](https://github.com/flipperdevices/flipperzero-ufbt).

```bash
# RF Tracker
cd rf_tracker && ufbt launch

# RF Surgeon
cd rf_surgeon && ufbt launch
```

Built against Flipper SDK API 87.1.

## Install

Copy the `.fap` files to `SD:/apps/Sub-GHz/` on your Flipper.

Pre-built FAPs are attached to each [release](../../releases).

## Author

[shuka0158](https://github.com/shuka0158)
