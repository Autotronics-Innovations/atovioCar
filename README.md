# atovioCar — Caer Car Air Purifier Firmware

Firmware for the **Caer** car air purifier by Atovio. ATtiny804, register-level C++, no Arduino framework dependency.

## Hardware

| Item | Detail |
|------|--------|
| MCU | ATtiny804 (20 MHz internal) |
| Display | SM16306SJ 7-segment shift register, 3 digits, 180° PCB-mounted |
| AQI sensor | PM2.5 particulate sensor |
| LEDs | WS2812B × 2 (GRB, bit-bang 800 kHz) |
| Fan PWM | TCA0 split-mode lower half, ~976 Hz on PB0 |
| Charger | BQ25170 |

## Flash Usage (ATtiny804, 20 MHz)

| Region | Used | Available |
|--------|------|-----------|
| Flash | 4114 B (50%) | 8192 B |
| SRAM | 34 B (6%) | 512 B |

## Firmware Files

| File | Description |
|------|-------------|
| `firmware/caer_v1.0.cpp` | Production firmware — caer v1.0 (display inversion fix) |
| `firmware/resetEEPROM.cpp` | EEPROM reset utility |
| `reference/car_v5.0.cpp` | Original car_v5.0 (ATtiny404 base, reference only) |

## Build

Using [arduino-cli](https://arduino.github.io/arduino-cli/) with [megaTinyCore](https://github.com/SpenceKonde/megaTinyCore):

```bash
# Rename to .ino for arduino-cli
cp firmware/caer_v1.0.cpp /tmp/caer/caer.ino
arduino-cli compile --fqbn "megaTinyCore:megaavr:atxy4:chip=804,clock=20internal" /tmp/caer/
```

## Key Features

- Indian NAQI (CPCB) AQI — piecewise linear from 7 PM2.5 breakpoints
- EMA smoothing (α = 1/8)
- 3-mode fan control: Auto / Turbo / Off
- AQI-weighted filter life aging, EEPROM persistence
- One-time calibration on first boot (EEPROM sentinel 0xFFFF)
- Display: 180° inversion corrected in segment tables + ISR index

## Display Inversion Note (v1.0)

The PCB mounts the 7-segment display rotated 180°. Fix applied in `caer_v1.0.cpp`:
- All segment bit patterns remapped (A↔D, B↔E, C↔F, G unchanged)
- Digit position order reversed via `[2 - cur_digit]` indexing in TCB0 ISR

## About

**Atovio** — air quality products made in India.
Brand: [atovio.com](https://atovio.com)
Contact: aditiagrawal486@gmail.com
