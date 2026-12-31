# Wiring (ESP32-S3-DevKitC-1 N16R8, direct GPIO PWM)

All servo signals use the **left header** (the side with the two 3V3 pins at the top), so the signal wires sit together right above 5V and GND.

```
        ┌──── antenna ────┐
  3V3  ─┤                 │
  3V3  ─┤                 │
  RST  ─┤                 │
  4    ─┤                 │
  5    ─┤                 │
  6    ─┤                 │
  7    ─┤                 │
  15   ─┤                 │
  16   ─┤                 │
  17   ─┤                 │
  18   ─┤                 │
  8    ─┤                 │
  3    ─┤ (avoid: strap)  │
  46   ─┤ (avoid: strap)  │
  9    ─┤                 │
  10   ─┤                 │
  11   ─┤ ◄ base          │
  12   ─┤ ◄ shoulder      │
  13   ─┤ ◄ elbow         │
  14   ─┤ ◄ gripper       │
  5V   ─┤ (don't power servos from this)
  GND  ─┤ ◄ servo ground  │
        └── UART  USB ────┘
```

| Joint | Channel | GPIO |
|---|---|---|
| base (turntable) | 0 | 11 |
| shoulder | 1 | 12 |
| elbow | 2 | 13 |
| gripper | 3 | 14 |

Change pins in `firmware/claw/config.h`. Other free pins on the left: 4–10, 15–18. Check the labels printed on your board, because clone boards sometimes differ.

Upload and use the serial monitor through the USB port labelled **UART** (or COM).

## Power, the most common cause of trouble

- **Do not power servos from the board's 5V/3V3 pins.** Use a separate 5–6 V supply (2–3 A for 4 micro servos, more for MG996R) for servo V+.
- **Tie grounds together**: servo supply GND ↔ the board's GND (bottom-left pin). Without this the PWM signal has no reference and servos jitter.
- Put a **470–1000 µF capacitor** across the servo supply near the servos to absorb start-up spikes (stops Wi-Fi brownout resets).
- 3.3 V PWM drives most hobby servos fine. If one jitters, add a 3.3→5 V level shifter on its signal line.
