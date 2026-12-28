# Ball and Hoop: serial protocol (FTDI, USART1, 460800 baud, 8N1)

ASCII lines ending in `\n`. All angles in rad, speeds in rad/s, times in s.
Every line from the PC resets the heartbeat watchdog. If the PC is silent for 1 s, the motor stops.

## PC → STM32

| Command | Meaning |
|---|---|
| `p <psi> <id>` | ball angle from the camera (rad), frame id 0–65535. `p x <id>` = ball not found |
| `m <n>` | mode: 0 off, 1 open-loop duty, 2 speed, 3 C1, 4 C2, 5 C3, 6 sine |
| `s <name> <value>` | set a parameter (table below) |
| `pulse <amp> <dur>` | add `amp` rad/s to the speed reference for `dur` s (impulse test) |
| `dist <amp> <dur>` | add `amp` to the motor duty for `dur` s, after the controller (disturbance test, limited to 0.4) |
| `z` | zero the hoop angle |
| `x` | stop (mode 0) |
| `hb` | heartbeat only |
| `?` | print all parameters as one `P ...` line |
| `i` | info: firmware version, encoder count and A/B levels (AS5600 status if `USE_ENCODER` is 0) |
| `cal` | turns the hoop with duty 0.3 for 0.3 s and fixes the motor sign so that +duty gives +theta |
| `t 0/1` | telemetry off/on |

Parameters (`s`):

| Name | Default | Meaning |
|---|---|---|
| duty | 0 | open-loop duty in mode 1 (−0.95…0.95) |
| wref | 0 | speed reference in mode 2 |
| kp, ti, ff | 0.106, 0.095, 0.0557 | inner PI: duty = ff·wref + kp·(e + ∫e/ti); ti = 0 switches the integral off |
| wf | 40 | speed filter cut-off (Hz) |
| wmax, amax | 13, 300 | speed reference limit and rate limit |
| kv, kth | 8, 1 | C1: wref = −kv·ψ̂ ; C2: wref = −kv·ψ̂ − kth·θ |
| k1…k4 | 6.32, 4.83, 19.49, 4.35 | C3: u = −K[θ, ω, ψ̂, ψ̂'], wref = ∫u |
| pred | 0 | 1 = use the model predictor |
| qz | 0 | quiet zone (rad): ball gains fade out as g = a²/(a² + qz²), a = swing amplitude; 0 = off |
| hd | 0 | hold (rad): hoop stands still once the swing is below hd (C2, C3: and the hoop is within 8° of its start), released above 2·hd; 0 = off |
| lp | 0.030 | latency compensated by the predictor (s) |
| xd | 0 | extra delay added to the camera measurement (s), for the delay test |
| amp, freq | 3, 1 | sine test: wref = amp·sin(2π·freq·t) |
| mb, mc, me | 0.335, 82.5, 0.403 | model b/a, c/a, e/a |
| dir | 1 | sign of the angle reading |
| cpr | 336 | encoder counts per hoop turn (3 pole pairs, 2 counts per cycle) |
| inv | 0 | motor sign (also set by `cal`) |

## STM32 → PC

| Line | Meaning |
|---|---|
| `T t th w wr du pm ph dph mode flags id` | telemetry at 200 Hz. t in ms; th, w, wr, pm, ph, dph in mrad or mrad/s; du in 1/1000, the controller output before a `dist` disturbance |
| `P name=value …` | parameter dump |
| `I …` | information |
| `OK …` / `E …` | command accepted / error |

`pm` is the last applied camera measurement, `ph`/`dph` the estimate used by the controller, `id` the frame id of the last applied measurement.

Flags: bit0 ball timeout, bit1 PC timeout, bit2 sensor failure (driven but no encoder counts, or wrong direction), bit3 overspeed, bit4 ball valid, bit5 predictor on, bit6 duty saturated, bit7 pulse active, bit8 disturbance active.

## Flashing (once, by the TAs)

BOOT0 = 1, press RESET, then

```
STM32_Programmer_CLI -c port=COM3 br=115200 -w build\Release\ballhoop.hex -v -g 0x08000000
```

and set BOOT0 back to 0 so the board starts the firmware by itself.
