# Firmware Implementation Plan

ESP-IDF v6.0.x, C, target esp32s3. Host tools in Python (`Tools/`).

## 1. Architecture

```
main/
  app_main.c          state machine: boot → awake → connected → streaming → sleep
  board/pins.h        single source of truth for all GPIOs
  board/power.c       VCC_EN rail, safe pin states, deep-sleep entry, wake cause
components/
  pbus/               9-lane parallel bit-bang I²C (bank-1 register access)
  lps28dfw/           pressure driver (lane-parallel API)
  tmag5273/           3D Hall driver (lane-parallel API, angle/CORDIC)
  lsm6dso/            IMU on HW I²C + flip-gesture wake config
  motor/              TMI8118 over MCPWM (brake/coast/drive, ramp, duty limit)
  battery/            BATT_GATE pulse + ADC1 calibrated read, charger status
  leds/               LEDC + fade; pattern engine driven by system state
  branch/             per-branch control: angle unwrap, LUTs, PID, safety
  calib/              LUT storage (NVS), calibration routines
  proto/              common ASCII protocol: parser + stream formatter
  link_usb/           USB-Serial-JTAG transport
  link_wifi/          WiFi STA, mDNS, TCP server transport
Tools/
  pulsesensor/        python lib: transports (serial/TCP), protocol, parsers
  ps_cli.py           interactive console
  ps_plot.py          live plot (pyqtgraph): 3×3 pressure, IMU, motors
  ps_calib.py         guided calibration runs, writes LUTs to device
```

### Tasks / cores

| Task         | Core | Prio | Period | Job |
|--------------|------|------|--------|-----|
| `sense_ctrl` | 1    | high | 1 ms   | TMAG read (6 lanes) → branch control → MCPWM; every 5th tick pressure (9 lanes) |
| `imu`        | 1    | mid  | 5 ms   | LSM6DSO FIFO read |
| `stream`     | 0    | mid  | event  | pack samples from ring buffer → active transport |
| `proto_rx`   | 0    | mid  | event  | parse commands from USB / TCP |
| `sys`        | 0    | low  | 100 ms | battery (1 s), LEDs, timeouts, sleep decisions |
| WiFi stack   | 0    | —    | —      | |

Core 1 is kept free of WiFi, so the bit-bang timing is not disturbed. Each I²C byte runs in
a short critical section.

### Parallel I²C (pbus)

- One transaction addresses all lanes with a lane mask. Writes take per-lane data, reads
  return per-lane data, and results carry a per-lane ACK mask (→ error flags).
- Lane groups: `PRESS = all 9`, `TMAG_SHAFT = A1,B1,C1`, `TMAG_PLAT = A2,B2,C2`, `TMAG_ALL = 6 lanes`.
- Target 400 kHz; measure on the scope during bring-up.
- Pressure sampling: all 9 sensors are triggered with a broadcast write (one-shot or
  synchronized continuous mode) → time-aligned 3×3 samples.

## 2. Phases

Each phase ends with something testable on the real board.

| # | Phase | Deliverable / test |
|---|-------|--------------------|
| 0 | **Skeleton + safe states** | Project renamed, pins.h, power module puts every pin in a safe state at boot, USB console with `help`, `ver`, `pins` |
| 1 | **Bring-up firmware** | `scan` command: per-lane I²C ACK scan (expects 0x5C/0x5D on 9 lanes, 0x35 on 6 lanes), rail on/off, raw GPIO toggle of each pin, LED test, motor jog open-loop, battery read. **This validates the board.** |
| 2 | **Sensor drivers** | LPS28DFW + TMAG5273 + LSM6DSO drivers, `read` commands, raw stream over USB |
| 3 | **Host tools v1** | Python lib + CLI + live plot over serial |
| 4 | **Motors** | MCPWM drive, ramps, duty limits, open-loop `jog`, stall detection |
| 5 | **Power management** | Battery measure, charger state, LED patterns, deep sleep + wake (USB, EXT1), 5-min timeout |
| 6 | **Flip wake** | LSM6DSO gesture (6D orientation first, then embedded FSM if useful) |
| 7 | **Calibration** | Shaft-angle LUT (constant-speed unloaded run), platform-vs-shaft curve, LUTs in NVS, `calib` commands + `ps_calib.py` |
| 8 | **Closed loop + safety** | Angle PID, optional pressure loop, breakaway detection, limits, fault latching |
| 9 | **WiFi link** | STA + mDNS + TCP server, same protocol as USB, credentials set over USB |
| 10 | **Polish** | Power measurements in sleep, error counters, OTA (optional) |

Phases 0–1 come first and quickly. They are what can still catch board mistakes before
you order a larger batch.

### Status

| Phase | State |
|-------|-------|
| 0–1 bring-up | done (builds, not yet run on hardware) |
| 2 sensor drivers + raw stream | done (builds, not yet run on hardware) |
| 3 host tools v1 | `ps_term`, `ps_bringup`, `ps_record` (CSV), `ps_plot` (live) |

### Sampling frame (phase 2, 200 Hz, 100 kHz bus)

| Step | Bus time |
|------|----------|
| Read 9 × LPS28DFW STATUS..TEMP (6 B) | ~0.9 ms |
| Broadcast one-shot trigger | ~0.3 ms |
| Read 6 × TMAG5273 X,Y,Z,status,angle (9 B) | ~1.1 ms |
| LSM6DSO 12 B (HW I²C, 400 kHz) | ~0.4 ms |
| **Total** | **~2.7 ms of 5 ms** (check with `sense stats`) |

- LPS28DFW defaults to the **4060 hPa** range (2048 LSB/hPa). The sensor reads absolute
  pressure, so ~1013 hPa ambient plus strong pressing could exceed the 1260 hPa range.
  Switch with `sense press 1260 4` if the DC stays low (double resolution).
- Default AVG = 4, so the one-shot conversion finishes within the frame. If `press` shows
  `stale`, the conversion is longer than the frame.
- TMAG angle plane defaults to XY for both sensors. Change it per role with
  `sense plane shaft|plat xy|yz|xz` once the magnet orientation is known.

## 3. Protocol (draft)

Line-based ASCII on both transports, `\n` terminated.

```
> cmd arg1 arg2          host → device
< OK [data]              reply
< ERR <code> <text>      reply
< #EVT <name> [data]     async event (fault, state change, wake cause)
< $D,<seq>,<t_us>,...    stream sample line
```

Example commands: `ver`, `status`, `rail on|off`, `scan`, `stream on <rate>|off`,
`motor <A|B|C> brake|coast|duty <-1..1>`, `move <A|B|C> <angle>`, `press <A|B|C> <kPa>`,
`calib ...`, `wifi set <ssid> <pass>`, `sleep`.

The stream line carries the 9 pressures, IMU 6-axis, per-branch shaft angle / height /
duty / state, battery, and flags.

## 4. Safety rules (firmware-enforced, independent of host)

- Rail off → all motor inputs and SCL low. Motor inputs are never driven while the rail is off.
- Watchdog on host link while motors are active. Link lost → brake, then release (unwind).
- Breakaway (measured height ≠ predicted height beyond threshold) → stop and latch fault.
- Stall (duty > threshold, |Δangle| ≈ 0 for N ms) → stop and latch fault.
- Max duty, max continuous drive time, soft angle limits per branch (from calibration).
- Max DC pressure limit per branch.
