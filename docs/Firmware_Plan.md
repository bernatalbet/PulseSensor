# Firmware Design and Status

ESP-IDF v6.0.x, C, target esp32s3. Host tools in Python (`Tools/`).

## 1. Architecture

```
main/
  app_main.c       init order: safe pins -> flip-wake decision -> drivers -> tasks
  flip.c           flip-to-wake gesture state machine (RTC memory)
  sys.c            rail sequences, battery, LED table, automatic deep sleep
  sense.c          fixed 200 Hz sampling engine (core 1, GPTimer)
  ctrl.c           per-branch estimation, position/pressure control, safety guards, calibration (NVS)
  stream.c         ASCII sample stream to the transport that started it
  proto.c          common ASCII command set
  console_usb.c    USB-Serial-JTAG transport
  link_wifi.c      WiFi STA + mDNS + TCP transport (port 3333)
components/
  board/           pin map, safe pin states, rail switch, deep sleep entry
  pbus/            9-lane parallel bit-banged I2C, 100 kHz, shared SCL
  lps28dfw/        pressure, lane-parallel, broadcast one-shot trigger
  tmag5273/        3D Hall, lane-parallel
  imu/             LSM6DSV (stream mode, flip-wake mode)
  motor/           TMI8118 over MCPWM, 20 kHz
  battery/         BATT_GATE pulse + ADC
  leds/            LEDC pattern engine
Tools/
  pulsesensor/     link (serial + TCP), calib (math), calrun (procedures + upload),
                   scale (force scale: load cell + HX711 on its own ESP32-S3)
  ps_gui.py        control panel: live plots, control, motors, calibration, recording, console
  ps_term.py       text console    ps_bringup.py  board check    ps_record.py  CSV recorder
  tests/           calibration math, simulated device, host-compiled firmware control test
```

| Task      | Core | Prio  | Trigger | Job |
|-----------|------|-------|---------|-----|
| `sense`   | 1    | max-2 | GPTimer 5 ms (ISR on core 1) | sampling slot + control loop |
| `stream`  | 0    | 6     | queue   | format frames → transport |
| `con_usb` | 0    | 5     | USB RX  | commands |
| `tcp_srv` | 0    | 5     | socket  | commands over WiFi |
| `sys`     | any  | 3     | 1 s     | battery, LEDs, sleep decisions |
| `leds`    | any  | 2     | 20 ms   | LED patterns |
| WiFi/lwIP | 0    | —     | —       | |

## 2. Parallel I²C timing

100 kHz, 4 quarter slots of 2.5 µs per bit (SDA changes in the middle of SCL low). Each
START/byte/STOP runs with interrupts masked on core 1, and every edge is timed from the
CPU cycle counter, so the clock inside a byte is square. `i2c freq 200000` can be tried
(not standard, but supported by these sensors). If more is ever needed, the next step is
the LCD_CAM parallel peripheral with DMA, not interrupts.

## 3. Sampling: fixed 200 Hz, identical slots

GPTimer ticks every 5 ms. Every slot does exactly the same work in the same order, so bus
activity is constant and reproducible:

| # | Action | Bus time @100 kHz |
|---|--------|-------------------|
| 0 | **trigger** 6 × TMAG5273 (standby/trigger mode, one write) | ~0.3 ms |
| 1 | read 9 × LPS28DFW (conversion started in the previous slot) | ~0.9 ms |
| 2 | **trigger** all 9 (one broadcast write; fixed offset from the timer edge) | ~0.3 ms |
| 3 | LSM6DSV (hardware I²C) | ~0.4 ms |
| 4 | read 6 × TMAG5273 (X, Y, Z, angle; converted during 1–3) | ~1.1 ms |
| 5 | control loop, publish frame | < 0.1 ms |
|   | **total** | **~3.0 ms of 5 ms** |

- Frame timestamp = trigger instant of the pressure it carries. The magnetic data is
  the middle of its conversion, ~0.5 ms into the slot (`m_t_us` internally).
- TMAG conversion (3 axes, +70 µs start): 8x ≈ 0.7 ms, 16x ≈ 1.4 ms, both done before
  step 4; 32x ≈ 2.9 ms, step 4 waits for it.
- `sense stats` reports `missed_slots`, `max_slot_us` and `max_jitter_us` (trigger
  deviation from the ideal 5 ms grid).
- Pressure averaging defaults to 8 (the conversion must finish within one slot; `stale`
  flags show it if not). Range 4060 hPa (absolute: ambient + pressing).
- Lower rates: decimate **on the host with filtering**. The firmware's `stream on <div>`
  only subsamples (no filter), so keep it for low-bandwidth links.

Sampling rate and the pulse (for the lab): CGC compares the waveform at 3 positions ×
3 hold-down depths. What matters is amplitude vs applied pressure and waveform shape.
The pulse spectrum reaches ~15–20 Hz, so 200 Hz with host-side filtering avoids aliasing
(motor vibration, tremor). All 9 sensors are sampled at the same instant, so any
inter-position timing analysis (transit time Cun→Chi ≈ 3–6 ms) has zero skew.

## 4. Mechanics that shape the control (per branch)

- Spool Ø4 mm → 12.6 mm of cord per output turn. Full travel 6.4 mm ≈ 0.51 turn (~183°),
  531:1 gear motor.
- The motor can only pull. Release relies on the return magnets (right, vertical).
- Shaft TMAG on the arm's sensor PCB (SDA1), beside the shaft magnet, rotation plane XZ
  (non-linear → calibration LUT). Platform TMAG on the main PCB (**SDA3**), sees a magnet on
  the arm. Lane positions are defined once in `main/sense.h` (`SENSE_SHAFT_IDX`, `SENSE_PLAT_IDX`).
- Protection platform (cord anchor) is held by 2 magnets (left, horizontal) and lifts only
  under overload.

## 5. Calibration

Host side: GUI **Calibration** tab → `pulsesensor/calrun.py` (procedure) and
`pulsesensor/calib.py` (math). Results go to `Tools/calib/<branch>_<type>_<date>.json`.
When a run ends the GUI offers to upload it (or **Open result...** + **Upload shown** for an
older file): it sends `cal` commands for that part only; `cal <b> commit` validates and
stores them in NVS. The platform run reads the shaft calibration from the device
(`cal <b> shaft show`: 8 lines `lut <start> <32 values in 0.01 deg>`, then
`OK shaft=1 xc= zc= a= b= rot= n=256`), so no shaft file is needed on the PC; its upload sends
the platform table only, after checking the device still holds that same shaft calibration.
With firmware that can't report it, the GUI falls back to the newest shaft file on the PC and
sends the table together with that shaft calibration.

**Shaft (cord removed).** Constant duty, several turns, both directions, 200 Hz.
Ellipse fit of (X, Z) → raw phase φ. The whole motor run is recorded (device time) and
only the steady parts are used (grey in the plots): the ends by full-turn times (the same
raw φ starts and ends a turn, so the distortion cancels; within 0.25 % of the run's trend,
which follows the fast turns: spin-up, braking and dips only slow it), dips in the middle
by a > 1.5° step of the residual (mean over the turn after minus the turn before), where
the run is split and the dip dropped. The speed (+ a slow drift) and offset of each steady
piece and the non-linearity are fitted jointly. The 256-bin table is averaged over all
turns. Runs with < 1 steady turn or a non-monotonic angle are rejected. The raw samples are
saved as `<b>_shaft_<time>_raw.csv` next to the result (`calrun.refit_shaft_raw()` fits
them again). Synthetic test: a 31° p-p non-linearity
corrects to 0.25° rms.

**Platform (cord attached, start at the top).** Top = least cord tension, the return
magnets hold the arm up; winding the cord pulls the arm down (sensor head out). The
tension direction is given, never detected by trial (rev 1: **−** winds); the cord is held
on the spool by friction, so the run never releases more than it wound. The direction in
which the calibrated shaft angle moves for a positive duty is taken from the shaft run
(rev 1: backwards on all branches) and stored as `asign`; motor polarity and magnet
orientation are independent, so it is never assumed. Firmware probes
(`ctrl <b> probe`, 200 Hz, brake within 80 ms): take-up until the arm moves (60° cap),
down until the arm stops while the shaft turns, then release exactly the wound angle. The
arm field is strongest at the top, so a probe that should wind stops at once if |B| rises
(`rise`: wrong sign, the cord is being released), and a table whose field grew along the
down sweep is refused. The top (x = 0) is where the arm starts to move; the table maps the
platform field (projected on its main axis) to cord travel.

Open check (yours): lift the protection platform by hand with the motor stopped and see
whether the shaft angle moves (stray field from the protection magnets).

## 6. Control and safety (`ctrl.c`, 200 Hz)

Estimates per branch: `x_shaft` (cord position from the calibrated shaft angle, unwrapped;
the turn nearest to `x_plat` is taken when sampling starts), `x_plat` (from the platform table,
extrapolation limited to ±1 mm), `p_dc` (mean of the 3 sensors, low-passed τ = 0.3 s: the zeroed
pressure when a pressure zero is stored, the same as the host plots; without one, relative to a
baseline captured at start / `ctrl zero`), and `p_fast`, the same low-passed only τ = 30 ms
(`press`/`force` stop their moves on it).

| Mode | Behavior |
|------|----------|
| `idle` | control does not drive the motor; manual jogs allowed |
| `pos <mm>` | P control on `x_shaft` with friction offset (`dmin`), duty limit (`dmax`) and slew. While the shaft is stuck short of the target (friction plus load), friction duty is added (+0.5 % per 5 ms, up to `dmax`) and kept while it moves; reset when the error changes sign. Inside the deadband it brakes and stays braked until the error leaves twice the deadband. `press`, `force` and `wave` use the same loop |
| `press <hPa>` | no fixed gain: the force per mm of cord differs between people and with depth (nothing in the air gap, then the tissue stiffens). **Approach** (stiffness unknown and far from the target): full duty (`dmax`) towards the bottom (top when releasing) until `p_fast` has covered `sfrac` (50 %) of the change, at least 0.1 mm, then brake. **Steps**: braked for `settle` (1 s), the value is the mean of `p_fast` over its last 0.85 s (about one beat); stiffness = change / cord moved since the previous point (after the approach: from where it first saw 15 % of the change, i.e. contact); move `sgain` (0.7) × error / stiffness when pressing, all of it when releasing. Moves of 0.12 mm and more: position moves at full duty, at most `sstep` (1.5 mm), braking on arrival. Smaller: **one timed pulse** at `dmax` (`motor_jog`, 2–40 ms, the driver brakes after it), its length from the cord each ms of pulse gave before (learned per direction; a pulse that does not move the cord makes the next one longer): a few hundredths of a mm. In contact but the stiffness unknown: a 0.04 mm pulse measures it (doubled until it shows). A move is cut short when `p_fast` passes the target by more than the tolerance plus the pulse ripple (measured while braked). **Hold**: within `stol` (4 %, at least 2 hPa / 0.03 N): braked. With `track` 1 (default): the value averaged over `htau` (8 s: the pulse and Mayer waves) still out of 1.5 × the band after at least that long → one pulse that changes it by at most `hstep` (2 %) of the target, then hold again; far off (4 × the band for 2 s: the wrist moved) → steps as above. `track` 0: holding never moves. **A new command** (another level, or the same mode again after a stop) keeps the stiffness and the pulse gains when the cord is within 0.3 mm of where they were measured: it settles and corrects from there with fine moves, no new approach, and acts on any error out of the tolerance. A winding move that advances < 0.05 mm in 0.5 s (blocked, or more force than the motor has) holds there, flags `stall` and makes no new steps until the next command. Nothing under the head: down to the bottom limit, hold, flag `range`. Typical (simulation, bench friction, motor spin-up 8 ms): 1.5–4.5 s to within 6 % from the top, 1–2 s for a small change (old rate loop: > 15 s on the device) |
| `retension` (auto) | slack detected → wind until shaft and platform agree, then resume. The duty rises from `retension` to `dmax` while the shaft does not turn; still stalled there → idle. `ctrl <b> rewind` does the same on demand for any length of loose cord (up to 90 %), then idles and clears the faults; with the arm behind the cord it unwinds instead (as `unwind`). It stops by position (cord and arm agree), not by the motor slowing down |
| `unwind` (auto) | breakaway → release the cord (duty `kp·mismatch + dmin`, between `relief` and `dmax`, so as fast as a position move while far away; more while the shaft does not turn) until `x_shaft − x_plat < slack/2`, so the protection platform drops back onto its magnets; then idle with the faults cleared. Gives up (idle, breakaway latched, no retry until `clear`/`rewind`/a new move) after releasing the largest mismatch seen + 0.5 mm (a fast push keeps growing it after the guard trips), below −1 mm, or on a stall. `ctrl <b> idle` / a motor command stops it the same way |
| `relief` (auto) | pressure > `pmax` or force > `fmax` → release until 85 % or the top (`x_shaft` = 0), then idle |
| `wave` | `ctrl wave [<mm> [<s>]]`: every calibrated branch follows a sine from the top to `mm` (default 3, limited to its travel − 0.2 mm) with period `s` (default 4), 120° between branches, fading in over the first cycle; runs until `ctrl park`, `ctrl all idle` or another command |
| `force <N>` | like `press`, on the calibrated force estimate (from `p_dc` / `p_fast` and the force table; guard `fmax`) |

Guards (+ = cord wound / platform toward the wrist):

| Guard | Signature | Action |
|-------|-----------|--------|
| slack | `x_plat − x_shaft > slack` (0.3 mm, above the offset when the move started) | `retension`, then the same target again. While releasing, the release pauses at half of it until the arm (lifted by the return magnets) catches up |
| breakaway | `x_shaft − x_plat > brk` (1.0 mm) | latch (refuse motion until it clears), `unwind` until cord and arm agree; needs shaft + platform calibration like every guard |
| overload | `p_dc > pmax` (1000 hPa) or force > `fmax` (8 N) | `relief` (or brake if uncalibrated) |
| stall | < 0.5° in 100 ms for 400 ms with the duty at its cap: `dmax` in `pos`/`press`/`force`/`wave`, the re-tension/unwind cap there, `stall_duty` (30 %) in `relief` | back off 300 ms, flag (re-tension/unwind: idle) |
| bottom | every target (pos, press, force, wave) is limited to `travel − 0.2 mm`: the platform calibration ends on the mechanical stop | press/force at that limit and still below target (nothing under the head): hold there, flag `range` |
| stroke | `x_shaft > travel + 0.2 mm` while winding | stop winding, flag |
| link lost | host program closed or silent for 5 s (WiFi, USB) | arms parked at the top |
| watchdog | `ctrl wdt <ms>` without `ping`/`ctrl` | branches under control go to 0 mm |

**Force.** Estimated from the pressure DC, with the table from the scale calibration
(see [Measurement.md](Measurement.md)): `cal <b> force <n>` then `cal <b> fp <start> <hPa> <N> ..`.
The cord stretch `x_shaft − x_plat` was a second estimate until Dec 2026. On rev 1, friction in
the cord path puts its pressing and releasing curves about 1 N apart, so it was removed. The
stored calibration keeps the old fields (unused), so calibrations saved before stay valid.
Calibration upload is staged per part: shaft, platform and force can each be uploaded alone.
On commit the uploaded parts are validated and the others are kept, except that a new shaft
invalidates the platform table (different angle frame). `cal <b> force off` disables the
force calibration (done automatically before a new force calibration run).

All gains and thresholds can be changed at runtime with `ctrl set <name> <value>`
(`ctrl params`). **The thresholds must be checked on hardware.** Slack and breakaway
must sit above the real cord/structure stretch at maximum force, so watch
`x_plat − x_shaft` in the GUI Control tab while pressing.

Verified on the PC: `Tools/tests/host` compiles the unmodified `ctrl.c` against stubs and
runs the closed-loop scenarios against a plant model. The calibration comes from the real
Python pipeline (`tests/gen_cal_cmds.py`). Scenarios: position, release, pressure on skin,
slack/re-tension, breakaway latch, overpressure relief, stall at an early stop without a
false breakaway, 0.2 mm steps against a growing load with friction (no stall, no hunting),
force control from pressure (with a scale-style calibration in the simulation), force
overload relief, partial calibration uploads. Press / force speed: bench gearbox friction
(grows with the load), a pulse of 10 % of the pressure, soft / medium / stiffening tissue
(the skin model can stiffen: `ks2`), a level sweep (2 → 4 → 1 N), tissue giving way while
holding, a blocked arm; fine moves with a motor that spins up in ~8 ms: 1.5 → 1.2 N on a stiff
wrist, Force again after a stop with the tissue relaxed (no new approach), 90 s of drift plus
Mayer waves while holding (few, small corrections), `track 0`. It also showed that the old force calibration
must be off during a new one, and that `brk` must exceed the normal stretch. This test found two host/firmware convention bugs before hardware
(table printing precision, flat table start), both fixed.

## 7. Power, wake and LEDs

- Deep sleep after **5 min** with no USB, no host (USB commands in the last 30 s or a WiFi
  client) and no stream (`power timeout <s>`, 0 = never). Below 3.3 V for 10 s without USB:
  shutdown.
- Wake: USB insertion (always boots) or the **flip gesture** face up → face down → face up
  within 1 s. LSM6DSV 6D orientation interrupt, latched on INT1. Each intermediate wake
  only reads the orientation and sleeps again within a few ms. The face-down step arms a
  1.2 s timer that cancels a half-done gesture. Bootloader image validation is skipped on
  deep-sleep wakes for speed. The "face up" axis (Z+) is set in `main/flip.c`.
- LEDs:

| Condition | LED |
|-----------|-----|
| USB, charging (< 4.1 V) | red breathing |
| USB, charged, no host | green breathing |
| no host / host connected / streaming | steady / blink / flash |
| ... with V_BAT < 3.5 V and no USB | same patterns in red |

## 8. WiFi

The device is a WiFi client (station) of the home/lab router, 2.4 GHz. It appears as
`pulsesensor.local`, and the TCP server on port 3333 speaks exactly the USB protocol. It has no
AP mode: an AP can't sleep its radio, and the PC would lose its own network. Where no suitable
network exists (login pages, user names, client isolation), use the PC's Mobile Hotspot
(2.4 GHz) as a normal saved network.

Set it up over USB with the **WiFi...** button of the GUI, or with the commands:

| Command | Action |
|---------|--------|
| `wifi` | state, network, IP, signal, last error (`password`, `not_found`, `security`, `no_ip`, `refused`) |
| `wifi scan` | visible networks, strongest first |
| `wifi set "<ssid>" "<password>"` | save (up to 4 networks, NVS) and connect now |
| `name [<name>]` | name on the network: `<name>.local`, letters, digits, `-` (default `pulsesensor`) |
| `wifi list`, `wifi forget "<ssid>"`, `wifi clear` | saved networks |

Arguments in quotes may contain spaces (`\"` and `\\` are escapes). Names in replies are
percent-encoded. With several saved networks the device joins the strongest one and retries
every 2–10 s.

**Lost link.** One client at a time. A client that sends nothing for 5 s
(`LINK_WIFI_SILENCE_S`) is dropped. Whenever a client leaves (closed, crashed, out of reach),
its stream stops and the arms are parked at the top. The Python transport sends an empty line
every second, so it is the program that holds the link, not the PC; other clients must do the
same. Over USB the same rule applies once a program has sent such an empty line with echo off;
a person typing in a terminal is not timed out. It doesn't count
as `ping`, so `ctrl wdt` still detects a hung application. The GUI reports a lost connection
after ~6 s without data and never restarts the stream or the control by itself.

**Finding the device.** Host: `Device("tcp://pulsesensor.local:3333")`. If the name doesn't
resolve, the last known IP is tried (`~/.pulsesensor.json`) and the name in the answer to `ver`
is checked. With several devices, give each its own name (GUI: **WiFi...** → Device name); the
port box lists all devices this PC has seen. Two devices with the same name: the second one
becomes `<name>-2.local`.

There is no access control: anyone on the same network can connect and move the motors.

WiFi stays in modem sleep while streaming. Stream at 200 Hz ≈ 70 KB/s.

## 9. Status

| # | Phase | State |
|---|-------|-------|
| 0–1 | Skeleton, safe states, USB console, bring-up commands | builds |
| 2 | Drivers, fixed 200 Hz slot sampling, ASCII stream | builds |
| 3 | Host tools + GUI | sim-tested |
| 4 | Motor control layer (estimation, modes, ramps, stall) | host-tested (C) |
| 5 | Power management, LED table | builds |
| 6 | Flip wake | builds |
| 7 | Calibration (host + upload + NVS + on-device use) | sim/host-tested |
| 8 | Closed loop + safety guards | host-tested (C) |
| 9 | WiFi STA + mDNS + TCP | builds; host transport + GUI tested against a fake device |
| 11 | Force calibration (scale) + force control + pulse sweep | host/sim-tested (C + Python) |
| 10 | Polish: sleep current measurement, OTA (optional), threshold tuning on HW | after first boards |

Nothing has run on real hardware yet. The first board will validate the rest:
[Bringup.md](Bringup.md).

## 10. Protocol

Line-based ASCII on every transport, `\n` terminated.

```
> cmd arg1 arg2          host → device
< data lines...          reply body
< OK [k=v ...]           reply end
< ERR <code> <text>      reply end
< #EVT <name> [data]     async event
< #HDR / #SCALE          stream column names / scale factors (on stream start)
< $D,<seq>,<t_us>,...    stream frame (columns in main/stream.h)
```
