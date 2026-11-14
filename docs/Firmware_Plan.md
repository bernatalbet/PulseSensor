# Firmware Implementation Plan

ESP-IDF v6.0.x, C, target esp32s3. Host tools in Python (`Tools/`).

## 1. Architecture

```
main/
  app_main.c       init order, safe states first
  sys.c            rail on/off sequences, battery + LED supervisor, deep sleep
  sense.c          slot-scheduled sampling engine (core 1, GPTimer)
  stream.c         ASCII sample stream to the active transport
  proto.c          common ASCII command set (USB now, TCP later)
  console_usb.c    USB-Serial-JTAG transport
components/
  board/           pin map, safe pin states, rail switch, deep sleep entry
  pbus/            9-lane parallel bit-banged I2C, 100 kHz, shared SCL
  lps28dfw/        pressure, lane-parallel, broadcast one-shot trigger
  tmag5273/        3D Hall, lane-parallel
  imu/             LSM6DSO on hardware I2C
  motor/           TMI8118 over MCPWM, 20 kHz
  battery/         BATT_GATE pulse + ADC
  leds/            LEDC pattern engine
  (next) branch/   per-branch control + safety, calib/ LUTs in NVS, link_wifi/
Tools/
  pulsesensor/     python lib (transport, protocol, stream parser)
  ps_gui.py        control panel: status, settings, motors, live plots, recording, console
  ps_term.py       text console        ps_bringup.py  automated board check
  ps_record.py     headless CSV recording
```

### Cores and tasks

| Task      | Core | Prio | Trigger | Job |
|-----------|------|------|---------|-----|
| `sense`   | 1    | max-2| GPTimer 5 ms (ISR on core 1) | slot schedule below; later also the motor control loop |
| `stream`  | 0    | 6    | queue   | format frames → transport |
| `con_usb` | 0    | 5    | USB RX  | command parser |
| `sys`     | any  | 3    | 1 s     | battery, LEDs, (later) timeouts and sleep |
| `leds`    | any  | 2    | 20 ms   | LED patterns |
| WiFi      | 0    | —    | —       | (phase 9) |

### Parallel I2C timing

100 kHz, 4 quarter slots of 2.5 µs per bit (SDA changes in the middle of SCL low). Each
START/byte/STOP runs with interrupts masked on core 1, and every edge is timed from the CPU
cycle counter, so the clock inside a byte is square with jitter in the tens of ns. Between
bytes there is a short gap (as with hardware masters). A timer interrupt every 2.5 µs is
not used: ISR entry/exit on the S3 is ~1 µs, which would load the core about the same and
add jitter. If more bus speed is needed one day, the next step is the LCD_CAM parallel
peripheral with DMA, not interrupts.

### Sampling: reserved slots

GPTimer ticks every **5 ms** (slot). A pressure frame = N slots; rate is configurable,
**default 50 Hz** (N = 4). Fixed order inside the slots:

| Slot | Action | Bus time @100 kHz |
|------|--------|-------------------|
| 0, first thing after the timer edge | **pressure trigger** (broadcast one-shot, all 9 sensors) | ~0.3 ms |
| every slot | 6 × TMAG5273 (X, Y, Z, angle) → motor control | ~1.1 ms |
| 0 | LSM6DSO (hardware I2C) | ~0.4 ms |
| N−1 | pressure read (this frame's conversion) → frame published | ~0.9 ms |

- The trigger is always the first bus action after the hardware timer edge, so the
  pressure sampling period is set by the timer: exactly 20.000 ms at 50 Hz. The trigger
  instant is the frame timestamp. `sense stats` reports `max_jitter_us` to verify it.
- All 9 sensors convert from the same write, so samples are simultaneous across the 3×3 matrix.
- Worst slot ≈ 2.3 ms of 5 ms. If a slot ever overruns, `missed_slots` counts it and the
  slot numbering stays locked to the timer.
- At 200 Hz (N = 1) the read moves to the start of the slot, before the trigger
  (`p_delay_frames=1` in the stream header).
- Lower rates allow more averaging: at 50 Hz the conversion has 15 ms, so the default is
  AVG = 16. If `press` reports `stale`, the conversion did not finish in time.
- LPS28DFW range: 4060 hPa by default (2048 LSB/hPa), because it reads absolute pressure
  (ambient + pressing). `sense press 1260 16` doubles the resolution if DC stays low.

Sampling rate and the pulse (for the lab):
- The CGC method compares the waveform at 3 positions × 3 hold-down depths. What matters
  is **amplitude vs applied pressure** and **waveform shape**; timing between positions is
  secondary. All 9 sensors are sampled at the same instant, so any inter-position timing
  analysis has zero skew.
- The pulse spectrum reaches ~15-20 Hz, and features such as the dicrotic notch are
  10-30 ms wide. 50 SPS (Nyquist 25 Hz) is borderline, and the sensor averages only
  over its few-ms conversion, so content above 25 Hz (motor vibration, tremor) can alias.
- Recommendation: record lab data at **200 Hz** (sensor maximum, fits the bus) and
  filter/decimate on the host. 50 Hz is fine for live viewing.
- Transit time Cun→Chi (36.8 mm at ~6-12 m/s) is ~3-6 ms. If ever needed, it comes from
  cross-correlation of simultaneous samples, not from staggered sampling.

## 2. Mechanics that shape the control (per branch)

- Spool Ø4 mm → 12.6 mm of cord per output turn. Full platform travel is 6.4 mm, so
  **~0.51 turn (~183°)** covers the whole stroke. With 531:1 reduction that's ~272
  motor turns. No multi-turn bookkeeping is needed in operation; firmware still unwraps
  the angle continuously for safety.
- The motor can only **pull** (tension). Release relies on the return magnet.
- Shaft magnet is next to the sensor (not on-axis), and the rotation plane is **XZ**. The
  on-chip CORDIC angle will be non-linear → LUT.

## 3. Calibration (phase 7)

### 3.1 Shaft angle (cord NOT assembled)

1. Run the motor at a constant duty (several turns; unloaded the output speed is
   constant, and the TMAG sample rate is far above the rotation rate).
2. Record raw X, Z (and Y) at 200 Hz for N full turns, in both directions.
3. Host: fit the ellipse/offset of (X, Z), compute the raw phase φ = atan2. True angle is
   θ = 360°·(t − t₀)/T_turn. Average over turns (gear ripple is at motor-side frequencies
   and averages out). Build the LUT φ → θ (e.g. 256 points) and check that φ is monotonic.
4. Store in NVS: offsets/gains + LUT. Firmware computes θ at 200 Hz.

Implemented on the host: GUI **Calibration** tab → `pulsesensor/calrun.py` (procedure) +
`pulsesensor/calib.py` (math). The speed of each run, its offset and the non-linearity are
fitted jointly (a non-integer number of turns would otherwise bias the speed). The table is
a 256-bin average over all turns. Runs with < 1 turn or a non-monotonic angle are rejected.
Results go to `Tools/calib/<branch>_shaft_<date>.json`. Tested on synthetic data:
a 31° p-p non-linearity is corrected to 0.25° rms (`Tools/tests`).

Open check (yours): lift the protection platform by hand with the motor stopped and see
whether φ moves. If it does, the breakaway magnets disturb the shaft sensor and we'll
need a correction (e.g. a 2-D table, or compensation from the platform sensor).

### 3.2 Platform height (cord assembled, protection platform not lifted)

1. Move slowly from the top to the bottom of the stroke and back, using the calibrated θ.
2. Record platform TMAG X, Y, Z vs θ.
3. Store the table θ → expected platform field (B_x, B_y, B_z). Its inverse gives the
   measured cord position from the platform sensor alone.

Implemented as host-side jog steps at 200 Hz sampling:
- tension direction auto-detected (from the released top, only the tension direction
  moves the arm)
- down sweep until the shaft stalls at the bottom stop (low duty limits the stall force)
- up sweep until the arm stops following (slack), then wind back until it moves again
- slack samples are excluded from the table
- the result shows travel, sensitivity (mT/mm), monotonicity and down/up hysteresis

This yields two independent estimates of the same cord position:

- `x_shaft` = position from the shaft angle (what the motor has wound)
- `x_plat` = position from the platform sensor (where the platform actually is)

## 4. Safety rules (firmware-enforced, independent of the host)

Sign convention: + = cord wound / platform toward the wrist.

| Situation | Signature | Action |
|-----------|-----------|--------|
| Pressing on skin (normal) | tension commanded, `x_shaft` and `x_plat` both barely move, pressure DC rises | allowed, limited by max pressure / duty / time |
| **Slack**: platform held down while releasing | release commanded, `x_shaft` decreases, `x_plat` does not follow (`x_plat − x_shaft` > thr) | stop releasing, wind back (tension direction) until `x_shaft ≈ x_plat` |
| **Breakaway**: protection platform lifted | `x_plat` moves up with `x_shaft` constant (`x_shaft − x_plat` > thr) | stop motor, latch fault, report |
| Stall | duty applied, θ not moving for N ms | stop, report (normal near max force; limit time) |

Plus: rail off → all motor inputs and SCL low. Max duty, ramped duty, soft stroke limits
from calibration, max DC pressure per branch, and a host-link watchdog while motors are active.

## 5. Phases

| # | Phase | State |
|---|-------|-------|
| 0–1 | Skeleton, safe states, USB console, bring-up commands | done, builds (not run on HW yet) |
| 2 | Sensor drivers, slot-scheduled sampling, raw ASCII stream | done, builds |
| 3 | Host tools: lib, console, bring-up, recorder, **GUI** | done (GUI v1) |
| 4 | Motors: angle unwrap, ramps, duty limits, stall detection | next |
| 5 | Power management: auto sleep, wake causes, LED states | |
| 6 | Flip wake (LSM6DSO 6D / FSM) | |
| 7 | Calibration (shaft LUT, platform table) + GUI wizard | host side done (GUI tab, sim-tested); firmware NVS + on-device use next |
| 8 | Closed loop (angle → pressure) + safety table above | |
| 9 | WiFi STA + mDNS + TCP, same protocol | |
| 10 | Polish: sleep current, OTA (optional) | |

## 6. Protocol

Line-based ASCII on every transport, `\n` terminated.

```
> cmd arg1 arg2          host → device
< data lines...          reply body
< OK [k=v ...]           reply end
< ERR <code> <text>      reply end
< #EVT <name> [data]     async event
< #HDR / #SCALE          stream column names / scale factors (on stream start)
< $D,<seq>,<t_us>,...    stream frame (see main/stream.h)
```
