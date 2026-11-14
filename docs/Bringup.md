# Board Bring-up Procedure

Firmware: phase 0–1 (`v0.1.0`). Every command below is typed in `idf.py monitor` or
`python Tools/ps_term.py`. Replies end with `OK ...` or `ERR ...`.

## 0. Before power

- Current-limited supply on V_BAT (e.g. 3.8 V, 200 mA limit) for the very first power-up.
- Mechanics: cords **unhooked** or platforms free, for the first motor jogs.

## 1. Boot and safe states

| Step | Command / action | Expect |
|------|------------------|--------|
| 1 | Plug USB, `idf.py flash monitor` | `#EVT ready`, log `reset=... wake=... usb=1` |
| 2 | `status` | `usb=1 rail=0 imu=0x6A or 0x6B` |
| 3 | Measure with a DMM | VCC_EN (IO4) ≈ 3.1 V, switched rail ≈ 0 V, SCL (IO33) = 0 V, M*_PWM = 0 V |
| 4 | `bat` | `vbat_mv` within ±50 mV of your DMM. Scope IO5: one ~1.5 ms low pulse per second |
| 5 | LEDs | USB present → red breathing (< 4.1 V) or green breathing |

## 2. Sensor rail and parallel I²C

| Step | Command | Expect |
|------|---------|--------|
| 1 | `rail on` | Rail ≈ 3.1 V, no brownout reset (`status` → `reset` unchanged) |
| 2 | Scope SCL + one SDA during `scan` | Clean edges at 100 kHz, low level < 0.4 V |
| 3 | `scan` | `pbus 0x35 A1,A2,B1,B2,C1,C2` and `pbus 0x5C (or 0x5D) A1..C3` |
| 4 | `id` | `errors=0`: all 9 LPS28DFW `who=B4`, 6 TMAG5273 `mfr=5449`, range `133/266mT` |
| 5 | `i2c freq 400000`, then `id` again | still `errors=0` |
| 6 | `rail off` | rail 0 V, SCL 0 V |

Raw access, e.g. LPS28DFW CTRL_REG1 on branch A:
`i2c r A 0x5C 0x10 1`, `i2c w A1,B1 0x35 0x00 0x00`.

## 2b. Sensor readings (rail on; sensors are configured automatically)

| Step | Command | Expect |
|------|---------|--------|
| 1 | `press` | 9 lanes ≈ ambient (~1013 hPa) ±1 hPa, no `stale`, plausible °C |
| 2 | Press a finger on each sensor | That lane rises |
| 3 | `mag` | 6 lanes, \|B\| of a few mT to tens of mT near magnets. Turn a shaft by hand → its `ang` moves |
| 4 | `imu` | \|a\| ≈ 1 g, gyro ≈ 0 at rest |
| 5 | `stream on`, wait 10 s, `stream off`, `sense stats` | `missed_slots=0`, `max_slot_us` < 5000, `max_jitter_us` small (tens of µs), `q_drops=0` |
| 6 | `python Tools/ps_gui.py` → Start stream, "Pulse view" | Live 3×3 pressure; pulse visible on the wrist; "Pulse matrix" tab shows which sensor sees the largest pulse |

## 3. Motors (rail on)

`motor A 30 150`: 30 % for 150 ms, then automatic brake. `motor A -30 150`: other
direction. `motor all coast`. Max 60000 ms per jog (long runs are for the cord-free shaft calibration). Check on the scope that the idle
inputs are HIGH/HIGH (brake) and that the PWM input shows 20 kHz with its **low** time = duty.

## 4. Deep sleep and wake

| Step | Action | Expect |
|------|--------|--------|
| 1 | With USB connected, `sleep` | Wakes immediately (USB_PRESENT is high), console comes back, `status` → `wake=usb reset=deepsleep` |
| 2 | Battery-only sleep / sleep current | Phase 5 (automatic sleep after timeout) |

Wake-on-flip needs the phase-6 IMU configuration.

## Automated

```
pip install -r Tools/requirements.txt
python Tools/ps_bringup.py            # sensors, IDs, LEDs
python Tools/ps_bringup.py --motors   # plus motor jogs (interactive y/n)
```
