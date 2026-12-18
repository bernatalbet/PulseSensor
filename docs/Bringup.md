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
| 2 | `status` | `usb=1 rail=1 imu=0x6A or 0x6B` (USB present → rail turns on by itself) |
| 3 | `rail off`, then measure with a DMM | VCC_EN (IO4) ≈ 3.1 V, switched rail ≈ 0 V, SCL (IO33) = 0 V, M*_PWM = 0 V |
| 4 | `bat` | `vbat_mv` within ±50 mV of your DMM. Scope IO5: one ~1.5 ms low pulse per second |
| 5 | LEDs | USB present → red breathing (< 4.1 V) or green breathing |

## 2. Sensor rail and parallel I²C

| Step | Command | Expect |
|------|---------|--------|
| 1 | `rail on` | Rail ≈ 3.1 V, no brownout reset (`status` → `reset` unchanged) |
| 2 | Scope SCL + one SDA during `scan` | Clean edges at 100 kHz, low level < 0.4 V |
| 3 | `scan` | `pbus 0x35 A1,A3,B1,B3,C1,C3` and `pbus 0x5C A1..C3` |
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

## 4. Calibration and control (GUI)

| Step | Action | Expect |
|------|--------|--------|
| 1 | Calibration tab → branch A → **shaft** (cord removed) | ≥ 2 turns per direction, monotonic, residual < ~1° rms |
| 2 | (your check) lift the protection platform by hand, motor stopped | Magnetic tab: shaft angle barely moves |
| 3 | Cord on, arm at the **top** (least cord tension, magnets holding it up) → **platform**, tension direction **−** on rev 1 | travel ≈ 6.4 mm, monotonic ≈ 100 %. If the arm goes up instead, the run stops (`rise`) and nothing is saved |
| 4 | Answer **Yes** to "Upload it now?" after each run (or **Open result...** + **Upload shown**) | `uploaded A: ... shaft=1 platform=1` |
| 4b | GUI → **Device status** | Shows what is stored per branch and what is still missing |
| 5 | Start stream, Control → A **Pos** 1.0 / 3.0 / 0.5 mm | Control tab: x_shaft follows; x_plat agrees within ~0.1 mm |
| 6 | Press the head with a finger while holding a position | `x_plat − x_shaft` stays below `brk` (1.0 mm) until the protection really lifts. Use it to tune `ctrl set brk` / `slack` |
| 7 | Push the head until the protection lifts | `ARM NOT FOLLOWING THE CORD`, mode UNWIND: the cord is given back until cord and arm agree (the protection drops back on its magnets), then idle with the fault cleared. Still held up: it stops after releasing the largest mismatch seen + 0.5 mm. A fast push from far down must still re-seat it, fault latched; **Clear** or **Rewind** tries again |
| 8 | Hold the arm down, command a release | `FAULT slack`, mode RETENSION, then it holds |
| 9 | Rubber (Shore 10A) on a scale under the head → Calibration → **Force** | tables from pressure and from stretch, compliance mm/N, suggested `brk` |
| 10 | Upload when asked (force source in the Force box), Control → **Force** 1 / 2 / 3 N on the rubber | scale reads the set force |
| 11 | On the wrist: **Zero pressure** (nothing touching), then **Pulse sweep** 0.5:0.5:5 N | amplitude curves per sensor, optimal force per branch, CSV in `Tools/sweeps/` |

## 5. Deep sleep, wake, LEDs

| Step | Action | Expect |
|------|--------|--------|
| 1 | With USB connected, `sleep` | Wakes immediately (USB_PRESENT high), `status` → `wake=usb reset=deepsleep` |
| 2 | Battery only, disconnect the host (default timeout 30 s) | Green steady → deep sleep after 30 s, LEDs off |
| 3 | Flip: face up → face down → face up within 1 s | Boots (LED on). A single flip or a slow one does not |
| 3b | Battery connected without USB (power-on reset) | Stays in deep sleep (LEDs off) until a flip or USB |
| 4 | Sleep current (battery, DMM or PPK2) | Only ESP32-S3 deep sleep + LSM6DSV low-power + DC-DC Iq (tens of µA expected) |
| 5 | LEDs | USB charging: red breathing; charged: green breathing; host connected: blink; streaming: flash |

If the flip doesn't work, check the IMU orientation: `imu` shows which axis reads ±1 g
face up. The face-up axis is set in `main/flip.c` (rev 1: Z−, i.e. `az` ≈ −1 g face up).

## 6. WiFi

| Step | Action | Expect |
|------|--------|--------|
| 1 | GUI over USB → **WiFi...** → Scan, choose, password, **Save and connect** | `Connected to ...` with IP and signal. A wrong password is reported |
| 2 | **Switch this program to WiFi** (or port box `tcp://pulsesensor.local:3333` → Connect) | Same GUI over WiFi |
| 3 | `python Tools/ps_record.py wifi.csv -s 300 --port tcp://pulsesensor.local` | ~60000 rows, 0 gaps; `q_drops` stays 0 |
| 4 | **Nothing on the wrist.** Branch A at 1 mm, then turn off the PC's WiFi | Branch goes back to 0 mm within ~5 s; the GUI reports the lost connection |
| 5 | Same, but put the PC to sleep | Same; after waking the PC, Reconnect works (flip the device if it went to sleep) |
| 6 | Same, but power off the router | Same; the device rejoins by itself when the router is back |
| 7 | **Nothing on the wrist.** Branch A at 1 mm, then Disconnect / close the GUI (WiFi and USB) | Arm goes to the top: at once over WiFi, after ~5 s over USB |
| 8 | Stream over USB, then pull the cable | Stream ends, rail off; on battery deep sleep after 30 s without a WiFi client |
| 9 | Battery current: WiFi idle, and streaming | Write the values down (modem sleep should keep the idle average low) |

## Automated

```
pip install -r Tools/requirements.txt
python Tools/ps_bringup.py            # sensors, IDs, LEDs
python Tools/ps_bringup.py --motors   # plus motor jogs (interactive y/n)
python Tools/tests/test_link.py       # no device needed: network transport
python Tools/tests/test_gui_wifi.py   # no device needed: WiFi window, lost connection
```
