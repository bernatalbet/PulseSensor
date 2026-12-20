# PulseSensor — System Description

Battery-powered wrist device that reproduces the TCM radial-pulse reading at the three
classic positions **Cun (distal), Guan (middle), Chi (proximal)**. Each position has a
motorized platform that presses the radial artery with a controlled force while a row of
pressure sensors records the pulse waveform (a large DC pressure plus the small AC pulse).

MCU: **ESP32-S3-MINI-1-N8** (8 MB flash, no PSRAM). Framework: ESP-IDF v6.0.x.

---

## 1. Mechanical concept

### 1.1 Sensor matrix (top view)

![Sensor matrix, top view: 3 branches (Chi, Guan, Cun) 18.4 mm apart along the radial artery, each with 3 pressure sensors P1-P3 at 3.3 mm pitch across it](img/sensor_matrix.svg)

- 3 identical **branches** (A, B, C), 18.4 mm apart along the artery.
- Each branch: 3 pressure sensors in a row **perpendicular** to the artery, 3.3 mm pitch →
  a 3 × 3 matrix with a 3.3 mm × 18.4 mm grid.
- The sensors sit under a soft silicone rubber in contact with the wrist. Three sensors per
  branch raise the chance that at least one is centered on the artery, so a low amplitude
  can be told apart from a misaligned sensor. (If all three turn out to read the same signal,
  the redundancy is harmless.)

### 1.2 Actuation (per branch)

- Mini planetary gear motor, high reduction ratio, driven by a **TMI8118** H-bridge.
- A thin **Dyneema** cord is wound on the output shaft and pulls the platform toward the
  artery. The motor can only add tension; it cannot push.
- A weak **return magnet** pulls the platform up, so the cord always keeps some tension and
  never goes slack.
- **Breakaway protection**: the sensor platform is held to its carrier by 2 magnets. If an
  external force exceeds their holding force, the platform pops up instead of breaking
  the cord or mechanism.

### 1.2b Drive numbers

- 6 mm coreless gear motor NFP-612-531-MG, 4-stage planetary, **531:1**.
- Spool Ø4 mm on the output shaft → 12.6 mm of cord per turn. Full platform travel is
  6.4 mm ≈ **0.51 turn (~183°)**.

### 1.2c Bodies and magnets (per branch)

- **Fixed:** housing + main PCB. The **platform TMAG** (SDA3) is soldered on the main
  PCB and sees a magnet glued on the primary arm.
- **Primary arm** (moves with every press): carries the motor, the spool and the sensor
  head. The head is a small PCB with the 3 pressure sensors on the wrist side and the
  **shaft TMAG** (SDA1) on the other side, next to the shaft magnet. It is connected to the
  main PCB through a 6-pin FPC (VCC, GND, SCL, SDA1, SDA2, SDA3).
- **Protection (secondary) platform:** normally fixed, held down by 2 magnets (left,
  horizontal). The cord runs from the motor spool to it and shares the arm's pivot. It only
  lifts under mechanical overload.
- **Return magnets** (right, vertical): pull the arm up, so the cord stays taut.

### 1.3 Position feedback (per branch)

There is no current sensing. Feedback comes only from two TMAG5273 3D Hall sensors:

| Sensor          | What it sees                                      | Output after calibration      |
|-----------------|---------------------------------------------------|-------------------------------|
| **Shaft TMAG**  | Diametrically magnetized magnet on output shaft, magnet beside the sensor, field rotates in **XZ** | Shaft angle (non-linear → LUT)|
| **Platform TMAG** | Fixed on the structure, sees the moving platform | Platform height (non-linear → LUT) |

**Breakaway detection**: platform height changes while the shaft angle does not (or does
not match the height predicted from the shaft angle). The same check runs while the motor
moves: if the measured height drifts from the height predicted by the shaft angle, the
motor is lifting the breakaway platform, which counts as a fault.

---

## 2. Electronics

### 2.1 Sensors per branch

| Qty | Part             | Function                          |
|-----|------------------|-----------------------------------|
| 3   | LPS28DFWTR       | Pressure (DC + pulse AC)          |
| 2   | TMAG5273A2QDBVR  | Shaft angle / platform height     |
| 1   | TMI8118          | Motor H-bridge                    |

Total: 15 I²C devices with fixed or colliding addresses. They are reached through a
**bit-banged parallel I²C bus**: one shared SCL and 9 independent SDA lines.

| Line   | Devices on it                       |
|--------|-------------------------------------|
| SCL    | All 15 devices (push-pull GPIO + 200 Ω series) |
| SDA1   | Pressure sensor P1 + **shaft** TMAG |
| SDA2   | Pressure sensor P2 only |
| SDA3   | Pressure sensor P3 + **platform** TMAG (main PCB) |

**Physical order ≠ net number.** Along the arm the sensors sit in the order net SDA1, SDA3,
SDA2 (net SDA3 reaches the middle sensor; checked by pressing each one). The firmware
numbers lanes by **physical position**, so lane A1/A2/A3 = first/middle/last sensor
and the platform TMAG appears on lane **2** (A2, B2, C2). Every tool (`press`, `id`,
stream columns `pA1..pC3`, GUI matrix) uses this numbering.

The SDA GPIOs run open-drain, each with its own 4.7 kΩ pull-up to the switched sensor rail.

### 2.2 TMI8118 truth table (inverted logic)

| IN_L | IN_R | Outputs                       | Use            |
|------|------|-------------------------------|----------------|
| L    | L    | Both Hi-Z                     | Coast          |
| H    | H    | Both low                      | **Brake (idle)** |
| H    | L    | OUT1 low, OUT2 high           | Drive dir. 1   |
| L    | H    | OUT1 high, OUT2 low           | Drive dir. 2   |

Idle is both inputs high (brake). To drive, hold one input high and apply a 20 kHz PWM to
the other; the low time of the PWM is the drive time (slow decay into brake).

### 2.3 Power

- Li-ion battery, charged automatically from USB by a **BQ24040DSQR** (no MCU control
  except an optional charge inhibit through TS).
- Ultra-low-Iq DC-DC → **3.1 V** always-on rail (ESP32-S3, accelerometer).
- **Switched sensor rail**: a P-MOS controlled by `VCC_EN` (active **low**) feeds the 15
  sensors, the 3 H-bridges and the 9 SDA pull-ups.
- The device is "always on": it spends most of its life in deep sleep and wakes on USB
  insertion or on a flip gesture.

### 2.4 Battery measurement

- `BATT_GATE` (IO5) drives the P-MOS gate through a 220 nF capacitor; a 200 kΩ resistor
  pulls the gate up to V_BAT. A **negative pulse** on IO5 turns the P-MOS on for a short
  time (τ ≈ 44 ms) and connects V_BAT to the divider. Leaving IO5 low just lets the
  P-MOS turn off again by itself.
- `BATT_ADC` (IO6): V_BAT / 2 (10 k + 10 k, 10 nF).
- Procedure, once per second: IO5 low → wait ~1 ms → ADC read → IO5 high.
- **Gain calibration** (stored in NVS, `bat` shows `gain_ppm`): when BQ24040 `CHG` goes high
  (charge terminated, USB still present, charging enabled, charged ≥ 2 min), the average of
  the last 10 s of readings is taken as V_REG = 4.20 V (±1 %), provided they were flat (≤ 20 mV
  spread). Error < 1 %: no change; 1–10 %: new gain; > 10 %: rejected. Manual: `bat cal <dmm_mv>`,
  `bat cal reset`.

### 2.5 Accelerometer

- LSM6DSV (6-axis IMU) on its own hardware I²C (IO8/IO9).
- INT → `ACCEL_WU` (IO1): wakes the ESP32 on the flip gesture, and supplies IMU data in the stream.

---

## 3. Pinout (ESP32-S3-MINI-1-N8)

| GPIO | Net            | Dir / mode                 | Notes |
|------|----------------|----------------------------|-------|
| 1    | ACCEL_WU       | In, RTC wake (EXT1, high)  | LSM6DSV INT |
| 2    | USB_PRESENT    | In, RTC wake (EXT1, high)  | VBUS through a 10 k/10 k divider |
| 4    | VCC_EN         | Out, **active low**        | Held HIGH in deep sleep. Gate RC 200 k / 1 µF: rail ramps over ~400 ms |
| 5    | BATT_GATE      | Out, idle HIGH             | Negative pulse to measure |
| 6    | BATT_ADC       | ADC1_CH5                   | V_BAT / 2 |
| 7    | BAT_CHG_EN     | Hi-Z (analog)              | Drive LOW to inhibit charge (TS) |
| 8/9  | IMU_SDA/IMU_SCL| HW I²C                     | LSM6DSV only |
| 10   | LED_G          | LEDC PWM                   | |
| 11   | LED_R          | LEDC PWM                   | |
| 12/13| M3_PWM_L/R     | PWM 20 kHz                 | Branch C motor |
| 14/15| M2_PWM_L/R     | PWM 20 kHz                 | Branch B motor |
| 16/17| M1_PWM_L/R     | PWM 20 kHz                 | Branch A motor |
| 18   | BAT_CHG        | In, internal pull-up       | BQ24040 CHG, low = charging |
| 19/20| USB D−/D+      | USB-Serial-JTAG            | Module pins 23/24: flash, debug, console |
| 33   | I2C_SCL_G      | Push-pull out              | Shared by all 15 sensors (200 Ω series) |
| 34/36/35 | I2C_SDA_A1/A2/A3 (nets) | Open-drain    | Branch A; firmware lanes A1/A2/A3 = GPIO 34/35/36 |
| 39/38/37 | I2C_SDA_B1/B2/B3 (nets) | Open-drain    | Branch B; firmware lanes B1/B2/B3 = GPIO 39/37/38 |
| 42/41/40 | I2C_SDA_C1/C2/C3 (nets) | Open-drain    | Branch C; firmware lanes C1/C2/C3 = GPIO 42/40/41 |
| 43/44| TXD0/RXD0      | Unused (using USB instead right now)                     | Module pins 39/40 |

**Power-domain rule:** while the sensor rail is off (VCC_EN high), SCL (IO33) and all 6
motor inputs must be **low or Hi-Z**, so the unpowered parts are not back-powered through
their ESD diodes. The SDA lines are safe because their pull-ups sit on the switched rail.
The P-MOS gate is slowed by a 200 kΩ / 1 µF RC (τ = 200 ms) so the 10 µF rail capacitors
charge gently. Firmware therefore waits `RAIL_RAMP_MS` (400 ms ≈ 2τ) after pulling VCC_EN
low before it releases SCL high or enables the motor drivers.

---

## 3b. Power (320 mAh cell)

Streaming at 200 Hz can't use sleep modes, so the firmware cuts the continuous loads:

| Measure | Where |
|---------|-------|
| WiFi stays in modem sleep (`WIFI_PS_MIN_MODEM`) while streaming; frames go out in ~100 ms batches (`STREAM_BATCH_MS`), awake ~10 ms after each burst | `stream.c`, `link_wifi.c`, `sdkconfig.defaults` |
| WiFi TX power follows the signal: 8.5 dBm when strong (≥ −55 dBm), 17 dBm when weak (≤ −62 dBm) (`LINK_WIFI_TX_MIN/MAX_QDBM`) | `link_wifi.h` |
| CPU at 80 MHz; pbus bit timing uses absolute deadlines so SCL stays at 100 kHz | `sdkconfig.defaults`, `pbus.c` |
| TMAG5273 in trigger mode: 3 mA only during the ~0.7 ms conversion, ~5 µA otherwise | `tmag5273.c`, `sense.c` |

Trade-offs: the stream arrives in 100 ms bursts and host commands over WiFi can take up to
one beacon interval (~100 ms) to arrive. Check `sense stats` (`max_slot_us`, `missed_slots`)
after changing the CPU frequency.

## 4. Behavior

### 4.1 Power states

```mermaid
stateDiagram-v2
    direction LR
    [*] --> DEEP_SLEEP : battery connected<br/>(power-on / brownout, no USB)
    [*] --> AWAKE : power-up with USB
    DEEP_SLEEP --> AWAKE : USB inserted<br/>or flip gesture
    AWAKE --> CONNECTED : host connects<br/>(USB console or TCP)
    CONNECTED --> STREAMING : stream on<br/>(sensor rail ON)
    STREAMING --> CONNECTED : stream off
    STREAMING --> AWAKE : host disconnects
    CONNECTED --> AWAKE : host disconnects
    AWAKE --> DEEP_SLEEP : 30 s without host<br/>and no USB

    note right of DEEP_SLEEP
        From any state: sleep command,
        or V_BAT below 3.3 V for 10 s
    end note

    AWAKE : AWAKE
    AWAKE : WiFi searching / waiting for host
    DEEP_SLEEP : DEEP_SLEEP
    DEEP_SLEEP : rail off, pins held, EXT1 wake
```

- **Wake sources:** `USB_PRESENT` rising, or the accelerometer **flip gesture**: from face-up,
  flip face-down and back face-up within < 1 s. "Face up" = IMU Z axis pointing **down**
  (rev 1 mounting, `FACE_UP` in `main/flip.c`).
- Power-on or brownout reset **without USB** (i.e. the battery was just connected) goes
  straight to deep sleep in flip-wake mode; with USB it boots. Other resets (panic,
  watchdog, `reboot`) always boot.
- If no host connects over WiFi within 30 s (and USB is not present), go back to deep sleep
  (`power timeout <s>` changes it until the next reset). A flip wakes it again.
- While USB is present, stay awake (charging + console).
- Sensor rail (VCC_EN low): **on whenever USB is present** (turned on at boot / plug-in; a manual
  `rail off` holds until the next plug-in). On battery it is on only while needed (streaming,
  calibration, motor moves), goes off at unplug if no host is using it, and is always off in deep sleep.

### 4.2 LEDs (green IO10, red IO11, active low)

| Condition                                   | LED |
|---------------------------------------------|-----|
| USB present, charging (CHG low)             | Red breathing |
| USB present, charged (CHG high)             | Green breathing |
| USB absent: ON, no host                     | Green steady |
| USB absent: host connected, not streaming   | Green blinking |
| USB absent: host connected, streaming       | Green flashing |
| Any of the 3 above with V_BAT < 3.5 V       | Same pattern in **red** |

### 4.3 Host communication

- USB CDC (USB-Serial-JTAG) **and** WiFi share **one common ASCII protocol**, used for
  debugging, calibration and plotting.
- The device does no high-level processing. It streams the raw data (9 pressures, IMU,
  shaft angles, platform heights, motor commands, battery, error flags) and runs low-level
  control (motor position / pressure loops and safety). Everything else lives in the host app.
- Python tools go in `Tools/`.

### 4.4 Control and safety (per branch)

- Inner loop: shaft angle (TMAG, LUT-corrected) → motor PWM.
- Outer loop (optional): DC pressure (low-pass of the 3 sensors) → shaft angle setpoint.
- Safety: breakaway detection (height vs. predicted height), stall detection (PWM applied
  but no shaft motion), stroke limits on **both** the shaft and the platform position
  (the gearbox keeps winding and stretching the cord after the platform has bottomed
  out), max pressure limit, max drive time.
- Manual `motor` jogs on a fully calibrated branch are watched by the same stroke limits
  and need sampling running (`stream on`), unless `ctrl guard off`. `stream off` brakes
  every motor (no sampling = no control loop).
- **Parking:** the arms go to the top (x = 0, lowest cord tension) before the rail is
  switched off: deep sleep, low-battery shutdown, USB removal, `rail off`, `reboot`
  (`ctrl park` does it on demand, 8 s timeout). The device never powers down with an
  arm pressing, so it can always assume the arms start at the top.
- Shaft position: single-turn absolute angle (ellipse + 256-point LUT, `cal`), the turn
  is re-derived every time sampling starts (the stroke is < 1 turn).

### 4.5 Stored calibration (NVS)

| Data | Command | Notes |
|------|---------|-------|
| Shaft angle (ellipse + LUT), per branch | `cal <b> shaft/lut/commit`, read back with `cal <b> shaft show` (GUI: Calibration) | Cord detached, motor at 80 %: ~25 rpm, 18–26° p-p non-linearity → ~2° rms |
| Platform = arm travel (top, travel, height table), per branch | `cal <b> plat/tab/commit` (GUI: Calibration) | Start with the arm at the top, cord just taut; tension direction given (rev 1: **−**). Firmware `ctrl <b> probe` drives continuously and brakes within ~80 ms: take-up until the arm moves (cap 60°), down until the arm stops while the shaft turns (rate-relative, speed independent), then releases exactly what it wound (the cord is held by friction and slips off with slack; the arm may not rise by itself). Table from the down sweep only |
| Force tables, per branch | `cal <b> force/fp` | Rubber on a scale |
| Pressure zero, per sensor | `press zero` / `press zero show` / `press zero clear` | Arms parked, nothing touching. Subtracted from every frame; sent as `#ZERO` in the stream header. `press zero common` shifts all 9 by the mean change (ambient drift), RAM only. Both also take the control's own pressure reference again (`ctrl zero`), which is independent of the stored zero; refused while a branch is controlled |
