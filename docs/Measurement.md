# Measurement: Force, Pulse Sweep, Arterial Pressure

## 1. What the device measures

| Quantity | Unit | Source | Notes |
|----------|------|--------|-------|
| Hold-down force per branch | N | calibrated estimate from the pressure DC | set point of the force loop |
| Contact pressure DC per sensor | hPa | LPS28DFW, relative to an unloaded baseline | 1 mmHg = 1.333 hPa |
| Arterial pulse (AC) per sensor | Pa | same sensors, band-passed 0.5–12 Hz | as seen through the silicone |
| Cord position / platform position | mm | shaft and platform TMAG + calibration | safety (slack, breakaway) |

All 9 pressure sensors are sampled at the same instant, at 200 Hz.

## 2. Force calibration (bench)

**Setup:** soft rubber (Shore 10A) on the force scale under the head of one branch, device
fixed so that the branch can only press the rubber. Shaft and platform calibrations must
already be uploaded (the run uses position steps).

**Force scale:** a 20 kg load cell + HX711 on a second ESP32-S3, firmware in the
`PulseSensorSerialScale` project (wiring and protocol in its README). It has its own USB port:
choose it in the Force section and press Connect. The zero and the calibration are kept in
the scale.
- *Calibrate once:* scale **horizontal** and empty → **Zero**; put an object on it whose
  weight you measured with a calibrated scale (1 kg or more is good), type its grams →
  **Calibrate to**. From then on it reads newtons.
- *Zero* again, with nothing on it, whenever the scale is moved or tilted. Only the component
  of the force along the axis of the load cell is measured, so press along that axis.

**Procedure** (GUI → Calibration → Force):
1. The old force calibration is disabled, the branch goes to the top, the pressure baseline
   is captured, and the scale reading (the weight of the rubber) is stored and subtracted.
2. The branch steps down (default 0.2 mm). Each step waits for the rubber to settle (creep,
   default 3 s), then averages the device and the scale over the same time window. It stops at the force or pressure limit, then steps
   back up (hysteresis). If the protection platform lifts first (more force than its magnets
   hold), the device unwinds until it is back down; the run drops that step, waits for the
   unwind, and steps back up from the last good step. The table then ends there, and the
   result says so.
3. `F = a·p + b·p²` through (0, 0) is fitted by least squares on the mean DC of the 3
   sensors (hPa), pressing and releasing together, using only the steps with contact
   (p > 2 hPa). The steps without contact are left out: zeroed pressure means 0 N by
   definition, whatever the scale drifts to meanwhile. If the parabola would not rise over
   the whole range, a straight line through 0 is used. The curve is sampled into the
   firmware's 16-point table (straight lines between points, < 0.003 N from the curve):
   one point below 0 on the tangent `F = a·p`, then (0, 0), then up to the highest
   pressure measured. The firmware continues the end segments in straight lines and does
   not limit the force to ≥ 0, so a zero that drifts negative (temperature) gives a small
   negative force instead of cutting the pulse flat. The cord stretch `x_shaft − x_plat` is
   logged at each step too, but only for the breakaway threshold.

**Reading the result:**
- `a` (slope at 0, N/hPa), `b`, *rms* and *worst* error of the fit, and the *hysteresis*
  (force pressing vs releasing at the same pressure). On the bench (rev 1, branch B, device
  held on a stand over the load cell, Dec 2026): a = 0.0057 N/hPa, b = 6.7e-6 N/hPa², 0.032 N
  rms, 0.07 N worst, 0.09 N hysteresis. The slope rises with the pressure (contact area grows
  as the soft rubber is pressed); a straight line would be 0.11 N rms.
- *Max cord stretch* and the *suggested breakaway threshold*: the breakaway guard must sit
  above the normal stretch at maximum force (`ctrl set brk <mm>`). Otherwise strong
  pressing looks like a breakaway. The stretch plot shows it as a dashed line.

Why stretch is no force estimate: on the same run, the stretch at a given force differed by
up to ~1.2 N between pressing and releasing. Friction in the cord path and the arm pivot
acts against the motion, so the cord tension and the force on the scale differ by the
friction, with the sign of the direction of motion.

Upload it when the GUI asks at the end of the run. Then `ctrl <b> force <N>` holds a force.

**Caveat (important):** the pressure → force relation depends on the contact (area,
curvature, stiffness). It is exact for the rubber and approximate on a wrist. Calibrating
with two rubber hardnesses brackets the error.

## 3. Pulse sweep (the measurement)

GUI → Pulse sweep: choose the branches, the hold-down mode (force N, or pressure hPa without
a force calibration), the levels (e.g. `0.5:0.5:5`), and the settle and record times. For
each level the device holds it, records the pulse, and computes for every sensor the
amplitude (robust p-p of the band-passed signal, Pa), the DC, and the heart rate.

Result: amplitude vs hold-down curves (3 sensors per branch), the level of maximum amplitude
and its sensor per branch, and a CSV with every raw frame labelled by level, for the lab's
own analysis.

This maps directly to the CGC method: superficial / middle / deep pressing = low / medium /
high hold-down. The shape of the amplitude-vs-force curve per position (where it peaks, how
wide, how fast it falls) is the quantitative version of "where and how strongly the pulse
is felt".

## 4. Arterial pressure: how other devices do it

The established technique is **applanation tonometry**: a pressure sensor flattens
(applanates) the radial artery against the radius bone.
- When the wall is partly flattened, the wall tension no longer carries pressure across the
  contact. The contact pressure then follows the intra-arterial pressure, so the waveform
  shape is reproduced well.
- Sweeping the hold-down force shows a maximum of pulse amplitude at the "optimal
  applanation". This is the same principle as oscillometric cuffs, where the amplitude peak
  occurs near mean arterial pressure.
- Commercial examples: pen-type tonometers used for pulse-wave analysis (e.g. SphygmoCor
  with a Millar sensor), radial tonometry monitors (e.g. Omron HEM-9000AI), and
  continuous-BP tonometers (e.g. Tensys T-Line, with servo-controlled hold-down like ours).

**Absolute calibration.** The raw tonometric signal has an unknown gain, due to sensor
area, the coupling layer (here the silicone), and positioning. So these devices calibrate
the waveform against a brachial cuff measurement: typically diastolic and mean (or systolic
and diastolic) from a validated oscillometric monitor, and the waveform is scaled to match.
Some devices estimate the scale from their own hold-down sweep, but a cuff reference is the
norm.

**For PulseSensor:**
1. **For CGC research, mmHg are not required.** Report the hold-down in N (scale-calibrated),
   and the AC amplitude in Pa as seen by each sensor. These are repeatable between sessions
   and devices, which is what comparisons need.
2. **If the lab wants mmHg:** measure brachial BP with a validated upper-arm cuff at the
   time of the recording. Take the branch/sensor at its optimal hold-down and scale its
   waveform (minimum → DBP, mean → MAP is the common choice). The CSV has everything needed
   to do this offline.
3. **To validate the instrument itself** (linearity, frequency response through the silicone,
   crosstalk between the 3 sensors), the best secondary device is an **arterial phantom**:
   a silicone tube in a soft gel "wrist", driven by a pulsatile pump, with a reference
   pressure sensor inside the tube. It gives a known pressure waveform at repeatable
   conditions. A small comparison against a commercial tonometer is the clinical
   counterpart.
