# RH-P12-RN(A) finger width calibration

Converts a gripper position command `c` (pulses, Goal Position) to the gap between
the finger pads `W` (mm) and back. Used by `tools/gripper_squeeze_test.py`
(`gap_mm`, `pulse_for_gap`).

## Model

The fingers move on a circular arc (parallel linkage). Base fit, from 15 ruler
measurements at c = 0, 50, ..., 700 (project notes "미니프로젝트1(로봇팔)"):

```
theta(c) = theta0 + k * (c + PULSE_OFFSET)
W(c)     = 2 * (xd + r * cos(theta(c)))        # finger gap, mm
H(c)     = yd + r * sin(theta(c))              # fingertip rise, mm (0 at c = 0)
c(W)     = (acos((W/2 - xd) / r) - theta0) / k - PULSE_OFFSET
```

| symbol | value |
|---|---|
| xd | 4.446124 mm |
| yd | -28.589039 mm |
| r | 56.302390 mm |
| theta0 | 0.532602 rad |
| k | 0.00151819 rad/pulse |

Base fit residual on its own data: <= 0.3 mm. Near W = 20 mm, 1 mm is about 6 pulses.
The fingertip rises by about 27.6 mm from fully open to c = 700 (H). The TCP is
therefore not fixed and depends on the opening.

## Pulse offset (setup-specific)

**PULSE_OFFSET can change whenever the gripper, the robot, the fingertips or the
controlling software changes.** The position zero (homing / offset register / the
software's own conversion) is not guaranteed to match the setup the base fit was
measured on. Re-check it after any such change before relying on widths.

### Check on 2026-12-26 (E0509 + RH-P12-RN(A), Modbus over flange X1, custom tips)

| command c | measured W (ruler) | base fit (offset 0) |
|---|---|---|
| 589 | 23 mm | 25.05 mm |
| 0 | ~105 mm | 105.9 mm |

- A constant width offset (-2 mm) was tried first. It predicted 103.9 mm at c = 0
  and was rejected.
- Pulse offsets required by each point: +10.2 (c = 0) and +12.1 (c = 589). They agree,
  so a single **PULSE_OFFSET = +11** is used. With it the model gives 104.9 mm and
  23.2 mm; the residual is <= 0.2 mm, at ruler precision.
- The geometry in the URDF (stock finger meshes) is NOT accurate for width: it gave
  25 mm at c = 605, but the real gap there is about 22 mm.

### Check on 2026-12-26, stock fingertips (sweep, calibrated commands)

Fingertips changed back to the stock ROBOTIS shape. Each command is the calibrated
width (PULSE_OFFSET = +11), 150 mA, ruler measured between the pads.

| target | c | model | URDF gap (nominal joint map) | measured |
|---|---|---|---|---|
| 100 | 52 | 100.0 | 102.2 | 101 |
| 90 | 143 | 90.0 | 92.7 | 91.2 |
| 80 | 223 | 80.0 | 83.0 | 81 |
| 70 | 295 | 70.0 | 73.4 | 71 |
| 60 | 363 | 59.9 | 63.6 | 61 |
| 50 | 427 | 50.0 | 53.9 | 51 (pad top) / 50.2 (bottom) |
| 40 | 488 | 40.1 | 44.3 | 41 |
| 30 | 549 | 29.9 | 34.3 | 31 |
| 10 | 666 | 10.1 | 14.7 | 11 (10.0-10.2 at the tip end) |

- Measured - model = +0.9..+1.2 mm, constant over the whole range; at the tip end the
  10 mm point reads 10.0-10.2 mm. The pads are slightly non-parallel (about 0.8 mm
  over the pad). Decision (operator): keep the model and PULSE_OFFSET = +11.
- The URDF gap with the nominal joint map (rh_r1 = 1.1/740 * c) is 2.2-4.6 mm too
  large and the error grows when closing. The driver now publishes
  rh_r1 = 0.001498 * c + 0.03255 rad (params rad_per_pulse, joint_offset_rad), fitted
  so the URDF gap equals the model width: residual <= 0.07 mm over c = 52..666. The
  URDF finger joint limit was raised from 1.101 to 1.15 rad so full close (c = 740,
  1.141 rad) is shown; the published angle is clamped at 1.15.

### Full-close point, stock fingertips (2026-12-26)

Closed one pulse at a time from c = 725 (model width 0) at 150 mA, two current reads
per step. Up to 734 the current stayed within the holding noise (about +-50 mA); from
735 it rose and stayed up (83/94 mA, then 49/83 mA). At 734 the operator saw the tips
just touching (7-8 mA after backing off). close_position = 734 in the driver, so a
plain "close" stops at contact instead of squeezing the tips together.
At 734 the model says -1.55 mm: near full close the real gap is about 1.5 mm wider
than the model (about +1 mm over the rest of the range).

### Refit with the contact point, stock fingertips (2026-12-26) - CURRENT MODEL

Data: the 13 ruler readings above (both sweeps, readings as given) plus the
constraint W(734) = 0 (tips touching). xd, r, theta0 kept from the Notion fit; refit
k and pulse_offset; width_offset follows from the constraint.

    W(c) = 2 (4.446124 + 56.302390 cos(0.532602 + 0.00149850 (c + 29.7269))) + 3.0496  [mm]

| c | 52 | 75 | 143 | 166 | 223 | 246 | 295 | 319 | 363 | 427 | 488 | 549 | 666 | 734 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ruler | 101 | 99 | 91.2 | 88 | 81 | 78 | 71 | 67.5 | 61 | 51 | 41 | 31 | 11 | 0 |
| model | 101.24 | 98.82 | 91.08 | 88.28 | 80.94 | 77.83 | 70.95 | 67.47 | 60.89 | 50.95 | 41.15 | 31.10 | 11.45 | 0.00 |

Residual rms 0.19 mm, max 0.45 mm (ruler precision). Model at c = 0: 106.3 mm
(fully open not re-measured with the stock tips yet). Driver params width_k,
width_pulse_offset, width_offset_mm; close_position 734; a width command <= 0 goes there.
The previous models (PULSE_OFFSET = +11, and the linear joint map) are superseded.

Joint map for RViz: rh_r1 = -5.0959141e-08 c^2 + 1.5449616e-03 c + 1.2642029e-02 rad
(driver param joint_coeffs), fitted so the URDF finger gap equals the model, pinned to
0 at c = 734 (1.119 rad). Max difference 0.11 mm over c = 0..734.

## Re-calibration procedure

1. Fully open (c = 0) and measure the gap with a ruler or calipers.
2. Command a mid-closed position (for example c = 589, about 23 mm) and measure
   again. Do not use a contact or squeeze position.
3. For each point compute `c(W_measured) - c_command` with PULSE_OFFSET = 0.
   - If both values agree within about 2 pulses, use their mean as PULSE_OFFSET.
   - If they disagree, the base fit itself no longer holds (different fingertip
     geometry). Repeat the full 0..700 sweep and refit xd, yd, r, theta0, k.
4. Update `PULSE_OFFSET` in `tools/gripper_squeeze_test.py`. A driver parameter will
   replace it later.
