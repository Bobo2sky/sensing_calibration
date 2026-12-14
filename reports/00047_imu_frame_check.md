# IMU frame identity check — segment `00047`

- **Bag**: `/workspace/sensing_calibration/data/hg_data_00047_LAAAVEDJ5S1001711_20261210130456.mcap`
- **IMU**: `/imu/data` — 2982 msgs, 30.00 s @ 99.4 Hz; units rad/s (gyro), m/s² (acc)
- **GNSS**: `/fix` — 291 msgs, NavSatFix status = [0] (plain GNSS, not RTK)
- **Reference gravity**: g = 9.79 m/s²

## 1. Static segment (`find_static`)

- longest run with |‖a‖−g| < 0.1 m/s² and ‖ω‖ < 0.01 rad/s: samples **[0, 681]** (682 frames, t = 0.00–7.00 s)
- mean specific force over static: (-0.113, -0.020, 9.779) m/s², ‖ā‖ = 9.779 m/s²

## 2. Gravity tilt (frame z-axis vs gravity) — **PASS**

- tilt = **0.67°** (pass line < 1.0°)
- z-axis aligned with gravity: yes

## 3. Gyro-integrated yaw (`integrate_yaw`)

- full segment (t = 0 → 30.00 s): **74.90°**
- cross-check window (t = 9.47 → 29.44 s): **67.98°**

## 4. Yaw consistency vs /fix displacement heading (±5°) — **PASS**

> ⚠️ **/fix is NOT RTK** (NavSatFix status = STATUS_FIX, position_covariance_type = UNKNOWN; typical accuracy ~13 m σ). This is a **coarse** cross-check of yaw consistency only — it is not an extrinsic ground truth.

- initial displacement window (straight pull-away) [8.02, 10.92] s: 3.31 m, displacement heading 179.4°
- final displacement window [28.97, 29.92] s: 1.47 m, displacement heading 110.6°
- /fix displacement heading change: **68.77°** (CCW/left)
- gyro-integrated yaw over the matched interval [9.47 → 29.44] s: **67.98°**
- **difference = -0.79° (≤ ±5°) → PASS**

Note: each /fix chord approximates the mean heading over its window (i.e. the heading at mid-window), so the gyro integral is evaluated midpoint-to-midpoint — from the initial window midpoint to the final window midpoint. Yaw accrued between the static end and the initial window midpoint is excluded: it is not visible to the /fix chords, and counting it would show up as a matching artifact rather than sensor disagreement. The turn is still in progress at bag end, hence the full-segment integral is larger.

## Verdict — **PASS**

- gravity tilt < 1.0°: PASS
- yaw consistency ±5°: PASS
- IMU frame identity is as expected: z-axis up (gravity along +z), yaw about z consistent with the GNSS displacement heading.
