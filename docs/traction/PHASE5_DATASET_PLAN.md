# Phase 5 plan: validate and refit with the RoSE Lab mobility dataset

Written Nov 20, 2026. Read with HANDOFF.md (Section 0 rules still apply), PROGRESS.md and
PHASE4_PLAN.md. Work in order and stop at each **STOP**.

## Why

Bailey Hopkins et al., "Rover Mobility in a Lunar Analogue Dataset," iSpaRo 2025
(PDF: Ayo's OneDrive `VIPER/Reference material/Rover_Mobility_in_a_Lunar_Analogue_Dataset.pdf`;
docs: https://github.com/RoSE-Lab-Admin/Rover-Mobility-Dataset). 1,680 RoSEy trials in the MLSS with
OptiTrack ground truth. About 1,260 are straight-line driving (60 flat, 1,200 on slopes from −30° to
+30°), which is our scope. This gives true slip without recording our own bags, and it shows our model
uses the wrong soil (Ding's, not the MLSS simulant).

## Facts from the paper and dataset README (verify against the data, report differences)

| Item | Value |
|---|---|
| Rover | RoSEy, 16.01 kg; wheels r 151.5 mm, b 51.58 mm, 18 grousers, h 13.00 mm, bolted to motor shafts |
| Size, COM | 703.7 × 422.0 × 405.2 mm (L × W × H). COM at (−354.7, 210.4, 220.9) mm from the front-bottom-left corner of the bounding box. Inertia in the paper, Eq. 1 |
| Stack in the dataset | Old RoSEy stack: Python nodes, BNO055 (mounted rotated 90°: IMU y along rover x), 10 Hz motor telemetry, RoboClaws one per side |
| Soil (CSM-LHT-T) | c 10.4 to 12.5 kPa, φ 20.7° to 24.7°, ρ 1.3026 to 1.9491 g/cm³. No Bekker or shear-modulus values (kc, kφ, n0, n1, K) in the paper |
| Speeds | 1 to 10 cm/s in 1 cm/s steps |
| Inclines | 0, ±5 to ±30° in 5° steps (positive = uphill). Slope trials are straight only. Rover **flipped at 25° uphill**. Wooden frames stay in place on slope trials (boundary effects) |
| Repetitions | Flat straight: 6. Slopes: 10. Turning (0 to 120 cm, CW and CCW, flat only): 3 + 3 |
| Trial timeline | 20 s stationary, 5 s wind-up, steady (15 s on slopes), 5 s wind-down, 20 s stationary |
| Storage | Public S3 bucket `rover-mobility-in-a-lunar-analogue-dataset` (us-west-2), no sign-in. Folders `Trial_Data/<Speed>_<Radius>_<Direction>_<Inclination>/Trial_i/`. About 1.8 GB per trial, mostly LiDAR and video |
| Processed_Data.csv | `time_s`; `pos_x/y/z` (mocap, trial frame: start at origin, initial heading +x, z up); `quat_x/y/z/w` (mocap); `ang_vel_*`, `lin_acc_*` (IMU); `enc1..4`, `enc1..4_rad`; `vel1..4_rad_s`; `current1..4` (**"raw ADC units"**). Wheel order 1 FL, 2 FR, 3 BL, 4 BR (same as our joints). Downsampled to the slowest stream (about 10 Hz). No commanded speed column |
| Raw topics | `/imu/data`, `/motor/encoder` (`custom_msgs/MotorData`), `/optitrack/pose` (PoseStamped, ~120 Hz), cameras, LiDAR. MCAP |

---

## Step 1: Get the data (small subset first)

1. Write `scripts/fetch_mobility_data.sh` using the AWS CLI with `--no-sign-request`. Data goes to
   `~/mobility_data` (outside the repo and outside OneDrive). Default: only `Processed_Data.csv` files.
2. First list `Trial_Data/` and report the folder naming (how straight-line runs are labeled, number of
   configurations, Off_Nominal_Data size). **Ask Ayo before any download over 10 GB** (raised from 5 GB on 2026-12-03).
3. Download the CSVs for: all flat straight-line trials, and straight-line slope trials at
   −10, −5, +5, +10, +15, +20° for all speeds. Also one turning trial (e.g. `5.0_120.0_Right_0.0`) for the
   wheel-order check, and one raw `motor_data.mcap` for the unit check.
4. If the network or AWS CLI is not available in your shell, give Ayo the exact commands to run.

## Step 2: Data checks

Write `scripts/check_mobility_data.py` (numpy + matplotlib, no pandas) and report:
1. **Current units.** Compare `current1..4` in the CSV to the raw `motor_data.mcap` values and to what
   we expect (no-load about 0.15 to 0.25 A; flat 5 cm/s a few tenths of an amp to about 1 A). State the
   conversion to amps (most likely raw / 100, the RoboClaw 10 mA step) and how sure you are.
2. **Wheel order and sign.** In the CCW turning trial the left wheels (1 FL, 3 BL) must turn slower
   than the right (2 FR, 4 BR). Forward driving gives positive `vel*`.
3. **Frames.** `pos_x` increases forward; on uphill trials `pos_z` increases; tilt from the mocap
   quaternion matches the folder's inclination within a few degrees.
4. **Timing.** Sample interval, gaps, and how to find the steady window automatically (from wheel
   speed and mocap speed, cross-checked with the 20/5/steady/5/20 s timeline).
5. True slip per wheel in the steady window: s = 1 − v/(r_s·ω), r_s = 0.158 m, with v the mocap speed
   along the rover's heading (3D, so slopes count the distance along the incline).

**STOP.** Report units, mapping, frames, and a table of mean true slip by speed and incline.

## Step 3: Replay dataset trials through the traction code

1. Add CSV input to the replay tool (`replay_bag --csv <Processed_Data.csv>` or a sibling
   `replay_csv`), reusing `TractionRunner` so the logic is identical to the node:
   - joint velocity from `vel1..4_rad_s`, current from `current1..4` converted to amps (Step 2),
   - orientation from the mocap quaternion, fed in as the IMU orientation (ground-truth tilt),
   - commanded `linear.x` = the folder's speed (cm/s → m/s) while the wheels turn, 0 otherwise,
   - monitor mode only (`enabled: false`); output the same `traction.csv` and `mocap.csv` so
     `analyze_run.py` works unchanged.
2. `scripts/run_dataset.sh <folder of trials>` runs the replay and analysis on every trial and writes
   one summary CSV: configuration, trial, valid fraction per wheel, slip_est vs true slip (bias, RMSE)
   for s ≤ 0.35, time limiting, false alarms and misses.
3. Test: a small synthetic `Processed_Data.csv` in `test/data/` replays to the expected trace.

## Step 4: Dataset analysis

`scripts/analyze_dataset.py` on the summary and per-trial outputs:
1. Estimator accuracy (current Ding-soil model) by speed and by incline, per wheel.
2. Mean true slip vs incline (with spread), next to the model's prediction from the slip table
   (s_min for that incline and load). Mark where the model says "infeasible" but the rover climbed.
3. Current (converted) vs true slip for flat trials: raw material for the soil fit in Step 6.

**STOP.** Report Steps 3 and 4 with plots.

## Step 5: Front/rear load transfer on slopes

Equal split is right on flat ground (COM is about 3 mm aft of center) but not on slopes:
COM height is about 0.22 m and the wheelbase about 0.40 m.
1. Get the wheelbase and COM position relative to the axles from the URDF wheel joints and the paper's
   COM; confirm the bounding-box bottom is the wheel contact plane before using 220.9 mm as COM height.
2. Params `load_transfer: false` (default for now), `com_height_m`, `com_x_from_rear_axle_m`,
   `wheelbase_m`. Per wheel: W_front, W_rear from the static moment balance with tilt; uphill moves
   load to the rear. Needs the true pitch sign: use the mocap quaternion for the dataset; on the rover
   it waits for the tilt test (`pitch_axis`, `pitch_sign`).
3. Tests: equal split at 0°, total = m·g·cos(tilt), rear > front uphill and the reverse downhill.
4. Rerun Step 4 with `load_transfer: true` and compare.

## Step 6 (stretch): fit MLSS soil parameters and regenerate the slip table

1. Add a C++ tool that writes `slip_table.h` the same way the Octave script does. First prove it
   reproduces the current `slip_table.h` (Ding soil) exactly.
2. Fit n0, n1 and K (and kc, kφ only if needed), with c and φ bounded to the paper's ranges, by matching
   model torque at (W, true slip) to measured torque in steady windows. Fit on odd-numbered trials,
   validate on even-numbered trials. Report residuals and the fitted values with uncertainty.
3. Note in the report: torque comes from current through the placeholder Kt and I0, so the fit is
   "soil given Kt". Refit when the wheel characterization arrives.
4. Generate a candidate `slip_table_mlss.h`; do not replace the default table until Ayo decides.

**STOP.** Report the fit and the new table side by side with the Ding table.

## Not now

Wheel-camera entry angle and sinkage (to check θf directly), turning trials, closed-loop plant
simulation, chainable controller.
