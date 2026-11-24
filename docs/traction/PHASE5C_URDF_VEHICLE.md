# Phase 5c: the URDF is the ground truth for the test rover

Written Nov 24, 2026. Ayo's decision: the rover under test is the build described by
`src/rosey_description/description/robot/roseybot_description.urdf.xacro` (Cameron's final URDF,
merged at 5748d60). Use it for mass, COM, wheel positions and wheel radius. This replaces
"Changes to Phase 5 Step 5" in PHASE5B_THESIS_UPDATE.md. Section 0 rules in HANDOFF.md apply.

## Values from the URDF (computed Nov 24 by summing every link's mass and inertial origin)

| Quantity | Value | Notes |
|---|---|---|
| Total mass | 14.676 kg | Replaces 16.01 kg (that was the 2025 dataset rover) |
| COM in `base_footprint` | x +0.0398, y +0.0012, z 0.2716 m | x measured from the axle midpoint, forward positive; z above the ground plane |
| Wheel centers | x ±0.1881, y ±0.16825, z 0.150 m | |
| Wheelbase (axle to axle) | 0.3762 m | |
| Track (wheel centers) | 0.3365 m | |
| Axle height = wheel radius | 0.150 m | `base_footprint` is the ground plane under the wheels |
| COM ahead of rear axle | 0.2279 m | COM behind front axle 0.1483 m |
| Static front share (flat) | 0.606 | Front wheels about 43.6 N each, rear 28.4 N, not 36.0 N each |
| Heavy items | base_link 7.58 kg, RealSense 2.57 kg (front, high), mocap mast 0.90 kg, wheels 0.87 kg each | RealSense and mast move the COM forward and up |

## Step 10: Vehicle geometry from the URDF

1. `scripts/urdf_mass_props.py`: parse the URDF (run xacro first if needed), sum link masses and
   COMs in `base_footprint`, find the wheel joints, and print the table above. It must reproduce
   these numbers.
2. Config (`traction.yaml`), vehicle preset `rosey_urdf` (default):
   `mass_kg: 14.676`, `wheelbase_m: 0.3762`, `com_x_from_rear_axle_m: 0.2279`,
   `com_height_m: 0.2716`, and `wheel.r: 0.150` (was 0.1515; r_s and R_j follow).
   Keep `b`, `h`, `lambda_s` as they are.
3. A second preset `rosey_dataset_2025` for replaying Bailey's dataset: 16.01 kg, r 0.1515,
   COM centered lengthwise (paper: 354.7 mm from the front of a 703.7 mm body), COM height 0.221 m
   as a placeholder until Bailey answers. The replay tool selects it by name.
4. A `software_` test that fails if the `rosey_urdf` preset and the URDF disagree (mass within
   0.01 kg, lengths within 1 mm), so a future URDF change can't silently go stale.

## Step 11: Per-wheel load with the real weight split

1. Static split on flat ground from the COM: each front wheel gets m·g·(a_r/L)/2, each rear wheel
   m·g·(a_f/L)/2, with a_r = COM ahead of the rear axle, a_f = COM behind the front axle,
   L = wheelbase. Use this always (replaces the equal split).
2. With `load_transfer: true` (default false until the tilt test settles `pitch_axis` and
   `pitch_sign`), on a slope with nose-up pitch α:
   front axle = m·g·(a_r·cos α − h·sin α)/L, rear axle = m·g·(a_f·cos α + h·sin α)/L,
   h = COM height. Split each axle load equally left/right (lateral transfer is out of scope).
   Use the full tilt (as now) for the cos term. For dataset replays use the mocap pitch.
3. Tests: totals equal m·g·cos α; flat split 0.606/0.394 for `rosey_urdf`; uphill moves load to
   the rear and downhill to the front; front axle load reaches zero near 40° uphill (static tip-over).
4. Report per-wheel load and the resulting s_max at 0, 10 and 20° uphill, for both presets.

## Effects to rerun

- Step 8 slip tables: regenerate the Ding and MLSS tables with r = 0.150 for the `rosey_urdf`
  preset; keep the golden tests on their own explicit parameters (r = 0.1515), unchanged.
- The T_max and current thresholds in TUNING.md (for example 3.413 N m, about 2.08 A) were for an
  equal 39.26 N per wheel; recompute them per wheel for the new loads.

**STOP.** Report Steps 10 and 11 with the tables.
