# Phase 5b: updates from Bailey Hopkins' dissertation

Written Nov 24, 2026. Read with HANDOFF.md (Section 0 rules still apply), PROGRESS.md and
PHASE5_DATASET_PLAN.md. This file changes Phase 5 Steps 5 and 6 and adds two new steps.
Source: B. C. Hopkins, PhD dissertation, Colorado School of Mines (submitted version, 150 pp.),
in Ayo's OneDrive `VIPER/Reference material/Bailey_Hopkins_PhD_Dissertation_ProQuest.pdf`.
Section and table numbers below refer to it. Work in order; stop at each **STOP**.

## What the dissertation tells us

| Topic | Finding | Where |
|---|---|---|
| MLSS soil values | Nominal set for CSM-LHT-T-30 (the MLSS simulant): κ = 26,278 Pa, n0 0.874, n1 0.590, c 179.9 Pa, ρ 1801 kg/m³, φ 35.6°, K 0.0328 m, a1 0.336, a2 0.247. φ and ρ are Jehn's triaxial values at 90% relative density; n0, n1, K, a1, a2 are "approximate, from mobility testing". | §6.7.2, Table 6.4 |
| Cohesion | Use about 180 Pa for wheel-soil contact, not Jehn's 14.8 to 17.3 kPa: Jehn's tests run at 25 to 90 kPa confining stress, far above a light rover's contact stress. | §6.7.2 |
| Pressure-sinkage form | Wong-Reece form: σ = κ·(r/b)^n·(cos θ − cos θf)^n with κ = c·kc + ρ·g·b·kφ (kc, kφ dimensionless). Ours is Bekker: σ = (kc/b + kφ)·r^n·(cos θ − cos θf)^n. Same shape; equivalent when (kc/b + kφ) = κ / b^n. | Eq. 3.6, §6.2 |
| Identifiability | kc and kφ cannot be separated from data, only κ. His Bayesian fit of 9 soil parameters from rover trajectories did not converge to unique values: about 60% of estimates sat at a search bound (many parameter sets fit equally well). | §6.2, §7.8 |
| θm | θm = (a1 + a2·i)·θf with a2 = +0.247 (Ding's c2 is −0.3). | Eq. 3.11, Table 6.4 |
| Exit angle | Assuming θr ≈ 0 is a low source of error. The entry angle θf is the largest error source. | §4.14 |
| Shear start | His shear displacement starts at θf (no Ding θf′ lug-entry term). Our validation needed θf′. | Eq. 3.13 |
| Grouser force | F_passive (Terzaghi local shear: N_active = θf·n_g/2π, z_avg = 0.6z, c_mod = 2/3·c, φ_mod = atan(2/3·tan φ)) is added to drawbar pull only, not torque. Bailey: that under-predicts torque; the fix would add N_active·F_single·r̄ to torque, with r̄ ≈ r + h/2 (our `drawbar_and_torque`). See "Bailey's answers" below. | Eq. 3.2 to 3.4, p. 15 |
| Slip | i uses r_s = r + λs·h in place of r (0 ≤ λs ≤ 1, rising with grouser count and φ; no value stated, his public code uses 0.5), with a braking branch for v > r_s·ω (negative slip). | Eq. 3.9, 3.10, 3.13, p. 17 |
| Cohesion sensitivity | Soil cohesion contributes under 0.01% to force and torque uncertainty. | §4.15 |
| Geometry | Table 6.5 lists "track width 0.422 m" and "wheelbase 0.7037 m"; those equal the rover's overall width and length, not axle spacing. COM (−354.7, 210.4, 220.9) mm from the front-bottom-left corner of the bounding box. b = 0.0516 m. | Table 6.5, §5.3 |
| Failure modes | Uphill above 20°: rear wheels sink; RoSEy either flips or the motors keep spinning, dig in and overheat (melted PLA, small fires on motor encoders). Downhill: if brake current drops, the rover rolls. Tests above |20°| were dropped. | §5.12 |

## Bailey's answers (received 2026-12-04)

Page numbers refer to the ProQuest copy above; they match the submitted version Bailey sent.

1. **r_s and F_passive are not double-counted** (p. 6, p. 17 after Eq. 3.10, §3.2 p. 19). r_s moves
   the tangential shear surface out to the grouser tips (moment arm and swept area of the shear
   integral). F_passive is the normal bearing reaction on each grouser's vertical face. Our model
   keeps both, as he does.
2. **F_passive and torque.** The motor must supply it. Eq. 3.3 (T = r_s²·b·∫τ dθ) carries the grouser
   only through r_s (one r_s for the arc element, one for the moment arm). The missing bearing
   moment is N_active·F_single·r̄, r̄ ≈ r + h/2. The gap comes from stitching Wong's smooth-wheel
   torque to Ding's additive DP term; his Chapters 4, 6 and 7 treat W, DP and T separately and
   never close a power balance, so his results are not affected. For current-to-torque it matters:
   we add the term (`grouser_passive: drawbar_and_torque`, default for `mlss_hopkins`).
3. **c_mod = 2/3·c**, standard Terzaghi local shear (p. 15, after Eq. 3.4). Matches our code.
4. **φ_mod = arctan(2/3·tan φ)**, same sentence. Matches our code.
5. **z_avg = 0.6·z**, z the wheel sinkage (p. 15). A modeling simplification, not derived; a
   candidate for a fitted coefficient if the model is calibrated. Fixed at 0.6 in our code for now.
6. **N_active = θf·n_g/(2π)** (p. 15, before Eq. 3.4): grousers from the bottom of the wheel to the
   entry angle, not over θf − θr as Zhou counts. Matches our code (with θr = 0 they agree anyway).
7. **Ding's density "1.605 kg/m³"** is the value as published (it reads as 1.605 g/cm³ =
   1605 kg/m³). He used it only to build a synthetic soil, so it just shifts numbers. Our
   `ding_wh2` set has no density and keeps the grouser force off; if it is ever turned on, use
   1605 kg/m³.
8. **Model code** (§4.4.3, pp. 26 to 27): https://github.com/RoSE-Lab-Admin/RoSE_Lab_Terramechanics.
   Checked 2026-12-04: last commit June 2025, before the thesis. W, DP and T as in Eqs. 3.1 to
   3.3 with r_s = r + 0.5·h hard-coded, slip with r_s and a braking branch, n = n0 + n1·|i|,
   full Reece σ. No F_passive and no θf′. Nothing to port; our model is a superset for driving.

**Radius rule (Ayo, 2026-12-04):** use r_s = r + λs·h instead of r wherever it gives the more
accurate result. Applied: kinematic slip (analyze_run.py, check_mobility_data.py,
check_field_trials.py, the test scenario bag, the Step 4 replay adapter) and the shear integral,
torque and slip-table slip in the model (as in the thesis). Plain r stays where it is geometry:
normal stress, sinkage z = r(1 − cos θf), the lug-entry angle (tip radius r + h), the grouser
face centroid r + h/2, and the command-to-wheel-speed conversion that copies diff_drive (0.150 m).
On the dataset, flat-ground slip reads −6.7% with r (impossible for a driven wheel) and −2.4%
with r_s (λs = 0.5); the zero-slip radius 0.1618 m would mean λs ≈ 0.78, but most flat runs spread
from λs ≈ 0.2 to 1.3, so λs stays 0.5, the value Bailey's code and our MLSS soil set use.

## Step 7: Wong-Reece pressure option and the MLSS soil set

1. Add `pressure_form` to the core `Params` and the node config: `"bekker"` (default, current
   behavior, golden tests unchanged) or `"reece"` with `kappa_pa`:
   σ = κ·(r/b)^N·(cos θ − cos θf)^N (front arc; the rear arc as now).
2. Add `use_theta_prime` (default true). False reproduces Bailey's form (shear starts at θf),
   for comparison only.
3. Add a second soil set to the config and the replay tool, selectable by name
   (`soil_set: "ding_wh2"` default, or `"mlss_hopkins"`): Reece form, κ 26278 Pa, n0 0.874,
   n1 0.590, c 179.9 Pa, φ 35.6°, K 0.0328 m, c1 = a1 = 0.336, c2 = a2 = 0.247, c3 = 0.
   Keep b = 0.05158 m (Bailey uses 0.0516).
4. Tests: Bekker and Reece give identical forces when (kc/b + kφ)·1e3 = κ / b^N at fixed N;
   existing golden tests still pass; `mlss_hopkins` gives finite W, DP, T over s 0 to 0.6 at
   20 to 60 N; `use_theta_prime: false` matches a hand-computed point.
5. Report, at W = 39.26 N for both soil sets: the entry angle, sinkage, DP and T at s = 0.1, 0.2,
   0.3, 0.4, and the slip at the tractive-force knee.

## Step 8: Generate and compare slip tables

1. The C++ slip-table generator from Phase 5 Step 6.1: first prove it reproduces the current
   `slip_table.h` (Ding soil) exactly.
2. Generate `slip_table_mlss_hopkins.h` (and a `use_theta_prime: false` variant for comparison).
   Do not replace the default table.
3. Report S_MAX and S_MIN side by side for both soil sets, and which inclines each says RoSEy can
   climb. The dissertation says RoSEy flipped or dug in above 20°.

**STOP.** Report Steps 7 and 8.

## Changes to Phase 5 Step 5 (load transfer)

Do not use Table 6.5's 0.7037 m as the wheelbase; it is the overall length. Take the axle
positions from the URDF wheel joints. Use the COM from §5.3 and confirm the bounding-box bottom is
the wheel contact plane (open question with Bailey).

## Changes to Phase 5 Step 6 (soil fit)

Bailey's 9-parameter fit from trajectories was not identifiable. Ours must be smaller and use a
different signal:
1. Start from `mlss_hopkins`. Fit at most κ and K (n1 only if residuals clearly need it); hold
   the rest at Table 6.4 values.
2. Use per-wheel torque from current vs true slip in steady windows. Bailey fit trajectories
   only; torque gives a more direct handle on κ and K.
3. Before fitting, compute the Jacobian of predicted torque with respect to the fitted parameters
   over the chosen trials and report its condition number. If the parameters are not separable,
   say so and fit fewer.
4. Fit on odd trials, validate on even trials, as planned.

## Step 9: Dig-in guard (new, flag-only by default)

The failure modes in §5.12 are what traction control should prevent.
1. Params: `dig_in_slip` (default 0.6), `dig_in_current_a` (default 4.0), `dig_in_time_s`
   (default 2.0), `dig_in_stop` (default false).
2. If any wheel's estimated slip stays above `dig_in_slip`, or its current above
   `dig_in_current_a`, for `dig_in_time_s` while the rover is commanded forward: set status
   "dig-in" and a new `dig_in` flag in `TractionState`. With `dig_in_stop: true` and
   `enabled: true`, output zero `linear.x`, latched until the incoming command returns to zero.
3. Tests for flag-only, latch and release, and no trigger while stopped. TUNING.md row for each
   param. The 4.0 A default is a placeholder; Ayo sets it from the wheel characterization and the
   motor ratings.

**STOP.** Report Step 9.

## Still blocked

Dataset access (Phase 5 Steps 2 to 4). The open questions are with Bailey.
