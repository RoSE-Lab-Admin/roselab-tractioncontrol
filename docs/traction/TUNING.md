# Traction control tuning

How `traction_node` turns motor current into a speed scale, which parameters change what, and how
to try changes offline before touching the rover. Parameters live in
`src/rosey_traction/config/traction.yaml`.

## What the controller does each cycle (10 Hz)

For each wheel:

1. Torque from current: `T = Kt * (|I| - I0) * sign(omega)`.
2. Load per wheel from the COM (see "Wheel loads"), scaled by `tilt_cos = cos(roll) * cos(pitch)`
   from the IMU (1 if the IMU is stale).
3. Slip estimate `s` from `(W, T)` with the terramechanics model (Newton, bisection fallback).
4. Limits for this load: `s_max` from the slip table, `t_max = T(W, s_max)`. The table is generated
   at startup from the configured model, soil set and mass.
5. Wheel error, in slip units: `e_i = max(s - s_max, (T - t_max) / t_max * s_max)`.

Then `e = max over wheels`, and the PI limiter gives the scale `k` applied to `linear.x`:

```
I  += e * dt               while e > 0
I  *= exp(-ki_bleed * dt)  while e <= 0
k   = clamp(1 - kp * max(e, 0) - ki * I, k_min, 1)
```

`k = 1` (no change) when: `enabled` is false (monitor mode), the turn bypass is active, or the
telemetry is stale or frozen. `angular.z` is never scaled.

## The torque term mainly backs up an invalid estimate

The torque term `(T - t_max) / t_max * s_max` is there for cycles where the slip estimate fails. The
estimator fails most often at very high slip, when the measured torque is above what the model gives
at s = 0.9. Without the torque term, the error would go silent exactly when slip is worst.

When the estimate is valid, the torque term rarely matters. The model torque rises with slip
(checked by the `TorqueAndSlipTermsAgreeInSign` test), so `T > t_max` and `s > s_max` always happen
together. How much it adds depends on the soil set. Flat ground, `fitrosey_urdf` (front wheel 43.61 N,
rear wheel 28.38 N):

| soil set | wheel | s | T [N m] | dT/ds | torque term | slip term |
|---|---|---|---|---|---|---|
| mlss_hopkins (default) | front | 0.646 | 5.611 | 2.62 | 0 | 0 |
| mlss_hopkins (default) | front | 0.90 | 6.229 | 2.35 | 0.071 | 0.254 |
| mlss_hopkins (default) | rear | 0.686 | 3.926 | 2.01 | 0 | 0 |
| mlss_hopkins (default) | rear | 0.90 | 4.336 | 1.89 | 0.072 | 0.214 |
| ding_wh2 | front | 0.360 | 3.741 | 2.16 | 0 | 0 |
| ding_wh2 | front | 0.60 | 4.000 | 0.44 | 0.025 | 0.240 |
| ding_wh2 | front | 0.90 | 4.071 | 0.15 | 0.032 | 0.540 |
| ding_wh2 | rear | 0.406 | 2.517 | 1.22 | 0 | 0 |
| ding_wh2 | rear | 0.90 | 2.720 | 0.13 | 0.033 | 0.494 |

With `ding_wh2` the torque curve flattens past `s_max`. With `mlss_hopkins` and the grouser torque
(F_passive grows with sinkage) it keeps rising up to s = 0.9, so the estimate stays well conditioned
at high slip and the torque term is about twice as large. (Old equal-split values, `ding_wh2`,
39.26 N per wheel: s_max 0.363, t_max 3.413 N m, T(0.9) 3.723 N m.)

So as a backup it is weak: with an invalid estimate the error is at most about 0.03 to 0.07, which
gives `k` around 0.93 to 0.86 from the P term, plus a slowly growing integral. If bench runs show the estimator
dropping out at high slip, options are to scale the torque term by the local slope `dT/ds` instead of
`t_max / s_max`, or to treat "invalid with T above t_max" as a fixed error such as `0.9 - s_max`.

## Parameters

| Parameter | Default | Effect | Notes |
|---|---|---|---|
| `enabled` | false | Monitor mode when false: estimates and `/traction/state` only, `k = 1`. | The only parameter that can change at runtime: `ros2 param set /traction_node enabled true`. Others need a restart. |
| `kp` | 2.0 | Immediate cut per unit slip error. `kp = 2` with `e = 0.1` cuts 20%. | Higher reacts faster to a slip spike but also to estimator noise. |
| `ki` | 0.5 | Cut that grows while slip stays above `s_max`. | Removes the steady error the P term leaves. Anti-windup caps `I` at `(1 - k_min) / ki`. |
| `ki_bleed` | 1.0 /s | How fast the integral decays once `e <= 0`. Sets recovery time: `I` falls to 37% in `1/ki_bleed` s, 5% in `3/ki_bleed` s. | Too high and `k` pumps back up while the wheel is still near its limit; too low and the rover stays slow after leaving the bad patch. |
| `k_min` | 0.2 | Lowest scale. The rover never drops below `k_min * linear.x`. | Keeps some forward motion; stopping completely on soft soil can dig in. |
| `turn_bypass_threshold` | 0.05 rad/s | Above this `|angular.z|`, commands pass through unchanged and the integral resets. | Skid steering slips by design, and the model is for straight driving. |
| `omega_min` | 0.05 rad/s | No estimate below this wheel speed. | Slip is not defined for a stopped wheel. |
| `kt_nm_per_a`, `i0_a` | 1.77, 0.15 | Current to wheel torque, per joint. | PLACEHOLDERS (bench mean). Errors here shift every estimate. At `s_max` on flat ground (`fitrosey_urdf`, default `mlss_hopkins`): front wheel t_max = 5.61 N m (3.32 A), rear 3.93 N m (2.37 A). Kt 10% too low reads as s = 0.45 (front) or 0.51 (rear) instead of 0.65 / 0.69; Kt 10% too high gives 6.17 / 4.32 N m, still below T(0.9) = 6.23 / 4.34 N m, so the estimate stays valid but reads high. With `ding_wh2`: t_max 3.74 / 2.52 N m (2.26 / 1.57 A), and Kt 10% too high pushes T above T(0.9), so only the torque term remains. Replace with the wheel characterization. |
| `torque_source` | "current" | Where wheel torque comes from: `"current"` uses `Kt * (|I| - I0)`; `"effort"` uses the hardware effort interface minus `effort_offset_nm`. | Effort is `current * 1.784` with no I0 offset and no sign, so it reads about 0.45 N m at no-load current. Without an offset that shows up as extra slip: small at low slip, where the torque curve is steep, large near `s_max`, where it is flat. Both values are published in `/traction/state` (`torque` and `effort_reported`) for comparison. |
| `effort_offset_nm` | 0.0 | Subtracted from `|effort|` when `torque_source` is `"effort"`. | Set it from the bench (effort on a lifted wheel at no load) before switching to effort. |
| `vehicle` | "rosey1" | Vehicle preset under `vehicles.<name>`: `mass_kg`, `wheel_r`, `wheelbase_m`, `com_x_from_rear_axle_m`, `com_height_m`. `rosey1` is the rover under test (Rosey 1, Ayo 2026-12-11), as documented in Hopkins Section 5.3.1: 16.01 kg, r 0.1515 m, COM centred (0.18735 m ahead of the rear axle), 0.2209 m high, wheelbase 0.3747 m derived from the 703.7 mm length (MEASURE). It does not include the mast camera over the rear wheels; weigh each axle (PI_GUIDE Step 9, W0). `rosey_dataset_2025` is the same rover for replaying Bailey's 2025 dataset. `fitrosey_urdf` is FitRosey (Rosey 2) from the URDF (14.676 kg, r 0.150 m, COM 0.2279 m ahead of the rear axle, 0.2716 m high); it was the default (named `fitrosey_urdf`) until 2026-12-11. | `software_urdf_vehicle` fails if `fitrosey_urdf` and the URDF disagree (0.01 kg, 1 mm); rerun `scripts/urdf_mass_props.py` after a URDF change. `software_replay_bag` fails if a preset in traction.yaml and the one built into the node disagree. |
| `joint_axles` | front, front, rear, rear | Which axle each joint in `joint_names` is on. | |
| `load_transfer` | false | Front/rear load transfer from pitch (see "Wheel loads"). | Off until the tilt test settles `pitch_axis` and `pitch_sign`: the sign of the transfer follows the pitch sign. The static split from the COM is always on. |
| `stale_timeout` | 0.5 s | `/dynamic_joint_states` older than this: `k = 1`, warning. | |
| `frozen_cycles` | 10 | This many frozen-looking messages in a row: `k = 1`, warning. A message looks frozen if a wheel reports a speed above `omega_min` but its joint position did not change, or if the rover is moving and every wheel's velocity, current and position are unchanged. | Moving = a wheel above `omega_min` or `|linear.x| > moving_cmd_min`. Position keeps a steady-speed wheel from looking frozen even when the quantized speed and current repeat. |
| `moving_cmd_min` | 0.01 m/s | See `frozen_cycles`. | |
| `cmd_timeout` | 0.5 s | Output goes to zero no later than this after the last `/cmd_vel`. | |
| `imu_timeout` | 0.5 s | IMU older than this: flat ground assumed. | |
| `dig_in_slip` | 0.8 | Dig-in guard: a wheel with a valid slip estimate above this counts toward dig-in (not while the turn bypass is active). | Kept above S_MAX so the limiter acts first: `mlss_hopkins` S_MAX is 0.60 to 0.72, `ding_wh2` 0.34 to 0.44. A dig-in therefore means slip kept rising after the limiter cut speed. The estimator is valid up to s = 0.9, so do not set it above about 0.85. Lower it (for example 0.6) only as an early warning. |
| `dig_in_current_a` | 4.0 A | Dig-in guard: a wheel above this current counts toward dig-in. | PLACEHOLDER: set from the wheel characterization and the motor ratings. With `mlss_hopkins` the rear wheel needs 3.4 A (`fitrosey_urdf`) to 4.1 A (`rosey_dataset_2025`) at t_max on 20 deg, so 4.0 A is inside normal climbing there. |
| `dig_in_time_s` | 2.0 s | How long the condition must hold, while commanded forward (`linear.x > moving_cmd_min`), before `dig_in` is set and the status says "dig-in". Any cycle without the condition restarts the timer. | |
| `dig_in_stop` | false | With `enabled`, a dig-in latches: linear.x is sent as 0 until the incoming linear.x returns to zero. Flag only when false, and always in monitor mode. | `dig_in` and `dig_in_stop` are published in `/traction/state` and written to `traction.csv` by `replay_bag`. |
| `pitch_axis`, `pitch_sign` | pitch, 1 | Reported pitch only. The load uses the full tilt and does not depend on these. | Settle in the bench tilt test. |
| `wheel.*`, `n_int` | Octave values | Wheel width, grouser height, `lambda_s`, grouser count (18) and Simpson intervals. The radius comes from the vehicle preset; `r_s` and `R_j` follow it. | |
| `soil_set` | "mlss_hopkins" | Which of `soil_sets.*` the model uses. `mlss_hopkins` (default, Ayo 2026-11-28): the CSM-LHT-T-30 nominal set from Hopkins' dissertation Table 6.4, Wong-Reece form, with the grouser passive force. `ding_wh2`: Ding 2011 soil, Bekker form, validated against Ding's Wh2 data (the earlier default). | The slip estimate and the slip limits both follow it (the table is generated at startup). Neither set is checked against RoSEy data yet (Phase 5 Step 4). See "Soil sets and slip tables". |
| `soil_sets.<name>.*` | built-in values | One soil set: `pressure_form` (`"bekker"` with `kc`, `kphi` in kPa units, or `"reece"` with `kappa_pa`), `n0`, `n1`, `c`, `phi_deg`, `K`, `c1`, `c2`, `c3`, `rho_kg_m3`, and `grouser_passive`: `"off"`, `"drawbar"` (Hopkins Eq. 3.4 force added to DP, Eq. 3.2) or `"drawbar_and_torque"` (also `F_passive * (r + h/2)` on the torque, Bailey's fix). `mlss_hopkins` uses `"drawbar_and_torque"` (Hopkins fit its values with the force in); `ding_wh2` has no density, so `"off"`. | Refit at most `kappa_pa` and `K` of `mlss_hopkins` from measured torque vs slip (Phase 5 Step 6, as changed by PHASE5B). |
| `use_theta_prime` | true | true: shear displacement starts where the lug tips enter the soil (theta_f', Ding 2009 Eq. 17). false: it starts at theta_f, as in Hopkins Eq. 3.13. | For comparison only. Without theta_f' the model under-predicted DP against Ding's Wh2 data (RMSE about 11 N instead of 3 N). |

Note: the model uses wheel radius 0.1515 m; `diff_drive` uses 0.150 m. They are kept separate on purpose.

## Estimator noise above s_max

Because `dT/ds` falls past `s_max`, the same current noise gives much larger slip noise there. With
1% current noise: about plus or minus 0.02 in `s` near `s_max`, about plus or minus 0.09 at `s = 0.6`.
`e` is the maximum over four wheels, so noise biases it upward. In practice this means:

- Below `s_max` the controller is quiet: in the replay, `k` stayed exactly 1 until `s` reached about 0.35.
- Above `s_max` the error is jumpy, and a high `kp` passes that straight to the speed.
- If real current noise is larger than 1%, consider filtering `e` (low-pass or median over a few
  cycles) before raising gains. Not implemented; Phase 5 decides based on recorded data.

## Trying gains offline

`replay_sim` runs the node's per-cycle logic (`TractionCore`) on a synthetic slip ramp: s = 0.1 for
2 s, up to 0.6 over 5 s, hold 1 s, back to 0.1 over 5 s, hold 5 s, at a constant 0.2 m/s command,
with seeded 1% current noise. Slip is prescribed, so the replay checks the controller logic, not how
the rover responds to being slowed.

```
colcon build --base-paths src/rosey_traction src/rosey_traction_msgs --packages-up-to rosey_traction
build/rosey_traction/replay_sim                         # table every 0.5 s
build/rosey_traction/replay_sim --kp=4 --ki_bleed=3     # override gains
build/rosey_traction/replay_sim --noise=0.02 --seed=7
build/rosey_traction/replay_sim --monitor               # k stays 1, LIMIT flags only
build/rosey_traction/replay_sim --csv > trace.csv       # every cycle
```

Results over 5 seeds (2026-11-06). Slip falls back below `s_max` at t = 10.4 s.

| Gains | First k < 1 at s | Mean k while s > 0.5 | k back to 0.95 at t |
|---|---|---|---|
| default (kp 2, ki 0.5, bleed 1) | 0.350 | 0.24 | 13.1 s |
| kp 1 | 0.350 | 0.38 | 13.1 s |
| kp 4 | 0.350 | 0.20 | 13.1 s |
| ki 2 | 0.350 | 0.20 | 13.3 s |
| bleed 0.3 | 0.350 | 0.24 | not within 18 s |
| bleed 3 | 0.350 | 0.24 | 11.4 s |
| default, 2% noise | 0.326 | 0.24 | 13.4 s |

At s = 0.6 the error is large enough that most gain sets sit at `k_min`; the gains matter most for
slip just above `s_max`, which is where the rover should spend its time once the loop is closed.
`ki_bleed` alone sets how quickly speed comes back.

`software_traction_replay` runs the same scenario as a test: `k` must be exactly 1 below
`s_max - 0.03`, drop only once slip reaches `s_max`, stay at or above `k_min`, only rise while
recovering, and be above 0.99 at the end.

## Recording and replaying rover runs

Record with the node in monitor mode (on the Pi, see `BENCH_CHECKLIST.md`):

```
ros2 run rosey_traction record_run.sh sandbox_flat_01 /mocap/topic   # Ctrl-C to stop
```

This writes `~/traction_bags/<date>_<time>_sandbox_flat_01/` with `bag/`, `params.yaml` (the
node's parameters at the start) and `notes.txt`. It refuses to record if `enabled` is true.

Replay offline through the same code the node runs (`TractionRunner`), at the node's rate in bag
time. The same bag and parameters always give the same output. Try different settings with `--set`:

```
ros2 run rosey_traction replay_bag <run>/bag --params <run>/params.yaml --mocap-topic /mocap/topic
ros2 run rosey_traction replay_bag <run>/bag --params <run>/params.yaml --set enabled=true \
    --set kt_nm_per_a=[1.61,1.85,1.88,1.74] --set i0_a=[0.25,0.25,0.25,0.25] --out <run>/kt_test
ros2 run rosey_traction analyze_run.py <run>/bag_replay
```

`replay_bag` writes `traction.csv` (one row per tick per wheel), `summary.txt` and, with a mocap
topic, `mocap.csv`. `analyze_run.py` computes kinematic slip from mocap
(`s = 1 - v / (r_s * omega)`, r_s from the replay's `summary.txt`: 0.1565 m for `fitrosey_urdf`), compares it with `slip_est` (bias and RMSE, overall
and for slip <= 0.35), counts false alarms and misses of the limiter, and plots slip, k and
effort vs torque into `<folder>/analysis/`. It needs numpy and matplotlib only.

The replay is open loop: in a monitor-mode bag the wheels never slowed, so `--set enabled=true`
shows what k would have been, not how the rover would have moved.

To try the tools without the rover, `build/rosey_traction/replay_sim --monitor --bag=/tmp/ramp
--mocap=/mocap/rosey/pose` writes the slip-ramp scenario as a bag with ideal mocap. The scenario is
built with the Octave reference rover and soil, so replay it with
`--set vehicle=rosey_dataset_2025 --set soil_set=ding_wh2` (same mass, radius, equal split and soil). On it, `analyze_run.py` gives a slip_est RMSE of about 0.01 for slip <= 0.35, which is the estimator
noise from 1% current noise.

## Soil sets and slip tables

The front-arc normal stress is `sigma = k_eq * (cos th - cos thf)^N` with `N = n0 + n1*s`:

- Bekker (`ding_wh2`): `k_eq = (kc/b + kphi) * 1e3 * r^N`
- Wong-Reece (`mlss_hopkins`): `k_eq = kappa * (r/b)^N`

They agree when `(kc/b + kphi) * 1e3 = kappa / b^N` (test `BekkerAndReeceAgreeAtFixedN`).

The slip limits are generated when the node starts, from the configured model (soil set,
`use_theta_prime`, `grouser_passive`, wheel radius) and mass, the same way section 4 of the Octave
script does (tractive-force knee for `S_MAX`, first DP crossing of `m*g*sin(alpha)/4` for `S_MIN`).
Values are rounded as the header would write them. The compiled `slip_table.h` is kept as the Octave
reference: `gen_slip_table` with the Octave rover reproduces it byte for byte, and the core's run-time
table equals it for the Octave parameters (`software_slip_table_gen`, `software_traction_core`).

```
ros2 run rosey_traction gen_slip_table --set vehicle=rosey_dataset_2025 --set soil_set=ding_wh2 --octave-header \
    | diff - include/rosey_traction/slip_table.h                      # identical
ros2 run rosey_traction gen_slip_table --summary                      # S_MAX, steepest incline (defaults)
ros2 run rosey_traction gen_slip_table --curves 43.6                  # forces vs slip at one load
ros2 run rosey_traction gen_slip_table --set load_transfer=true --wheels 0,10,20  # per-wheel limits
```

`src/rosey_traction/tables/` holds the MLSS tables for the Octave rover (r 0.1515 m, 16.01 kg) with
the grouser force off; they are fixtures for the Octave cross-check, not used by the node.

### Comparison (2026-11-24, `fitrosey_urdf`: 14.676 kg, r 0.150 m)

`S_MAX` per load and the steepest incline each table says is feasible (`S_MIN` reached at or below
`S_MAX`), on the 0, 5, 10, 15, 20 deg grid.

| W [N] | ding_wh2 S_MAX | steepest | mlss_hopkins S_MAX | steepest, grouser force off | steepest, grouser force on |
|---|---|---|---|---|---|
| 20 | 0.44 | 10 | 0.72 | 5 | 20 |
| 25 | 0.42 | 10 | 0.70 | 5 | 20 |
| 30 | 0.40 | 15 | 0.68 | 5 | 20 |
| 35 | 0.38 | 15 | 0.68 | 10 | 20 |
| 40 | 0.36 | 20 | 0.66 | 10 | 20 |
| 45 to 60 | 0.36 to 0.34 | 20 | 0.64 to 0.60 | 10 | 20 |

Without the grouser passive force, `mlss_hopkins` says RoSEy cannot hold speed above 10 deg, against
the dissertation's slope tests up to 20 deg. Hopkins fit n0, n1, K, a1, a2 with that force in his
model; with it on (`soil_sets.mlss_hopkins.grouser_passive`, now the default) the MLSS table allows 20 deg at every load, and the
flat `S_MIN` drops from about 0.12 to 0. The force is large: about 9 N per wheel at the MLSS entry
angles (about 37 deg), more than the MLSS drawbar pull without it.

## Wheel loads

`L` = wheelbase, `a_r` = COM ahead of the rear axle, `a_f = L - a_r`, `h` = COM height,
`alpha` = nose-up pitch = `-pitch` (REP-103, positive pitch nose down):

```
front axle = m*g*(a_r*tilt_cos - h*sin(alpha)) / L
rear axle  = m*g*(a_f*tilt_cos + h*sin(alpha)) / L      (sin terms only with load_transfer)
```

Each axle load is clamped to `[0, m*g*tilt_cos]` and split equally left and right (no lateral
transfer). For `fitrosey_urdf` the flat split is 0.606 front / 0.394 rear: 43.6 N per front wheel,
28.4 N per rear wheel (equal split would be 36.0 N). For `rosey1` (the default since 2026-12-11)
the split is even: 39.3 N per wheel, t_max 5.19 N m on mlss_hopkins. The front axle unloads completely at
`atan(a_r/h)` = 40.0 deg uphill (static tip-over). For dataset replays the pitch should come from
the mocap orientation (the dataset replay tool is not written yet, Phase 5 Step 3).

Per-wheel load and limits with `load_transfer: true` (`gen_slip_table --wheels 0,10,20`):

| vehicle | uphill | front wheel [N] | rear wheel [N] | s_max front / rear, ding_wh2 | s_max front / rear, mlss_hopkins + grouser force |
|---|---|---|---|---|---|
| fitrosey_urdf | 0 | 43.61 | 28.38 | 0.360 / 0.406 | 0.646 / 0.686 |
| fitrosey_urdf | 10 | 33.92 | 36.97 | 0.384 / 0.372 | 0.680 / 0.672 |
| fitrosey_urdf | 20 | 23.20 | 44.44 | 0.427 / 0.360 | 0.707 / 0.642 |
| rosey_dataset_2025 | 0 | 39.26 | 39.26 | 0.363 / 0.363 | 0.663 / 0.663 |
| rosey_dataset_2025 | 10 | 28.82 | 48.51 | 0.405 / 0.360 | 0.685 / 0.626 |
| rosey_dataset_2025 | 20 | 17.51 | 56.29 | 0.440 / 0.340 | 0.720 / 0.615 |

## Not settled yet (needs the rover)

- Reversing: no estimate while a wheel turns backwards. Testing will decide how reversing is handled.
- Current sign convention and which `current` belongs to which wheel (bench checklist, Phase 4).
- Pitch axis and sign from the UM7 (tilt test).
- Kt and I0 per wheel (wheel characterization).
- Gains and any filtering (Phase 5, from recorded runs).
