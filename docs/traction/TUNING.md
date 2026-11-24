# Traction control tuning

How `traction_node` turns motor current into a speed scale, which parameters change what, and how
to try changes offline before touching the rover. Parameters live in
`src/rosey_traction/config/traction.yaml`.

## What the controller does each cycle (10 Hz)

For each wheel:

1. Torque from current: `T = Kt * (|I| - I0) * sign(omega)`.
2. Load: `W = m * g * tilt_cos / 4`, with `tilt_cos = cos(roll) * cos(pitch)` from the IMU (1 if the IMU is stale).
3. Slip estimate `s` from `(W, T)` with the terramechanics model (Newton, bisection fallback).
4. Limits for this load: `s_max` from the slip table, `t_max = T(W, s_max)`.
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
together. It is also small. The torque curve flattens past `s_max`, so at W = 39.26 N:

| s     | T [N m] | dT/ds | torque term | slip term |
|-------|---------|-------|-------------|-----------|
| 0.363 | 3.413   | 2.0   | 0           | 0         |
| 0.45  | 3.546   | 1.13  | 0.014       | 0.087     |
| 0.60  | 3.654   | 0.43  | 0.026       | 0.237     |
| 0.90  | 3.723   | 0.14  | 0.033       | 0.537     |

So as a backup it is weak: with an invalid estimate the error is at most about 0.03, which gives
`k` around 0.93 from the P term, plus a slowly growing integral. If bench runs show the estimator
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
| `kt_nm_per_a`, `i0_a` | 1.77, 0.15 | Current to wheel torque, per joint. | PLACEHOLDERS (bench mean). Errors here shift every estimate. At `s_max` (T = 3.41 N m), Kt 10% too low reads as s = 0.25; Kt 10% too high gives T = 3.75 N m, above T(0.9) = 3.72, so the estimate fails and only the torque term remains. Replace with the wheel characterization. |
| `torque_source` | "current" | Where wheel torque comes from: `"current"` uses `Kt * (|I| - I0)`; `"effort"` uses the hardware effort interface minus `effort_offset_nm`. | Effort is `current * 1.784` with no I0 offset and no sign, so it reads about 0.45 N m at no-load current. Without an offset that shows up as extra slip: small at low slip, where the torque curve is steep, large near `s_max`, where it is flat. Both values are published in `/traction/state` (`torque` and `effort_reported`) for comparison. |
| `effort_offset_nm` | 0.0 | Subtracted from `|effort|` when `torque_source` is `"effort"`. | Set it from the bench (effort on a lifted wheel at no load) before switching to effort. |
| `mass_kg` | 16.01 | Wheel load `W`. | Update if payload changes. |
| `stale_timeout` | 0.5 s | `/dynamic_joint_states` older than this: `k = 1`, warning. | |
| `frozen_cycles` | 10 | This many frozen-looking messages in a row: `k = 1`, warning. A message looks frozen if a wheel reports a speed above `omega_min` but its joint position did not change, or if the rover is moving and every wheel's velocity, current and position are unchanged. | Moving = a wheel above `omega_min` or `|linear.x| > moving_cmd_min`. Position keeps a steady-speed wheel from looking frozen even when the quantized speed and current repeat. |
| `moving_cmd_min` | 0.01 m/s | See `frozen_cycles`. | |
| `cmd_timeout` | 0.5 s | Output goes to zero no later than this after the last `/cmd_vel`. | |
| `imu_timeout` | 0.5 s | IMU older than this: flat ground assumed. | |
| `pitch_axis`, `pitch_sign` | pitch, 1 | Reported pitch only. The load uses the full tilt and does not depend on these. | Settle in the bench tilt test. |
| `wheel.*`, `n_int` | Octave values | Wheel geometry and Simpson intervals of the terramechanics model. | |
| `soil_set` | "ding_wh2" | Which of `soil_sets.*` the slip estimator uses. `ding_wh2`: Ding 2011 soil, Bekker form (the validated default). `mlss_hopkins`: the CSM-LHT-T-30 nominal set from Hopkins' dissertation Table 6.4, Wong-Reece form. | Changes the estimate only. `s_max` and `s_min` still come from the compiled `slip_table.h` (generated for `ding_wh2`); the node warns at startup when they do not match. See "Soil sets and slip tables". |
| `soil_sets.<name>.*` | built-in values | One soil set: `pressure_form` (`"bekker"` with `kc`, `kphi` in kPa units, or `"reece"` with `kappa_pa`), `n0`, `n1`, `c`, `phi_deg`, `K`, `c1`, `c2`, `c3`. | Refit at most `kappa_pa` and `K` of `mlss_hopkins` from measured torque vs slip (Phase 5 Step 6, as changed by PHASE5B). |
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
(`s = 1 - v / (r_s * omega)`, r_s = 0.158 m), compares it with `slip_est` (bias and RMSE, overall
and for slip <= 0.35), counts false alarms and misses of the limiter, and plots slip, k and
effort vs torque into `<folder>/analysis/`. It needs numpy and matplotlib only.

The replay is open loop: in a monitor-mode bag the wheels never slowed, so `--set enabled=true`
shows what k would have been, not how the rover would have moved.

To try the tools without the rover, `build/rosey_traction/replay_sim --monitor --bag=/tmp/ramp
--mocap=/mocap/rosey/pose` writes the slip-ramp scenario as a bag with ideal mocap. On it,
`analyze_run.py` gives a slip_est RMSE of about 0.01 for slip <= 0.35, which is the estimator
noise from 1% current noise.

## Soil sets and slip tables

The front-arc normal stress is `sigma = k_eq * (cos th - cos thf)^N` with `N = n0 + n1*s`:

- Bekker (`ding_wh2`): `k_eq = (kc/b + kphi) * 1e3 * r^N`
- Wong-Reece (`mlss_hopkins`): `k_eq = kappa * (r/b)^N`

They agree when `(kc/b + kphi) * 1e3 = kappa / b^N` (test `BekkerAndReeceAgreeAtFixedN`).

`gen_slip_table` writes `slip_table.h` for any soil set, the same way section 4 of the Octave script
does (tractive-force knee for `S_MAX`, first DP crossing of `m*g*sin(alpha)/4` for `S_MIN`). With
`ding_wh2` it reproduces the current `slip_table.h` byte for byte (`software_slip_table_gen`):

```
ros2 run rosey_traction gen_slip_table --octave-header | diff - include/rosey_traction/slip_table.h
ros2 run rosey_traction gen_slip_table --set soil_set=mlss_hopkins --out tables/slip_table_mlss_hopkins.h
ros2 run rosey_traction gen_slip_table --set soil_set=mlss_hopkins --curves 39.26   # forces vs slip
```

Candidate tables are in `src/rosey_traction/tables/`; they are not compiled in. To try one, copy it
over `include/rosey_traction/slip_table.h` and rebuild (`software_slip_table` then needs its
expected values updated).

Comparison (2026-11-24). `S_MAX` per load, and the highest incline each table says is feasible
(`S_MIN` reached at or below `S_MAX`), on the 0, 5, 10, 15, 20 deg grid. Equal split loads per wheel:
39.3 N flat, 38.7 N at 10 deg, 37.9 N at 15 deg, 36.9 N at 20 deg.

| W [N] | ding_wh2 S_MAX | max incline | mlss_hopkins S_MAX | max incline | mlss_hopkins, no theta_f' S_MAX | max incline |
|---|---|---|---|---|---|---|
| 20 | 0.44 | 10 | 0.72 | 5 | 0.78 | 5 |
| 25 | 0.42 | 10 | 0.70 | 5 | 0.78 | 5 |
| 30 | 0.40 | 15 | 0.68 | 5 | 0.76 | 5 |
| 35 | 0.38 | 15 | 0.68 | 5 | 0.74 | 5 |
| 40 | 0.36 | 15 | 0.66 | 10 | 0.72 | 5 |
| 45 | 0.36 | 20 | 0.64 | 10 | 0.72 | 5 |
| 50 | 0.36 | 20 | 0.62 | 10 | 0.70 | 5 |
| 55 | 0.34 | 20 | 0.62 | 10 | 0.68 | 5 |
| 60 | 0.34 | 20 | 0.60 | 10 | 0.66 | 5 |

`mlss_hopkins` in this model says RoSEy cannot hold speed at 10 deg with the equal split load, but
the dissertation's slope tests ran up to 20 deg (RoSEy flipped or dug in only above 20 deg). A likely
reason: Hopkins' model adds the grouser passive force to drawbar pull and ours does not, and his
n0, n1, K, a1, a2 were fit with that term in. So the MLSS set is not yet usable with this model as
it is; the dataset (Phase 5 Steps 2 to 4) decides which set, or which refit, matches RoSEy.

## Not settled yet (needs the rover)

- Reversing: no estimate while a wheel turns backwards. Testing will decide how reversing is handled.
- Current sign convention and which `current` belongs to which wheel (bench checklist, Phase 4).
- Pitch axis and sign from the UM7 (tilt test).
- Kt and I0 per wheel (wheel characterization).
- Gains and any filtering (Phase 5, from recorded runs).
