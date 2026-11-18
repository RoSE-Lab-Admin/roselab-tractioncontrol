# Phase 4 plan: sync with the lab branch, cleanups, bag recording and offline replay

Written Nov 17, 2026. Read with HANDOFF.md (Section 0 rules still apply) and PROGRESS.md.

Goal: get real rover data into the traction code without closing the loop on the rover.
Ayo records bags with the node in monitor mode; we replay them offline through `TractionCore`.
**No chainable controller this semester.** Replay works on topics, and `TractionCore` has no ROS
dependency, so an offline tool is simpler, faster than real time and repeatable.

Work in order. Stop at each **STOP**, summarize, and wait for Ayo.

---

## Step 1: Cleanups

1. Add `.DS_Store` and `**/.DS_Store` to `.git/info/exclude` (local only, not `.gitignore`).
2. Revert commit `e4b3e2b` ("updated drive setup"). It only added `.claude/settings.local.json` to the
   shared `.gitignore`; that file is already ignored through `.git/info/exclude`. Use `git revert e4b3e2b`
   (the branch is pushed, so no history rewriting). Confirm `git status` still hides `.claude/`.
3. `~/build`, `~/install` and `~/log` look like leftovers from running colcon in the home folder.
   List their top-level contents and tell Ayo whether they are colcon output. **Do not delete them**;
   Ayo deletes them himself after you confirm.

## Step 2: Merge the updated lab branch

`origin/dev-fitRoseyRefactored` moved from `4475bd0` to `5748d60` (Cameron, Nov 10 to 17):
`9d80be5` final URDF (adds mocap links, renames realsense link), `b217715` robot_localization from IMU +
diff_drive, `b727ba4` joint `effort` state interface (untested), `5748d60` IMU USB port.

1. `git fetch origin`, then `git merge origin/dev-fitRoseyRefactored` into `feature/traction-control`
   (merge, not rebase: the branch is already pushed to `tc`). Resolve conflicts only in our files;
   if a lab file conflicts, stop and ask.
2. Re-verify against the new code and record file:line in PROGRESS.md:
   - wheel joint names and order (traction.yaml `joint_names` must still match),
   - `imu_link` frame and the IMU topic (`/imu/data`), and anything the new robot_localization
     launch remaps,
   - the `effort` interface: `effort = current * torque_constant`, `torque_constant = 1.784`,
     no I0 offset and no sign (reads about 0.45 N m at no-load current),
   - our `traction` launch arg in `rosey_bringup/bringup/launch/ros2_control.launch.py` still resolves
     to the same default node commands as the lab version,
   - mocap: link names in the URDF and, if any launch file starts a mocap client, its topic names.
3. Build with the same `--base-paths` command as before, run all tests (expect 48+ pass), and rerun the
   mock check (`use_mock_hardware:=true traction:=true`, localhost only, private ROS_DOMAIN_ID).

**STOP.** Report the merge, verification table and test results.

## Step 3: Torque source and effort logging

Keep torque from current as the default. Cameron's effort has no I0 offset, which would bias slip
estimates high (about 0.02 at low slip, up to about 0.1 near s_max).

1. New params: `torque_source: "current"` (or `"effort"`), `effort_offset_nm: 0.0`
   (subtracted from |effort| when `torque_source` is `"effort"`; sign from omega as with current).
2. Add `float64 effort_reported` to `WheelTraction.msg` (NaN if the interface is missing), so every
   `/traction/state` message carries both torque values for comparison.
3. Tests: effort source with and without offset; missing effort interface does not break the
   current path.

## Step 4: Bench checklist and recording script (Claude writes, Ayo runs)

1. `docs/traction/BENCH_CHECKLIST.md`. Per-wheel current is now confirmed by the lab; keep:
   - current sign when driving forward and backward (decides the reversing behavior),
   - UM7 tilt test: nose up, nose down, left side up; record `/imu/data` and the node's reported pitch,
     then set `pitch_axis` and `pitch_sign`,
   - telemetry timing: message interval of `/dynamic_joint_states` at 10 Hz, to see if 20 Hz is possible,
   - effort vs `Kt*(|I| - I0)` on a lifted wheel at 3 speeds,
   - a full `colcon build` on the Pi (all packages, including `rosey_drivers` and the UM7 driver).
2. `scripts/record_run.sh <run_name>`: checks that the traction node is up and `enabled` is false,
   then `ros2 bag record` with: `/dynamic_joint_states`, `/joint_states`, `/imu/data`, `/cmd_vel`,
   `/traction/cmd_vel`, `/traction/state`, `/tf`, `/tf_static`, the robot_localization output, and a
   mocap topic given as an argument (topic name to be confirmed by Ayo). Writes a short `notes.txt`
   next to the bag (date, terrain, load, run description) from prompts.

## Step 5: Offline bag replay tool

`replay_bag` executable in `rosey_traction` (C++, `rosbag2_cpp` reader; check rosbag2 and its storage
plugin are in the Mac Jazzy build first, report if not).

1. Inputs: bag path, params yaml (default `config/traction.yaml`), optional `--set name=value`
   overrides (gains, Kt, I0, torque_source, soil values, rate), output folder.
2. Behavior: read messages in bag-time order; keep the latest joint states, IMU and `/cmd_vel`;
   step `TractionCore` on its own tick every 1/rate seconds of bag time, exactly as the node would.
   Deterministic: same inputs give the same output.
3. Outputs:
   - `traction.csv`, one row per tick per wheel: t, joint, omega, current, effort, torque, load,
     slip_est, theta_f, valid, s_max, t_max, e, k, limiting, status, cmd_linear_x, out_linear_x.
   - `mocap.csv` if a mocap topic is given: t, x, y, z, qx, qy, qz, qw.
   - `summary.txt`: ticks, valid fraction per wheel, time limiting, min k, warnings.
4. Test `software_replay_bag`: write a small bag in the test from `replay_scenario.hpp` with
   `rosbag2_cpp::Writer`, replay it, and check it matches `software_traction_replay` (k trace within 1e-9).

## Step 6: Analysis script

`scripts/analyze_run.py <replay_output_folder>` (pandas + matplotlib, read the CSVs, no rosbag2_py):
1. Ground speed from mocap: differentiate position, low-pass, project onto the rover heading.
2. Kinematic slip per wheel: s = 1 - v / (r_s * omega), r_s = 0.158 m, only where omega > omega_min.
3. Compare to `slip_est`: bias and RMSE overall and for s <= 0.35, per wheel; fraction of ticks where the
   limiter would have acted while true slip was below s_max (false alarms) and the reverse (misses).
4. Plots: slip_est and kinematic slip vs time per wheel; k vs time; effort vs current-based torque.
5. Run it on a synthetic bag from Step 5 (no mocap) to check it handles a missing mocap file.

**STOP.** Show the tool on the synthetic bag, then wait for Ayo's first rover bags.

## Later (not now)

- Closed-loop "what if" simulation: one-dimensional rover model with the terramechanics model as the
  plant, soil values fit from bags and varied so the plant does not match the estimator exactly.
- Chainable ros2_control controller for per-wheel control (needs `write()` changes in `rosey_drivers`;
  next semester, with Cameron).
