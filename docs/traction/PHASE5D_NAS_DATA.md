# Phase 5d: real rover data from the RoSE Lab NAS

Written Nov 28, 2026. Read with HANDOFF.md (Section 0 rules still apply), PROGRESS.md and
PHASE5_DATASET_PLAN.md. This replaces the S3 source in Phase 5 Step 1 (the bucket returns
NoSuchBucket). Work in order and stop at each **STOP**.

## Credentials rule (read first)

- Ayo mounts the NAS himself in Finder (Cmd+K, Connect to Server) with the lab login. You never ask
  for, type, store, echo or log the username or password.
- No credentials in scripts, config, YAML, shell history, PROGRESS.md, test data or commits. If you
  find credentials in any file, stop and tell Ayo instead of using or committing them.
- Treat the NAS as read-only. Never write, move, rename or delete anything on it.

## Step 0: Repo state

1. Report `git status` and `git diff --stat`. There are uncommitted changes in traction.yaml,
   terramechanics, traction_runner and three tests. Say what they are, whether they belong to
   Phase 5c, and whether all software tests pass (Ayo counts 42). Do not commit them yet.

**STOP.** Report, and wait for Ayo to say commit, keep, or discard.

## Step 1: Survey the NAS

1. Ask Ayo for the mount point (for example `/Volumes/<share>`) once he has mounted it.
2. List the top levels (depth 3, names and sizes only, no file contents). Report:
   - where the mobility dataset lives and whether its layout matches
     `Trial_Data/<Speed>_<Radius>_<Direction>_<Inclination>/Trial_i/` from the plan,
   - whether `Processed_Data.csv` files exist, and where raw MCAP (`motor_data.mcap`) lives,
   - any bags recorded with the current refactored stack (topics `/dynamic_joint_states`,
     `/cmd_vel`, IMU). These replay through `replay_bag` with no adapter and are the most valuable.
   - total size of the straight-line subset from Phase 5 Step 1.3.

**STOP.** Report the layout and sizes. Ask before any copy over 10 GB (raised from 5 GB on 2026-12-03).

## Step 2: Copy a working subset

1. Add `--source <path>` to `scripts/fetch_mobility_data.py` so it can copy from a mounted folder as
   well as S3. Same output layout in `~/mobility_data` (outside the repo and outside OneDrive).
   Copy, never move. Skip files that already exist with the same size.
2. Copy the Phase 5 Step 1.3 subset (CSVs for flat and -10 to +20 deg straight trials, one turning
   trial, one raw `motor_data.mcap`), plus up to 3 refactored-stack bags if Step 1 found any.
3. Log what was copied (paths relative to the share, counts, sizes) in PROGRESS.md. No share address.

## Step 3: Data checks (Phase 5 Step 2, unchanged)

Run `check_mobility_data.py` on the copied subset and report current units, wheel order and sign,
frames, timing and the true-slip table by speed and incline.

**STOP.** Report before replaying anything.

## Step 4: Real-data replay (the immediate goal)

1. Refactored-stack bags, if any: run `replay_bag` in monitor mode with `vehicle=rosey_urdf`, then
   `analyze_run.py`. Report valid fraction per wheel, slip estimate vs mocap true slip (bias, RMSE
   for s <= 0.35), guard trips (frozen, stale, dig-in) and any crash or NaN.
2. Dataset trials: carry out Phase 5 Step 3 (CSV input to the replay, reusing TractionRunner,
   `vehicle=rosey_dataset_2025`) on a few flat and +10 deg trials first, then the full subset with
   `run_dataset.sh`.
3. Add a software_ golden test from one short real-data segment (a trimmed CSV or bag of a few
   seconds in `test/data/`, under 1 MB). It must pass with the full test suite.

**STOP.** Report results with a short table, then wait before tuning anything. Commit only what Ayo
approves; never commit data from the NAS except the trimmed test segment.
