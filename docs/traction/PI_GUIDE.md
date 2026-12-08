# Putting the traction code on the rover's Pi and running it

Second draft, 2026-12-07. Written for Ayo. Each step says what to type, what you should see, and
why the step exists. Section 14 lists the settings you may need to change during a test and how
to change them; Section 15 is a one-page command card. Steps marked **CONFIRM** depend on how the
lab's Pi is set up; check them with Cameron the first time and fix this guide.

Placeholders: `<pi>` is the Pi's host name or IP address, `<user>` its login. Never write
passwords into this file, a script or a commit.

---

## 0. The idea in one paragraph

The traction code is plain ROS 2 source code. It is not copied to the Pi as a finished program:
the Pi downloads the source and builds it itself, because the Mac builds programs for macOS on
an Apple chip, and the Pi needs programs for Linux on an ARM chip. Once built, `traction_node`
sits between the joystick and the drive controller:

```
joystick --> /cmd_vel --> traction_node --> /traction/cmd_vel --> roseybot_base_controller --> wheels
                              ^      ^
   /dynamic_joint_states -----+      +----- /imu/data
   (wheel speed, motor current)             (tilt, for wheel load)
```

It starts in **monitor mode** (`enabled: false`): it estimates slip and publishes
`/traction/state`, but always passes the joystick command through unchanged (k = 1). Nothing
about how the rover drives changes until you turn it on (Step 11). If anything looks wrong,
launch without `traction:=true` and the rover is back to the stock setup (Step 13).

---

## 1. On the Mac, before going to the lab

```bash
cd ~/Documents/CubeRover
git status                       # nothing unexpected left uncommitted
git log --oneline -3             # note the top commit id: this is what goes on the rover
source ~/ros2_venv/bin/activate && source ~/ros2_jazzy/install/setup.zsh \
  && source ~/ros2_control_ws/install/setup.zsh && source install/setup.zsh
colcon build --packages-select rosey_traction_msgs rosey_traction
cd build/rosey_traction && ctest && cd -
```

**Expect:** `100% tests passed out of 9`.
**Why:** whatever is broken on the Mac will be broken on the Pi too, and the Pi is a slow and
awkward place to find out. The commit id lets you say exactly which code was on the rover for a
given run.

Then get the code where the Pi can reach it. Two ways:

- **A. Through GitHub (recommended).** Push the branch: `git push -u origin feature/traction-control`.
  The Pi then pulls it like any other lab branch. Pushing shares the branch with the lab, so
  decide that first.
- **B. Copy the source directly** (no push), from the Mac on the lab network:
  ```bash
  rsync -av --exclude build --exclude install --exclude log --exclude .git \
    ~/Documents/CubeRover/src/rosey_traction ~/Documents/CubeRover/src/rosey_traction_msgs \
    <user>@<pi>:~/CubeRover/src/
  ```
  `build`, `install` and `log` are excluded on purpose: they hold Mac binaries that would
  confuse the Pi's build. Also copy the one launch-file change,
  `src/rosey_bringup/bringup/launch/ros2_control.launch.py` (the `traction` argument).

---

## 2. Log in and look before touching anything

```bash
ssh <user>@<pi>
uname -m                         # expect aarch64 (64-bit ARM)
lsb_release -ds                  # CONFIRM: Ubuntu 24.04 for ROS 2 Jazzy
printenv ROS_DISTRO              # expect jazzy (after sourcing, see Step 4)
ls ~                             # CONFIRM where the lab's workspace lives, e.g. ~/CubeRover
cd ~/CubeRover && git status && git log --oneline -1
```

**Why:** the Pi is shared lab equipment. Writing down the current branch and commit means you
can put it back exactly as you found it. If `git status` shows someone else's uncommitted work,
stop and ask before changing branches; checking out over it can lose their changes.

---

## 3. Get the traction code into the Pi's workspace

With option A:

```bash
cd ~/CubeRover
git fetch origin
git checkout feature/traction-control
git submodule update --init --recursive     # the UM7 IMU driver lives in a submodule
git log --oneline -1                        # same commit id you noted on the Mac
```

**Expect:** the commit id matches Step 1.
**Why:** the branch contains the lab's refactor branch plus our two packages
(`rosey_traction`, `rosey_traction_msgs`) and the `traction` launch argument. The submodule
step makes sure the IMU driver is present; without it the full build fails.

---

## 4. Install what the new packages depend on

```bash
source /opt/ros/jazzy/setup.bash
cd ~/CubeRover
rosdep install --from-paths src --ignore-src -r -y
```

**Expect:** either "All required rosdeps installed successfully", or a list of apt packages it
installs (it may ask for your sudo password; type it at the prompt, never in a script).
**Why:** `rosey_traction` uses a few ROS packages the rest of the rover may not, mainly
`rosbag2_cpp` and `rosbag2_storage_mcap` (for the replay tool and recording) and
`control_msgs` (for `/dynamic_joint_states`). `rosdep` reads each `package.xml` and installs
whatever is missing.

---

## 5. Build on the Pi

```bash
cd ~/CubeRover
MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

**Expect:** `Summary: N packages finished` with no failures. The first build can take 10 to 30
minutes on a Pi; later builds only rebuild what changed.
**Why:** this compiles everything, including the hardware interface (`rosey_drivers`) and the
IMU driver, which the Mac never builds. `-j2` and `--parallel-workers 2` limit how many compilers
run at once: the terramechanics code is heavy to compile and a Pi can run out of memory and
freeze with the default. `--symlink-install` means edits to YAML and launch files take effect
without rebuilding (Section 14 relies on this).

If the build fails in `rosey_traction`, copy the first error line (not the last) and bring it
back to the Mac.

---

## 6. Run the tests on the Pi

```bash
colcon test --packages-select rosey_traction --ctest-args -R software_
colcon test-result --verbose | tail -5
```

**Expect:** 9 test suites, 0 failures.
**Why:** this checks the model, the slip estimator, the limiter and the node logic on the Pi's
own compiler and CPU. A floating-point or library difference would show up here, not in the
field.

---

## 7. Check the install

```bash
ros2 pkg executables rosey_traction
```

**Expect:** `traction_node`, `replay_bag`, `gen_slip_table`, `record_run.sh`, `analyze_run.py` and a
few data scripts.
**Why:** this confirms the shell sees the new build. "Package not found" almost always means
`source install/setup.bash` was skipped in that terminal. Every new terminal needs:

```bash
source /opt/ros/jazzy/setup.bash && source ~/CubeRover/install/setup.bash
```

---

## 8. Dry run on the Pi with fake hardware

```bash
ros2 launch rosey_bringup ros2_control.launch.py use_mock_hardware:=true traction:=true
```

In a second terminal (sourced):

```bash
ros2 node list                         # /traction_node is there
ros2 param get /traction_node enabled  # Boolean value is: False
ros2 topic hz /traction/state          # about 10 Hz
ros2 topic info /traction/cmd_vel -v   # publisher traction_node, subscriber roseybot_base_controller
```

**Expect:** as noted. The wheels' `estimate_valid` flags stay false, because fake hardware
reports zero current and zero speed, so there is nothing to estimate.
**Why:** this tests the wiring (launch argument, topic remap, parameter file) without any motor
able to move. `traction:=true` does two things: it starts `traction_node`, and it tells the drive
controller to listen to `/traction/cmd_vel` instead of `/cmd_vel`. The last command proves the
second part happened. Stop it with Ctrl-C.

---

## 9. Wheels off the ground

Follow `docs/traction/BENCH_CHECKLIST.md`. In short: rover on the stand, all four wheels off the
ground, power switch in reach, then

```bash
ros2 launch rosey_bringup hardware_startup.launch.py traction:=true
```

**Expect:** `/imu/data` at about 60 Hz, `/dynamic_joint_states` at about 15 Hz, `/traction/state`
at 10 Hz, and each wheel's current reading positive when it is driven forward.
**Why:** this is the first time the code sees real telemetry. The checklist confirms each current
belongs to the right wheel, the sign convention, the no-load current (I0) and the tilt axis.

The 2026 teleoperated data (134 runs, PROGRESS.md 2026-12-07) showed three checks are needed.
Do them in this order; the second one matters most.

**9a. Wheel loads must not depend on which way the rover faces.** Watch
`ros2 topic echo /traction/state --field wheels` (the `load` values) and
`ros2 topic echo /traction/state --field pitch`. With the rover level, the loads should sit
near the static split (about 43.6 N front, 28.4 N rear) and pitch near 0. Turn the stand (or
the rover on the floor) by 90 and 180 degrees: the loads must stay the same.
**Why:** the UM7 driver reorders the quaternion's components when it converts to ENU
(`tf_ned_to_enu: true` in `um7.yaml`). Read as published, a level rover looks tipped by its
compass heading, and facing south every load is 0, so the controller can never act.
`imu_orientation: "um7_enu"` in `traction.yaml` undoes that. If the loads change with heading,
that setting is not matching the driver: stop and report.

**9b. Each wheel's speed and current must come from the same wheel.**
In the teleop data they did not seem to. On each side, the current reported for the rear wheel
rose and fell with the speed of the *front* wheel (correlation 0.55 to 0.65), and hardly with
its own (0.05 to 0.12); the front wheels showed the mirror image. The firmware reads a wheel's
encoder and current from the same RoboClaw channel (FL and FR on RoboClaw 1, BL and BR on
RoboClaw 2), so software cannot cause this. It points at the wiring: on each side the front and
rear **motor leads**, or the front and rear **encoder leads**, may be crossed between the two
RoboClaws. CONFIRM with Cameron before touching anything.

The test, rover on the stand, slowest forward speed, power switch in reach:

1. In a second terminal: `ros2 topic echo /dynamic_joint_states` (one block per joint:
   position, velocity, current).
2. Hold the deadman and push the stick gently forward so all wheels turn slowly.
3. Press a block of wood lightly against the tread of **one** wheel (the front left first) for
   about two seconds. Keep fingers away from the grousers.
4. Note which joint's **velocity** dropped and which joint's **current** rose. Repeat for each
   wheel.

| What you see when you brake the front left wheel | Meaning | Do |
|---|---|---|
| velocity drops and current rises on `front_left_wheel_joint` | wiring matches the names | good; report it, since the data then needs another explanation |
| velocity drops on `front_left`, current rises on `back_left` | current leads crossed front and rear | set `joint_axles` to `[rear, rear, front, front]` (Section 14) until Cameron fixes the wiring |
| velocity drops on `back_left` | encoder leads crossed: each RoboClaw regulates one motor with the other wheel's encoder | stop; the wheels on each side fight each other. Cameron fixes the wiring before any traction test |

**Why it matters:** the node matches each current with that joint's load and torque limit. The
rear limit is lower (about 3.9 N m, against 5.3 to 5.6 N m at the front) because the rear wheels
carry less weight. In the teleop data 99% of the moments over the limit were on the two rear
joints. If those currents really belong to the front wheels, the controller is comparing the
front wheels' torque with the rear wheels' limit. Replaying all 134 runs with the axles swapped,
the straight-line time over the limit drops from 12.6% to 4.4%, and the cuts made while
OptiTrack showed slip under 0.2 fall by 70%, while two thirds of the cuts at real slip (0.2 and
above) remain.

**9c. Current sign, wheel by wheel, with no load.** Each wheel's current should be positive when
it turns forward freely. In the teleop data, current against the wheel's motion was common: the
front inner wheel in turns about half the time, and FR on straights 24% of the time. On the
stand, with no ground, it should not happen at all. Note each wheel's free-running current at
test speed: that is its `i0_a` (Section 14).

---

## 10. On the testbed, monitor mode, recording

Same launch as Step 9, rover on the soil, OptiTrack running. Then in another terminal:

```bash
ros2 run rosey_traction record_run.sh testbed_flat_01 /FitRosey_passive/pose
```

Drive with the joystick: straight runs first, then a slope, then a few turns. Ctrl-C stops the
recording.

**Expect while driving:** `ros2 topic echo /traction/state --field scale` stays at 1.0 (monitor
mode never scales), and the per-wheel `slip_est` values move with the terrain.
**Why:** this is the data that decides whether the controller is ready. `record_run.sh` refuses
to record if the node is not in monitor mode, saves the node's exact parameters (including any
you changed, Section 14), and asks for notes, so the run can be replayed on the Mac later with
`ros2 run rosey_traction replay_bag <run>/bag --params <run>/params.yaml --mocap-topic /FitRosey_passive/pose`,
then `ros2 run rosey_traction analyze_run.py <replay output>` to count false alarms against
OptiTrack. Copy the run folders (`~/traction_bags/`) back to the Mac.

---

## 11. Turning the controller on (only after the replays look right)

Do this only when the replays of Step 10 show the controller cutting speed where OptiTrack shows
high slip, and staying at k = 1 elsewhere.

```bash
ros2 param set /traction_node enabled true     # closed loop on
ros2 param set /traction_node enabled false    # back to monitor mode, takes effect next tick (0.1 s)
```

**What happens:** each tick (10 Hz) the node compares every wheel's torque with its limit t_max
and, when the estimate is valid, its estimated slip with s_max. Both come from the same measured
torque, so in practice a wheel is "over" when its torque is above t_max. If any wheel is over,
the node scales the forward speed down (never below `k_min` = 0.2 of the command) and lets it
recover when the torque drops. Turning commands above 0.05 rad/s pass through untouched. Only
`linear.x` is ever changed.

**Drive straight for these tests.** In the 2026 teleop data 84% of the driving time was turning
by more than 0.05 rad/s, where the controller stands aside. On straights it reacted to 97% of the
moments a wheel went over its limit.

**Expect false alarms, and know how to spot one.** In the teleop data the controller would have
cut speed at moments when OptiTrack showed almost no slip. OptiTrack slip in those moments was
around 0 (median), never near s_max (0.65), and the rover's total torque was about half its
total limit. They come from two sources:

- **Wheel mapping** (Step 9b): 99% of the over-limit moments were on the rear joints. Settle 9b
  first; it is the larger effect.
- **Starts and speed changes:** over-limit moments are about 2.4 times as frequent within a
  second of pushing the stick as in steady driving. The torque needed just to speed the rover's
  mass up is small (removing it clears only 5% of them), so the cause is mostly how the wheels
  share torque while their speed controllers catch up. With the wiring fixed, almost all (89%)
  of the remaining over-limit moments are at starts and speed changes.

This is the limiter doing exactly what it is coded to do (a wheel's torque went over t_max).
What makes it a false alarm is that the wheel was not slipping. While driving, watch
`ros2 topic echo /traction/state --field scale`. When it dips, ask:

| | Likely false alarm | Likely real slip |
|---|---|---|
| When | right after a stick push, lasting under 0.5 s | during steady driving, on a slope or soft patch |
| Which wheel has `limiting: true` | a rear wheel, at normal speed on flat ground | any wheel, with `slip_est` climbing |
| What you see | wheels and rover move together | a wheel spins or digs, the rover slows |

Ramp the stick up gently to keep start transients out of a test. After the run, `analyze_run.py`
counts false alarms against OptiTrack for you.

**Why it is safe to try:** the node can only slow the rover, never speed it up or steer it; the
joystick's own deadman and the power switch still work; and setting `enabled false` returns
full control within one tick. For the first closed-loop runs, start the node with
`k_min:=0.5` (Section 14) so a false alarm can at most halve the speed.

---

## 12. What you should see, and what it means

| You see | Meaning | Do |
|---|---|---|
| `status: joint states stale` | `/dynamic_joint_states` older than 0.5 s | check the Teensy link; k stays 1 |
| `status: joint states frozen` | telemetry identical for 10 messages while moving | serial link stuck; k stays 1 |
| `status: imu stale, pitch = 0` | no IMU for 0.5 s | pitch taken as 0; check the UM7 port |
| `status: reversing, no estimate` | driving backwards | expected; no estimate in reverse |
| `status: dig-in` | high slip or current held 2 s while driving forward | a wheel may be digging in; watch it |
| wheel `load` near 0, or changing as the rover turns on level ground | IMU orientation read wrongly | check `imu_orientation` (Step 9a) |
| `limiting: true` on a rear wheel on flat ground, at low slip | wheel mapping (Step 9b) or a start transient | see Step 11 |
| a wheel `current` far above 10 A for one sample | telemetry glitch (one 104.6 A sample in the 2026 data) | k may dip to 0.2 for about 2.8 s; see Open items |
| `bypass_turning: true` | turning above 0.05 rad/s | expected in turns |
| `scale` below 1 in monitor mode | should never happen | stop and report |
| rover stops 0.5 s after the joystick is released | diff_drive's command timeout | expected |
| rover stops and will not drive after you stopped `traction_node` | expected with `traction:=true`: the drive controller only listens to `/traction/cmd_vel` | restart the node (Section 14) or relaunch without `traction:=true` |

---

## 13. Undo

- Run without traction: launch without `traction:=true`. The drive controller listens to
  `/cmd_vel` again exactly as before; `traction_node` is not started.
- Put the Pi back: `git checkout <branch you noted in Step 2>`, then rebuild (Step 5).

---

## 14. Settings you may need to change on the spot

All of the traction settings live in one file,
`~/CubeRover/src/rosey_traction/config/traction.yaml` on the Pi. To see what the running node is
using: `ros2 param get /traction_node <name>`, or `ros2 param dump /traction_node` for all of them.

### How to change a setting

**A. While running (only `enabled`).**

```bash
ros2 param set /traction_node enabled true
```

Every other setting is read once at startup, and the node refuses a change with "only 'enabled'
(bool) can change at runtime; restart to change ...". **Why:** the slip limits are generated from
the model when the node starts, and swapping gains mid-drive would make a run impossible to
replay.

**B. Restart only the traction node, with overrides (for one session).** Leave the hardware
launch running and, in another terminal:

```bash
pkill -INT -f rosey_traction/traction_node       # stops traction_node only
ros2 run rosey_traction traction_node --ros-args \
  --params-file $(ros2 pkg prefix --share rosey_traction)/config/traction.yaml \
  -p k_min:=0.5 -p ki_bleed:=2.0
```

**Expect:** the startup lines print the settings; `ros2 param get /traction_node k_min` shows
0.5. While the node is down the rover will not drive (the drive controller hears nothing on
`/traction/cmd_vel` and stops after 0.5 s), which is the safe way round. The node always comes
back in monitor mode unless you add `-p enabled:=true`. Each `-p` after `--params-file` wins over
the file. Lists are written in brackets and quoted for the shell:
`-p 'kt_nm_per_a:=[1.61, 1.85, 1.88, 1.74]'`, `-p 'joint_axles:=[rear, rear, front, front]'`.
Stop it with Ctrl-C in that terminal.

**C. Edit the file (to keep a change).**

```bash
nano ~/CubeRover/src/rosey_traction/config/traction.yaml
```

Then restart the node as in B (without the `-p` overrides), or relaunch everything. With the
`--symlink-install` build of Step 5 no rebuild is needed (CONFIRM the Pi was built that way:
`ls -l ~/CubeRover/install/rosey_traction/share/rosey_traction/config/` shows an arrow to `src`).
Bring the same change back to the Mac and commit it, so the repo matches the rover.

**Always:** a recording made with `record_run.sh` saves the parameters in use, overrides
included, so the replay on the Mac uses exactly what the rover used. Say in the run notes what
you changed and why.

### The settings

Changed with B or C unless the table says otherwise. Defaults are as of commit b9da9f0.

**On and off**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `enabled` | `false` | `false`: monitor mode, estimates and publishes but never changes the command. `true`: scales `linear.x`. **Changes at runtime (A).** | on for closed-loop tests, off at any sign of trouble |

**How hard and how long it cuts.** Each tick the node takes the worst wheel's error e (for torque,
e = (torque - t_max) / t_max x s_max; a wheel 20% over its limit gives e of about 0.13) and sets
k = 1 - kp x e - ki x I, kept between k_min and 1, where I adds up e over time while a wheel is
over and fades at the rate ki_bleed once none is.

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `k_min` | 0.2 | the lowest the speed can be scaled to; the rover never goes below k_min x the command | raise to 0.5 for the first closed-loop runs, so a false alarm at most halves the speed. 1.0 means it never cuts |
| `kp` | 2.0 | the immediate cut: a wheel 20% over its limit drops k to about 0.74 at once | lower (1.0) if cuts are abrupt; raise if slip runs away before it reacts. Placeholder |
| `ki` | 0.5 | the cut that builds while a wheel stays over | lower for gentler build-up; 0 turns it off. Placeholder |
| `ki_bleed` | 1.0 per s | how fast the built-up cut fades once every wheel is under its limit. From the deepest cut, k is back to 0.95 after ln((1 - k_min) / 0.05) / ki_bleed seconds: 2.8 s at the defaults | raise to 2.0 (1.4 s) if false alarms linger |

**When it stands aside**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `turn_bypass_threshold` | 0.05 rad/s | turn commands faster than this pass through untouched (the estimator assumes straight driving) | raise (to 0.2) only to try the controller in gentle curves |
| `omega_min` | 0.05 rad/s | wheels slower than this get no estimate and no torque check | leave |
| `moving_cmd_min` | 0.01 m/s | a command above this counts as moving, for the frozen-telemetry check | leave |
| `stale_timeout`, `cmd_timeout`, `imu_timeout` | 0.5 s each | ages after which telemetry, the joystick command or the IMU count as lost | leave |
| `frozen_cycles` | 10 | identical telemetry messages while moving that count as a stuck link | leave |

**Dig-in guard** (Hopkins Section 5.12)

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `dig_in_stop` | `false` | with `enabled` true, a dig-in sends `linear.x` = 0 until the stick returns to zero | turn on for slope tests once the controller is trusted |
| `dig_in_current_a` | 4.0 A | a wheel current held this long counts as dig-in. Placeholder | the teleop data peaked at 7.6 A; set from the wheel characterization |
| `dig_in_slip` | 0.8 | an estimated slip held this long counts as dig-in | leave |
| `dig_in_time_s` | 2.0 s | how long either must last | shorter for a quicker stop |

**IMU and tilt**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `imu_orientation` | `"um7_enu"` | undoes the UM7 driver's ENU reordering. Must match `tf_ned_to_enu` in `um7.yaml`: `true` needs `"um7_enu"`, `false` needs `"standard"` | only if the IMU driver setting changes, or Step 9a fails |
| `imu_topic` | `/imu/data` | where the tilt comes from | if the IMU is renamed |
| `pitch_axis`, `pitch_sign` | `"pitch"`, 1.0 | which tilt is reported as pitch, and its sign (loads use the full tilt either way) | after the tilt test |
| `load_transfer` | `false` | shifts load between front and rear on slopes | only after the tilt test settles pitch |

**Motor model and wheel mapping**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `joint_axles` | `[front, front, rear, rear]` | which axle each joint's torque is matched with (sets its load and t_max), in `joint_names` order FL, FR, BL, BR | `[rear, rear, front, front]` if Step 9b shows the current leads crossed |
| `i0_a` | 0.15 A each | no-load current taken off before converting to torque | set each wheel from Step 9c |
| `kt_nm_per_a` | 1.77 each | wheel torque per amp. Placeholder: the bench fit gave 1.61, 1.85, 1.88, 1.74 | after the wheel characterization |
| `torque_source` | `"current"` | `"effort"` uses the hardware's effort reading instead (no I0, no sign) | for comparison only |
| `joint_names` | FL, FR, BL, BR | the joints, in this order | leave |

**Do not change at the test:** `vehicle`, `vehicles`, `wheel`, `soil_set`, `soil_sets`,
`use_theta_prime`, `n_int`, `rate_hz`, `gravity`. They define the model and the slip limits built
at startup; check any change with a replay on the Mac first.

### Lab settings outside the traction package

These belong to the rover's own setup (`~/CubeRover/src/rosey_bringup/bringup/config/`). Agree
with Cameron before changing them, and relaunch everything afterwards.

| File and setting | Value | What it does | Why you might care |
|---|---|---|---|
| `roseybot_controllers.yaml`: `linear.x.max_acceleration` | 0.5 m/s^2 | how fast the drive controller lets the speed rise | lower (0.25) gives gentler starts and fewer start false alarms |
| `roseybot_controllers.yaml`: `linear.x.max_velocity` | 0.3 m/s | top speed, forward and back | caps the joystick's turbo speed |
| `roseybot_controllers.yaml`: `cmd_vel_timeout` | 0.5 s | stops the wheels when commands stop | why the rover halts when the node is down |
| `joystick.yaml`: `scale_linear.x`, `scale_linear_turbo.x` | 0.2, 0.35 m/s | full stick speed, normal and with the turbo button (5) | slower runs for cleaner data |
| `joystick.yaml`: `enable_button` | 4 | the deadman: hold it to drive | |
| `um7.yaml`: `tf_ned_to_enu` | `true` | the reordering that `imu_orientation` undoes | must stay matched with `imu_orientation` |
| `um7.yaml`: `zero_gyros` | `true` | zeroes the gyros at boot | keep the rover still while it starts |

### Recording a closed-loop run

`record_run.sh` only records in monitor mode, so the data that judges the controller cannot be
shaped by it. For a run with `enabled` true, record by hand:

```bash
D=~/traction_bags/$(date +%Y-%m-%d_%H%M%S)_closed_<name> && mkdir -p $D
ros2 param dump /traction_node > $D/params.yaml
ros2 bag record -s mcap -o $D/bag /dynamic_joint_states /joint_states /imu/data /cmd_vel \
  /traction/cmd_vel /traction/state /tf /tf_static /odometry/filtered \
  /roseybot_base_controller/odom /FitRosey_passive/pose
```

Write the notes (terrain, load, what changed) in `$D/notes.txt` yourself.

---

## 15. Command card

```bash
# every terminal
source /opt/ros/jazzy/setup.bash && source ~/CubeRover/install/setup.bash

# start, with traction in monitor mode
ros2 launch rosey_bringup hardware_startup.launch.py traction:=true

# watch
ros2 topic echo /traction/state --field scale      # 1.0 = no cut
ros2 topic echo /traction/state --field status
ros2 topic echo /traction/state --field wheels     # per wheel: load, torque, t_max, slip_est, limiting

# record a monitor-mode run
ros2 run rosey_traction record_run.sh <name> /FitRosey_passive/pose

# closed loop on / off (instant)
ros2 param set /traction_node enabled true
ros2 param set /traction_node enabled false

# restart only traction_node with a changed setting
pkill -INT -f rosey_traction/traction_node
ros2 run rosey_traction traction_node --ros-args \
  --params-file $(ros2 pkg prefix --share rosey_traction)/config/traction.yaml -p k_min:=0.5

# stock rover, no traction: relaunch without traction:=true
```

---

## Open items for this guide

- CONFIRM: the Pi's OS version, workspace path, and whether the lab builds natively or in the
  Docker dev container on the Pi.
- CONFIRM: the OptiTrack topic name for the session (`/FitRosey_passive/pose` in Nov to Dec 2026,
  `/FitRosey_V1/pose` in Sep 2026).
- CONFIRM with Cameron: how each motor's power and encoder leads run to the two RoboClaws
  (Step 9b), and whether the RoboClaws keep reporting encoders with motor power off.
- Decide: a current plausibility guard. The 2026 teleop data has one impossible sample
  (104.6 A, highest real value 7.6 A) in about 2.4 hours of telemetry. On a straight that one
  sample would drop k to 0.2 and keep it below 0.95 for about 2.8 s. Proposed: ignore any sample
  above a limit (placeholder 15 A, CONFIRM the motor driver's limit with Cameron) and hold the
  last good value.
- Decide: if start false alarms remain after 9b, a short hold-off on the torque check after a
  speed step, or a lower `linear.x.max_acceleration`.
