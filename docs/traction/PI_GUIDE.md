# Putting the traction code on the rover's Pi and running it

Third draft, 2026-12-11. Written for Ayo. Each step says what to type, what you should see, and
why the step exists. Section 14 lists the settings you may need to change during a test and how
to change them; Section 15 is a one-page command card; Section 16 is the trade study and test plan
for simulating a slope with weights. Steps marked **CONFIRM** depend on how the lab's Pi is set
up; check them with Cameron the first time and fix this guide.

**Changed since the second draft (2026-12-07):** Step 9b is now a full wiring and torque-sharing
check. The second draft read a pattern in the driving data as crossed wiring and suggested
swapping `joint_axles`; that was overstated (Step 9b says why), and the swap is now only for one
specific wiring fault. Step 9a now includes a tilt test: in the 2026 data the slope shows up in
the IMU's roll, not its pitch. The current plausibility guard is built (Section 14, Step 12).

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

The 2026 teleoperated data (134 runs, PROGRESS.md 2026-12-07 and 2026-12-11) showed three
checks are needed. Do them in this order.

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

Then the **tilt test**: put a block about 5 cm high under both front wheels (nose up) and watch
`ros2 topic echo /traction/state --field pitch`. Nose up must read **negative** (the ROS
convention: positive pitch is nose down).

| What `pitch` does with the nose up | Do |
|---|---|
| goes clearly negative (about -7.6 degrees, or -0.13 rad, for 5 cm over the 0.376 m wheelbase) | pitch is right; `load_transfer` can be turned on |
| hardly moves | the slope is on the other axis: restart with `-p pitch_axis:=roll` (Section 14) and repeat |
| goes positive | wrong sign: add `-p pitch_sign:=-1.0` and repeat |

**Expect `pitch_axis: roll`.** In the 2026 teleop data the slope shows up in the IMU's roll, not
its pitch: on the seven runs with the most slope driving, the roll followed the OptiTrack grade
(correlation -0.67 to -0.97, about -13 degrees of roll on an 11.5 degree climb) and the pitch did
not. With `pitch_axis: "pitch"` the node sees no slope at all, so `load_transfer` does nothing.
Replaying all 134 runs with `pitch_axis: roll` and `load_transfer: true`, the rear wheels' load on
climbs steeper than 8 degrees rose from 27.6 to 38.9 N (the model gives 37 to 39 N at 10 to
12.5 degrees), and the share of uphill straight driving with a wheel over its limit fell from 55%
to 16%. Once the tilt test agrees, keep both settings (Section 14, method C).
**Why:** on a climb the rear wheels carry more of the weight and can give more torque. Without
load transfer the node keeps the rear limit at its level-ground value and cuts speed on every
climb even when nothing slips.

**9b. Wiring, and how the four wheels share the torque.**

*What the data shows.* On straight driving the rear wheels drew most of the current: a median 70%
of the four wheels' total across 92 runs (half the runs between 64% and 83%), although the rear
axle carries only 39% of the weight at the URDF centre of mass. The front wheels often braked,
and 99% of the moments a wheel went over its limit were on the two rear joints. The rear limit
is the lower one (about 3.9 N m, against 5.6 N m at the front) because it is set from the rear
load, so the rear wheels reach it first.

*Correction to the second draft.* The second draft said this pointed at crossed wiring (each
joint's current followed the speed of the other wheel on its side more than its own) and
suggested swapping `joint_axles`. That was overstated, for two reasons. A RoboClaw measures the
current of its own output, so a current reading cannot be crossed on its own. And correct wiring
can give the same pattern: the two wheels on a side are tied together through the ground, so
when one speeds up, its speed loop backs off and the other's pushes harder. The pattern also
varies from run to run (on 2026-09-17 09:58 each joint's current moved more with its own
wheel's speed than with the other wheel's on its side). The
driving data cannot settle the wiring; the checks below can. Leave `joint_axles` as it is unless
W1 or W3 finds the one fault it fixes.

*What the firmware expects* (`Arduino_ROS`, read-only):

| RoboClaw | Teensy port | Channel M1 (motor M1A/M1B, encoder EN1) | Channel M2 (motor M2A/M2B, encoder EN2) |
|---|---|---|---|
| 1 | Serial1 | front left | front right |
| 2 | Serial3 | back left | back right |

Both boards get the same command: M1 the left speed, M2 the right speed. Each channel runs its
own speed loop on its own encoder and reports that encoder's speed and its own motor current
under one joint name. A channel works properly only if its motor and its encoder are on the same
wheel.

**W0. Weigh each axle** (power off, level floor). Put the two front wheels on one bathroom
scale and the two rear wheels on another of the same height, or use one scale and a block of
the same height and swap ends. Write down front, rear and total.
The URDF says 14.68 kg total and a rear share of 0.394 (43.6 N on each front wheel, 28.4 N on
each rear one).
**Why:** each axle's torque limit comes from its load. If the real centre of mass is further
back than the URDF's, the rear limit is set too low, and that alone makes the rear wheels look
over their limit when they are not. Bring the numbers back to the Mac: set
`vehicles.rosey_urdf.mass_kg` to the total and `com_x_from_rear_axle_m` to
0.3762 x front / total, replay the Step 10 runs, and commit (the model settings are not changed
at the test, Section 14).

**W1. Trace the leads** (power off, with Cameron). Follow each wheel's motor cable and encoder
cable to the RoboClaw terminals and fill in:

| Wheel | Motor leads at | Encoder at |
|---|---|---|
| front left | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |
| front right | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |
| back left | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |
| back right | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |

It should match the firmware table. Two faults to look for: a wheel whose motor and encoder go
to **different** channels (the serious one), and a wheel whose motor and encoder both go to the
other axle's board (the whole front and rear harness swapped: each channel still controls one
wheel, but the joint names are front for rear).

**W2. Free run on the stand** (all four wheels off the ground, slowest forward, hand on the power
switch). All four wheels should settle within a few seconds at the same steady speed, and each
joint's `velocity` should match the command.
If the two wheels on one side drift apart instead (one speeds up while the other slows, stops or
turns backwards, or the firmware's wrong-direction safety stop trips), power off at once: a
channel is driving one wheel's motor while reading the other wheel's encoder.
**Why it shows on the stand:** off the ground nothing ties the two wheels together, so the two
speed loops push each other further apart. On the ground the rover's body ties the wheels
together and the rover still drives, but the two wheels fight, which is why driving data cannot
show this.

**W3. Hand brake** (only after W2 passes; same stand, same speed):

1. In a second terminal: `ros2 topic echo /dynamic_joint_states` (one block per joint:
   position, velocity, current).
2. Hold the deadman and push the stick gently forward so all wheels turn slowly.
3. Press a block of wood lightly against the tread of **one** wheel (the front left first) for
   about two seconds. Keep fingers away from the grousers.
4. Note which joint's **velocity** dropped and which joint's **current** rose. Repeat for each
   wheel.

| What you see when you brake the front left wheel | Meaning | Do |
|---|---|---|
| velocity drops and current rises on `front_left_wheel_joint` | wiring matches the names | good; go on to W4 |
| velocity drops and current rises on `back_left_wheel_joint` | the whole harness is swapped front and rear (W1) | set `joint_axles` to `[rear, rear, front, front]` (Section 14) until Cameron swaps the harness back |
| anything else | not one of the expected cases | stop and report; no traction test until it is explained |

**W4. Torque sharing from a run.** After a monitor-mode run on the soil (Step 10):

```bash
ros2 run rosey_traction check_wheel_sharing.py ~/traction_bags/<run>/bag --rear-load-frac <W0 rear share>
```

It prints, for straight forward driving, each wheel's median current, how often it brakes, its
speed relative to the other three, and the rear axle's share of the current next to its share of
the weight. If torque followed load the two shares would be close; in the 2026 data they were
70% and 39%. The script does not judge the wiring (see the correction above). Use it to compare
runs before and after any change.

*What to do with the results.*

- W1 to W3 pass: the wiring is right. Put the W0 centre of mass into the model on the Mac and
  replay. If the rear wheels still reach their limit at low OptiTrack slip, the cause is how the
  speed loops share torque (Open items). Leave `joint_axles` alone.
- Whole harness swapped: `joint_axles` swap until it is fixed, as in the W3 table.
- A channel with its motor and encoder on different wheels: Cameron fixes it; repeat W2 and W3.

For scale only: replaying all 134 runs with `joint_axles` swapped cut the straight-line time with
a wheel over its limit from 12.6% to 4.4%. That shows how much the rear limit matters, not that
the swap is right.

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
total limit. They come from three sources:

- **The rear wheels doing most of the work** (Step 9b): 99% of the over-limit moments were on
  the rear joints, which drew about 70% of the current while carrying 39% of the weight. Do
  Step 9b (W0 to W4) first; it is the larger effect.
- **Slopes without load transfer** (Step 9a): on climbs the node kept the rear limit at its
  level-ground value. Over 8 degrees uphill a wheel was over its limit 55% of the straight
  driving time with `pitch_axis: pitch`, and 16% with `pitch_axis: roll` and `load_transfer`
  on.
- **Starts and speed changes:** over-limit moments are about 2.4 times as frequent within a
  second of pushing the stick as in steady driving. The torque needed just to speed the rover's
  mass up is small (removing it clears only 5% of them), so the cause is mostly how the wheels
  share torque while their speed controllers catch up.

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
| `limiting: true` on a rear wheel on flat ground, at low slip | rear wheels doing most of the work (Step 9b) or a start transient | see Step 11 |
| `limiting: true` on the rear wheels on a climb, at low slip | the node is using level-ground loads | check `pitch_axis` and `load_transfer` (Step 9a) |
| `status: <joint> current implausible, holding last good value` | that wheel's current was above `current_max_a` (15 A) or not a number; the node uses its last good reading for up to 0.5 s (one 104.6 A sample in the 2026 data) | one glitch: nothing to do. If it repeats, check the Teensy link and that RoboClaw |
| `status: <joint> current implausible, wheel ignored` | the bad readings lasted over `current_hold_s` (0.5 s), or there was no good reading yet | that wheel gets no torque check or estimate until its current is good again; the others still work. Stop and check that wheel's RoboClaw |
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
`-p 'kt_nm_per_a:=[1.61, 1.85, 1.88, 1.74]'`; words need no quotes: `-p pitch_axis:=roll`.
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

Changed with B or C unless the table says otherwise. Defaults are as of 2026-12-11.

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

**Current plausibility guard.** A current reading that is not a number, or above `current_max_a`
in size, is a telemetry glitch, not a torque (the 2026 data has one 104.6 A sample; the highest
real reading was 7.6 A). Without the guard that one sample would cut the speed to k_min and keep
it below 0.95 for about 2.8 s. With it, the node uses that wheel's last good current for up to
`current_hold_s`, timed from the first bad reading; after that, or if there has been no good
reading yet, the wheel gets no torque check and no estimate until its current is good again.
`/traction/state` still shows the raw current, and the status says which wheel and what the node
did (Step 12).

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `current_max_a` | 15.0 A | readings above this, in size, count as glitches. Placeholder: CONFIRM the RoboClaw's current limit with Cameron. Must stay above `dig_in_current_a` (the node refuses to start otherwise) | set just above the highest current the motors can really draw |
| `current_hold_s` | 0.5 s | how long a wheel's last good current stands in for glitches | 0 to stop holding (a glitching wheel is ignored at once) |

**IMU and tilt**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `imu_orientation` | `"um7_enu"` | undoes the UM7 driver's ENU reordering. Must match `tf_ned_to_enu` in `um7.yaml`: `true` needs `"um7_enu"`, `false` needs `"standard"` | only if the IMU driver setting changes, or Step 9a fails |
| `imu_topic` | `/imu/data` | where the tilt comes from | if the IMU is renamed |
| `pitch_axis`, `pitch_sign` | `"pitch"`, 1.0 | which IMU angle is taken as pitch, and its sign. Used for the reported pitch and for `load_transfer` (the up and down load uses the full tilt either way) | after the tilt test (Step 9a). The 2026 data says `"roll"`, 1.0 |
| `load_transfer` | `false` | shifts load between front and rear on slopes, so each axle's limit follows its real load | `true` once the tilt test shows pitch going negative with the nose up |

**Motor model and wheel mapping**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `joint_axles` | `[front, front, rear, rear]` | which axle each joint's torque is matched with (sets its load and t_max), in `joint_names` order FL, FR, BL, BR | `[rear, rear, front, front]` only if Step 9b (W1 or W3) finds the whole harness swapped front and rear |
| `i0_a` | 0.15 A each | no-load current taken off before converting to torque | set each wheel from Step 9c |
| `kt_nm_per_a` | 1.77 each | wheel torque per amp. Placeholder: the bench fit gave 1.61, 1.85, 1.88, 1.74 | after the wheel characterization |
| `torque_source` | `"current"` | `"effort"` uses the hardware's effort reading instead (no I0, no sign) | for comparison only |
| `joint_names` | FL, FR, BL, BR | the joints, in this order | leave |

**Do not change at the test:** `vehicle`, `vehicles`, `wheel`, `soil_set`, `soil_sets`,
`use_theta_prime`, `n_int`, `rate_hz`, `gravity`. They define the model and the slip limits built
at startup; check any change with a replay on the Mac first. The one you will change after
Step 9b (W0) is `vehicles.rosey_urdf`: `mass_kg` and `com_x_from_rear_axle_m` from weighing
each axle.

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

## 16. Simulating a slope with weights: trade study and test plan

**The question.** For the test campaign, can weights stand in for driving up an incline? Two
ideas were proposed: blocks (dead weight on the rover) and weights hanging on the back.

**The answer.** Blocks: no. A weight hanging from the rover: no. A weight on a cord that runs
back from the rover, level, over a pulley and then down: **yes**, for most of the sweep. It
matches a real slope's slip within about 5% up to 15 degrees and stays usable to about 20
degrees. Back it with a few runs on a real slope at 10 and 15 degrees.

### 16.1 What a slope does to the rover

Climbing at a steady speed on a slope of angle theta, the rover's weight Mg splits in two
(Hopkins Eqs. 3.14 and 3.15):

- **along the slope**, Mg sin(theta) pulls the rover back downhill. The wheels must make that
  much extra pull (drawbar pull, DP) on top of the soil's rolling resistance. More pull needs
  more torque and more slip, and that is what the traction controller watches.
- **into the slope**, Mg cos(theta) presses the wheels down: slightly less than on the flat
  (3.4% less at 15 degrees), so slightly less grip.
- The downhill pull acts at the centre of mass, 0.27 m above the ground, so it also **shifts
  load from the front wheels to the rear**: at 15 degrees each rear wheel carries 40.9 N instead
  of 28.4 N.

A good stand-in has to reproduce the first effect; the second and third set how close it gets.

### 16.2 The options

| Option | Extra pull the wheels must make | Load on the wheels | Front to rear load shift | Verdict |
|---|---|---|---|---|
| Blocks on the rover | none | more (wrong way) | none, or from where the blocks sit | **no**: in the model slip stays 0.000 with 0 to 7.5 kg added. It tests a heavier rover on the flat, not a slope |
| Weight hanging straight down from the back | none | more | some, to the rear | **no**: it pulls down, not back. If it drags on the soil, the pull depends on how it digs in, so it is unknown and changes from run to run |
| Weight on a level cord over a pulley (the rig) | **m_h g, constant and known** | the same as on the flat | matches the slope if the cord is at the centre-of-mass height | **yes**, to about 20 degrees |
| Real slope (simulant ramp in frames) | Mg sin(theta) | Mg cos(theta) | the real one | the reference; a few runs only |

The rig is how drawbar pull is tested in terramechanics labs: NASA Glenn's drawbar pull
procedures (Creager et al., 2017; the same guidelines Hopkins used for preparing the soil), and
Nagaoka et al. (Section 2.3), who loaded a four-wheel skid-steer micro-rover through pulleys
with 0 to 31.1 N, chosen to equal the downhill pull of slopes from 0 to 30 degrees. Drawbar pull is defined parallel to the ground surface (ISTVS standards, He et al.,
2020, Section 2.4.8), which is why the cord has to be level.

A real slope for every run was considered and rejected for the sweep. Each angle needs the ramp
rebuilt and the soil prepared again, and above 20 degrees Hopkins' rover rolled back, flipped,
dug in at the rear, overheated its motors, melted PLA parts and started small fires at the
encoders (Hopkins, Section 5.12.2). The rig cannot roll or flip the rover, and changing the
"slope" means changing a weight.

### 16.3 How much weight

The hanging mass is m_h = M sin(theta), where M is the rover's mass. With the URDF mass
(14.68 kg; use the W0 weight from Step 9b):

| Slope | Hanging mass | Pull | Slip, real slope (model) | Slip, rig (model) | Rear wheel load: slope / rig, cord at 0.27 m / rig, cord at axle height |
|---|---|---|---|---|---|
| 5 deg | 1.28 kg | 12.6 N | 0.000 | 0.000 | 32.8 / 32.9 / 30.9 N |
| 10 deg | 2.55 kg | 25.0 N | 0.061 | 0.059 | 37.0 / 37.4 / 33.4 N |
| 12.5 deg | 3.18 kg | 31.2 N | 0.107 | 0.103 | 39.0 / 39.6 / 34.6 N |
| 15 deg | 3.80 kg | 37.3 N | 0.161 | 0.153 | 40.9 / 41.8 / 35.8 N |
| 17.5 deg | 4.41 kg | 43.3 N | 0.224 | 0.210 | 42.7 / 44.0 / 37.0 N |
| 20 deg | 5.02 kg | 49.2 N | 0.301 | 0.275 | 44.4 / 46.2 / 38.2 N |
| 22.5 deg | 5.62 kg | 55.1 N | 0.399 | 0.353 | 46.1 / 48.3 / 39.4 N |
| 25 deg | 6.20 kg | 60.8 N | 0.531 | 0.448 | 47.7 / 50.3 / 40.5 N |

Model: `rosey_urdf`, `mlss_hopkins` soil, the same terramechanics code as the node. On level
ground the model's largest total pull is 80.8 N (56% of the weight, about 34 degrees). The model
reads zero slip at small pulls (a known offset of the model at low slip), so compare shapes and
the high end, not the first few points.

What the table says:

- **Up to 15 degrees** the rig's slip is within 5% of the slope's. The rig reads a little low
  because the wheels carry the full weight instead of Mg cos(theta).
- **From 20 degrees** the gap grows: 9% at 20 degrees, 16% at 25 degrees. Treat rig angles above
  20 degrees as "at least this steep", and compare those runs with the rig column, not the slope
  column.
- **The cord height matters.** At the centre-of-mass height (0.27 m) the rear loads match the
  slope's within 1 N up to 15 degrees and 2.6 N at 25 degrees. At axle height the rear wheels
  carry 4 to 7 N less than on the slope (10 to 25 degrees), so they slip more and reach their
  limit sooner than they would on a real climb.

**Bailey's slope data says where to look.** On her dataset rover she measured slip 0.00 at
+15 degrees and 0.55 at +25 degrees (the OptiTrack path was 21.9 degrees); the model for that
rover gives 0.17 and 0.65. The real curve is flat to at least 15 degrees and then rises steeply,
so the test matrix uses fine steps between 15 and 25 degrees.

### 16.4 The rig

```
                             rover drives this way -->
  bed pulley O===== cord, level, 0.27 m above the soil =====[hitch] ROVER
  (on a post)|
             |  the weight rises as far as the rover drives
             |
         [weight]
         [catch box with foam]
```

- **Bed pulley:** a ball-bearing pulley on a post at the start end of the bed, its groove at the
  hitch height above the prepared surface, on the line the rover will drive.
- **Hitch:** a bracket at the back of the rover on its centreline, at the centre-of-mass height:
  0.27 m above the ground from the URDF; CONFIRM on the rover (W0 gives the front to rear
  position, not the height). On the centreline the pull also helps keep the rover straight.
- **Cord:** low-stretch braided line rated for at least 50 kg. Tie a tape flag where the weight
  would reach the pulley; stop the run before the flag reaches it.
- **Travel:** the weight rises as far as the rover drives. If the bed pulley is not high enough
  above the floor for the run, add a high pulley on a frame so the weight hangs from higher up.
  A 2:1 pulley on the weight halves the travel but doubles the mass and adds friction; avoid it
  unless there is no other way.
- **Weights:** a bucket of sand or shot, or gym plates, weighed together with the hook and
  bucket on a kitchen scale. That total is m_h.
- **Friction check, before each session:** with the weight hung, pull the cord at the hitch end
  with a luggage or spring scale, slowly lifting the weight, then slowly letting it down. The
  rover feels the **lifting** reading (the weight plus the pulleys' friction). Friction is half
  the difference; with good pulleys expect a few percent. Write both readings in the run notes.
- **Better, if one can be borrowed:** an inline load cell at the hitch, recorded with the run.
  It measures the pull directly.

### 16.5 Test matrix

| Block | Equivalent slope | Hanging mass (URDF mass) | Runs | Mode |
|---|---|---|---|---|
| A, baseline | 0 deg, cord attached, no weight | 0 | 3 | monitor |
| B, sweep | 5, 10, 15 deg | 1.28, 2.55, 3.80 kg | 3 each | monitor |
| C, the knee | 17.5, 20, 22.5, 25 deg | 4.41, 5.02, 5.62, 6.20 kg | 3 each | monitor |
| D, controller | 15, 20, 22.5, 25 deg | as above | 3 each | `enabled` true, `k_min` 0.5 first |
| E, reference | real ramp at 10 and 15 deg, no cord | none | 3 each | monitor |

That is 42 runs, about two lab sessions for A to D and one for E. Do block D only after A to C
replay cleanly on the Mac (Step 10). Recompute the masses from the W0 weight first.

### 16.6 Procedure for one run

1. Prepare the surface the same way every run (medium-scale preparation: loosen with a shovel,
   then rake level, as in Hopkins Chapter 5).
2. Place the rover at the start, square to the bed and on the cord's line, hitch at the bed
   pulley's height. Check the cord is level with a tape measure at both ends.
3. Power on and launch as in Step 10. A helper keeps a hand on the rover while the weight is
   hung, and lifts the hand when you drive.
4. Start recording:
   `ros2 run rosey_traction record_run.sh rig_15deg_01 /FitRosey_passive/pose`. In the notes:
   hanging mass, equivalent slope, hitch height, both friction readings, and anything odd.
5. Ramp the stick up gently to a steady speed (the normal stick scale, 0.2 m/s or less) and
   drive straight. Keep the stick still: only steady driving is analysed.
6. Stop before the flag reaches the pulley, or at once if the rover stops advancing while the
   wheels turn (dig-in). Release the deadman; the helper holds the rover; lower and unhook the
   weight.
7. Keep runs short (about 15 s of steady driving, as Hopkins did on slopes) and let the motors
   cool between the heaviest runs.

### 16.7 Safety

- Nobody stands under or beside the weight's path. A padded catch box sits under it.
- If the drive stops (power, deadman, the firmware's safety stop), the weight pulls the rover
  back towards the pulley, as a real slope would (Hopkins' rover rolled down her ramp whenever
  its braking current was interrupted between trials). Leave a clear stretch behind the start, keep the helper ready, and keep the
  heaviest masses for when the procedure is routine.
- Motor heat at high pull is the main hardware risk (Hopkins Section 5.12.2). Touch-check the
  motor cans between runs; stop for the day if one is too hot to hold.
- For block D at 20 degrees and above, set `dig_in_stop: true` (Section 14).
- Power switch within reach, as always.

### 16.8 What to get out of it

- **The rover's drawbar pull to slip curve on this soil** (ISTVS 2.4.9): for each run, the pull
  (the lifting reading) against the steady slip from OptiTrack. Compare it with the model
  (Section 16.3 table, rig column) and with Bailey's slope data. This checks the soil set the
  node's limits come from.
- **The estimator:** each wheel's `slip_est` against OptiTrack slip at known pulls (replay with
  `analyze_run.py`).
- **The limiter (block D):** does it cut only once slip passes the knee, and does it prevent
  dig-in at the highest pulls? Compare slip, sinkage and progress with block C at the same mass.
- **Rig against slope (block E):** at 10 and 15 degrees the rig's slip should be within about 5%
  of the ramp's (the model's prediction). If it is, the rig stands in for the slope across the
  sweep; if not, the difference tells you how to read the rig's numbers.

### 16.9 Limits of the rig

- **The IMU sees level ground.** The node uses level-ground loads on the rig: no cos(theta), no
  load transfer, whatever `load_transfer` is set to. The physical rear loads go up (with the cord
  at 0.27 m), but the node's rear limit does not. In the model the rear wheels need about 4.0 N m
  at 17.5 degrees, above the level-ground rear limit of 3.9 N m, so on the rig the node starts
  cutting from about 17.5 degrees even at moderate slip. On a real slope with `load_transfer` on
  it would not. The rig tests the estimator and the limiter against a known pull; how the node
  uses the IMU on a slope needs block E.
- **The hanging mass has to be accelerated too:** 3.8 kg at 15 degrees adds 26% to the mass being
  sped up. Ramp gently and use steady driving only.
- **Wheel load is Mg, not Mg cos(theta),** so the rig reads slip low above 20 degrees (Section
  16.3).
- **The soil is level.** A slope's own failure (the simulant sliding downhill under the wheels)
  does not happen on the rig; block E is where it shows.

---

## Open items for this guide

- CONFIRM: the Pi's OS version, workspace path, and whether the lab builds natively or in the
  Docker dev container on the Pi.
- CONFIRM: the OptiTrack topic name for the session (`/FitRosey_passive/pose` in Nov to Dec 2026,
  `/FitRosey_V1/pose` in Sep 2026).
- CONFIRM with Cameron: the RoboClaws' current limit (for `current_max_a`), and whether the
  RoboClaws keep reporting encoders with motor power off.
- Do: Step 9b W0 to W3, and the tilt test in Step 9a. Then set `pitch_axis` (the 2026 data says
  `roll`) and `load_transfer: true`, and put the weighed centre of mass into `vehicles.rosey_urdf`.
- Built (2026-12-11): the current plausibility guard, `current_max_a` and `current_hold_s`
  (Section 14). The 15 A limit is a placeholder until the RoboClaw limit is confirmed.
- Look into: if the wiring is right and the rear wheels still do most of the work, how the
  RoboClaws' speed loops share torque between the two wheels on a side (their PID gains are
  set in each RoboClaw's memory; read them out with Cameron and compare the four).
- Decide: if start false alarms remain after 9b, a short hold-off on the torque check after a
  speed step, or a lower `linear.x.max_acceleration`.
- Decide: for the incline rig (Section 16), whether the replay tool should take a fixed pitch,
  so rig runs can be replayed as the node would see the matching slope.
