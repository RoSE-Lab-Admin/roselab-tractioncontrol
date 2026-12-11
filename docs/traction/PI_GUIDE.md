# Putting the traction code on the rover's Pi and running it

Fourth draft, 2026-12-11. Written for Ayo. Part 1 is in the order you do things, from the Mac
the day before to packing up after a test. Part 2 is reference: what the node's messages mean,
every setting and how to change it, a one-page command card, the bugs and questions found during
development, and what is still open. Each step says what to type, what you should see, and why
the step exists. Steps marked **CONFIRM** depend on how the lab's Pi is set up; check them with
Cameron the first time and fix this guide. Steps marked **SCHEDULE** are the wiring and tilt
checks you will book separately.

**Changed since the third draft (also 2026-12-11):**

- **The model is now Rosey 1.** The node used to take the rover's mass and centre of mass from
  the FitRosey (Rosey 2) CAD in `rosey_description`: 14.68 kg with only 39% of the weight on the
  rear axle, which gave the rear wheels a torque limit of 3.9 N m. The default is now `rosey1`,
  from Hopkins' dissertation (Section 5.3.1): 16.01 kg, weight split evenly, 39.3 N on every
  wheel and a limit of 5.19 N m on all four. Replaying the 134 teleop runs with it cut the
  straight-line time with a wheel over its limit from 12.6% to 4.6% (Step 13). Rosey 1 also
  has a mast camera over the rear wheels that no document weighs; Step 9 (W0) measures it.
- `current_max_a` 15 A is confirmed.
- Reordered into the order of operation. The wiring checks (W0 to W3) and the tilt test are
  marked SCHEDULE. Until they are done, the node runs in monitor mode only (see the box below).
- New: Section 19, the bugs found and questions answered during development, by date.
- The lab's firmware change of 2026-12-09 (faster RoboClaw link, max-speed fault after 300 ms)
  is merged; Step 10 says what it changes for the bench checks.

Placeholders: `<pi>` is the Pi's host name or IP address, `<user>` its login. Never write
passwords into this file, a script or a commit.

---

## 0. The idea, and what to schedule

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
about how the rover drives changes until you turn it on (Step 13). If anything looks wrong,
launch without `traction:=true` and the rover is back to the stock setup (Step 15).

**Checks to schedule.** These need the rover on the bench, some of them with Cameron. Book them
before the first closed-loop run; monitor-mode recording (Step 12) does not need them.

| Check | Where | Needs | Takes (about) | Must be done before |
|---|---|---|---|---|
| W0 weigh each axle (mast camera on), measure the axle spacing | Step 9 | two bathroom scales or one scale and a block, tape measure | 20 min | turning the controller on (Step 13) |
| W1 trace the motor and encoder leads | Step 9 | Cameron, power off | 30 min | turning the controller on |
| Tilt test | Step 10b | a 5 cm block | 10 min | any slope run with `load_transfer` on |
| W2 free run on the stand | Step 10c | stand, power switch in reach | 10 min | turning the controller on |
| W3 hand brake | Step 10d | stand, a block of wood | 15 min | turning the controller on |

**Until they are done:** run in monitor mode only, with the defaults (`vehicle: rosey1` as
documented, `pitch_axis: pitch`, `load_transfer: false`). The recordings are still useful: once
the checks give the real numbers, the same runs are replayed on the Mac with them.

---

## Part 1: In order of operation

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

- **A. Through GitHub (recommended).** Push the branch to the traction-control repository
  (`git push tc feature/traction-control`). On the Pi, add that repository as a remote once if it
  is not there (`git remote -v` shows the remotes). Pushing shares the branch, so decide that
  first.
- **B. Copy the source directly** (no push), from the Mac on the lab network:
  ```bash
  rsync -av --exclude build --exclude install --exclude log --exclude .git \
    ~/Documents/CubeRover/src/rosey_traction ~/Documents/CubeRover/src/rosey_traction_msgs \
    <user>@<pi>:~/CubeRover/src/
  ```
  `build`, `install` and `log` are excluded on purpose: they hold Mac binaries that would
  confuse the Pi's build. Also copy the one launch-file change,
  `src/rosey_bringup/bringup/launch/ros2_control.launch.py` (the `traction` argument).

**Which lab branch this is built on.** `feature/traction-control` is built on Cameron's
`dev-fitRoseyRefactored` branch and is up to date with it (including his 2026-12-09 firmware
change). It is **not** merged with the CubeRover `main` branch: `main` still has the old
single-package layout (`src/roseybot_control`) and is 119 commits apart, and merging it conflicts
in the firmware, `rosey_drivers` and `rosey_bringup` (Section 20). Find out which branch the Pi
runs before going (Step 2).

---

## 2. Log in and look before touching anything

```bash
ssh <user>@<pi>
uname -m                         # expect aarch64 (64-bit ARM)
lsb_release -ds                  # CONFIRM: Ubuntu 24.04 for ROS 2 Jazzy
printenv ROS_DISTRO              # expect jazzy (after sourcing, see Step 4)
ls ~                             # CONFIRM where the lab's workspace lives, e.g. ~/CubeRover
cd ~/CubeRover && git status && git branch --show-current && git log --oneline -1
```

**Why:** the Pi is shared lab equipment. Writing down the current branch and commit means you
can put it back exactly as you found it. If `git status` shows someone else's uncommitted work,
stop and ask before changing branches; checking out over it can lose their changes. If the Pi
runs `main` (the old layout), checking out the traction branch swaps the whole rover stack for
the refactored one, firmware included: agree that with Cameron first.

---

## 3. Get the traction code into the Pi's workspace

With option A:

```bash
cd ~/CubeRover
git fetch tc                                # or the remote name you gave the traction repository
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
without rebuilding (Section 17 relies on this).

If the build fails in `rosey_traction`, copy the first error line (not the last) and bring it
back to the Mac. The firmware (`Arduino_ROS`) is not built here; if the Teensy needs the
2026-12-09 firmware, Cameron flashes it.

---

## 6. Run the tests on the Pi

```bash
colcon test --packages-select rosey_traction --ctest-args -R software_
colcon test-result --verbose | tail -5
```

**Expect:** 9 test suites, 0 failures.
**Why:** this checks the model, the slip estimator, the limiter and the node logic on the Pi's
own compiler and CPU. A floating-point or library difference would show up here, not in the
field. One suite also checks that the `rosey1` numbers in `traction.yaml` match the ones built
into the node.

---

## 7. Check the install

```bash
ros2 pkg executables rosey_traction
```

**Expect:** `traction_node`, `replay_bag`, `gen_slip_table`, `record_run.sh`, `analyze_run.py`,
`check_wheel_sharing.py` and a few data scripts.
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
ros2 param get /traction_node vehicle  # String value is: rosey1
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

## 9. Power-off checks on the rover (SCHEDULE)

Rover powered off, on a level floor. Write every number down; they go into the model on the Mac
in Step 11.

**Which rover the model describes.** The node sets each wheel's torque limit from the load on
it, and the load from the rover's mass and centre of mass (`vehicle` in `traction.yaml`). The
default, `rosey1`, is Rosey 1 as Hopkins documented it (dissertation Section 5.3.1): 16.01 kg,
703.7 mm long, centre of mass 354.7 mm from the front (2.85 mm behind the middle) and 220.9 mm
up, wheel radius 151.5 mm with 13 mm grousers. That puts half the weight on each axle: 39.3 N
on every wheel. Two numbers are not measured:

- **The axle spacing.** The dissertation gives the overall length, not the wheelbase. The model
  uses 0.3747 m, the length minus one wheel radius with grousers at each end.
- **The mast camera.** Rosey 1 carries a mast camera above the rear wheels. It adds weight and
  moves the centre of mass back and up, so the rear wheels carry more than half. No document
  gives its weight, and the dissertation's numbers are from before it.

The repository's URDF (`rosey_description`) is FitRosey (Rosey 2): 14.68 kg with 61% on the
front axle. It is kept as the `fitrosey_urdf` preset, for comparison only.

**W0. Weigh each axle, with the mast camera fitted.** Put the two front wheels on one bathroom
scale and the two rear wheels on another of the same height, or use one scale and a block of the
same height and swap ends. Write down front, rear and total. Then measure the axle spacing L:
centre of the front axle to centre of the rear axle, on both sides, and take the mean.

From these, on the Mac (Step 11):

- `mass_kg` = front + rear (in kg),
- `wheelbase_m` = L,
- `com_x_from_rear_axle_m` = L x front / total.

As documented (no camera) you would read 8.0 kg front and 8.0 kg rear.
**Why:** each axle's torque limit comes from its load. If the real centre of mass is further back
than the model's, the rear limit is set too low, and that alone makes the rear wheels look over
their limit when they are not. That is what happened with the FitRosey model (39% rear), and it
was the larger part of the false alarms in the 2026 data (Step 13).

**Optional, the height of the centre of mass** (for the incline rig's hitch, Step 14, and for
`load_transfer`). With the rear wheels still on the scale, raise the front wheels by a known
height d (15 cm of blocks under both front wheels) and read the rear scale again. The tilt is
theta = asin(d / L); if the rear reading rose by dR kg, the centre of mass sits
h = L x dR / (total x tan(theta)) above the axles. Add the axle height above the floor
(measure it: about 0.15 m, or 0.165 m if the wheels stand on their grousers) for the height above
the ground. As documented: 0.221 m. Raise the front slowly and chock the rear wheels.

**W1. Trace the leads** (with Cameron). Follow each wheel's motor cable and encoder cable to the
RoboClaw terminals and fill in:

| Wheel | Motor leads at | Encoder at |
|---|---|---|
| front left | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |
| front right | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |
| back left | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |
| back right | RoboClaw ___, M___A/B | RoboClaw ___, EN___ |

What the firmware expects (`Arduino_ROS`, read-only):

| RoboClaw | Teensy port | Channel M1 (motor M1A/M1B, encoder EN1) | Channel M2 (motor M2A/M2B, encoder EN2) |
|---|---|---|---|
| 1 | Serial1 | front left | front right |
| 2 | Serial3 | back left | back right |

Both boards get the same command: M1 the left speed, M2 the right speed. Each channel runs its
own speed loop on its own encoder and reports that encoder's speed and its own motor current
under one joint name. A channel works properly only if its motor and its encoder are on the same
wheel. Two faults to look for: a wheel whose motor and encoder go to **different** channels (the
serious one), and a wheel whose motor and encoder both go to the other axle's board (the whole
front and rear harness swapped: each channel still controls one wheel, but the joint names are
front for rear).

**Why this is checked by hand.** In the 2026 driving data the rear wheels drew most of the
current (Step 12, W4), and a pattern in it looked like crossed leads. It is not proof: a
RoboClaw measures its own output current, so a current reading cannot be crossed on its own, and
with correct wiring the two wheels on a side, tied together through the ground, produce the same
pattern. Only W1 to W3 can settle the wiring (Section 19, 2026-12-07 and 2026-12-11).

---

## 10. On the stand, wheels off the ground

Follow `docs/traction/BENCH_CHECKLIST.md`. In short: rover on the stand, all four wheels off the
ground, power switch in reach, then

```bash
ros2 launch rosey_bringup hardware_startup.launch.py traction:=true
```

**Expect:** `/imu/data` at about 60 Hz, `/dynamic_joint_states` at about 15 Hz (the drive
controller's rate), `/traction/state` at 10 Hz, and each wheel's current reading positive when it
is driven forward.
**Why:** this is the first time the code sees real telemetry.

**What the 2026-12-09 firmware changes here.** The Teensy now talks to the RoboClaws at 460800
baud (was 38400) and reads the battery voltage only every tenth cycle, so each telemetry read is
quicker and serial timeouts, which make the driver repeat old values, should be rarer. The topic
rate is still 15 Hz. The firmware also no longer faults the moment a wheel goes above its top
speed: a wheel must stay above 80% of the top speed (about 3.2 rad/s, 0.49 m/s at the rim) for
300 ms. The drive controller's top speed (0.3 m/s) is well under that, so a speed fault on the
stand points at a runaway wheel (W2).

**10a. Wheel loads must not depend on which way the rover faces** (every session, 2 minutes).
Watch `ros2 topic echo /traction/state --field wheels` (the `load` values) and
`ros2 topic echo /traction/state --field pitch`. With the rover level, every wheel's load should
sit near 39.3 N (the `rosey1` model before W0) and pitch near 0. Turn the stand (or the rover on
the floor) by 90 and 180 degrees: the loads must stay the same.
**Why:** the UM7 driver reorders the quaternion's components when it converts to ENU
(`tf_ned_to_enu: true` in `um7.yaml`). Read as published, a level rover looks tipped by its
compass heading, and facing south every load is 0, so the controller can never act.
`imu_orientation: "um7_enu"` in `traction.yaml` undoes that. If the loads change with heading,
that setting is not matching the driver: stop and report.

**10b. Tilt test (SCHEDULE).** Put a block about 5 cm high under both front wheels (nose up) and
watch `ros2 topic echo /traction/state --field pitch`. Nose up must read **negative** (the ROS
convention: positive pitch is nose down).

| What `pitch` does with the nose up | Do |
|---|---|
| goes clearly negative (about -7.7 degrees, or -0.13 rad, for 5 cm over the 0.375 m axle spacing) | pitch is right; `load_transfer` can be turned on |
| hardly moves | the slope is on the other axis: restart with `-p pitch_axis:=roll` (Section 17) and repeat |
| goes positive | wrong sign: add `-p pitch_sign:=-1.0` and repeat |

**Expect `pitch_axis: roll`.** In the 2026 teleop data the slope shows up in the IMU's roll, not
its pitch: on the seven runs with the most slope driving, the roll followed the OptiTrack grade
(correlation -0.67 to -0.97, about -13 degrees of roll on an 11.5 degree climb) and the pitch did
not. With `pitch_axis: "pitch"` the node sees no slope at all, so `load_transfer` does nothing.
Replaying all 134 runs with the Rosey 1 model, `pitch_axis: roll` and `load_transfer: true`, the
rear wheels' load on climbs steeper than 8 degrees rose from 38.2 to 48.3 N (the model gives
47 to 48 N at 10 to 12.5 degrees), and the share of that uphill straight driving with a wheel
over its limit fell from 16% to 7.6% (with the old FitRosey model it was 55%). On level ground
and downhill it changes little (3.3% to 3.0%, and 1.3% to 1.6%). Once the tilt test agrees, keep
both settings (Section 17, method C).
**Why:** on a climb the rear wheels carry more of the weight and can give more torque. Without
load transfer the node keeps the rear limit at its level-ground value and cuts speed on climbs
even when nothing slips.

**10c. W2, free run on the stand (SCHEDULE).** All four wheels off the ground, slowest forward,
hand on the power switch. All four wheels should settle within a few seconds at the same steady
speed, and each joint's `velocity` should match the command. If the two wheels on one side drift
apart instead (one speeds up while the other slows, stops or turns backwards, or the firmware's
wrong-direction or max-speed stop trips), power off at once: a channel is driving one wheel's
motor while reading the other wheel's encoder.
**Why it shows on the stand:** off the ground nothing ties the two wheels together, so the two
speed loops push each other further apart. On the ground the rover's body ties the wheels
together and the rover still drives, but the two wheels fight, which is why driving data cannot
show this.

**10d. W3, hand brake (SCHEDULE; only after W2 passes; same stand, same speed).**

1. In a second terminal: `ros2 topic echo /dynamic_joint_states` (one block per joint:
   position, velocity, current).
2. Hold the deadman and push the stick gently forward so all wheels turn slowly.
3. Press a block of wood lightly against the tread of **one** wheel (the front left first) for
   about two seconds. Keep fingers away from the grousers.
4. Note which joint's **velocity** dropped and which joint's **current** rose. Repeat for each
   wheel.

| What you see when you brake the front left wheel | Meaning | Do |
|---|---|---|
| velocity drops and current rises on `front_left_wheel_joint` | wiring matches the names | good |
| velocity drops and current rises on `back_left_wheel_joint` | the whole harness is swapped front and rear (W1) | set `joint_axles` to `[rear, rear, front, front]` (Section 17) until Cameron swaps the harness back |
| anything else | not one of the expected cases | stop and report; no traction test until it is explained |

With the Rosey 1 model the front and rear limits are the same on level ground, so a front/rear
harness swap matters much less than it did with the FitRosey model; it still matters on slopes
with `load_transfer` on.

**10e. Current sign and no-load current, wheel by wheel** (once, then after any motor change).
Each wheel's current should be positive when it turns forward freely. In the teleop data, current
against the wheel's motion was common: the front inner wheel in turns about half the time, and FR
on straights 24% of the time. On the stand, with no ground, it should not happen at all. Note
each wheel's free-running current at test speed: that is its `i0_a` (Section 17).

---

## 11. Back on the Mac: put the measured rover into the model

Only after Step 9 or 10b gave new numbers. The model settings are never changed at the test
(Section 17), because the slip limits are built from them when the node starts and every
recording must be replayable.

1. W0: in `src/rosey_traction/config/traction.yaml`, under `vehicles.rosey1`, set `mass_kg`,
   `wheelbase_m` and `com_x_from_rear_axle_m` (and `com_height_m` if you measured it).
2. Set the same numbers in the built-in preset (`vehiclePreset`, "rosey1", in
   `src/rosey_traction/src/traction_runner.cpp`) and the expected values in
   `test/test_replay_bag.cpp` (`VehicleFromYaml`). The tests fail until all three agree; that is
   on purpose, so the node never runs on numbers nobody wrote down.
3. Tilt test: set `pitch_axis`, `pitch_sign` and `load_transfer` in `traction.yaml`.
4. 10e: set `i0_a` per wheel.
5. Build, run the tests (Step 1), and replay the monitor-mode runs you have with the new numbers:
   ```bash
   ros2 run rosey_traction replay_bag <run>/bag --params src/rosey_traction/config/traction.yaml \
     --mocap-topic /FitRosey_passive/pose
   ros2 run rosey_traction analyze_run.py <replay output>
   ```
6. Commit, push, and pull and rebuild on the Pi (Steps 3 and 5) before the next session.

---

## 12. On the testbed, monitor mode, recording

Same launch as Step 10, rover on the soil, OptiTrack running. Then in another terminal:

```bash
ros2 run rosey_traction record_run.sh testbed_flat_01 /FitRosey_passive/pose
```

Drive with the joystick: straight runs first, then a slope, then a few turns. Ctrl-C stops the
recording.

**Expect while driving:** `ros2 topic echo /traction/state --field scale` stays at 1.0 (monitor
mode never scales), and the per-wheel `slip_est` values move with the terrain.
**Why:** this is the data that decides whether the controller is ready. `record_run.sh` refuses
to record if the node is not in monitor mode, saves the node's exact parameters (including any
you changed, Section 17), and asks for notes, so the run can be replayed on the Mac later
(Step 11) and `analyze_run.py` can count false alarms against OptiTrack. Copy the run folders
(`~/traction_bags/`) back to the Mac.

**W4. How the four wheels share the torque.** After a run, on the Pi or the Mac:

```bash
ros2 run rosey_traction check_wheel_sharing.py ~/traction_bags/<run>/bag \
  --rear-load-frac <rear share from W0>
```

It prints, for straight forward driving, each wheel's median current, how often it brakes, its
speed relative to the other three, and the rear axle's share of the current next to its share of
the weight (default 0.5, Rosey 1 without its camera). If torque followed load the two shares would
be close. In the 2026 data the rear wheels drew a median 70% of the current (half the runs between
64% and 83%, 92 runs) and the front wheels often braked. The script does not judge the wiring
(Step 9). Use it to compare runs before and after any change.

What to do with the W1 to W4 results:

- W1 to W3 pass: the wiring is right. Put the W0 numbers into the model (Step 11) and replay. If
  the rear wheels still reach their limit at low OptiTrack slip, the cause is how the speed loops
  share torque (Section 20). Leave `joint_axles` alone.
- Whole harness swapped: `joint_axles` swap until it is fixed, as in the W3 table.
- A channel with its motor and encoder on different wheels: Cameron fixes it; repeat W2 and W3.

---

## 13. Turning the controller on (only after the replays look right)

Do this only after W0 to W3 (Steps 9 and 10), and when the replays of Step 12's runs show the
controller cutting speed where OptiTrack shows high slip, and staying at k = 1 elsewhere.

```bash
ros2 param set /traction_node enabled true     # closed loop on
ros2 param set /traction_node enabled false    # back to monitor mode, takes effect next tick (0.1 s)
```

**What happens:** each tick (10 Hz) the node compares every wheel's torque with its limit t_max
and, when the estimate is valid, its estimated slip with s_max. Both come from the same measured
torque, so in practice a wheel is "over" when its torque is above t_max (5.19 N m, about 3.1 A,
on every wheel of the Rosey 1 model on level ground). If any wheel is over, the node scales the
forward speed down (never below `k_min` = 0.2 of the command) and lets it recover when the torque
drops. Turning commands above 0.05 rad/s pass through untouched. Only `linear.x` is ever changed.

**Drive straight for these tests.** In the 2026 teleop data 84% of the driving time was turning
by more than 0.05 rad/s, where the controller stands aside. On straights it reacted to 98% of the
moments a wheel went over its limit.

**Expect a few false alarms, and know how to spot one.** Replaying the 134 teleop runs:

| | FitRosey model (until 2026-12-11) | Rosey 1 model (now) |
|---|---|---|
| straight driving with a wheel over its limit | 12.6% | 4.6% |
| time cut (k below 0.95) | 97.8 s in 386 episodes | 35.8 s in 165 episodes |
| lowest k in a run (median over runs) | 0.48 | 0.88 |
| cut moments at OptiTrack slip under 0.2 | 760 of 6073 (12.5%) | 246 of 6073 (4.1%) |
| over-limit moments on the rear joints | 99% | 96% |

What is left comes from three sources:

- **Starts and speed changes.** 85% of the remaining over-limit moments on straights fall within
  1.5 s of a start or 1 s of a speed step. Each lasts under 1 s (median 0.1 s). Some are real
  slip: OptiTrack slip was 0.2 or more in 30% of them (6% in steady driving), but almost never
  near s_max (0.66). The torque needed just to speed the rover's mass up is small, so the cause
  is mostly how the wheels share torque while their speed controllers catch up.
- **The rear wheels doing most of the work** (W4): they drew about 70% of the current. The mast
  camera puts more weight on them than the documented 50%, so W0 should raise the rear limit
  further.
- **Slopes without load transfer** (Step 10b): on climbs the node keeps the rear limit at its
  level-ground value until `pitch_axis` and `load_transfer` are set.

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
`k_min:=0.5` (Section 17) so a false alarm can at most halve the speed.

---

## 14. Simulating a slope with weights: trade study and test plan

The incline campaign comes after the flat-ground monitor runs (Step 12); its controller block
(D) comes after Step 13.

**The question.** For the test campaign, can weights stand in for driving up an incline? Two
ideas were proposed: blocks (dead weight on the rover) and weights hanging on the back.

**The answer.** Blocks: no. A weight hanging from the rover: no. A weight on a cord that runs
back from the rover, level, over a pulley and then down: **yes**, for most of the sweep. It
matches a real slope's slip within about 5% up to 15 degrees and stays usable to about 20
degrees. Back it with a few runs on a real slope at 10 and 15 degrees.

### 14.1 What a slope does to the rover

Climbing at a steady speed on a slope of angle theta, the rover's weight Mg splits in two
(Hopkins Eqs. 3.14 and 3.15):

- **along the slope**, Mg sin(theta) pulls the rover back downhill. The wheels must make that
  much extra pull (drawbar pull, DP) on top of the soil's rolling resistance. More pull needs
  more torque and more slip, and that is what the traction controller watches.
- **into the slope**, Mg cos(theta) presses the wheels down: slightly less than on the flat
  (3.4% less at 15 degrees), so slightly less grip.
- The downhill pull acts at the centre of mass, 0.22 m above the ground, so it also **shifts
  load from the front wheels to the rear**: at 15 degrees each rear wheel carries 49.9 N instead
  of 39.3 N.

A good stand-in has to reproduce the first effect; the second and third set how close it gets.

### 14.2 The options

| Option | Extra pull the wheels must make | Load on the wheels | Front to rear load shift | Verdict |
|---|---|---|---|---|
| Blocks on the rover | none | more (wrong way) | none, or from where the blocks sit | **no**: in the model slip stays 0.000 with 0 to 7.5 kg added. It tests a heavier rover on the flat, not a slope |
| Weight hanging straight down from the back | none | more | some, to the rear | **no**: it pulls down, not back. If it drags on the soil, the pull depends on how it digs in, so it is unknown and changes from run to run |
| Weight on a level cord over a pulley (the rig) | **m_h g, constant and known** | the same as on the flat | matches the slope if the cord is at the centre-of-mass height | **yes**, to about 20 degrees |
| Real slope (simulant ramp in frames) | Mg sin(theta) | Mg cos(theta) | the real one | the reference; a few runs only |

The rig is how drawbar pull is tested in terramechanics labs: NASA Glenn's drawbar pull
procedures (Creager et al., 2017; the same guidelines Hopkins used for preparing the soil), and
Nagaoka et al. (Section 2.3), who loaded a four-wheel skid-steer micro-rover through pulleys
with 0 to 31.1 N, chosen to equal the downhill pull of slopes from 0 to 30 degrees. Drawbar pull
is defined parallel to the ground surface (ISTVS standards, He et al., 2020, Section 2.4.8),
which is why the cord has to be level.

A real slope for every run was considered and rejected for the sweep. Each angle needs the ramp
rebuilt and the soil prepared again, and above 20 degrees Hopkins' rover rolled back, flipped,
dug in at the rear, overheated its motors, melted PLA parts and started small fires at the
encoders (Hopkins, Section 5.12.2). The rig cannot roll or flip the rover, and changing the
"slope" means changing a weight.

### 14.3 How much weight

The hanging mass is m_h = M sin(theta), where M is the rover's mass. With the documented Rosey 1
mass (16.01 kg; use the W0 total, which includes the mast camera):

| Slope | Hanging mass | Pull | Slip, real slope (model) | Slip, rig (model) | Rear wheel load: slope / rig, cord at 0.22 m / rig, cord at axle height |
|---|---|---|---|---|---|
| 5 deg | 1.40 kg | 13.7 N | 0.000 | 0.000 | 43.2 / 43.3 / 42.0 N |
| 10 deg | 2.78 kg | 27.3 N | 0.067 | 0.065 | 46.7 / 47.3 / 44.8 N |
| 12.5 deg | 3.47 kg | 34.0 N | 0.116 | 0.112 | 48.4 / 49.3 / 46.1 N |
| 15 deg | 4.14 kg | 40.6 N | 0.173 | 0.165 | 49.9 / 51.2 / 47.5 N |
| 17.5 deg | 4.81 kg | 47.2 N | 0.242 | 0.226 | 51.4 / 53.2 / 48.8 N |
| 20 deg | 5.48 kg | 53.7 N | 0.327 | 0.298 | 52.7 / 55.1 / 50.1 N |
| 22.5 deg | 6.13 kg | 60.1 N | 0.441 | 0.387 | 54.0 / 57.0 / 51.4 N |
| 25 deg | 6.77 kg | 66.4 N | 0.603 | 0.501 | 55.2 / 58.8 / 52.7 N |

Model: `rosey1`, `mlss_hopkins` soil, the same terramechanics code as the node. On level ground
the model's largest total pull is 85.4 N (54% of the weight, about 33 degrees). The model reads
zero slip at small pulls (a known offset of the model at low slip), so compare shapes and the
high end, not the first few points.

What the table says:

- **Up to 15 degrees** the rig's slip is within 5% of the slope's. The rig reads a little low
  because the wheels carry the full weight instead of Mg cos(theta).
- **From 20 degrees** the gap grows: 9% at 20 degrees, 17% at 25 degrees. Treat rig angles above
  20 degrees as "at least this steep", and compare those runs with the rig column, not the slope
  column.
- **The cord height matters less on Rosey 1** than on FitRosey, because its centre of mass is low
  (0.22 m, against 0.27 m). With the cord at the centre-of-mass height the rear loads are within
  1.3 N of the slope's up to 15 degrees (2.4 N at 20, 3.6 N at 25, on the high side). At axle
  height (0.15 m) they are 2 to 2.6 N low from 10 to 25 degrees. The slip hardly changes between
  the two (within 0.01 up to 20 degrees). Use the centre-of-mass height from W0 if you measured
  it; axle height is an acceptable fallback on this rover.

**Bailey's slope data says where to look.** On this rover (before the mast camera) she measured
slip 0.00 at +15 degrees and 0.55 at +25 degrees (the OptiTrack path was 21.9 degrees); the model
gives 0.17 and 0.60. The real curve is flat to at least 15 degrees and then rises steeply, so the
test matrix uses fine steps between 15 and 25 degrees.

### 14.4 The rig

```
                             rover drives this way -->
  bed pulley O===== cord, level, 0.22 m above the soil =====[hitch] ROVER
  (on a post)|
             |  the weight rises as far as the rover drives
             |
         [weight]
         [catch box with foam]
```

- **Bed pulley:** a ball-bearing pulley on a post at the start end of the bed, its groove at the
  hitch height above the prepared surface, on the line the rover will drive.
- **Hitch:** a bracket at the back of the rover on its centreline, at the centre-of-mass height:
  0.22 m above the ground as documented, higher with the mast camera (W0, optional part). On the
  centreline the pull also helps keep the rover straight. Keep it clear of the mast camera mount.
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

### 14.5 Test matrix

| Block | Equivalent slope | Hanging mass (16.01 kg; recompute from W0) | Runs | Mode |
|---|---|---|---|---|
| A, baseline | 0 deg, cord attached, no weight | 0 | 3 | monitor |
| B, sweep | 5, 10, 15 deg | 1.40, 2.78, 4.14 kg | 3 each | monitor |
| C, the knee | 17.5, 20, 22.5, 25 deg | 4.81, 5.48, 6.13, 6.77 kg | 3 each | monitor |
| D, controller | 15, 20, 22.5, 25 deg | as above | 3 each | `enabled` true, `k_min` 0.5 first |
| E, reference | real ramp at 10 and 15 deg, no cord | none | 3 each | monitor |

That is 42 runs, about two lab sessions for A to D and one for E. Do block D only after A to C
replay cleanly on the Mac (Step 11) and after Step 13's conditions are met.

### 14.6 Procedure for one run

1. Prepare the surface the same way every run (medium-scale preparation: loosen with a shovel,
   then rake level, as in Hopkins Chapter 5).
2. Place the rover at the start, square to the bed and on the cord's line, hitch at the bed
   pulley's height. Check the cord is level with a tape measure at both ends.
3. Power on and launch as in Step 12. A helper keeps a hand on the rover while the weight is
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

### 14.7 Safety

- Nobody stands under or beside the weight's path. A padded catch box sits under it.
- If the drive stops (power, deadman, the firmware's safety stop), the weight pulls the rover
  back towards the pulley, as a real slope would (Hopkins' rover rolled down her ramp whenever
  its braking current was interrupted between trials). Leave a clear stretch behind the start,
  keep the helper ready, and keep the heaviest masses for when the procedure is routine.
- Motor heat at high pull is the main hardware risk (Hopkins Section 5.12.2). Touch-check the
  motor cans between runs; stop for the day if one is too hot to hold.
- For block D at 20 degrees and above, set `dig_in_stop: true` (Section 17).
- Power switch within reach, as always.

### 14.8 What to get out of it

- **The rover's drawbar pull to slip curve on this soil** (ISTVS 2.4.9): for each run, the pull
  (the lifting reading) against the steady slip from OptiTrack. Compare it with the model
  (Section 14.3 table, rig column) and with Bailey's slope data. This checks the soil set the
  node's limits come from.
- **The estimator:** each wheel's `slip_est` against OptiTrack slip at known pulls (replay with
  `analyze_run.py`).
- **The limiter (block D):** does it cut only once slip passes the knee, and does it prevent
  dig-in at the highest pulls? Compare slip, sinkage and progress with block C at the same mass.
- **Rig against slope (block E):** at 10 and 15 degrees the rig's slip should be within about 5%
  of the ramp's (the model's prediction). If it is, the rig stands in for the slope across the
  sweep; if not, the difference tells you how to read the rig's numbers.

### 14.9 Limits of the rig

- **The IMU sees level ground.** The node uses level-ground loads on the rig: no cos(theta), no
  load transfer, whatever `load_transfer` is set to. The physical rear loads go up, but the node's
  rear limit stays at its level value (5.19 N m). In the model the rear wheels need 5.1 N m at
  17.5 degrees and 5.7 N m at 20 degrees, so on the rig the node starts cutting from about 18
  degrees even at moderate slip. On a real slope with `load_transfer` on it would not (the rear
  limit there is 6.6 N m at 20 degrees). The rig tests the estimator and the limiter against a
  known pull; how the node uses the IMU on a slope needs block E.
- **The hanging mass has to be accelerated too:** 4.1 kg at 15 degrees adds 26% to the mass being
  sped up. Ramp gently and use steady driving only.
- **Wheel load is Mg, not Mg cos(theta),** so the rig reads slip low above 20 degrees (Section
  14.3).
- **The soil is level.** A slope's own failure (the simulant sliding downhill under the wheels)
  does not happen on the rig; block E is where it shows.

---

## 15. End of the session

- Copy the run folders (`~/traction_bags/`) back to the Mac.
- Run without traction: launch without `traction:=true`. The drive controller listens to
  `/cmd_vel` again exactly as before; `traction_node` is not started.
- Put the Pi back if the lab needs it as it was: `git checkout <branch you noted in Step 2>`,
  then rebuild (Step 5).
- Any setting you changed with method C (Section 17): bring the same change back to the Mac and
  commit it, so the repository matches the rover.

---

## Part 2: Reference

## 16. What you should see, and what it means

| You see | Meaning | Do |
|---|---|---|
| `status: joint states stale` | `/dynamic_joint_states` older than 0.5 s | check the Teensy link; k stays 1 |
| `status: joint states frozen` | telemetry identical for 10 messages while moving | serial link stuck; k stays 1 |
| `status: imu stale, pitch = 0` | no IMU for 0.5 s | pitch taken as 0; check the UM7 port |
| `status: reversing, no estimate` | driving backwards | expected; no estimate in reverse |
| `status: dig-in` | high slip or current held 2 s while driving forward | a wheel may be digging in; watch it |
| wheel `load` near 0, or changing as the rover turns on level ground | IMU orientation read wrongly | check `imu_orientation` (Step 10a) |
| wheel `load` not near 39.3 N on level ground, with `load_transfer` off | a different `vehicle`, or the W0 numbers are in | `ros2 param get /traction_node vehicle` |
| `limiting: true` on a rear wheel on flat ground, at low slip | a start transient, or the rear wheels doing most of the work | see Step 13 |
| `limiting: true` on the rear wheels on a climb, at low slip | the node is using level-ground loads | check `pitch_axis` and `load_transfer` (Step 10b) |
| `status: <joint> current implausible, holding last good value` | that wheel's current was above `current_max_a` (15 A) or not a number; the node uses its last good reading for up to 0.5 s (one 104.6 A sample in the 2026 data) | one glitch: nothing to do. If it repeats, check the Teensy link and that RoboClaw |
| `status: <joint> current implausible, wheel ignored` | the bad readings lasted over `current_hold_s` (0.5 s), or there was no good reading yet | that wheel gets no torque check or estimate until its current is good again; the others still work. Stop and check that wheel's RoboClaw |
| `bypass_turning: true` | turning above 0.05 rad/s | expected in turns |
| `scale` below 1 in monitor mode | should never happen | stop and report |
| rover stops 0.5 s after the joystick is released | diff_drive's command timeout | expected |
| rover stops and will not drive after you stopped `traction_node` | expected with `traction:=true`: the drive controller only listens to `/traction/cmd_vel` | restart the node (Section 17) or relaunch without `traction:=true` |
| status LED blinking, wheels stopped, after a fast or stuck wheel | firmware safety stop (wrong direction, or above 80% of top speed for 300 ms) | clear it the way the lab does (CONFIRM with Cameron); if on the stand, see W2 (Step 10c) |

---

## 17. Settings you may need to change on the spot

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
did (Section 16).

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `current_max_a` | 15.0 A | readings above this, in size, count as glitches. Confirmed by Ayo (2026-12-11). Must stay above `dig_in_current_a` (the node refuses to start otherwise) | only if the motors or RoboClaw limits change |
| `current_hold_s` | 0.5 s | how long a wheel's last good current stands in for glitches | 0 to stop holding (a glitching wheel is ignored at once) |

**IMU and tilt**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `imu_orientation` | `"um7_enu"` | undoes the UM7 driver's ENU reordering. Must match `tf_ned_to_enu` in `um7.yaml`: `true` needs `"um7_enu"`, `false` needs `"standard"` | only if the IMU driver setting changes, or Step 10a fails |
| `imu_topic` | `/imu/data` | where the tilt comes from | if the IMU is renamed |
| `pitch_axis`, `pitch_sign` | `"pitch"`, 1.0 | which IMU angle is taken as pitch, and its sign. Used for the reported pitch and for `load_transfer` (the up and down load uses the full tilt either way) | after the tilt test (Step 10b). The 2026 data says `"roll"`, 1.0 |
| `load_transfer` | `false` | shifts load between front and rear on slopes, so each axle's limit follows its real load | `true` once the tilt test shows pitch going negative with the nose up |

**Motor model and wheel mapping**

| Setting | Default | What it does | When you might change it |
|---|---|---|---|
| `joint_axles` | `[front, front, rear, rear]` | which axle each joint's torque is matched with (sets its load and t_max), in `joint_names` order FL, FR, BL, BR | `[rear, rear, front, front]` only if W1 or W3 finds the whole harness swapped front and rear |
| `i0_a` | 0.15 A each | no-load current taken off before converting to torque | set each wheel from Step 10e |
| `kt_nm_per_a` | 1.77 each | wheel torque per amp. Placeholder: the bench fit gave 1.61, 1.85, 1.88, 1.74 | after the wheel characterization |
| `torque_source` | `"current"` | `"effort"` uses the hardware's effort reading instead (no I0, no sign) | for comparison only |
| `joint_names` | FL, FR, BL, BR | the joints, in this order | leave |

**The rover model (change on the Mac only, Step 11).** These define the loads and the slip limits
built at startup. Check any change with a replay on the Mac first.

| Setting | Default | What it is | Source |
|---|---|---|---|
| `vehicle` | `"rosey1"` | which preset under `vehicles` the node uses | |
| `vehicles.rosey1.mass_kg` | 16.01 | Rosey 1's mass, without the mast camera | Hopkins 5.3.1; W0 replaces it |
| `vehicles.rosey1.wheel_r` | 0.1515 m | wheel radius to the rim (grousers 13 mm on top) | Hopkins 5.3.1 |
| `vehicles.rosey1.wheelbase_m` | 0.3747 m | axle spacing | derived from the length; W0 measures it |
| `vehicles.rosey1.com_x_from_rear_axle_m` | 0.18735 m | centre of mass ahead of the rear axle (half the wheelbase: an even split) | Hopkins 5.3.1 (2.85 mm aft of centre, ignored); W0 replaces it |
| `vehicles.rosey1.com_height_m` | 0.2209 m | centre of mass above the ground, used by `load_transfer` | Hopkins 5.3.1; W0 optional part |
| `vehicles.rosey_dataset_2025` | same numbers as `rosey1` | the same rover in Bailey's 2025 dataset; kept apart so replays of that data do not change when `rosey1` gets the W0 numbers | Hopkins 5.3.1 |
| `vehicles.fitrosey_urdf` | 14.676 kg, r 0.150, wheelbase 0.3762, COM 0.2279 ahead of the rear axle, 0.2716 up | FitRosey (Rosey 2), from the `rosey_description` URDF; the default until 2026-12-11. A test checks it against the URDF | CAD |
| `soil_set` | `"mlss_hopkins"` | soil parameters for the model (with the grouser force) | Hopkins Chapter 6 |
| `wheel`, `soil_sets`, `use_theta_prime`, `n_int`, `rate_hz`, `gravity` | | wheel width and grousers, soil values, model options, node rate | leave |

### Lab settings outside the traction package

These belong to the rover's own setup (`~/CubeRover/src/rosey_bringup/bringup/config/` and
`rosey_description`). Agree with Cameron before changing them, and relaunch everything afterwards.

| File and setting | Value | What it does | Why you might care |
|---|---|---|---|
| `roseybot_controllers.yaml`: `wheel_radius` | 0.150 m | converts `linear.x` into wheel speed | FitRosey's value. Rosey 1's is 0.1515 m (1% faster at the rim than commanded); CONFIRM with Cameron |
| `roseybot_controllers.yaml`: `wheel_separation` | 0.3365 m | converts `angular.z` into the left and right wheel speeds | FitRosey's value. Rosey 1's track is about 0.37 m (0.422 m wide minus one wheel width); CONFIRM. With 0.3365 the wheels turn the rover about 9% slower than commanded, and odometry overstates the turn |
| `roseybot_controllers.yaml`: `linear.x.max_acceleration` | 0.5 m/s^2 | how fast the drive controller lets the speed rise | lower (0.25) gives gentler starts and fewer start false alarms |
| `roseybot_controllers.yaml`: `linear.x.max_velocity` | 0.3 m/s | top speed, forward and back | caps the joystick's turbo speed |
| `roseybot_controllers.yaml`: `cmd_vel_timeout` | 0.5 s | stops the wheels when commands stop | why the rover halts when the node is down |
| `roseybot_controllers.yaml`: `update_rate` | 15 Hz | rate of `/dynamic_joint_states` | 20 Hz only with Cameron's OK |
| `roseybot_control.urdf.xacro`: `max_velocity_percent` | 80 | the firmware faults if a wheel stays above this share of its top speed for 300 ms | raised from 75 on 2026-12-09 |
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

## 18. Command card

```bash
# every terminal
source /opt/ros/jazzy/setup.bash && source ~/CubeRover/install/setup.bash

# start, with traction in monitor mode
ros2 launch rosey_bringup hardware_startup.launch.py traction:=true

# watch
ros2 topic echo /traction/state --field scale      # 1.0 = no cut
ros2 topic echo /traction/state --field status
ros2 topic echo /traction/state --field wheels     # per wheel: load, torque, t_max, slip_est, limiting
ros2 param get /traction_node vehicle              # rosey1

# record a monitor-mode run
ros2 run rosey_traction record_run.sh <name> /FitRosey_passive/pose

# torque sharing after a run (W4)
ros2 run rosey_traction check_wheel_sharing.py ~/traction_bags/<run>/bag --rear-load-frac 0.5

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

## 19. Bugs found and questions answered during development

In date order. "Mac only" items affect the development Mac, not the Pi. The full log is
`docs/traction/PROGRESS.md` on the Mac.

| Date | What came up | Outcome |
|---|---|---|
| 2026-11-04 | Kt: wheel or motor-axle torque constant? | Wheel (project manager): T = Kt (I - I0) is wheel torque, no gear ratio. The code assumed this |
| 2026-11-04 | Rover mass | 16.01 kg confirmed |
| 2026-11-04 | Slip estimator missed the 0.02 spec at s = 0.3 with worst-case noise corners | The model itself is that sensitive there. Test changed to seeded 1% Gaussian noise (Ayo); RMS error 0.014 to 0.018 at s = 0.3 |
| 2026-11-04 | ros2_control missing on the Mac; three macOS build failures (backward_ros link flags, Boost headers, a `dlclose` crash in rcutils) | Mac only: overlay workspace with local patches. The Pi uses the stock packages |
| 2026-11-05 | A test `/cmd_vel` from the Mac could reach a rover on the same network | All Mac tests run on localhost with a private domain id |
| 2026-11-06 | The torque backup term was applied only where the slip estimate was valid, so it could never back the estimate up | Fixed: applies to every wheel with a usable torque |
| 2026-11-06 | Command timeout measured wrong; the real zero-out came up to 0.55 s after the last command (spec 0.5 s) | Fixed (22f4b00): 0.41 to 0.50 s |
| 2026-11-06 | Reversing: what should the node do? | No estimate in reverse; testing decides (Ayo) |
| 2026-11-06 | When does the rover count as moving for the frozen-telemetry check? | Wheel speed or commanded speed above a threshold (Ayo) |
| 2026-11-17 | Lab merge: controller rate 10 to 15 Hz; new effort interface; IMU port renamed `/dev/ttyUSB` | Node unaffected. `torque_source` option added for effort. Port flagged to Cameron |
| 2026-11-17 | "Joint states frozen" at steady speed: speed and current are quantized, so a steady wheel repeats exact values | Fixed (7d7b1d4, Ayo approved): the check also compares wheel position, which keeps changing while a wheel turns |
| 2026-11-17 | Replay tool: a `--set` override of a different type kept the old value next to the new; mixed whole and decimal numbers in a list are rejected | Fixed: each override parsed on its own. Write lists as 2.0, not 2 |
| 2026-11-17 | Mac only: `colcon test` loses the library path, so ROS tests fail to load | Run `ctest` in `build/rosey_traction`. The Pi is not affected |
| 2026-11-24 | Model: with the MLSS soil the rover could not climb 10 degrees, though Hopkins tested to 20 | The grouser passive force was missing. Added (Ayo), as Bailey suggested: on drawbar pull and torque |
| 2026-11-24 | `analyze_run.py` assumed a rolling radius of 0.158 m for every rover | Fixed: takes it from the replay summary |
| 2026-11-24 | Tilt sign: does nose up read positive or negative? | Negative (ROS convention); the code and the tilt test use that |
| 2026-11-28 | Which soil set by default | `mlss_hopkins` with the grouser force (Ayo) |
| 2026-11-28 | Dig-in slip threshold 0.6 sat below the model's s_max (0.60 to 0.72), so dig-in would fire before the limiter | Raised to 0.8 (Ayo) |
| 2026-12-03 | The OneDrive copy of the lab data had only empty folders | Ayo re-copied it |
| 2026-12-03 | Bailey's data: wheel order, current units, encoder counts, clocks | Measured from the data: wheels 1 FL, 2 BL, 3 FR, 4 BR (Ayo: assume yes); current in 10 mA steps with per-run offsets of about 1 A; 5281.1 counts per wheel turn (Ayo confirmed); use bag receive times (IMU stamps days off); turn radius in cm |
| 2026-12-04 | Bailey's eight model questions | His answers matched the model on every point; comment changes only |
| 2026-12-04 | Which radius for slip | r + lambda_s h wherever it is more accurate than r (Ayo) |
| 2026-12-04 | Field replay: three tool bugs (a copy option skipped every filter; the turn bypass was not logged; uphill holding current was zeroed as an offset) | Fixed |
| 2026-12-04 | On flat ground the estimator is never valid on Bailey's data (torque under the model's torque at zero slip); the soil set under-predicts traction on slopes | Soil fit tried, not adopted. Still open (Section 20) |
| 2026-12-04 | A 181.6 A current sample in Bailey's data held k at k_min for 6 s | Current plausibility guard proposed |
| 2026-12-07 | UM7: a level rover looked tipped by its compass heading; facing south every load was 0 | Fixed (b9da9f0): `imu_orientation: "um7_enu"`. Check every session (Step 10a) |
| 2026-12-07 | NAS dropped during the copy of the 2026 teleop runs | 134 of 182 runs replayed; 45 left |
| 2026-12-07 | Speed cuts at starts and speed steps: false alarms or the limiter doing its job? | The limiter as coded (torque over t_max), but the wheels were mostly not slipping. Rover inertia explains about 5% |
| 2026-12-07 | Braking current (against the wheel's motion) is read as drive torque | Common in turns (bypassed) and on FR on straights; never put a wheel over its limit on a straight. Open (Section 20) |
| 2026-12-11 | "Wiring crossed" reading of the 12-07 data | Withdrawn: driving data cannot settle the wiring. Bench checks W0 to W3 instead (Steps 9 and 10) |
| 2026-12-11 | 104.6 A sample in the 2026 data | Current plausibility guard built (2eff69b); 15 A limit confirmed by Ayo |
| 2026-12-11 | In the 2026 bags the slope is in the IMU's roll, not its pitch, so `load_transfer` did nothing | Confirm with the tilt test (Step 10b), then `pitch_axis: roll`, `load_transfer: true` |
| 2026-12-11 | Can weights simulate an incline? | Pulley rig yes to about 20 degrees; blocks and hanging weights no (Step 14) |
| 2026-12-11 | The model was FitRosey (Rosey 2), but the rover is Rosey 1, with a mast camera over the rear wheels | Default changed to `rosey1` from Hopkins 5.3.1; W0 measures the camera's effect. Straight over-limit time 12.6% to 4.6% in the replays |
| 2026-12-11 | Claude co-author lines on commits | Removed from all future commits. The commits already pushed still carry them; rewriting them needs a force push (Ayo to decide) |
| 2026-12-11 | Up to date with the lab? | Up to date with `dev-fitRoseyRefactored` (Cameron's 2026-12-09 firmware merged). Not merged with `main`: conflicts in lab files (Section 20) |

---

## 20. Open items

- **Schedule:** W0 (weigh axles with the mast camera, axle spacing, optionally the centre-of-mass
  height), W1 with Cameron, the tilt test, W2 and W3 (box in Section 0). Then Step 11.
- **CONFIRM:** the Pi's OS version, workspace path, which branch it runs, and whether the lab
  builds natively or in the Docker dev container on the Pi.
- **CONFIRM:** that the 2026 teleop runs were Rosey 1. Their OptiTrack bodies are named
  `FitRosey_V1` (Sep 2026) and `FitRosey_passive` (Nov to Dec 2026). If any were FitRosey, those
  runs should be replayed with `fitrosey_urdf`.
- **CONFIRM:** the OptiTrack topic name for the session (`/FitRosey_passive/pose` in Nov to
  Dec 2026).
- **CONFIRM with Cameron:** whether the RoboClaws keep reporting encoders with motor power off;
  the drive controller's `wheel_radius` and `wheel_separation` (FitRosey's values, Section 17).
- **No Rosey 1 URDF.** The repository's URDF is FitRosey's CAD. The traction model no longer
  depends on it, but `robot_state_publisher`, the drive controller and the sensor frames (the
  IMU's position) still use FitRosey's geometry. A Rosey 1 URDF needs its CAD or measurements.
- **CubeRover `main`:** not merged. It still has the old single-package layout, and a merge
  conflicts in the firmware (`motor_driver.cpp`, `motor_driver.h`), `rosey_drivers`
  (`CMakeLists.txt`, `wheel.hpp`), `rosey_bringup/package.xml`, and ten test files `main` added
  under `src/roseybot_control/test/` that would move to `src/rosey_drivers/test/`. These are lab
  files: resolve with Cameron.
- **Look into:** if the wiring is right and the rear wheels still do most of the work, how the
  RoboClaws' speed loops share torque between the two wheels on a side (their PID gains are set
  in each RoboClaw's memory; read them out with Cameron and compare the four).
- **Decide:** if start false alarms remain after W0, a short hold-off on the torque check after
  a speed step, or a lower `linear.x.max_acceleration`.
- **Decide:** braking current (current against the wheel's motion) is read as drive torque. It
  never caused a straight-line cut in the data, but it would matter if the turn bypass narrows.
- **Placeholders:** `dig_in_current_a` (4.0 A), `kt_nm_per_a` (1.77 each), `kp`, `ki`.
- **Model on flat ground:** on Bailey's data the measured torque on flat ground sat under the
  model's torque at zero slip, so the slip estimate is rarely valid there. The incline rig's
  drawbar pull curve (Step 14) is the data to fix the soil set with.
- **Data:** 45 of the 182 teleop runs are still on the NAS (5, 6, 10, 12, 17, 19 Nov and 3 Dec).
- **Decide:** for the incline rig, whether the replay tool should take a fixed pitch, so rig runs
  can be replayed as the node would see the matching slope.
- **Known, not urgent:** on a serial timeout the driver repeats old values with a fresh time
  stamp, so only the frozen check catches it (rarer since the 2026-12-09 firmware); the IMU only
  starts with `hardware_startup.launch.py`, not `ros2_control.launch.py`.
