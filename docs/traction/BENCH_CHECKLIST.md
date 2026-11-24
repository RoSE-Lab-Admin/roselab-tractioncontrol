# Bench checklist (Phase 4)

Ayo runs this on the rover. Each item says what to record; fill in the tables and keep the bag
folders. Steps 2 to 6 are on a stand with **all four wheels off the ground**. Keep the power
switch in reach. diff_drive limits forward speed to 0.3 m/s.

Everything here runs with traction_node in **monitor mode** (`enabled: false`): it reports but
never changes a command.

## 0. Setup

On the Pi, in every shell:

```
source /opt/ros/jazzy/setup.bash
source ~/CubeRover/install/setup.bash        # adjust to where the repo is
```

Launch (IMU, ros2_control, EKF and traction_node):

```
ros2 launch rosey_bringup hardware_startup.launch.py traction:=true
```

Check before going on:

| Check | Command | Expect | Result |
|---|---|---|---|
| Node in monitor mode | `ros2 param get /traction_node enabled` | `Boolean value is: False` | |
| IMU publishing | `ros2 topic hz /imu/data` | about 60 Hz | |
| Joint states | `ros2 topic hz /dynamic_joint_states` | about 15 Hz | |
| Traction state | `ros2 topic hz /traction/state` | 10 Hz | |

If the IMU does not come up: the lab's `um7.yaml` now has `port: /dev/ttyUSB` with no number
(`rosey_bringup/bringup/config/um7.yaml:8`). Check `ls /dev/ttyUSB*` and ask Cameron.

Recording: `ros2 run rosey_traction record_run.sh <run_name> [mocap_topic]` records everything
the replay needs, saves the node's parameters and asks for notes. Ctrl-C stops it.

## 1. Full build on the Pi

The Mac only builds the traction and bringup packages; the Pi must build everything.

```
cd ~/CubeRover
colcon build                                     # all packages, including rosey_drivers and umx_driver
colcon test --ctest-args -R software_ && colcon test-result --all
```

| Item | Result |
|---|---|
| `colcon build` succeeds (all packages) | |
| Build time | |
| `software_*` tests: 9 suites, all pass | |
| Errors or warnings worth noting | |

## 2. Wheel mapping and current sign

Decides how reversing is handled, and confirms each `current` belongs to the right wheel.

Drive forward, then backward, at 0.1 m/s (joystick, or
`ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"`).
Then turn in place with `angular.z: 0.5` (left wheels backward, right wheels forward).
Record each as a run (`record_run.sh bench_fwd`, `bench_back`, `bench_turn`), and watch:

```
ros2 topic echo /traction/state --field wheels
```

| Command | Wheel | Physically turns (fwd/back) | velocity sign | current sign | effort sign |
|---|---|---|---|---|---|
| forward 0.1 | front_left | | | | |
| | front_right | | | | |
| | back_left | | | | |
| | back_right | | | | |
| backward 0.1 | front_left | | | | |
| | front_right | | | | |
| | back_left | | | | |
| | back_right | | | | |
| turn +0.5 | front_left | | | | |
| | front_right | | | | |
| | back_left | | | | |
| | back_right | | | | |

Also: brake one wheel lightly by hand (glove) while driving forward; only that wheel's current
should rise. Wheel braked / current that rose: ______

## 3. No-load current and effort, 3 speeds

Gives I0 per wheel (current at no load), the effort offset (`effort_offset_nm`), and checks
`effort = current * 1.784`. On the stand there is no load, so the node's `torque` should be close
to 0 if I0 is right.

Run 15 s at each speed, recording each: `record_run.sh bench_noload_005`, `_015`, `_030`.

| Speed [m/s] | 0.05 | 0.15 | 0.30 |
|---|---|---|---|

Then replay each and take the means per wheel:

```
ros2 run rosey_traction replay_bag <run>/bag --params <run>/params.yaml
python3 - <run>/bag_replay/traction.csv <<'EOF'
import csv, sys, statistics as st
rows = [r for r in csv.DictReader(open(sys.argv[1])) if float(r['omega']) > 0.05]
for j in dict.fromkeys(r['joint'] for r in rows):
    w = [r for r in rows if r['joint'] == j]
    f = lambda k: st.mean(float(r[k]) for r in w)
    print(f"{j:26s} omega {f('omega'):6.2f}  current {f('current'):.3f} A  "
          f"effort {f('effort'):.3f} N m  torque {f('torque'):+.3f} N m")
EOF
```

| Wheel | current at 0.05 / 0.15 / 0.30 [A] | effort at 0.05 / 0.15 / 0.30 [N m] | effort / current |
|---|---|---|---|
| front_left | | | |
| front_right | | | |
| back_left | | | |
| back_right | | | |

## 4. UM7 tilt test

Sets `pitch_axis` and `pitch_sign`. The normal load uses the full tilt and does not depend on them,
but the front/rear load transfer (`load_transfer`, off until this test is done) does: it takes
nose-up pitch as `-pitch`. Convention (REP-103, as the code assumes): reported pitch is **negative
nose up**, positive nose down, and near 0 when only the side is raised. Choose `pitch_axis` and
`pitch_sign` so that holds.

Rover on the floor (wheels down, not driving). Measure each angle with a phone inclinometer on the
deck. Hold each pose about 10 s.

```
ros2 topic echo /imu/data --field orientation
ros2 topic echo /traction/state --field pitch
```

| Pose | Measured angle [deg] | qx | qy | qz | qw | reported pitch [rad] |
|---|---|---|---|---|---|---|
| flat | | | | | | |
| nose up | | | | | | |
| nose down | | | | | | |
| left side up | | | | | | |

Check: in every pose `1 - 2 (qx^2 + qy^2)` should be close to cos(measured angle).

## 5. Telemetry timing

The controller manager now runs at 15 Hz (`roseybot_controllers.yaml:3`); traction_node ticks at
10 Hz.

```
ros2 topic hz /dynamic_joint_states -w 200
ros2 topic hz /imu/data -w 200
```

| Topic | average rate | min / max interval | std dev |
|---|---|---|---|
| /dynamic_joint_states | | | |
| /imu/data | | | |

Serial read timeouts in the launch log while driving (search for "timeout"): ______

Only with Cameron's OK (his file): set `update_rate: 20` in `roseybot_controllers.yaml`, rebuild,
repeat the two measurements and the timeout check, then set it back.

| update_rate 20 | average rate | min / max interval | timeouts |
|---|---|---|---|
| /dynamic_joint_states | | | |

## 6. Frozen-telemetry guard at steady speed

The node marks telemetry "frozen" after 10 frozen-looking messages (0.67 s at 15 Hz). It now
also compares joint position, so a wheel at steady speed should not trip it even if the quantized
speed and 10 mA current steps repeat; a wheel that reports speed while its position stands still
does trip it. Check both on the real encoders. Drive at a constant 0.15 m/s for 30 s on the
stand, recording (`record_run.sh bench_steady`):

```
ros2 topic echo /traction/state --field status
```

| Item | Result |
|---|---|
| "joint states frozen" seen? How often? | |
| Same with the rover on the ground at 0.15 m/s (if there is room) | |

## 7. First run on the ground (optional, if there is room)

2 m straight at 0.1 m/s on the lab floor: `record_run.sh lab_floor_01`. Slip estimates should be
small and steady.

## Send back

The filled tables and the run folders (`~/traction_bags/...`, each with `bag/`, `params.yaml`,
`notes.txt`). From these: I0 and the effort offset per wheel, the reversing decision, pitch axis
and sign, whether the node should tick at 15 Hz, and whether the frozen guard needs the
position check.
