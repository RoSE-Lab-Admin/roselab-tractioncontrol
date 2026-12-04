#!/usr/bin/env python3
"""field_trial_to_bag.py: rewrite an old-stack field trial as a bag that replay_bag reads.

    field_trial_to_bag.py TRIAL_DIR OUT_BAG [--imu-topic /imu/data] [--mocap-topic /mocap/pose]

The 2025-26 MLSS trials (Hopkins' dataset rover, old RoSEy stack) hold motor_bag
(rover_interfaces/msg/MotorData), imu_bag (BNO055) and mocap_bag (OptiTrack PoseStamped). The
replay tool reads the new stack's topics, so this writes a new MCAP bag with:

  /dynamic_joint_states  control_msgs/DynamicJointState, one message per MotorData message, at its
                         receive time, joints front_left/front_right/back_left/back_right with
                         interfaces position [rad], velocity [rad/s] and current [A]
  /cmd_vel               geometry_msgs/TwistStamped, synthesized (the old stack sent goals to an
                         action server, not /cmd_vel): folder speed and turn rate v / R, scaled by
                         the measured wheel-speed ramp, zero before and after the drive
  IMU topic              the original sensor_msgs/Imu bytes (orientation is what the node uses)
  mocap topic            the original PoseStamped bytes (for replay_bag --mocap-topic)

Conventions, all measured from the data by check_field_trials.py (PROGRESS.md 2026-12-03/04):
  - wheel columns 1, 2, 3, 4 are FL, BL, FR, BR (1-2 left on RoboClaw 1, 2 and 4 rear)
  - forward is positive on every wheel; 5281.1 encoder counts per wheel revolution
  - the MotorData speed field is 0.978 x the encoder count rate: the factor is measured per trial
    (end to end over the steady window) and divided out
  - current is in 10 mA steps with a per-trial, per-wheel offset: zeroed with the median over the
    rest window before motion (Hopkins zeroes the same way). Exception: on an uphill trial a
    positive rest current above HOLD_MIN_A is the motors holding the rover on the slope, not an
    offset (10-27-2025, +25 deg: rear wheels hold 2.2 to 2.7 A before moving), so it is kept
  - folder radius is in cm, + = counter-clockwise; radius 0 is a turn in place
  - bag receive times only (IMU and mocap header stamps are off by seconds to days)
Writes OUT_BAG/../<name>.json next to the bag with the values used.
"""

import argparse
import json
import math
import os
import re
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fetch_mobility_data as fm  # noqa: E402
import rank_field_trials as rf  # noqa: E402

CPR = 5281.1
COLS = [0, 2, 1, 3]   # our FL, FR, BL, BR from MotorData wheel 1, 3, 2, 4
JOINTS = ['front_left_wheel_joint', 'front_right_wheel_joint',
          'back_left_wheel_joint', 'back_right_wheel_joint']
HALF_TRACK = 0.3365 / 2   # m, for the turn-in-place rate (roseybot_controllers.yaml track)
DEFAULT_VEL_FACTOR = 0.978
HOLD_MIN_A = 0.5   # A; uphill rest current above this is holding current, not offset
STRAIGHT_RE = r'(?i)inf|\+inf|-1|-1\.0|999|999\.0|straight'   # fetch_mobility_data default


def motion_window(t, vel):
    """Onset, stop and the steady window (middle 60%) from the mean wheel speed."""
    sv = np.abs(vel).mean(axis=1)
    thr = 0.2 * np.percentile(sv, 90)
    mv = np.nonzero(sv > thr)[0] if thr > 0 else []
    if len(mv) < 10:
        raise ValueError('rover never moves')
    ta, tb = t[mv[0]], t[mv[-1]]
    return ta, tb, ta + 0.2 * (tb - ta), tb - 0.2 * (tb - ta)


def convert(trial_dir, out_bag, imu_topic, mocap_topic):
    import rosbag2_py
    from builtin_interfaces.msg import Time
    from control_msgs.msg import DynamicJointState, InterfaceValue
    from geometry_msgs.msg import TwistStamped
    from rclpy.serialization import serialize_message

    m = fm.FIELD_TRIAL_RE.fullmatch(os.path.basename(os.path.normpath(trial_dir)))
    if not m:
        raise ValueError(f'not a Trial_ folder name: {trial_dir}')
    v_folder = float(m['speed']) / 100.0
    straight = fm.is_straight(m['radius'], STRAIGHT_RE)
    radius_m = math.inf if straight else float(m['radius']) / 100.0

    motor = rf.read_bag(os.path.join(trial_dir, 'motor_bag'))
    imu = rf.read_bag(os.path.join(trial_dir, 'imu_bag'))
    mocap = rf.read_bag(os.path.join(trial_dir, 'mocap_bag'))
    raw = np.array([[t] + list(struct.unpack('<12i', d[4:52])) for t, d in motor], float)
    t, enc, vel, cur = raw[:, 0], raw[:, 1:5], raw[:, 5:9], raw[:, 9:13]
    ta, tb, sa, sb = motion_window(t, vel)

    # speed field vs encoder rate, end to end over the steady window
    st = (t >= sa) & (t <= sb)
    factor = DEFAULT_VEL_FACTOR
    if np.sum(st) > 5:
        de = (enc[st][-1] - enc[st][0]) / (t[st][-1] - t[st][0])
        ratio = vel[st].mean(axis=0) / np.where(de != 0, de, np.nan)
        if np.any(np.isfinite(ratio)):
            factor = float(np.nanmedian(ratio))
    rest = t < ta - 0.5
    offset = np.median(cur[rest], axis=0) if np.sum(rest) >= 3 else np.zeros(4)
    holding = (float(m['slope']) > 0) & (offset * 0.01 > HOLD_MIN_A)
    offset = np.where(holding, 0.0, offset)

    omega = vel / factor * 2 * math.pi / CPR
    pos = enc * 2 * math.pi / CPR
    amps = (cur - offset) * 0.01
    steady_speed = float(np.abs(omega[st]).mean()) if np.any(st) else 0.0

    # synthesized command, following the measured ramp
    ramp = np.clip(np.abs(omega).mean(axis=1) / steady_speed, 0, 1) if steady_speed > 0 \
        else np.zeros(len(t))
    ramp[(t < ta) | (t > tb)] = 0.0
    if straight:
        lin, ang = v_folder, 0.0
    elif radius_m == 0.0:
        left = omega[st][:, [0, 2]].mean() if np.any(st) else 0.0
        lin, ang = 0.0, math.copysign(v_folder / HALF_TRACK, -left)   # left wheels back: CCW
    else:
        lin, ang = v_folder, v_folder / radius_m

    os.makedirs(os.path.dirname(os.path.abspath(out_bag)), exist_ok=True)
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=out_bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = [('/dynamic_joint_states', 'control_msgs/msg/DynamicJointState'),
              ('/cmd_vel', 'geometry_msgs/msg/TwistStamped'),
              (imu_topic, 'sensor_msgs/msg/Imu'),
              (mocap_topic, 'geometry_msgs/msg/PoseStamped')]
    for i, (name, typ) in enumerate(topics):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=typ,
                                                serialization_format='cdr'))

    def stamp(ts):
        ns = int(round(ts * 1e9))
        return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000), ns

    events = []
    for k in range(len(t)):
        st_, ns = stamp(t[k])
        js = DynamicJointState()
        js.header.stamp = st_
        js.joint_names = JOINTS
        for j, c in enumerate(COLS):
            iv = InterfaceValue()
            iv.interface_names = ['position', 'velocity', 'current']
            iv.values = [float(pos[k, c]), float(omega[k, c]), float(amps[k, c])]
            js.interface_values.append(iv)
        events.append((ns, 0, '/dynamic_joint_states', serialize_message(js)))
        cmd = TwistStamped()
        cmd.header.stamp = st_
        cmd.twist.linear.x = lin * float(ramp[k])
        cmd.twist.angular.z = ang * float(ramp[k])
        events.append((ns, 1, '/cmd_vel', serialize_message(cmd)))
    for ts, data in imu:
        events.append((stamp(ts)[1], 2, imu_topic, data))
    for ts, data in mocap:
        events.append((stamp(ts)[1], 3, mocap_topic, data))
    events.sort(key=lambda e: (e[0], e[1]))
    for ns, _, name, data in events:
        w.write(name, data, ns)
    del w

    info = {'trial': os.path.basename(os.path.normpath(trial_dir)), 'speed_m_s': v_folder,
            'radius_m': None if straight else radius_m, 'slope_deg': float(m['slope']),
            'cmd_linear_x': lin, 'cmd_angular_z': ang, 'onset_s': ta - t[0], 'stop_s': tb - t[0],
            'steady_s': [sa - t[0], sb - t[0]], 'vel_factor': factor,
            'current_offset_raw_FL_FR_BL_BR': [float(offset[c]) for c in COLS],
            'holding_current_kept_FL_FR_BL_BR': [bool(holding[c]) for c in COLS],
            'rest_samples': int(np.sum(rest)), 'motor_msgs': len(motor), 'imu_msgs': len(imu),
            'mocap_msgs': len(mocap), 'start_receive_time_s': t[0]}
    with open(os.path.normpath(out_bag) + '.json', 'w') as f:
        json.dump(info, f, indent=1)
    return info


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('trial_dir')
    ap.add_argument('out_bag')
    ap.add_argument('--imu-topic', default='/imu/data')
    ap.add_argument('--mocap-topic', default='/mocap/pose')
    args = ap.parse_args()
    if os.path.exists(args.out_bag):
        sys.exit(f'{args.out_bag} exists')
    info = convert(args.trial_dir, args.out_bag, args.imu_topic, args.mocap_topic)
    print(f"{info['trial']}: {info['motor_msgs']} joint, {info['imu_msgs']} imu, "
          f"{info['mocap_msgs']} mocap msgs; cmd {info['cmd_linear_x']:.3f} m/s "
          f"{info['cmd_angular_z']:+.4f} rad/s; vel factor {info['vel_factor']:.4f}")


if __name__ == '__main__':
    main()
