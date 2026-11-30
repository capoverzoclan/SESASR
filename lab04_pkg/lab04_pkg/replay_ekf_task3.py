import argparse
import csv
import math
import sys
import types
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve()
PKG_ROOT = HERE.parents[1]
DATA_DIR = HERE.parents[2] / 'lab04_data'


# --- minimal stand-in for rclpy / message classes ---
class NS:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class Sim:
    now_ns = 0


def vec3():
    return NS(x=0.0, y=0.0, z=0.0)


class Odometry:
    def __init__(self):
        self.header = NS(stamp=NS(sec=0, nanosec=0), frame_id='')
        self.child_frame_id = ''
        self.pose = NS(pose=NS(position=vec3(),
                               orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0)),
                       covariance=[0.0] * 36)
        self.twist = NS(twist=NS(linear=vec3(), angular=vec3()),
                        covariance=[0.0] * 36)


class Dummy:
    pass


class Time:
    def __init__(self, ns):
        self.ns = ns

    def to_msg(self):
        return NS(sec=self.ns // 10**9, nanosec=self.ns % 10**9)


class Clock:
    def now(self):
        return Time(Sim.now_ns)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class Logger:
    def __getattr__(self, name):
        return lambda *a, **k: None


class Node:
    def __init__(self, name):
        self.subs, self.timers, self.pubs = [], [], []

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subs.append((topic, callback))

    def create_publisher(self, msg_type, topic, qos):
        pub = Publisher()
        self.pubs.append(pub)
        return pub

    def create_timer(self, period, callback):
        self.timers.append((period, callback))

    def get_clock(self):
        return Clock()

    def get_logger(self):
        return Logger()


def install_stubs():
    def module(name, **attrs):
        m = types.ModuleType(name)
        m.__path__ = []
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    rclpy = module('rclpy')
    rclpy.node = module('rclpy.node', Node=Node)
    module('nav_msgs').msg = module('nav_msgs.msg', Odometry=Odometry)
    module('landmark_msgs').msg = module(
        'landmark_msgs.msg', LandmarkArray=Dummy, Landmark=Dummy)
    module('sensor_msgs').msg = module('sensor_msgs.msg', Imu=Dummy)


# --- data ---
def load_events(res_dir):
    events = []
    odom = pd.read_csv(res_dir / 'odom.csv')
    for t, v, w in zip(odom['bag_time_ns'], odom['vx'], odom['wz']):
        msg = NS(twist=NS(twist=NS(linear=NS(x=float(v)),
                                   angular=NS(z=float(w)))))
        events.append((int(t), 0, 'odom', msg))

    imu = pd.read_csv(res_dir / 'imu.csv')
    for t, w in zip(imu['bag_time_ns'], imu['wz']):
        events.append((int(t), 1, 'imu',
                       NS(angular_velocity=NS(z=float(w)))))

    lm = pd.read_csv(res_dir / 'camera_landmarks.csv')
    for t, grp in lm.groupby('bag_time_ns', sort=True):
        landmarks = [NS(id=int(r.id), range=float(r.range),
                        bearing=float(r.bearing))
                     for r in grp.itertuples() if not math.isnan(r.id)]
        events.append((int(t), 2, 'landmarks', NS(landmarks=landmarks)))

    events.sort(key=lambda e: (e[0], e[1]))
    return events


def load_landmarks(option):
    if option == 'node':
        return None
    path = DATA_DIR / 'task3_run_data' / 'tag_positions.txt' \
        if option == 'real' else Path(option)
    table = np.loadtxt(path, ndmin=2)
    return {int(i): (float(x), float(y)) for i, x, y in table[:, :3]}


# --- replay ---
def replay(node_cls, events, landmarks):
    t_first, t_last = events[0][0], events[-1][0]
    Sim.now_ns = t_first
    node = node_cls()
    if landmarks is not None:
        node.landmarks_map = landmarks

    period = int(round(node.timer_period * 1e9))
    timer_cb = node.timers[0][1]
    callbacks = {}
    for topic, cb in node.subs:
        callbacks.setdefault(topic, []).append(cb)

    tick = t_first + period
    for t, _, topic, msg in events:
        while tick < t:
            Sim.now_ns = tick
            timer_cb()
            tick += period
        Sim.now_ns = t
        for cb in callbacks.get(topic, []):
            cb(msg)
    while tick <= t_last:
        Sim.now_ns = tick
        timer_cb()
        tick += period

    return node.pubs[0].messages


# --- output ---
FIELDS = [
    'time', 'time_ns', 'bag_time_ns', 'bag_elapsed',
    'frame_id', 'child_frame_id',
    'x', 'y', 'z',
    'qx', 'qy', 'qz', 'qw', 'yaw',
    'vx', 'vy', 'vz',
    'wx', 'wy', 'wz'
]
FIELDS += [f'{k}_cov_{i}{j}' for k in ('pose', 'twist')
           for i in range(6) for j in range(6)]


def write_csv(path, messages, start_ns):
    with path.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        for msg in messages:
            ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            v = msg.twist.twist.linear
            w = msg.twist.twist.angular
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            writer.writerow([
                ns / 1e9, ns, ns, (ns - start_ns) / 1e9,
                msg.header.frame_id, msg.child_frame_id,
                p.x, p.y, p.z,
                q.x, q.y, q.z, q.w, yaw,
                v.x, v.y, v.z,
                w.x, w.y, w.z,
                *msg.pose.covariance,
                *msg.twist.covariance
            ])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', nargs='?', default='rosbag_task3')
    parser.add_argument('--results', type=Path, default=DATA_DIR / 'results')
    parser.add_argument('--name', default='rosbag_task3_replay')
    parser.add_argument('--landmarks', default='real',
                        help="'real', 'node' or path to an 'id x y' file")
    args = parser.parse_args()

    res_dir = args.results / args.bag
    if not (res_dir / 'odom.csv').is_file():
        parser.error(f'{res_dir / "odom.csv"} not found: '
                     f'run extr_rb_task3.py {args.bag} first')

    install_stubs()
    sys.path.insert(0, str(PKG_ROOT))
    from lab04_pkg.ekf import RobotEKF
    from lab04_pkg.ekf_extended import RobotEKFExtended

    events = load_events(res_dir)
    landmarks = load_landmarks(args.landmarks)
    out = args.results / args.name
    out.mkdir(parents=True, exist_ok=True)

    for name, node_cls in (('ekf', RobotEKF), ('ekf_ext', RobotEKFExtended)):
        messages = replay(node_cls, events, landmarks)
        write_csv(out / f'{name}.csv', messages, events[0][0])
        print(f'{name}: {len(messages)} messages -> {out / (name + ".csv")}')


if __name__ == '__main__':
    main()
