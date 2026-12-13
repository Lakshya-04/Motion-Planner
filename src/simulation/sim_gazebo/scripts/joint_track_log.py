#!/usr/bin/env python3
"""Record the joint positions (/joint_states) to a CSV (about 10 Hz), one column per joint.

Diagnostic for "the arm stops a few cm short of the commanded pose" in Gazebo: with the JTAC controller there is no
controller_state topic (that is the plain joint_trajectory_controller's), so the measured positions are recorded and
compared offline with the plan (manager.log ARMSTATE lines, the executed trajectories).

Also the input of the offline collision audit (collision_audit, docs/collision_audit.md): columns t,<joints...>,
base_x,base_y,base_yaw (the base_footprint pose in --base-frame, nan before the transform exists), and a sidecar
FILE.start.json {"wall_start": wall clock of t = 0}, the same convention as run.csv.start.json.

usage: joint_track_log.py --out FILE [--topic /joint_states] [--rate 10] [--timeout SEC]
"""
import argparse
import csv
import json
import math
import time

BASE_COLUMNS = ['base_x', 'base_y', 'base_yaw']


def header_row(names):
    return ['t'] + list(names) + BASE_COLUMNS


def format_row(t, names, positions, base):
    """One CSV row: t seconds since the recorder start (wall clock, so it lines up with the wall-stamped manager.log;
    Gazebo runs at a real-time factor below 1), one position per name (nan when missing), then base x, y, yaw."""
    return ([f'{t:.3f}'] + [f'{positions.get(n, float("nan")):.5f}' for n in names] + [f'{v:.5f}' for v in base])


def write_sidecar(out, wall_start):
    """FILE.start.json: wall clock of t = 0, the sidecar collision_audit reads (docs/collision_audit.md)."""
    with open(out + '.start.json', 'w') as f:
        json.dump({'wall_start': wall_start, 'clock': 'wall'}, f)


try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformListener
except ImportError:  # host tests of the pure functions above run without ROS
    Node = object


class JointTrackLog(Node):
    def __init__(self, topic, out, rate, base_frame='odom'):
        super().__init__('joint_track_log')
        self._base_frame = base_frame
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        wall_start, self._t0 = time.time(), time.monotonic()
        write_sidecar(out, wall_start)
        self._file = open(out, 'w', newline='')
        self._writer = csv.writer(self._file)
        self._header = False
        self._period = 1.0 / max(rate, 0.1)
        self._last = 0.0
        self.create_subscription(JointState, topic, self._on_state, 10)

    def _on_state(self, msg):
        now = time.monotonic()
        if now - self._last < self._period:
            return
        self._last = now
        names = list(msg.name)
        if not self._header:
            self._names = names
            self._writer.writerow(header_row(names))
            self._header = True
        self._writer.writerow(format_row(now - self._t0, self._names, dict(zip(names, msg.position)), self._base_pose()))
        self._file.flush()

    def _base_pose(self):
        """(x, y, yaw) of base_footprint in the base frame, nan when the transform is not there yet."""
        try:
            tr = self._tf.lookup_transform(self._base_frame, 'base_footprint', rclpy.time.Time()).transform
        except Exception:  # noqa: BLE001
            return (float('nan'),) * 3
        q = tr.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return tr.translation.x, tr.translation.y, yaw

    def close(self):
        self._file.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--topic', default='/joint_states')
    ap.add_argument('--base-frame', default='odom', help='frame of the base_x/base_y/base_yaw columns')
    ap.add_argument('--rate', type=float, default=10.0)
    ap.add_argument('--timeout', type=float, default=0.0, help='stop after this many seconds (0 = until killed)')
    a = ap.parse_args()
    rclpy.init()
    node = JointTrackLog(a.topic, a.out, a.rate, a.base_frame)
    deadline = time.monotonic() + a.timeout if a.timeout > 0 else None
    try:
        while rclpy.ok() and (deadline is None or time.monotonic() < deadline):
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
