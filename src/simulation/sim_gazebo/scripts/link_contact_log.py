#!/usr/bin/env python3
"""Logs every robot contact in Gazebo for the collision scorer (docs/collision_scorer.md).

Subscribes to the per-collision contact sensors sim.launch.py adds (/link_contacts/*, bridged from gz) and the tool's
/tool_contact/contacts, and prints one raw line per contact onset (UNEXPECTED_CONTACT / TOOL_CONTACT) plus cumulative
*_SUMMARY lines every `summary_period_s` and at shutdown. ROS logs them with the wall clock, so they land in
sim_launch.log, where collision_score.py reads them. Logic: sim_gazebo/link_contacts.py. Evaluation only.

Parameters: topics (list), robot_name, ignore (list of 'A|B' fnmatch pairs that are part of the design), self_collide
(bool, only reported in the header line), summary_period_s.
"""
import subprocess

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sim_gazebo import link_contacts as lc


class LinkContactNode(Node):
    def __init__(self):
        super().__init__('link_contact_log')
        self.declare_parameter('topics', [''])
        self.declare_parameter('robot_name', 'mobile_manipulator')
        self.declare_parameter('ignore', [''])
        self.declare_parameter('self_collide', False)
        self.declare_parameter('summary_period_s', 30.0)
        self.declare_parameter('min_period_s', 0.0)   # 0: every sensor message (the sensors run at SENSOR_RATE_HZ)
        topics = [t for t in self.get_parameter('topics').value if t]
        self.log = lc.LinkContactLog(self.get_parameter('robot_name').value,
                                     [p for p in self.get_parameter('ignore').value if p])
        self.topics = topics
        self.min_dt = float(self.get_parameter('min_period_s').value)
        self.last_t = {}
        self.dirty = False
        self.missing, self.live, self.checks, self.warned_prefix = list(topics), None, 0, False
        for t in topics:
            self.create_subscription(Contacts, t, lambda m, t=t: self.on_contacts(t, m), qos_profile_sensor_data)
        self.get_logger().info(lc.header_line(len(topics), self.get_parameter('self_collide').value))
        self.create_timer(float(self.get_parameter('summary_period_s').value), self.summary)
        self.check_timer = self.create_timer(5.0, self.check_sensors)

    def check_sensors(self):
        """Every 5 s, up to 12 times (until all are there): which injected sensors have no gz topic. Idle sensors are
        silent by design, so liveness is the topic's existence, not a message."""
        injected = [t for t in self.topics if t.startswith(lc.TOPIC_PREFIX)]
        try:
            out = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, timeout=8).stdout
        except Exception as e:  # noqa: BLE001  (no gz CLI in this environment)
            out = None
            self.get_logger().warn(f'LINK_CONTACT_CHECK: gz topic -l failed ({e}); sensor liveness unknown')
        self.checks += 1
        if out is not None:
            self.missing = lc.missing_topics(out, injected)
            self.live = len(injected) - len(self.missing)
        if out is None or not self.missing or self.checks >= 12:
            self.check_timer.cancel()
            self.report_check()

    def report_check(self):
        injected = len([t for t in self.topics if t.startswith(lc.TOPIC_PREFIX)])
        line = lc.check_line(injected, self.live, self.missing if self.live is not None else [],
                             lc.prefix_status(self.log))
        (self.get_logger().warn if self.missing and self.live is not None else self.get_logger().info)(line)

    def on_contacts(self, topic, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_t.get(topic, -1e9) < self.min_dt:   # 0 = every sensor message (100 Hz); idle sensors publish nothing
            return
        self.last_t[topic] = now
        lines = self.log.feed(msg, now)
        if self.log.foreign and not self.log.robot_seen and not self.warned_prefix:
            self.warned_prefix = True
            self.get_logger().error(f'LINK_CONTACT_LOG robot_name mismatch: contacts carry {sorted(self.log.foreign)}, '
                                    f'not {self.log.robot}; nothing is logged until they match')
        for line in lines:
            self.get_logger().warn(line) if line.startswith('UNEXPECTED') else self.get_logger().info(line)
            self.dirty = True

    def summary(self):
        if self.dirty:
            for line in self.log.summary_lines():
                self.get_logger().info(line)
            self.dirty = False


def main():
    rclpy.init()
    node = LinkContactNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.report_check()
        node.destroy_node()


if __name__ == '__main__':
    main()
