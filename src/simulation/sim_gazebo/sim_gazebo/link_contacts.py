"""Gazebo link-contact log: a contact sensor on every robot collision, and the classification of what they report.

ROS-free (duck-typed on the gz Contacts fields) so it is unit-testable on the host. Used by launch/sim.launch.py (sensor
injection) and scripts/link_contact_log.py (the logging node).

gz-sim has no world-level contact topic: contacts come from `contact` sensors, one per collision. `inject_contact_sensors`
adds one to every collision of the robot description (all links: base, lift stages, arm links, tool mount, tool). Each
publishes only while its collision touches something. A link joined by a fixed joint is lumped into its parent by
the URDF to SDF conversion, which renames its collision (`<parent>_fixed_joint_lump__<child>_collision`); the sensor goes on
the surviving link with that name, computed from the URDF's fixed-joint tree (the lumping is not changed: preserving a joint
whose child has no inertial breaks the spawn). The node's startup check catches what still does not bind. `LinkContactLog` turns the messages into the raw lines the
collision scorer reads (sim_mujoco/collision_score.py: UNEXPECTED_CONTACT, TOOL_CONTACT and their SUMMARY lines):

  robot link against a world body            UNEXPECTED_CONTACT ... [link_world]
  robot link against another robot link      UNEXPECTED_CONTACT ... [self]       (needs the model's self_collide)
  the tool tip against a world body          TOOL_CONTACT       (the scorer allows the target in contact stages)
  the tool tip against a robot link          UNEXPECTED_CONTACT ... [self]

A pair is reported once per onset (a new onset after `gap_s` without contact); both sensors of a pair report it, the log
keeps one. Names: a robot link is its link name, a world body its model name (wall_0, ground, obstacle_1).
"""
import fnmatch
import math
import re
import xml.etree.ElementTree as ET

TOOL_LINK = 'tool_tip_link'
SENSOR_RATE_HZ = 100.0   # the sensors' own rate; a graze of 10 ms or more is seen, idle sensors publish nothing
TOPIC_PREFIX = '/link_contacts'


LUMP = '_fixed_joint_lump__'


def collision_names(link):
    """SDF names gz-sim gets for the <collision> elements of a URDF <link> before any lumping (an unnamed one is
    link_collision, then link_collision_1, ...; a name attribute is kept)."""
    out = []
    for i, c in enumerate(link.findall('collision')):
        out.append(c.get('name') or (f'{link.get("name")}_collision' + (f'_{i}' if i else '')))
    return out


def lumped_collision(link_name, collision, parent_joint, preserved):
    """-> (surviving link, SDF collision name) after the URDF to SDF conversion.

    sdformat lumps the child of every fixed joint into its parent (children first, so a chain accumulates) unless the joint
    carries preserveFixedJoint and disableFixedJointLumping, or its parent is the `world` link; the child's collision then
    lives on the parent as `<parent>_fixed_joint_lump__<child collision name>`. parent_joint: {child: (joint, parent,
    type)}. The lumping itself is left as the description has it (a massless link cannot be preserved: sdformat drops
    the model)."""
    cur, name = link_name, collision
    while cur in parent_joint:
        joint, parent, typ = parent_joint[cur]
        if typ != 'fixed' or joint in preserved or parent == 'world':
            break
        name = f'{parent}{LUMP}{name}'
        cur = parent
    return cur, name


def inject_contact_sensors(urdf_text, rate_hz=SENSOR_RATE_HZ, skip=(TOOL_LINK,), self_collide=False):
    """-> (urdf with a contact sensor per collision, [dict(link, collision, topic, on)]).

    The sensor sits on the link that survives lumping, named by the collision's real SDF name (lumped_collision); `link` is
    the URDF link the collision came from (the topic and sensor names use it). The description's lumping is not changed.
    skip: links that already have a sensor (the tool tip: /tool_contact/contacts, read by the same node).
    self_collide: also set the model's self_collide, so robot links can touch each other (gz ignores self contact
    otherwise; DART never reports adjacent links of a joint)."""
    root = ET.fromstring(urdf_text)
    sensors = []
    preserved = {g.get('reference') for g in root.findall('gazebo')
                 if g.find('preserveFixedJoint') is not None and g.find('disableFixedJointLumping') is not None}
    parent_joint = {}
    for j in root.findall('joint'):
        if j.find('child') is not None and j.find('parent') is not None:
            parent_joint[j.find('child').get('link')] = (j.get('name'), j.find('parent').get('link'), j.get('type'))
    for link in root.findall('link'):
        name = link.get('name')
        if name in skip:
            continue
        for i, col in enumerate(collision_names(link)):
            on, sdf_name = lumped_collision(name, col, parent_joint, preserved)
            topic = f'{TOPIC_PREFIX}/{name}' + (f'_{i}' if i else '')
            g = ET.SubElement(root, 'gazebo', reference=on)
            s = ET.SubElement(g, 'sensor', name=f'lc_{name}_{i}', type='contact')
            ET.SubElement(s, 'always_on').text = 'true'
            ET.SubElement(s, 'update_rate').text = f'{rate_hz:g}'
            c = ET.SubElement(s, 'contact')
            ET.SubElement(c, 'topic').text = topic
            ET.SubElement(c, 'collision').text = sdf_name
            sensors.append(dict(link=name, collision=sdf_name, topic=topic, on=on))
    if self_collide:
        g = ET.SubElement(root, 'gazebo')
        ET.SubElement(g, 'self_collide').text = 'true'
    return ET.tostring(root, encoding='unicode'), sensors


def bridge_args(sensors):
    return [f'{s["topic"]}@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts' for s in sensors]


def parse_collision(scoped, robot):
    """'model::link::collision' -> (is_robot, label): a robot link is named by its link, a world body by its model."""
    parts = [p for p in scoped.split('::') if p]
    if not parts:
        return False, scoped or 'unknown'
    # collision names of lumped links carry the parent's prefix: parent_fixed_joint_lump__child_collision
    if parts[0] == robot and len(parts) >= 2:
        if len(parts) >= 3 and LUMP in parts[2]:   # the survivor is the lump root: name the link the collision came from
            return True, re.sub(r'_collision(_\d+)?$', '', parts[2].split(LUMP)[-1])
        return True, parts[1]
    return False, parts[0]


def ignored(a, b, patterns):
    """patterns: 'A|B' fnmatch pairs, either order (a contact that is part of the design, e.g. base_skid_link|ground)."""
    for p in patterns:
        if '|' not in p:
            continue
        x, y = p.split('|', 1)
        if (fnmatch.fnmatch(a, x) and fnmatch.fnmatch(b, y)) or (fnmatch.fnmatch(b, x) and fnmatch.fnmatch(a, y)):
            return True
    return False


def _pair_stats(c):
    """depth (max over points, abs), force N (norm of the summed body-1 force)."""
    depth = max((abs(d) for d in getattr(c, 'depths', []) or []), default=0.0)
    fx = fy = fz = 0.0
    for w in getattr(c, 'wrenches', []) or []:
        f = w.body_1_wrench.force
        fx, fy, fz = fx + f.x, fy + f.y, fz + f.z
    return depth, math.sqrt(fx * fx + fy * fy + fz * fz)


class LinkContactLog:
    """State of the contacts seen so far. feed(msg, now_s) returns the raw log lines to print for this message."""

    def __init__(self, robot, ignore=(), gap_s=0.5, period_s=1.0 / SENSOR_RATE_HZ, tool_link=TOOL_LINK):
        self.robot, self.ignore, self.gap_s, self.period_s, self.tool = robot, tuple(ignore), gap_s, period_s, tool_link
        self.robot_seen = False
        self.foreign = set()   # first name component of contacts that involve no robot collision (robot_name mismatch)
        self.pairs = {}   # key -> dict(a, b, kind, last, active_s, depth, force, onsets)

    def classify(self, label1, robot1, label2, robot2):
        """-> (kind, a, b); kind in link_world, self, tool_world."""
        tool1, tool2 = label1 == self.tool and robot1, label2 == self.tool and robot2
        if (tool1 and not robot2) or (tool2 and not robot1):
            return 'tool_world', label1, label2
        if robot1 and robot2:
            return 'self', label1, label2
        return 'link_world', label1, label2

    def feed(self, msg, now_s, sim_t=None):
        lines = []
        for c in msg.contacts:
            r1, l1 = parse_collision(c.collision1.name, self.robot)
            r2, l2 = parse_collision(c.collision2.name, self.robot)
            if r1 or r2:
                self.robot_seen = True
            elif self.robot:
                self.foreign.add(c.collision1.name.split('::')[0])   # a robot sensor never reports two world bodies
            if not (r1 or r2) or l1 == l2 or ignored(l1, l2, self.ignore):
                continue   # two world bodies, or a link on its own collision
            kind, a, b = self.classify(l1, r1, l2, r2)
            key = ' <-> '.join(sorted((a, b)))
            depth, force = _pair_stats(c)
            p = self.pairs.get(key)
            if p is not None and 0 <= now_s - p['last'] < 0.5 * self.period_s:   # the pair's other sensor, same instant
                p['depth'], p['force'] = max(p['depth'], depth), max(p['force'], force)
                continue
            onset = p is None or now_s - p['last'] > self.gap_s
            if p is None:
                p = self.pairs[key] = dict(a=a, b=b, kind=kind, last=now_s, active_s=0.0, depth=0.0, force=0.0, onsets=0)
            p['active_s'] += self.period_s if onset else min(now_s - p['last'], self.gap_s)
            p['last'] = now_s
            p['depth'], p['force'] = max(p['depth'], depth), max(p['force'], force)
            if onset:
                p['onsets'] += 1
                t = sim_t if sim_t is not None else now_s
                if kind == 'tool_world':
                    lines.append(f'TOOL_CONTACT t={t:.3f} {a} <-> {b} depth={depth:.4f} force={force:.2f}')
                else:
                    lines.append(f'UNEXPECTED_CONTACT t={t:.3f} {a} <-> {b} [{kind}] depth={depth:.4f}')
        return lines

    def summary_lines(self, step_s=0.01):
        """Cumulative; the scorer keeps the last one per pair, so this can be printed again and again."""
        link = [p for p in self.pairs.values() if p['kind'] != 'tool_world']
        tool = [p for p in self.pairs.values() if p['kind'] == 'tool_world']

        def item(p, with_force):
            s = f'{p["a"]} <-> {p["b"]} ' + ('' if with_force else f'[{p["kind"]}] ')
            s += f'steps={max(1, round(p["active_s"] / step_s))} max_depth={p["depth"]:.4f} m'
            return s + (f' max_force={p["force"]:.2f} N;' if with_force else ';')
        out = []
        if link:
            out.append('UNEXPECTED_CONTACT_SUMMARY ' + ' '.join(item(p, False) for p in link))
        if tool:
            out.append('TOOL_CONTACT_SUMMARY ' + ' '.join(item(p, True) for p in tool))
        return out


def prefix_status(log):
    """'ok' (a robot collision was seen), 'none_seen' (no contact yet) or 'mismatch:<names>' (contacts came from the robot's
    sensors but none carries robot_name: wrong prefix, so every pair is read as two world bodies and dropped)."""
    if log.robot_seen:
        return 'ok'
    return 'mismatch:' + ','.join(sorted(log.foreign)) if log.foreign else 'none_seen'


def missing_topics(gz_topic_list, topics):
    """Sensor topics absent from the output of `gz topic -l` (a contact sensor advertises its topic when it is created, so a
    missing one never bound to its collision)."""
    have = {ln.strip() for ln in gz_topic_list.splitlines()}
    return [t for t in topics if t not in have]


def check_line(injected, live, missing, prefix):
    """Sensor liveness: injected sensors, those whose gz topic exists (live is None when it could not be checked)."""
    return (f'LINK_CONTACT_CHECK injected={injected} live={"unknown" if live is None else live} '
            f'silent_sensors={",".join(missing) if missing else "none"} robot_prefix={prefix}')


CHECK = re.compile(r'LINK_CONTACT_CHECK injected=(\d+) live=(\d+|unknown) silent_sensors=(\S+) robot_prefix=(\S+)')


def header_line(n_sensors, self_collide):
    """First log line: tells the scorer a link contact log exists, and whether robot-robot contacts can be seen."""
    return f'LINK_CONTACT_LOG sensors={n_sensors} self_collide={str(bool(self_collide)).lower()}'


HEADER = re.compile(r'LINK_CONTACT_LOG sensors=(\d+) self_collide=(true|false)')
