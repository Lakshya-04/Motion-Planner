"""link_contacts: sensor injection and contact classification (no ROS, no Gazebo)."""
import os
import sys
import xml.etree.ElementTree as ET
from types import SimpleNamespace as NS

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'sim_mujoco'))

from sim_gazebo import link_contacts as lc  # noqa: E402
from sim_mujoco import collision_score as cs  # noqa: E402

URDF = """<robot name="r">
  <link name="base_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
  <link name="arm_link">
    <collision><geometry><box size="1 1 1"/></geometry></collision>
    <collision name="arm_extra"><geometry><box size="1 1 1"/></geometry></collision>
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
  <link name="tool_tip_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
  <link name="empty_link"/>
</robot>"""


def _v(x=0.0, y=0.0, z=0.0):
    return NS(x=x, y=y, z=z)


def contact(c1, c2, depth=0.001, force=(0, 0, 5.0)):
    return NS(collision1=NS(name=c1), collision2=NS(name=c2), depths=[depth],
              wrenches=[NS(body_1_wrench=NS(force=_v(*force)), body_2_wrench=NS(force=_v()))])


def msg(*cs_):
    return NS(contacts=list(cs_))


def test_every_collision_gets_a_sensor_and_the_tool_is_skipped():
    out, sensors = lc.inject_contact_sensors(URDF)
    assert [(s['link'], s['collision']) for s in sensors] == [
        ('base_link', 'base_link_collision'), ('arm_link', 'arm_link_collision'), ('arm_link', 'arm_extra'),
        ('arm_link', 'arm_link_collision_2')]
    root = ET.fromstring(out)
    gz = root.findall('gazebo')
    assert len(gz) == 4 and {g.get('reference') for g in gz} == {'base_link', 'arm_link'}
    sens = gz[2].find('sensor')
    assert sens.get('type') == 'contact' and sens.find('update_rate').text == '100'
    assert sens.find('contact/collision').text == 'arm_extra' and sens.find('contact/topic').text == '/link_contacts/arm_link_1'
    assert len({g.find('sensor').get('name') for g in gz}) == 4
    assert len(lc.bridge_args(sensors)) == 4 and lc.bridge_args(sensors)[0].endswith('Contacts[gz.msgs.Contacts')
    assert root.find('gazebo/self_collide') is None


def test_self_collide_is_a_model_level_element_only_on_request():
    out, _ = lc.inject_contact_sensors(URDF, self_collide=True)
    sc = [g for g in ET.fromstring(out).findall('gazebo') if g.find('self_collide') is not None]
    assert len(sc) == 1 and sc[0].get('reference') is None


def test_parse_collision_names():
    assert lc.parse_collision('r::arm_link::arm_link_collision', 'r') == (True, 'arm_link')
    assert lc.parse_collision('wall_0::link::collision', 'r') == (False, 'wall_0')
    assert lc.parse_collision('ground::link::collision', 'r') == (False, 'ground')


def test_link_against_world_is_link_world_and_one_line_per_onset():
    log = lc.LinkContactLog('r')
    m = msg(contact('r::arm_link::c', 'obstacle_1::link::collision', 0.002, (0, 3, 4)))
    out = log.feed(m, 10.0, 10.0)
    assert out == ['UNEXPECTED_CONTACT t=10.000 arm_link <-> obstacle_1 [link_world] depth=0.0020']
    assert log.feed(m, 10.05, 10.05) == [] and log.feed(m, 10.1, 10.1) == []   # same onset
    assert len(log.feed(m, 12.0, 12.0)) == 1                                   # new onset after the gap
    assert log.pairs['arm_link <-> obstacle_1']['onsets'] == 2
    assert log.pairs['arm_link <-> obstacle_1']['force'] == pytest.approx(5.0)


def test_robot_pair_is_self_and_both_sensors_count_once():
    log = lc.LinkContactLog('r')
    a = msg(contact('r::arm_link::c', 'r::base_link::c'))
    b = msg(contact('r::base_link::c', 'r::arm_link::c'))
    assert len(log.feed(a, 5.0)) == 1
    assert log.feed(b, 5.003) == []
    p = log.pairs['arm_link <-> base_link']
    assert p['kind'] == 'self' and p['active_s'] == pytest.approx(0.01)


def test_two_world_bodies_and_designed_contacts_are_not_logged():
    log = lc.LinkContactLog('r', ignore=['base_skid_link|ground', '*wheel*|ground'])
    assert log.feed(msg(contact('wall_0::l::c', 'ground::l::c')), 1.0) == []
    assert log.feed(msg(contact('r::base_skid_link::c', 'ground::l::c')), 1.0) == []
    assert log.feed(msg(contact('ground::l::c', 'r::front_wheel_link::c')), 1.0) == []
    assert len(log.feed(msg(contact('r::base_link::c', 'ground::l::c')), 1.0)) == 1


def test_tool_pad_against_world_is_a_tool_contact_and_against_a_link_is_self():
    log = lc.LinkContactLog('r')
    t = log.feed(msg(contact('r::tool_tip_link::c', 'wall_0::link::collision', 0.0005, (0, 0, 9.0))), 3.0)
    assert t == ['TOOL_CONTACT t=3.000 tool_tip_link <-> wall_0 depth=0.0005 force=9.00']
    s = log.feed(msg(contact('r::tool_tip_link::c', 'r::arm_link::c')), 4.0)
    assert s[0].endswith('[self] depth=0.0010')


def test_lines_round_trip_through_the_scorer():
    log = lc.LinkContactLog('r')
    lines = [lc.header_line(31, True)]
    for t in (10.0, 10.05, 10.1):
        lines += log.feed(msg(contact('r::arm_link::c', 'r::lift_link::c', 0.003)), t, t)
        lines += log.feed(msg(contact('r::tool_tip_link::c', 'obstacle_0::l::c', 0.001, (0, 0, 12))), t, t)
        lines += log.feed(msg(contact('r::tool_tip_link::c', 'wall_0::l::c', 0.001, (0, 0, 9))), t, t)
    lines += log.summary_lines()
    raw = ['[1700000000.5] [x] ' + ln for ln in lines]
    mgr = ['[mm] [INFO] [1700000020.000000000] [manipulation_manager]: segment_exec id=0 label=wall_column_4_contact '
           'outcome=completed mode=cartesian planner=ompl wp=[0,0] attempted=1 completed=1 ratio=1 reason=none stage=none '
           'planning_ms=1 execution_ms=30000 fallback=false']
    res = cs.score(mgr, raw, target_regex='^wall_0')
    by = {e['pair']: e for e in res['events']}
    assert set(by) == {'arm_link <-> lift_link', 'obstacle_0 <-> tool_tip_link'}   # the target wall_0 is allowed
    assert by['arm_link <-> lift_link']['type'] == 'self' and by['arm_link <-> lift_link']['depth_m'] == pytest.approx(0.003)
    assert by['arm_link <-> lift_link']['duration_s'] == pytest.approx(0.11, abs=0.011)
    assert by['obstacle_0 <-> tool_tip_link']['force_n'] == pytest.approx(12.0)
    assert not any('no arm-link contact log' in n for n in res['notes'])


def test_header_line_parses():
    m = lc.HEADER.search(lc.header_line(31, False))
    assert m and m.group(1) == '31' and m.group(2) == 'false'


LUMPED = """<robot name="r">
  <link name="base_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
  <link name="mid_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
  <link name="bare_link"/>
  <link name="kept_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
  <joint name="j_mid" type="fixed"><parent link="base_link"/><child link="mid_link"/></joint>
  <joint name="j_bare" type="fixed"><parent link="base_link"/><child link="bare_link"/></joint>
  <joint name="j_kept" type="fixed"><parent link="base_link"/><child link="kept_link"/></joint>
  <joint name="j_rev" type="revolute"><parent link="mid_link"/><child link="base_link"/></joint>
  <gazebo reference="j_kept"><preserveFixedJoint>true</preserveFixedJoint>
    <disableFixedJointLumping>true</disableFixedJointLumping></gazebo>
</robot>"""


def test_fixed_joints_of_links_with_collisions_are_preserved_so_names_do_not_change():
    out, _ = lc.inject_contact_sensors(LUMPED)
    pres = [g.get('reference') for g in ET.fromstring(out).findall('gazebo')
            if g.find('preserveFixedJoint') is not None]
    assert sorted(pres) == ['j_kept', 'j_mid']   # not j_bare (no collision), j_rev (not fixed); j_kept is not doubled


def test_missing_topics_and_check_line():
    listing = '/clock\n/link_contacts/base_link\n/tool_contact/contacts\n'
    miss = lc.missing_topics(listing, ['/link_contacts/base_link', '/link_contacts/arm_link'])
    assert miss == ['/link_contacts/arm_link']
    m = lc.CHECK.search(lc.check_line(2, 1, miss, 'ok'))
    assert m.groups() == ('2', '1', '/link_contacts/arm_link', 'ok')
    assert lc.CHECK.search(lc.check_line(2, None, [], 'none_seen')).group(2) == 'unknown'


def test_prefix_mismatch_is_detected_and_ok_once_a_robot_collision_is_seen():
    log = lc.LinkContactLog('r')
    assert lc.prefix_status(log) == 'none_seen'
    assert log.feed(msg(contact('robotX::arm_link::c', 'wall_0::l::c')), 1.0) == []   # nothing carries 'r'
    assert lc.prefix_status(log).startswith('mismatch:robotX')
    log.feed(msg(contact('r::arm_link::c', 'wall_0::l::c')), 2.0)
    assert lc.prefix_status(log) == 'ok'
