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


def _box():
    return '<collision><geometry><box size="1 1 1"/></geometry></collision>'


INERT = '<inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'

# the shape of the real description: world -> massless base_footprint -> base_link (+ skid, lift mount chain, a two-deep
# chain of fixed links, an F/T sensor joint that gazebo_tags.xacro preserves)
CHAIN = f"""<robot name="r">
  <link name="world"/>
  <link name="base_footprint"/>
  <link name="base_link">{INERT}{_box()}</link>
  <link name="base_skid_link">{INERT}{_box()}</link>
  <link name="lift_mount_link">{INERT}{_box()}</link>
  <link name="lift_cover_link">{INERT}{_box()}</link>
  <link name="arm_link">{INERT}{_box()}</link>
  <link name="flange_link">{INERT}</link>
  <link name="ft_sensor_link">{INERT}{_box()}</link>
  <link name="tool_mount_link">{INERT}{_box()}</link>
  <joint name="sim_world_joint" type="fixed"><parent link="world"/><child link="base_footprint"/></joint>
  <joint name="base_footprint_joint" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>
  <joint name="base_skid_joint" type="fixed"><parent link="base_footprint"/><child link="base_skid_link"/></joint>
  <joint name="lift_mount_joint" type="fixed"><parent link="base_link"/><child link="lift_mount_link"/></joint>
  <joint name="lift_cover_joint" type="fixed"><parent link="lift_mount_link"/><child link="lift_cover_link"/></joint>
  <joint name="arm_joint" type="revolute"><parent link="lift_cover_link"/><child link="arm_link"/></joint>
  <joint name="flange_joint" type="fixed"><parent link="arm_link"/><child link="flange_link"/></joint>
  <joint name="ft_sensor_joint" type="fixed"><parent link="flange_link"/><child link="ft_sensor_link"/></joint>
  <joint name="tool_mount_joint" type="fixed"><parent link="ft_sensor_link"/><child link="tool_mount_link"/></joint>
  <gazebo reference="ft_sensor_joint"><preserveFixedJoint>true</preserveFixedJoint>
    <disableFixedJointLumping>true</disableFixedJointLumping></gazebo>
  <gazebo reference="tool_mount_joint"><preserveFixedJoint>true</preserveFixedJoint>
    <disableFixedJointLumping>true</disableFixedJointLumping></gazebo>
</robot>"""

# what sdformat names them: children first, so a lump chain accumulates through each lump
EXPECTED = {
    'base_link': ('base_footprint', 'base_footprint_fixed_joint_lump__base_link_collision'),
    'base_skid_link': ('base_footprint', 'base_footprint_fixed_joint_lump__base_skid_link_collision'),
    'lift_mount_link': ('base_footprint', 'base_footprint_fixed_joint_lump__base_link_fixed_joint_lump__lift_mount_link_collision'),
    'lift_cover_link': ('base_footprint', 'base_footprint_fixed_joint_lump__base_link_fixed_joint_lump__lift_mount_link_'
                                          'fixed_joint_lump__lift_cover_link_collision'),
    'arm_link': ('arm_link', 'arm_link_collision'),
    'ft_sensor_link': ('ft_sensor_link', 'ft_sensor_link_collision'),
    'tool_mount_link': ('tool_mount_link', 'tool_mount_link_collision'),
}


def _check_chain(urdf_text):
    out, sensors = lc.inject_contact_sensors(urdf_text)
    root = ET.fromstring(out)
    assert {s['link']: (s['on'], s['collision']) for s in sensors}.keys() >= {'base_link', 'arm_link'}
    return root, sensors


def test_lumping_is_left_alone_and_sensors_get_the_lumped_names():
    before = ET.fromstring(CHAIN)
    root, sensors = _check_chain(CHAIN)
    # no preserve/disable tag was added anywhere: the same joints carry them as before
    tagged = lambda r: sorted(g.get('reference') for g in r.findall('gazebo') if g.find('preserveFixedJoint') is not None)  # noqa: E731
    assert tagged(root) == tagged(before) == ['ft_sensor_joint', 'tool_mount_joint']
    got = {s['link']: (s['on'], s['collision']) for s in sensors}
    assert got == EXPECTED
    # the sensor sits on the surviving link and names a collision that link has after lumping (a massless child is never
    # preserved: base_footprint has no inertial and keeps its fixed children lumped)
    for g in root.findall('gazebo'):
        sens = g.find('sensor')
        if sens is not None:
            assert g.get('reference') in {on for on, _ in EXPECTED.values()}
            assert sens.find('contact/collision').text in {n for _, n in EXPECTED.values()}


def test_no_preserve_tag_is_added_on_a_joint_whose_child_has_no_inertial():
    massless = CHAIN.replace('<link name="base_skid_link">' + INERT, '<link name="base_skid_link">')
    root, _ = _check_chain(massless)
    inertial = {l.get('name') for l in root.findall('link') if l.find('inertial') is not None}
    for g in root.findall('gazebo'):
        if g.find('preserveFixedJoint') is not None:
            j = next(j for j in root.findall('joint') if j.get('name') == g.get('reference'))
            assert j.find('child').get('link') in inertial


def test_lumped_labels_name_the_link_the_collision_came_from():
    assert lc.parse_collision('r::base_footprint::' + EXPECTED['lift_cover_link'][1], 'r') == (True, 'lift_cover_link')
    assert lc.parse_collision('r::base_footprint::' + EXPECTED['base_link'][1], 'r') == (True, 'base_link')
    assert lc.parse_collision('r::arm_link::arm_link_collision', 'r') == (True, 'arm_link')


def test_real_description_sensors_resolve_to_predicted_names():
    """The ur10e_telescopic description rendered for gazebo (CI, where xacro and the packages are installed)."""
    xacro = pytest.importorskip('xacro')
    ament = pytest.importorskip('ament_index_python.packages')
    try:
        desc = ament.get_package_share_directory('mobile_manipulator_description')
        ament.get_package_share_directory('sim_gazebo')
    except Exception:  # noqa: BLE001
        pytest.skip('description / sim_gazebo not installed')
    from sim_gazebo import profile as prof
    profile = prof.load_profile('ur10e_telescopic')
    urdf = xacro.process_file(os.path.join(desc, 'urdf', 'mobile_manipulator.urdf.xacro'),
                              mappings=prof.xacro_mappings(profile, 'gazebo')).toxml()
    out, sensors = lc.inject_contact_sensors(urdf)
    root = ET.fromstring(out)
    assert sensors
    links = {l.get('name'): l for l in root.findall('link')}
    inertial = {n for n, l in links.items() if l.find('inertial') is not None}
    for g in root.findall('gazebo'):   # nothing new is preserved on a massless child
        if g.find('preserveFixedJoint') is not None:
            j = next(j for j in root.findall('joint') if j.get('name') == g.get('reference'))
            assert j.find('child').get('link') in inertial
    names = [s['collision'] for s in sensors]
    assert len(names) == len(set(names))
    for s in sensors:
        assert s['on'] in links and (s['on'] == s['link'] or s['collision'].startswith(s['on'] + lc.LUMP))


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
