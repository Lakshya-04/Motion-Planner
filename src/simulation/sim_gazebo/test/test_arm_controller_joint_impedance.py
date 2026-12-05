"""arm_controller:=joint_impedance: description, launch, config and controller-source consistency.

Nothing here starts ROS, Gazebo or the controller. It checks that the xacro option, the launch wiring, controllers.yaml
and the controller's own declared parameters agree. None of it says the controller runs in Gazebo: it has not.
"""
import os
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

xacro = pytest.importorskip('xacro')
ament = pytest.importorskip('ament_index_python.packages')
try:
    ament.get_package_share_directory('mobile_manipulator_description')
    ament.get_package_share_directory('sim_gazebo')
except Exception:  # noqa: BLE001
    pytest.skip('description / sim_gazebo not installed', allow_module_level=True)

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
ROOT = SIM.parents[2]
JI = ROOT / 'src' / 'control' / 'joint_impedance_controller'
DESC = ROOT / 'src' / 'description' / 'mobile_manipulator_description'
sys.path.insert(0, str(DESC))
sys.path.insert(0, str(SIM))

from sim_gazebo import profile as prof  # noqa: E402

LAUNCH = (SIM / 'launch' / 'sim.launch.py').read_text()


def _render(profile_name, **extra):
    profile = prof.load_profile(profile_name)
    doc = xacro.process_file(str(DESC / 'urdf' / 'mobile_manipulator.urdf.xacro'),
                             mappings={**prof.xacro_mappings(profile, 'gazebo'), **extra})
    return profile, doc.toxml()


def _cmd(robot_xml):
    rc = ET.fromstring(robot_xml).find("ros2_control[@name='mobile_manipulator_system']")
    return {j.get('name'): {c.get('name') for c in j.findall('command_interface')} for j in rc.findall('joint')}


def _flatten(d, prefix=''):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from _flatten(v, f'{prefix}{k}.')
        else:
            yield f'{prefix}{k}'


def _declared():
    src = (JI / 'src' / 'joint_impedance_controller.cpp').read_text()
    return set(re.findall(r'declareIfMissing\(\s*n,\s*"([^"]+)"', src))


def _cfg():
    return yaml.safe_load((JI / 'config' / 'joint_impedance_controller.yaml').read_text())


@pytest.mark.parametrize('name', ['generic_6dof_telescopic'])
def test_default_description_has_no_effort_interface(name):
    profile, xml = _render(name)
    for joint, cmds in _cmd(xml).items():
        assert 'effort' not in cmds, joint


@pytest.mark.parametrize('name', ['generic_6dof_telescopic'])
def test_effort_mode_gives_the_arm_joints_effort_only_and_leaves_the_lift(name):
    profile, xml = _render(name, gz_arm_effort='true')
    cmds = _cmd(xml)
    for j in prof.arm_joints(profile):
        assert cmds[j] == {'effort'}, j
    assert profile.lift_joint and cmds[profile.lift_joint] == {'position', 'velocity'}
    # state interfaces the controller reads are still there
    rc = ET.fromstring(xml).find("ros2_control[@name='mobile_manipulator_system']")
    for j in rc.findall('joint'):
        if j.get('name') in prof.arm_joints(profile):
            assert {s.get('name') for s in j.findall('state_interface')} == {'position', 'velocity', 'effort'}


def test_effort_mode_changes_nothing_but_the_arm_command_interfaces():
    _, a = _render('generic_6dof_telescopic')
    _, b = _render('generic_6dof_telescopic', gz_arm_effort='true')
    strip = lambda x: re.sub(r'<command_interface name="[a-z]+"/>', '', x)  # noqa: E731
    assert strip(a) == strip(b)


def test_effort_flag_is_ignored_off_gazebo():
    profile = prof.load_profile('generic_6dof_telescopic')
    doc = xacro.process_file(str(DESC / 'urdf' / 'mobile_manipulator.urdf.xacro'),
                             mappings={**prof.xacro_mappings(profile, 'jtac_mock'), 'gz_arm_effort': 'true'})
    assert 'name="effort"/>' not in re.sub(r'<state_interface name="effort"/>', '', doc.toxml())


def test_launch_selects_effort_description_only_for_joint_impedance():
    assert "arm_sel == 'joint_impedance'" in LAUNCH and "mappings['gz_arm_effort'] = 'true'" in LAUNCH
    m = re.search(r"CONTROLLER_NAMES = (\{.*?\})", LAUNCH, re.S)
    names = eval(m.group(1))  # noqa: S307  (a literal dict from our own file)
    assert names['joint_impedance'] == 'joint_impedance_controller'
    assert names['jtc'] == 'joint_trajectory_controller' and names['cartesian_tracking'] == 'cartesian_tracking_controller'
    assert re.search(r"DeclareLaunchArgument\('arm_controller', default_value=''", LAUNCH)


def test_controller_is_registered_with_the_gazebo_controller_manager():
    text = (SIM / 'config' / 'controllers.yaml').read_text()
    m = re.search(r'joint_impedance_controller:\s*\n\s*type: (\S+)', text)
    assert m
    assert f'name="{m.group(1)}"' in (JI / 'joint_impedance_controller.xml').read_text()


def test_every_yaml_key_is_a_declared_parameter_and_posture_is_off():
    assert list(_cfg()) == ['joint_impedance_controller']
    p = _cfg()['joint_impedance_controller']['ros__parameters']
    assert set(_flatten(p)) <= _declared(), sorted(set(_flatten(p)) - _declared())
    assert p['posture']['enabled'] is False


@pytest.mark.parametrize('name', ['generic_6dof_telescopic'])
def test_overrides_come_from_the_profile_and_the_description(name):
    profile, xml = _render(name, gz_arm_effort='true')
    arm = prof.arm_joints(profile)
    limits = prof.joint_effort_limits(xml, arm)
    assert len(limits) == len(arm) and all(x > 0 for x in limits)
    cfg = prof.joint_impedance_overrides(_cfg(), arm, limits, profile)
    p = cfg['joint_impedance_controller']['ros__parameters']
    assert p['joints'] == arm and p['effort_limits'] == limits
    assert len(p['kp']) == len(p['kd']) == len(arm)
    assert p['bias']['source'] == 'none'
    assert p['kinematics']['base'] == profile.frames['arm_base'] and p['kinematics']['tip'] == profile.frames['flange']
    assert p['posture']['enabled'] is False
    assert set(_flatten(p)) <= _declared()


def test_posture_overrides_are_sized_to_the_arm_when_enabled():
    profile, xml = _render('generic_6dof_telescopic', gz_arm_effort='true')
    arm = prof.arm_joints(profile)
    cfg = _cfg()
    cfg['joint_impedance_controller']['ros__parameters']['posture'].update(enabled=True, kp=[], kd=[], q=[])
    p = prof.joint_impedance_overrides(cfg, arm, prof.joint_effort_limits(xml, arm), profile)
    post = p['joint_impedance_controller']['ros__parameters']['posture']
    assert len(post['kp']) == len(post['kd']) == len(post['q']) == len(arm) == 6
    assert post['q'] == [float(profile.home[j]) for j in arm]


def test_missing_effort_limit_is_an_error_not_a_default():
    with pytest.raises(ValueError):
        prof.joint_effort_limits('<robot><joint name="a"><limit lower="0"/></joint></robot>', ['a'])
    with pytest.raises(ValueError):
        prof.joint_effort_limits('<robot/>', ['a'])
