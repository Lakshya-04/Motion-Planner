"""`actuated_wheels:=true|steering` turns the base wheels into joints; the default leaves them fixed.

Per controller kind of sim_gazebo's base_drive.py the joint names must be the ones the controller yamls expect.
Host only: xacro expansion plus URDF parsing (check_urdf when installed); no simulator.
"""
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import pytest
import xacro

PKG = pathlib.Path(__file__).resolve().parents[1]
NAME = 'mobile_manipulator_description'
SIM_GAZEBO = PKG.parents[1] / 'simulation' / 'sim_gazebo'

# (base, actuated_wheels, base_drive kind)
CASES = [('mir100', 'true', 'diff_drive'), ('turtlebot3_burger', 'true', 'diff_drive'),
         ('scout_mini', 'true', 'skid_steer'), ('husky', 'true', 'skid_steer'),
         ('mpo_500', 'true', 'mecanum'), ('dingo_o', 'true', 'mecanum'),
         ('ranger_mini', 'steering', 'ackermann')]


@pytest.fixture(scope='module', autouse=True)
def ament_prefix():
    tmp = tempfile.TemporaryDirectory()
    root = pathlib.Path(tmp.name)
    (root / 'share').mkdir()
    (root / 'share' / NAME).symlink_to(PKG)
    idx = root / 'share' / 'ament_index' / 'resource_index' / 'packages'
    idx.mkdir(parents=True)
    (idx / NAME).touch()
    old = os.environ.get('AMENT_PREFIX_PATH', '')
    os.environ['AMENT_PREFIX_PATH'] = f'{root}:{old}' if old else str(root)
    yield
    os.environ['AMENT_PREFIX_PATH'] = old
    tmp.cleanup()


def _xml(base, actuated, hardware='mock'):
    m = {'base': base, 'arm': 'generic_6dof', 'hardware': hardware}
    if actuated:
        m['actuated_wheels'] = actuated
    return xacro.process_file(str(PKG / 'urdf' / 'mobile_manipulator.urdf.xacro'), mappings=m).toxml()



def _urdf_joints(xml):
    return {j.get('name'): j.get('type') for j in ET.fromstring(xml).findall('joint')}


def _base_drive():
    sys.path.insert(0, str(SIM_GAZEBO))
    pytest.importorskip('yaml')
    from sim_gazebo import base_drive
    return base_drive


@pytest.mark.parametrize('base', [c[0] for c in CASES] + ['generic_base'])
def test_default_is_unchanged_fixed_wheels(base):
    xml = _xml(base, None)
    explicit = _xml(base, 'false')
    assert xml == explicit
    j = _urdf_joints(xml)
    assert not [n for n, t in j.items() if n.endswith(('_wheel_joint', '_steer_joint')) and t != 'fixed']
    assert not [n for n in j if n.endswith('_steer_joint')]


@pytest.mark.parametrize('base,actuated,kind', CASES)
def test_joints_match_what_the_controller_expects(base, actuated, kind):
    bd = _base_drive()
    j = _urdf_joints(_xml(base, actuated))
    wheels, steers = bd.required_joints(kind)
    assert bd.missing_actuated_joints(_xml(base, actuated), kind) == []
    for w in wheels:
        assert j[w] == 'continuous'
    for s in steers:
        assert j[s] == 'revolute'
    assert bd.actuated_wheels_arg(kind) == actuated
    extra = {n for n, t in j.items() if t in ('continuous', 'revolute') and n.endswith(('_wheel_joint', '_steer_joint'))}
    if kind == 'ackermann':
        assert extra == set(wheels) | set(steers) | {'fl_wheel_joint', 'fr_wheel_joint'}
    else:
        assert extra == set(wheels)


def test_wrong_layout_is_reported_not_silently_accepted():
    bd = _base_drive()
    assert bd.missing_actuated_joints(_xml('mir100', 'true'), 'skid_steer') == [
        'fl_wheel_joint', 'rl_wheel_joint', 'fr_wheel_joint', 'rr_wheel_joint']


def test_steered_front_wheel_hangs_off_the_steer_link():
    robot = ET.fromstring(_xml('ranger_mini', 'steering'))
    joints = {j.get('name'): j for j in robot.findall('joint')}
    assert joints['fl_steer_joint'].find('parent').get('link') == 'base_link'
    assert joints['fl_steer_joint'].find('child').get('link') == 'fl_steer_link'
    assert joints['fl_wheel_joint'].find('parent').get('link') == 'fl_steer_link'
    assert joints['fl_wheel_joint'].find('axis').get('xyz') == '0 1 0'
    assert joints['rl_wheel_joint'].find('parent').get('link') == 'base_link'


@pytest.mark.parametrize('base,actuated,kind', CASES)
def test_ros2_control_interfaces(base, actuated, kind):
    bd = _base_drive()
    robot = ET.fromstring(_xml(base, actuated, 'jtac_mock'))
    rc = robot.find("ros2_control[@name='mobile_manipulator_system']")
    by = {j.get('name'): j for j in rc.findall('joint')}
    wheels, steers = bd.required_joints(kind)
    for w in wheels:
        assert [c.get('name') for c in by[w].findall('command_interface')] == ['velocity']
        assert {s.get('name') for s in by[w].findall('state_interface')} == {'position', 'velocity'}
    for s in steers:
        assert [c.get('name') for c in by[s].findall('command_interface')] == ['position']
    # every ros2_control base joint exists in the URDF as a non-fixed joint
    urdf = _urdf_joints(_xml(base, actuated, 'jtac_mock'))
    for n in by:
        if n.endswith(('_wheel_joint', '_steer_joint')):
            assert urdf[n] in ('continuous', 'revolute')


def test_no_base_interfaces_by_default():
    rc = ET.fromstring(_xml('mpo_500', None, 'jtac_mock')).find("ros2_control[@name='mobile_manipulator_system']")
    assert not [j for j in rc.findall('joint') if j.get('name').endswith(('_wheel_joint', '_steer_joint'))]


@pytest.mark.skipif(shutil.which('check_urdf') is None, reason='check_urdf not installed')
@pytest.mark.parametrize('base,actuated,kind', CASES)
def test_check_urdf_accepts_it(base, actuated, kind, tmp_path):
    f = tmp_path / 'r.urdf'
    f.write_text(_xml(base, actuated))
    r = subprocess.run(['check_urdf', str(f)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
