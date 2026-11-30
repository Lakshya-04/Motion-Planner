"""Base drive controller selection and parameters (no Gazebo, no ROS install needed)."""
import ast
import glob
import os
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from sim_gazebo import base_drive as bd  # noqa: E402

PROFILES = os.path.join(HERE, '..', '..', '..', 'description', 'mobile_manipulator_description', 'config', 'profiles')
LAUNCH = os.path.join(HERE, '..', 'launch', 'sim.launch.py')
GEOM = {'wheel_radius_m': 0.1, 'track_m': 0.4, 'wheelbase_m': 0.3}


def _bases():
    out = {}
    for path in sorted(glob.glob(os.path.join(PROFILES, '*.yaml'))):
        with open(path) as f:
            out[os.path.basename(path)[:-5]] = (yaml.safe_load(f) or {}).get('base') or {}
    return out


def test_every_profile_resolves_or_names_a_reason():
    bases = _bases()
    assert bases
    for name, base in bases.items():
        kind = bd.resolve_kind(base)
        if kind is None:
            assert base['drive_type'] == '4ws', name
            with pytest.raises(bd.BaseDriveError, match='no standard'):
                bd.select({**base, **GEOM})
        else:
            assert kind in bd.KINDS, name


def test_drive_type_mapping():
    assert bd.resolve_kind({'drive_type': 'diff'}) == 'diff_drive'
    assert bd.resolve_kind({'drive_type': 'skid'}) == 'skid_steer'
    assert bd.resolve_kind({'drive_type': 'omni'}) == 'mecanum'
    assert bd.resolve_kind({'drive_type': '4ws'}) is None
    with pytest.raises(bd.BaseDriveError):
        bd.resolve_kind({'drive_type': 'legs'})


def test_modes():
    base = {'drive_type': '4ws', 'modes': ['ackermann', 'crab', 'spin']}
    assert bd.resolve_kind(base, 'ackermann') == 'ackermann'
    assert bd.resolve_kind(base, 'crab') is None
    with pytest.raises(bd.BaseDriveError, match='not in the profile'):
        bd.resolve_kind({'drive_type': 'omni', 'modes': ['omni']}, 'spin')
    with pytest.raises(bd.BaseDriveError, match='unknown'):
        bd.resolve_kind(base, 'moonwalk')


def test_config_yaml_matches_kinds():
    files = {os.path.basename(p) for p in glob.glob(os.path.join(bd.CONFIG_DIR, '*.yaml'))}
    assert files == {v[0] for v in bd.KINDS.values()}
    for kind, (_, ctype, wheels, steers) in bd.KINDS.items():
        p = bd.load_defaults(kind)[bd.CONTROLLER_NAME]['ros__parameters']
        assert p['type'] == ctype
        assert p['enable_odom_tf'] is False        # gz OdometryPublisher owns odom -> base_footprint
        assert wheels and len(set(wheels)) == len(wheels)


def test_diff_and_skid_params():
    kind, ctype, params = bd.select({'drive_type': 'diff', **GEOM}, prefix='')
    p = params[bd.CONTROLLER_NAME]['ros__parameters']
    assert (kind, ctype) == ('diff_drive', 'diff_drive_controller/DiffDriveController')
    assert p['left_wheel_names'] == ['l_wheel_joint'] and p['right_wheel_names'] == ['r_wheel_joint']
    assert p['wheel_separation'] == 0.4 and p['wheel_radius'] == 0.1
    kind, _, params = bd.select({'drive_type': 'skid', **GEOM})
    p = params[bd.CONTROLLER_NAME]['ros__parameters']
    assert kind == 'skid_steer'
    assert p['left_wheel_names'] == ['fl_wheel_joint', 'rl_wheel_joint']
    assert p['right_wheel_names'] == ['fr_wheel_joint', 'rr_wheel_joint']


def test_prefix_applies_to_joint_names():
    _, _, params = bd.select({'drive_type': 'skid', **GEOM}, prefix='b_')
    assert params[bd.CONTROLLER_NAME]['ros__parameters']['left_wheel_names'][0] == 'b_fl_wheel_joint'


def test_mecanum_params():
    _, _, params = bd.select({'drive_type': 'omni', **GEOM})
    p = params[bd.CONTROLLER_NAME]['ros__parameters']
    assert p['front_left_wheel_command_joint_name'] == 'fl_wheel_joint'
    assert p['rear_right_wheel_command_joint_name'] == 'rr_wheel_joint'
    assert p['kinematics']['wheels_radius'] == 0.1
    assert p['kinematics']['sum_of_robot_center_projection_on_X_Y_axis'] == pytest.approx(0.35)


def test_ackermann_params_by_mode():
    _, ctype, params = bd.select({'drive_type': '4ws', **GEOM}, mode='ackermann')
    p = params[bd.CONTROLLER_NAME]['ros__parameters']
    assert ctype.startswith('ackermann_steering_controller/')
    assert p['front_wheels_names'] == ['fl_steer_joint', 'fr_steer_joint']
    assert p['rear_wheels_names'] == ['rl_wheel_joint', 'rr_wheel_joint']
    assert p['wheelbase'] == 0.3


def test_missing_geometry_is_named():
    with pytest.raises(bd.BaseDriveError, match='wheel_radius_m'):
        bd.select({'drive_type': 'diff', 'name': 'x', 'wheel_radius_m': None, 'track_m': 0.4})


def test_defaults_are_not_mutated():
    bd.select({'drive_type': 'diff', **GEOM})
    assert 'left_wheel_names' not in bd.load_defaults('diff_drive')[bd.CONTROLLER_NAME]['ros__parameters']


def test_missing_actuated_joints():
    urdf = ('<robot><joint name="l_wheel_joint" type="continuous"/>'
            '<joint name="r_wheel_joint" type="fixed"/></robot>')
    ET.fromstring(urdf)
    assert bd.missing_actuated_joints(urdf, 'diff_drive') == ['r_wheel_joint']


def test_missing_actuated_joints_ignores_ros2_control_joint_entries():
    urdf = ('<robot><joint name="l_wheel_joint" type="fixed"/><joint name="r_wheel_joint" type="continuous"/>'
            '<ros2_control name="s" type="system"><joint name="l_wheel_joint"/></ros2_control></robot>')
    assert bd.missing_actuated_joints(urdf, 'diff_drive') == ['l_wheel_joint']


def test_actuated_wheels_arg():
    assert bd.actuated_wheels_arg('diff_drive') == bd.actuated_wheels_arg('mecanum') == 'true'
    assert bd.actuated_wheels_arg('ackermann') == 'steering'


def test_launch_declares_and_uses_the_arguments():
    with open(LAUNCH) as f:
        src = f.read()
    tree = ast.parse(src)
    declared = {n.args[0].value for n in ast.walk(tree)
                if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'DeclareLaunchArgument'}
    assert {'base_controller', 'base_drive_mode'} <= declared
    assert "lc('base_controller')" in src and 'base_drive.select' in src
    assert "mappings['actuated_wheels']" in src
    assert os.path.isdir(bd.CONFIG_DIR)
