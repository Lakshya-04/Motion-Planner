"""arm_controller:=cartesian_tracking: launch, config and pass-script consistency, read from the sources.

Nothing here starts ROS, Gazebo or the controller; it checks that the names, parameters and profile values the
launch file and the pass script rely on agree with cartesian_tracking_controller's own sources.
"""
import ast
import pathlib
import re
import subprocess
import sys

import pytest
import yaml

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
ROOT = SIM.parents[2]
CT = ROOT / 'src' / 'control' / 'cartesian_tracking_controller'
DESC = ROOT / 'src' / 'description' / 'mobile_manipulator_description'
sys.path.insert(0, str(DESC))
sys.path.insert(0, str(SIM))

from sim_gazebo import profile as prof  # noqa: E402
BRIDGE_OVERRIDES = prof.trajectory_reference_bridge_overrides

LAUNCH = (SIM / 'launch' / 'sim.launch.py').read_text()
SCRIPT = SIM / 'scripts' / 'run_multi_stand_pass.sh'


def _flatten(d, prefix=''):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from _flatten(v, f'{prefix}{k}.')
        else:
            yield f'{prefix}{k}'


def _declared():
    src = (CT / 'src' / 'cartesian_tracking_controller.cpp').read_text()
    return set(re.findall(r'declareIfMissing\(\s*n,\s*"([^"]+)"', src))


def _cfg():
    return yaml.safe_load((CT / 'config' / 'cartesian_tracking_controller.yaml').read_text())


def test_every_yaml_key_is_a_declared_parameter():
    keys = set(_flatten(_cfg()['cartesian_tracking_controller']['ros__parameters']))
    assert keys and keys <= _declared(), sorted(keys - _declared())


def test_spawned_name_is_the_yaml_root_and_the_name_map_keeps_the_old_entries():
    assert list(_cfg()) == ['cartesian_tracking_controller']
    m = re.search(r'CONTROLLER_NAMES = (\{.*?\})', LAUNCH, re.S)
    names = ast.literal_eval(m.group(1))
    assert names['cartesian_tracking'] == 'cartesian_tracking_controller'
    assert names['jtc'] == 'joint_trajectory_controller' and names['jtac'] == 'combined_arm_lift_controller'


def test_controller_is_registered_with_the_gazebo_controller_manager():
    # the gz plugin owns the controller_manager and loads config/controllers.yaml; the spawner needs a type there
    ctl = yaml.safe_load((SIM / 'config' / 'controllers.yaml').read_text())['controller_manager']['ros__parameters']
    m = re.search(r"cartesian_tracking_controller:\s*\n\s*type: (\S+)", (SIM / 'config' / 'controllers.yaml').read_text())
    assert m, 'cartesian_tracking_controller is not declared in controllers.yaml'
    assert f'name="{m.group(1)}"' in (CT / 'cartesian_tracking_controller.xml').read_text()
    assert 'update_rate' in ctl


@pytest.mark.parametrize('name', ['ur10e_telescopic', 'xarm7_telescopic'])
def test_overrides_come_from_the_profile(name):
    profile = prof.load_profile(name)
    joints = prof.controlled_joints(profile)
    cfg = prof.cartesian_tracking_overrides(_cfg(), joints, profile)
    p = cfg['cartesian_tracking_controller']['ros__parameters']
    assert p['joints'] == joints
    assert p['kinematics']['base'] == profile.frames['base']
    assert p['kinematics']['tip'] == profile.frames['flange'] != profile.frames['tcp']
    assert p['tool']['xyz'] == [float(v) for v in profile.xacro_mappings()['tcp_xyz'].split()]
    assert set(_flatten(p)) <= _declared()


def test_launch_argument_defaults_to_off_and_old_path_is_kept():
    for node in ast.walk(ast.parse(LAUNCH)):
        if (isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'DeclareLaunchArgument'
                and node.args and getattr(node.args[0], 'value', None) == 'arm_controller'):
            kw = {k.arg: ast.literal_eval(k.value) for k in node.keywords if k.arg == 'default_value'}
            assert kw['default_value'] == ''
            break
    else:
        pytest.fail('arm_controller launch argument not declared')
    assert "arm = lc('arm_controller') or lc('controller')" in LAUNCH


def _run_case(env_value):
    text = SCRIPT.read_text()
    m = re.search(r'^case "\$\{MULTI_STAND_ARM_CONTROLLER.*?^esac\n', text, re.S | re.M)
    assert m
    env = {'PATH': '/usr/bin:/bin'}
    if env_value is not None:
        env['MULTI_STAND_ARM_CONTROLLER'] = env_value
    return subprocess.run(['bash', '-c', m.group(0) + 'echo "[$ARM_LAUNCH_ARGS][$ARM_CTL_NAME][$ARM_FOLLOW_LINE]"'],
                          env=env, capture_output=True, text=True)


def test_pass_script_default_is_unchanged():
    assert _run_case(None).stdout.strip() == '[][combined_arm_lift_controller][]'


def test_pass_script_cartesian_tracking_points_the_manager_at_the_bridge():
    assert _run_case('cartesian_tracking').stdout.strip() == (
        '[arm_controller:=cartesian_tracking][trajectory_reference_bridge][]')
    assert _run_case('bogus').returncode == 2


def test_launch_starts_the_trajectory_bridge_with_the_controllers_chain():
    bridge = ROOT / 'src' / 'control' / 'trajectory_reference_bridge'
    cfg = yaml.safe_load((bridge / 'config' / 'trajectory_reference_bridge.yaml').read_text())
    assert list(cfg) == ['trajectory_reference_bridge']
    src = (bridge / 'src' / 'trajectory_reference_bridge_node.cpp').read_text()
    declared = set(re.findall(r'declare_parameter<[^>]*>(?:>)?\(\s*"([^"]+)"', src))
    keys = set(_flatten(cfg['trajectory_reference_bridge']['ros__parameters']))
    assert keys <= declared, sorted(keys - declared)
    assert "package='trajectory_reference_bridge'" in LAUNCH
    ct = _cfg()['cartesian_tracking_controller']['ros__parameters']
    out = BRIDGE_OVERRIDES(cfg, ct)['trajectory_reference_bridge']['ros__parameters']
    assert out['joints'] == ct['joints']
    assert out['kinematics']['tip'] == ct['kinematics']['tip']
    assert out['kinematics']['base'] == ct['kinematics']['base']
    assert out['tool'] == {'xyz': ct['tool']['xyz'], 'rpy': ct['tool']['rpy']}


def test_bridge_is_an_exec_dependency():
    assert '<exec_depend>trajectory_reference_bridge</exec_depend>' in (SIM / 'package.xml').read_text()
