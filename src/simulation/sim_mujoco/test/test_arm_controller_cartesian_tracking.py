"""arm_controller:=cartesian_tracking: launch, config and pass-script consistency, read from the sources.

Nothing here starts ROS, a simulator or the controller; it checks that the names, parameters and profile values the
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

from sim_mujoco.generate import cartesian_tracking_overrides  # noqa: E402
from sim_mujoco.generate import trajectory_reference_bridge_overrides as BRIDGE_OVERRIDES  # noqa: E402

LAUNCH = (SIM / 'launch' / 'sim_mujoco.launch.py').read_text()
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


def _profile(name):
    from mobile_manipulator_description.profile import load_profile
    return load_profile(name)


def test_every_yaml_key_is_a_declared_parameter():
    keys = set(_flatten(_cfg()['cartesian_tracking_controller']['ros__parameters']))
    assert keys, 'no keys parsed'
    assert keys <= _declared(), sorted(keys - _declared())


def test_yaml_root_key_is_the_name_the_launch_spawns():
    assert list(_cfg()) == ['cartesian_tracking_controller']
    m = re.search(r"CT_CONTROLLER_NAME = '([^']+)'", LAUNCH)
    assert m and m.group(1) == 'cartesian_tracking_controller'


def test_controller_type_matches_the_plugin_description():
    m = re.search(r"CT_CONTROLLER_NAME: \{'type': '([^']+)'\}", LAUNCH)
    xml = (CT / 'cartesian_tracking_controller.xml').read_text()
    assert m and f'name="{m.group(1)}"' in xml


@pytest.mark.parametrize('name', ['ur10e_telescopic', 'xarm7_telescopic'])
def test_overrides_come_from_the_profile(name):
    prof = _profile(name)
    raw = yaml.safe_load((DESC / 'config' / 'profiles' / f'{name}.yaml').read_text())
    joints = list(prof.joints)
    cfg = cartesian_tracking_overrides(_cfg(), joints, raw['frames'], raw['robot'].get('xacro_args', {}))
    p = cfg['cartesian_tracking_controller']['ros__parameters']
    assert p['joints'] == joints
    assert p['kinematics']['base'] == raw['frames']['base']
    assert p['kinematics']['tip'] == raw['frames']['flange'] != raw['frames']['tcp']
    assert len(p['tool']['xyz']) == 3 and len(p['tool']['rpy']) == 3
    assert set(_flatten(cfg['cartesian_tracking_controller']['ros__parameters'])) <= _declared()


def test_flange_to_tcp_offset_is_the_xacro_tcp_xyz():
    base = cartesian_tracking_overrides(_cfg(), ['a'], {}, {'tcp_xyz': '0.1 0 0.2', 'tcp_rpy': '0 0 1.5'})
    p = base['cartesian_tracking_controller']['ros__parameters']
    assert p['tool'] == {'xyz': [0.1, 0.0, 0.2], 'rpy': [0.0, 0.0, 1.5]}


def test_launch_argument_defaults_to_off():
    tree = ast.parse(LAUNCH)
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'DeclareLaunchArgument'
                and node.args and getattr(node.args[0], 'value', None) == 'arm_controller'):
            kw = {k.arg: ast.literal_eval(k.value) for k in node.keywords if k.arg == 'default_value'}
            assert kw['default_value'] == ''
            return
    pytest.fail('arm_controller launch argument not declared')


def test_launch_keeps_the_old_paths_when_off():
    assert "arm_controller = arg('arm_controller') or arg('controller')" in LAUNCH
    assert "CONTROLLER_NAME = 'combined_arm_lift_controller'" in LAUNCH


def _run_case(env_value):
    """Source only the case block of the script and print what it sets."""
    text = SCRIPT.read_text()
    m = re.search(r'^case "\$\{MULTI_STAND_ARM_CONTROLLER.*?^esac\n', text, re.S | re.M)
    assert m
    env = {'PATH': '/usr/bin:/bin'}
    if env_value is not None:
        env['MULTI_STAND_ARM_CONTROLLER'] = env_value
    return subprocess.run(['bash', '-c', m.group(0) + 'echo "[$ARM_LAUNCH_ARGS][$ARM_CTL_NAME][$ARM_FOLLOW_LINE]"'],
                          env=env, capture_output=True, text=True)


def test_pass_script_default_is_unchanged():
    r = _run_case(None)
    assert r.stdout.strip() == '[][combined_arm_lift_controller][]'
    assert _run_case('jtac').stdout.strip() == r.stdout.strip()


def test_pass_script_cartesian_tracking_points_the_manager_at_the_bridge():
    assert _run_case('cartesian_tracking').stdout.strip() == (
        '[arm_controller:=cartesian_tracking][trajectory_reference_bridge][]')


def test_pass_script_rejects_an_unknown_controller():
    assert _run_case('nonsense').returncode == 2


def test_pass_script_default_manager_yaml_has_no_extra_lines():
    text = SCRIPT.read_text()
    assert '${ARM_FOLLOW_LINE:+' in text and '${ARM_LAUNCH_ARGS:+' in text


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
