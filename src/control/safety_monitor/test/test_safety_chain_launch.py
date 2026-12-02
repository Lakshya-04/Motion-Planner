"""Launch-file tests for the opt-in safety chain wiring. No ROS graph, no MoveIt, no simulator needed.

The manager launch imports MoveIt's config builder at module level, so it is checked by parsing its source;
safety_chain.launch.py is imported and its description evaluated with the launch library.
"""
import ast
import importlib.util
import re
from pathlib import Path

import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

PKG = Path(__file__).resolve().parents[1]
SRC = PKG.parent.parent
YAML = PKG / 'config' / 'safety_chain.yaml'
MANAGER_LAUNCH = SRC / 'manipulation' / 'manipulation_manager' / 'launch' / 'manipulation_manager.launch.py'


def _load_launch():
    spec = importlib.util.spec_from_file_location('safety_chain_launch', PKG / 'launch' / 'safety_chain.launch.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _params():
    return yaml.safe_load(YAML.read_text())['safety_chain_node']['ros__parameters']


def _declared_in_node():
    text = (PKG / 'src' / 'safety_chain_node.cpp').read_text()
    return set(re.findall(r'declare_parameter<[^>]+>\(\s*"([^"]+)"', text))


def test_yaml_keys_are_node_parameters():
    declared = _declared_in_node()
    for key in _params():
        if key.startswith('severity.'):
            assert key.split('.', 1)[1] in _load_launch().CAUSES
        else:
            assert key in declared, key


def test_yaml_topics_match_launch_defaults():
    args = _load_launch().ARGS
    for key, value in _params().items():
        if key.endswith('_topic'):
            assert value == args[key][0], key
    assert _params()['wrench_topic'] == '/ft_conditioner/wrench_conditioned'


def test_yaml_limits_and_timeouts_valid():
    p = _params()
    assert p['force_abort_n'] > 0 and p['torque_abort_nm'] > 0  # node refuses to start without thresholds
    assert p['ft_stale_s'] > 0 and p['joint_stale_s'] > 0 and p['rate_hz'] > 0
    assert p['estop_topic'].startswith('/')
    for key, value in p.items():
        if key.startswith('severity.'):
            assert value in ('none', 'hold', 'estop')


def test_launch_description_declares_params_file_and_builds_node():
    mod = _load_launch()
    ld = mod.generate_launch_description()
    assert isinstance(ld, LaunchDescription)
    names = {a.name for a in ld.entities if isinstance(a, DeclareLaunchArgument)}
    assert {'params_file', 'estop_topic', 'force_abort_n', 'use_sim_time'} <= names
    ctx = LaunchContext()
    ctx.launch_configurations['params_file'] = str(YAML)
    for k, v in mod.ARGS.items():
        ctx.launch_configurations[k] = v[0]
    for c in mod.CAUSES:
        ctx.launch_configurations['severity_' + c] = mod.SEVERITY_DEFAULTS[c]
    opaque = [e for e in ld.entities if isinstance(e, OpaqueFunction)][0]
    nodes = opaque.execute(ctx)
    assert len(nodes) == 1 and isinstance(nodes[0], Node)
    # the YAML must be the last parameter source so it overrides the argument defaults
    assert len(nodes[0]._Node__parameters) == 2


def test_manager_launch_safety_chain_is_opt_in():
    tree = ast.parse(MANAGER_LAUNCH.read_text())
    declared = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'DeclareLaunchArgument'
                and node.args and isinstance(node.args[0], ast.Constant)):
            kw = {k.arg: k.value for k in node.keywords}
            declared[node.args[0].value] = ast.literal_eval(kw['default_value'])
    assert declared.get('safety_chain') == 'false'
    text = MANAGER_LAUNCH.read_text()
    assert 'IfCondition(LaunchConfiguration("safety_chain"))' in text
    assert 'safety_chain.launch.py' in text and 'config", "safety_chain.yaml' in text


def test_package_installs_config_and_manager_depends():
    assert 'launch config' in (PKG / 'CMakeLists.txt').read_text()
    manager_xml = (MANAGER_LAUNCH.parents[1] / 'package.xml').read_text()
    assert '<exec_depend>safety_monitor</exec_depend>' in manager_xml
