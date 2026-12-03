"""effort_actuators mode of the MJCF generator: motor actuators, ctrlrange == forcerange, no hidden PD."""
import pathlib
import xml.etree.ElementTree as ET

import pytest

from sim_mujoco.mjcf_generator import urdf_to_mjcf

try:
    import mujoco
except ImportError:  # the build image has no MuJoCo python package
    mujoco = None
needs_mujoco = pytest.mark.skipif(mujoco is None, reason='mujoco python package not installed')

DATA = pathlib.Path(__file__).parent / 'data'
URDF = DATA / 'test_arm.urdf'
HOME = {'lift_joint': 0.2, 'joint1': 0.1, 'joint2': -0.4}
COMMANDED = ['lift_joint', 'joint1', 'joint2']


def generate(tmp_path, **options):
    return urdf_to_mjcf(URDF.read_text(), tmp_path, urdf_dir=DATA, home=HOME, commanded=COMMANDED, **options)


def compile_model(path):
    """Compile; MuJoCo before 3.2 does not know `maxhullvert`, so retry on a copy without it."""
    try:
        return mujoco.MjModel.from_xml_path(str(path))
    except ValueError as exc:
        if 'maxhullvert' not in str(exc):
            raise
        text = path.read_text().replace(' maxhullvert="64"', '')
        patched = path.with_name('robot_compat.xml')
        patched.write_text(text)
        return mujoco.MjModel.from_xml_path(str(patched))


def floats(text):
    return [float(v) for v in text.split()]


def test_default_is_unchanged_position_actuators(tmp_path):
    root = ET.parse(generate(tmp_path)).getroot()
    acts = root.find('actuator')
    assert [a.tag for a in acts] == ['position'] * 3
    assert root.find("custom/numeric[@name='sim_mujoco_effort_actuators']") is None


def test_explicit_false_equals_default(tmp_path):
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    a = ET.parse(generate(tmp_path / 'a')).getroot()
    b = ET.parse(generate(tmp_path / 'b', effort_actuators=False)).getroot()
    assert ET.tostring(a) == ET.tostring(b)


def test_effort_mode_emits_motors_with_matching_ranges(tmp_path):
    root = ET.parse(generate(tmp_path, effort_actuators=True)).getroot()
    acts = list(root.find('actuator'))
    assert [a.get('joint') for a in acts] == COMMANDED
    efforts = {}
    urdf_root = ET.fromstring(URDF.read_text())
    for j in urdf_root.iter('joint'):
        lim = j.find('limit')
        if j.get('name') in COMMANDED and lim is not None:
            efforts[j.get('name')] = float(lim.get('effort'))
    for a in acts:
        assert a.tag == 'motor'
        assert a.get('ctrlrange') == a.get('forcerange')           # the saturation trap
        lo, hi = floats(a.get('ctrlrange'))
        assert lo == -hi and hi > 0
        assert hi == pytest.approx(efforts[a.get('joint')])
        assert a.get('ctrllimited') == 'true' and a.get('forcelimited') == 'true'
        # none of the position / affine attributes that carry a hidden PD term
        for attr in ('kp', 'kv', 'biastype', 'biasprm', 'gainprm'):
            assert a.get(attr) is None
    assert root.find("custom/numeric[@name='sim_mujoco_effort_actuators']").get('data') == '1'


def test_effort_mode_leaves_base_actuators_as_position(tmp_path):
    base = dict(drive='omni', max_linear=0.5, max_angular=1.0)
    root = ET.parse(generate(tmp_path, effort_actuators=True, base_motion=base)).getroot()
    tags = [a.tag for a in root.find('actuator')]
    assert tags == ['motor'] * 3 + ['position'] * 3


@needs_mujoco
def test_compiled_motor_has_no_bias_and_the_ranges_agree(tmp_path):
    m = compile_model(generate(tmp_path, effort_actuators=True, gravcomp=False))
    assert m.nu == 3
    for i in range(m.nu):
        assert m.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_NONE
        assert m.actuator_gaintype[i] == mujoco.mjtGain.mjGAIN_FIXED
        assert list(m.actuator_ctrlrange[i]) == list(m.actuator_forcerange[i])
        assert m.actuator_ctrllimited[i] and m.actuator_forcelimited[i]


@needs_mujoco
def test_position_actuators_do_carry_a_bias_which_is_why_effort_mode_exists(tmp_path):
    m = compile_model(generate(tmp_path))
    assert all(m.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_AFFINE for i in range(m.nu))


@needs_mujoco
def test_zero_command_motor_applies_zero_force_and_torque_command_is_passed_through(tmp_path):
    m = compile_model(generate(tmp_path, effort_actuators=True, gravcomp=False))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    assert list(d.actuator_force) == [0.0, 0.0, 0.0]
    limit = m.actuator_forcerange[1][1]
    d.ctrl[1] = 0.5 * limit
    mujoco.mj_forward(m, d)
    assert d.actuator_force[1] == pytest.approx(0.5 * limit)  # not clipped to the default +-1
    d.ctrl[1] = 10 * limit
    mujoco.mj_forward(m, d)
    assert d.actuator_force[1] == pytest.approx(limit)        # clipped to the limit, not beyond


@needs_mujoco
def test_bias_publisher_matches_mujoco_qfrc_bias(tmp_path):
    from sim_mujoco.effort_bias import bias_torque
    m = compile_model(generate(tmp_path, effort_actuators=True, gravcomp=False))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qvel[:] = [0.1, -0.2, 0.3, 0.05][:m.nv] if m.nv <= 4 else 0.1
    mujoco.mj_forward(m, d)
    qpos_before = d.qpos.copy()
    got = bias_torque(m, d, COMMANDED)
    for name, value in zip(COMMANDED, got):
        dof = m.jnt_dofadr[m.joint(name).id]
        assert value == pytest.approx(d.qfrc_bias[dof], abs=1e-9)
    assert (d.qpos == qpos_before).all()
    # gravity is in it: at rest the shoulder holds a non-zero torque
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    assert abs(bias_torque(m, d, COMMANDED)[2]) > 1e-3
    with pytest.raises(KeyError):
        bias_torque(m, d, ['nope'])
