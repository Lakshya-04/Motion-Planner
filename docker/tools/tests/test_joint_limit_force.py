"""Host tests for docker/tools/joint_limit_force.py with synthetic logs (numpy only)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import joint_limit_force as jlf  # noqa: E402

XACRO = """<robot xmlns:xacro="x">
  <!-- <xacro:sa_joint prefix="${prefix}" n="9" lower="-1" upper="1"/> -->
  <xacro:sa_joint prefix="${prefix}" n="1" parent="a" child="b" lower="${-2*pi}" upper="${2*pi}"/>
  <xacro:sa_joint prefix="${prefix}" n="2" parent="a" child="b"
    rpy="${-pi/2} 0 0" lower="-2.059" upper="2.0944"/>
  <joint name="plain" type="revolute"><limit lower="-0.5" upper="0.5" effort="1" velocity="1"/></joint>
</robot>"""


def _write(path, header, rows):
    body = '\n'.join(','.join('%.5f' % v for v in r) for r in rows)
    path.write_text(header + '\n' + body + '\n')


@pytest.fixture()
def files(tmp_path):
    (tmp_path / 'arm.xacro').write_text(XACRO)
    t = np.arange(0, 20, 0.1)
    # joint 2 sits on its lower limit from 5 to 10 s; joint 1 stays mid-range
    j2 = np.where((t >= 5) & (t < 10), -2.059, 0.5)
    _write(tmp_path / 'joints.csv', 't,arm_joint1,arm_joint2,other', [(100 + a, 0.1, q, 0.0) for a, q in zip(t, j2)])
    rt = np.arange(0, 20, 0.05)
    active = ((rt >= 4) & (rt < 12)).astype(float)
    force = np.where((rt >= 5) & (rt < 10), 40.0, 3.0) * active
    _write(tmp_path / 'run.csv', 't,x,y,z,force,active,tilt_deg',
           [(a, 0.0, 0.0, 0.0, b, c, 1.0) for a, b, c in zip(rt, force, active)])
    return tmp_path


def test_parse_limits_evaluates_pi_and_skips_comments(files):
    lim = jlf.parse_limits(str(files / 'arm.xacro'))
    assert lim['arm_joint1'] == pytest.approx((-2 * math.pi, 2 * math.pi))
    assert lim['arm_joint2'] == (-2.059, 2.0944)
    assert lim['plain'] == (-0.5, 0.5)
    assert 'arm_joint9' not in lim


def test_eval_rejects_calls():
    with pytest.raises(ValueError):
        jlf._eval('${__import__("os")}')


def test_strokes():
    assert jlf.strokes([0, 1, 1, 0, 1, 0, 1]) == [(1, 3), (4, 5), (6, 7)]


def test_force_coincides_with_limit(files):
    names, jt, jq = jlf.load_joints(str(files / 'joints.csv'))
    lim = jlf.parse_limits(str(files / 'arm.xacro'))
    res = jlf.analyse(names, jt, jq, jlf.load_run(str(files / 'run.csv')), lim, margin=0.05)
    assert res['joints'] == ['arm_joint1', 'arm_joint2']   # 'other' has no limit
    (s,) = res['strokes']
    assert s['force_peak'] == 40.0
    assert s['near_limit_fraction'] == pytest.approx(5 / 8, abs=0.03)
    assert s['near_limit_by_joint']['arm_joint2'] > 0.5 and s['near_limit_by_joint']['arm_joint1'] == 0.0
    assert s['nearest_joint_at_peak'] == 'arm_joint2'
    assert s['pearson'] < -0.9 and s['spearman'] < -0.9


def test_offset_misaligns(files):
    names, jt, jq = jlf.load_joints(str(files / 'joints.csv'))
    lim = jlf.parse_limits(str(files / 'arm.xacro'))
    res = jlf.analyse(names, jt, jq, jlf.load_run(str(files / 'run.csv')), lim, joint_offset=6.0)
    assert res['strokes'][0]['pearson'] > -0.9


def test_ignore_wide_and_cli(files, capsys):
    jlf.main([str(files / 'joints.csv'), str(files / 'run.csv'), '--urdf', str(files / 'arm.xacro'), '--ignore-wide'])
    out = capsys.readouterr().out
    assert 'joints: arm_joint2' in out and 'all contact' in out
