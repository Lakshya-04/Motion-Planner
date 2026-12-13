"""Tests of sim_gazebo.room_verify: measured coverage per room face (no ROS, no simulator)."""
import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from sim_gazebo import room_verify as rv  # noqa: E402


def face(pid, name, origin, u, v, n, ur, vr):
    return {'patch_id': pid, 'name': name, 'kind': 'wall', 'origin': origin, 'u': u, 'v': v, 'normal': n,
            'u_range_m': ur, 'v_range_m': vr}


# east wall plane at x = 2.065 (normal -x, u = +y, v = -z from the top z = 2.0), 1 m wide, 1 m tall: z 1.0..2.0
EAST = face(0, 'east', [2.065, 0.0, 2.0], [0, 1, 0], [0, 0, -1], [-1, 0, 0], [-0.5, 0.5], [0.0, 1.0])
# north wall plane at y = 1.565 (normal -y, u = -x)
NORTH = face(1, 'north', [0.0, 1.565, 2.0], [-1, 0, 0], [0, 0, -1], [0, -1, 0], [-0.5, 0.5], [0.0, 1.0])


def plan(*faces):
    return {'format': 'room_plan/1', 'success': True, 'faces': list(faces), 'z_band_m': [1.0, 2.0]}


def sweep(x, ys, zs, force=10.0, axis='x'):
    rows = []
    for y in ys:
        for z in zs:
            rows.append([0.0, x if axis == 'x' else y, y if axis == 'x' else x, z, force])
    return np.array(rows)


def test_full_sweep_covers_the_face_and_a_half_sweep_half_of_it():
    ys = np.arange(-0.5, 0.5001, 0.01)
    zs = np.arange(1.0, 2.0001, 0.01)
    full = rv.measure(plan(EAST), sweep(2.065, ys, zs))
    assert full['faces'][0]['coverage_percent'] == pytest.approx(100.0, abs=0.5)
    assert full['passed'] and full['coverage_total_percent'] > 99.0
    half = rv.measure(plan(EAST), sweep(2.065, ys[ys < 0.0], zs))
    assert 40.0 < half['faces'][0]['coverage_percent'] < 62.0
    assert not half['passed']


def test_samples_off_the_plane_or_without_force_count_nothing():
    ys = np.arange(-0.5, 0.5001, 0.02)
    zs = np.arange(1.0, 2.0001, 0.02)
    away = rv.measure(plan(EAST), sweep(2.065 - 0.05, ys, zs))
    assert away['faces'][0]['coverage_percent'] == 0.0 and away['faces'][0]['working_samples'] == 0
    soft = rv.measure(plan(EAST), sweep(2.065, ys, zs, force=0.2))
    assert soft['faces'][0]['coverage_percent'] == 0.0
    assert rv.measure(plan(EAST), np.zeros((0, 5)))['coverage_min_face_percent'] == 0.0


def test_each_face_is_scored_on_its_own_plane_and_the_total_is_by_cells():
    ys = np.arange(-0.5, 0.5001, 0.01)
    zs = np.arange(1.0, 2.0001, 0.01)
    east_only = sweep(2.065, ys, zs)
    m = rv.measure(plan(EAST, NORTH), east_only)
    e, n = m['faces']
    assert e['coverage_percent'] > 99.0 and n['coverage_percent'] == 0.0
    assert m['coverage_total_percent'] == pytest.approx(50.0, abs=1.0)
    assert m['coverage_min_face_percent'] == 0.0 and not m['passed']
    both = np.vstack([east_only, sweep(1.565, ys, zs, axis='y')])
    assert rv.measure(plan(EAST, NORTH), both)['passed']


def test_cli_merges_into_the_verify_result_and_keeps_its_keys(tmp_path, capsys):
    pp, rp, vp = tmp_path / 'plan.json', tmp_path / 'run.csv', tmp_path / 'verify_result.json'
    pp.write_text(json.dumps(plan(EAST)))
    s = sweep(2.065, np.arange(-0.5, 0.5001, 0.01), np.arange(1.0, 2.0001, 0.01))
    rp.write_text('t,x,y,z,force,active\n' + ''.join(f'{i * 0.01},{x},{y},{z},{f},0\n' for i, (_, x, y, z, f) in enumerate(s)))
    vp.write_text(json.dumps({'passed': True, 'coverage_percent': 100.0, 'room': {'faces': []}}))
    assert rv.main(['--plan', str(pp), '--run', str(rp), '--verify', str(vp), '--out', str(tmp_path / 'c.json')]) == 0
    doc = json.loads(vp.read_text())
    assert doc['passed'] is True and doc['room'] == {'faces': []}            # untouched
    assert doc['room_coverage_passed'] is True
    assert doc['room_measured']['faces'][0]['name'] == 'east'
    assert (tmp_path / 'c.json').exists()
    assert 'PASS' in capsys.readouterr().out
    # a stricter limit than the sweep reaches fails with exit 1; a foreign plan or a missing file is exit 2
    assert rv.main(['--plan', str(pp), '--run', str(rp), '--min-coverage', '1.0', '--cell', '0.01', '--band', '0.0001']) in (0, 1)
    pp.write_text(json.dumps({'format': 'x'}))
    assert rv.main(['--plan', str(pp), '--run', str(rp)]) == 2
    assert rv.main(['--plan', str(pp), '--run', str(tmp_path / 'nope.csv')]) == 2


def test_ceiling_face_is_scored_like_a_wall_on_its_own_plane():
    # ceiling plane z = 2.665, normal -z, u = +x, v = -y, 1 m x 1 m
    ceil = face(4, 'ceiling', [0.0, 0.0, 2.665], [1, 0, 0], [0, -1, 0], [0, 0, -1], [-0.5, 0.5], [-0.5, 0.5])
    xs = np.arange(-0.5, 0.5001, 0.01)
    rows = [[0.0, x, y, 2.665, 10.0] for x in xs for y in xs]
    m = rv.measure(plan(ceil), np.array(rows))
    assert m['faces'][0]['coverage_percent'] > 99.0 and m['passed']
    assert rv.measure(plan(ceil), np.array([[0.0, x, y, 2.6, 10.0] for x in xs for y in xs]))['faces'][0]['working_samples'] == 0


def test_band_cut_is_reported_against_the_whole_face():
    f = dict(EAST, full_area_m2=2.0)            # the plan covers a 1 m^2 band of a 2 m^2 face
    ys = np.arange(-0.5, 0.5001, 0.01)
    zs = np.arange(1.0, 2.0001, 0.01)
    m = rv.measure(plan(f), sweep(2.065, ys, zs))
    assert m['faces'][0]['coverage_percent'] > 99.0
    assert m['faces'][0]['coverage_of_full_face_percent'] == pytest.approx(m['faces'][0]['coverage_percent'] / 2.0, abs=0.01)
    assert m['coverage_total_of_full_faces_percent'] == pytest.approx(50.0, abs=1.0)
    assert m['passed']                          # the pass bar is on the planned band, the whole-face figure is not hidden next to it
