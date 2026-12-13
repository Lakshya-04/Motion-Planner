"""Launcher pieces that need no MoveIt: the npz -> joint-log conversion, the stage-window JSON, the scene unwrap."""
import importlib.util
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('collision_audit_launcher', os.path.join(HERE, '..', 'scripts', 'collision_audit.py'))
ca = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ca)


def test_npz_to_joint_log(tmp_path):
    t = np.array([100.0, 100.1, 100.2])
    q = np.array([[0.0, 1.0], [0.1, 1.0], [0.2, 1.0]])
    base = np.array([[100.0, 1.0, 2.0, 0.0], [100.2, 1.2, 2.0, 0.2]])
    np.savez(tmp_path / 'run_film.npz', t=t, q=q, names=np.array(['lift_joint', 'arm_joint1']), ft=np.array([[99.9, 1.0]]), base=base)
    (tmp_path / 'run.csv.start.json').write_text(json.dumps({'wall_start': 1700000000.0}))
    out = ca.npz_to_joint_log(str(tmp_path / 'run_film.npz'), str(tmp_path / 'joint_track.csv'), str(tmp_path))
    rows = open(out).read().splitlines()
    assert rows[0] == 't,lift_joint,arm_joint1,base_x,base_y,base_yaw'
    first = rows[1].split(',')
    assert abs(float(first[0]) - 0.1) < 1e-6          # sim stamp minus the first force stamp
    assert abs(float(rows[2].split(',')[3]) - 1.1) < 1e-4   # base interpolated at the joint stamp
    assert json.load(open(out + '.start.json'))['wall_start'] == 1700000000.0


def test_segments_json_uses_collision_score_windows(tmp_path):
    (tmp_path / 'manager.log').write_text(
        '[1700000100.0] segment_exec id=1 label=room_east_column_1_contact outcome=success x execution_ms=10000\n'
        '[1700000120.0] segment_exec id=2 label=wall_column_3_approach outcome=success x execution_ms=5000\n')
    out = tmp_path / 'seg.json'
    nseg, nwin = ca.write_segments(str(tmp_path), str(out), '^wall_', ('contact', 'press'), 1.0, 5.0, 3.0)
    d = json.loads(out.read_text())
    assert (nseg, nwin) == (2, 1)
    assert d['windows'][0]['target'].startswith('^room_east')
    assert abs(d['windows'][0]['start'] - 1700000090.0) < 1e-6
    assert d['segments'][1]['stage'] == 'approach'


def test_unwrap_scene(tmp_path):
    inner = {'walls': [{'id': 0}]}
    p = tmp_path / 'wall_scene_odom.yaml'
    p.write_text(json.dumps({'data': json.dumps(inner)}))
    got = ca.unwrap_scene(str(p), str(tmp_path))
    assert json.load(open(got)) == inner
    q = tmp_path / 'plain.json'
    q.write_text(json.dumps(inner))
    assert ca.unwrap_scene(str(q), str(tmp_path)) == str(q)
