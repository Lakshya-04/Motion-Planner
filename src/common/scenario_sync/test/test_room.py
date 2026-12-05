"""Tests of scenario_sync.room: spec, generators, checks (no ROS, no simulator)."""
import json
import os
import re
import sys

import numpy as np
import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from scenario_sync import room  # noqa: E402
from scenario_sync.check_sync import FAIL, PASS, SKIP  # noqa: E402
from scenario_sync.scenario_gen import find_repo  # noqa: E402

REPO = find_repo()
needs_repo = pytest.mark.skipif(REPO is None, reason='no source tree with the simulator generators')
EX = os.path.join(ROOT, 'examples', 'room_default.yaml')


def statuses(rows, source=None):
    return {(r.source, r.name): r.status for r in rows if source is None or r.source == source}


def test_default_spec_faces_and_normals():
    s = room.RoomSpec.load(EX)
    faces = s.faces()
    assert [f.name for f in faces] == ['east', 'north', 'west', 'south', 'ceiling']
    assert [f.kind for f in faces] == ['wall'] * 4 + ['ceiling']
    for f in faces:
        assert np.allclose(np.cross(f.u, f.v), f.n)
        assert float(f.n @ (s.centre3 - f.origin)) > 0          # into the room
    assert np.allclose(faces[4].n, [0, 0, -1])
    for f in faces[:4]:
        assert np.allclose(f.u, np.cross(f.n, [0, 0, 1])) and np.allclose(f.v, [0, 0, -1])
    assert sum(f.area for f in faces) == pytest.approx(2 * 2.6 * 4 + 2 * 2.6 * 3 + 12)


def test_floor_optional():
    faces = room.RoomSpec(floor=True).faces()
    assert faces[-1].kind == 'floor' and np.allclose(faces[-1].n, [0, 0, 1])
    assert np.allclose(np.cross(faces[-1].u, faces[-1].v), faces[-1].n)


@pytest.mark.parametrize('bad', [{'length': 0}, {'width': -1}, {'height': float('nan')}, {'thickness': 9},
                                 {'bogus': 1}, {'center': [1]}, {'name': ''}])
def test_invalid_specs(bad):
    with pytest.raises(room.RoomError):
        room.RoomSpec.from_dict(bad)


def test_scene_json_matches_planner_convention(tmp_path):
    s = room.RoomSpec(length=5.0, width=2.0, height=3.0, center=(1.0, -2.0))
    doc = room.room_scene(s)
    assert doc['frame_id'] == 'odom' and len(doc['walls']) == 5
    east = doc['walls'][0]
    assert east['normal_outward'] == [-1.0, 0.0, 0.0] and east['origin_xyz'] == [3.5, -2.0, 3.0]
    assert east['basis_u'] == [0.0, 1.0, 0.0] and east['basis_v'] == [0.0, 0.0, -1.0]
    assert east['u_range_m'] == [-1.0, 1.0] and east['v_range_m'] == [0.0, 3.0]


def gen(tmp_path, spec=None, sim=True, step=0.1):
    spec = spec or room.RoomSpec()
    files, man = room.generate(spec, str(tmp_path), step=step, repo=REPO, sim_generators=sim)
    return spec, files, man


@needs_repo
@pytest.mark.parametrize('kw', [dict(), dict(floor=True), dict(length=6.0, width=2.5, height=3.2, thickness=0.2,
                                                               center=(1.0, -0.5))])
def test_generate_and_check_clean(tmp_path, kw):
    spec, files, man = gen(tmp_path, room.RoomSpec(**kw))
    rows = room.run_checks(spec, str(tmp_path), 0.1)
    bad = [(r.source, r.name, r.detail) for r in rows if r.status != PASS]
    assert not bad
    n = len(spec.faces())
    assert statuses(rows)[('room.sdf', 'box count')] == PASS
    assert len(re.findall(r'<model name="room_', open(files['gazebo_sdf']).read())) == n
    assert man['faces'] == [f.name for f in spec.faces()]


@needs_repo
def test_sdf_is_closed_with_collision_and_visual(tmp_path):
    _, files, _ = gen(tmp_path)
    boxes = room._boxes_from_sdf(files['gazebo_sdf'])
    assert len(boxes) == 5 and all(b['visual_ok'] for b in boxes)


def test_no_sim_generators_skips(tmp_path):
    spec, files, man = gen(tmp_path, sim=False)
    assert 'gazebo_sdf' not in files and man['skipped']
    rows = room.run_checks(spec, str(tmp_path), 0.1)
    assert statuses(rows)[('room.sdf', 'file')] == SKIP
    assert all(r.status in (PASS, SKIP) for r in rows)


def test_pcd_covers_every_face(tmp_path):
    spec, files, _ = gen(tmp_path, sim=False, step=0.05)
    pts = room.read_pcd(files['pcd'])
    rows = room.check_pcd(spec, pts, 0.05)
    assert all(r.status == PASS for r in rows)
    # a face with a hole in it is caught
    f = spec.faces()[0]
    keep = ~((pts[:, 3] == f.id) & (np.abs((pts[:, :3] - f.origin) @ f.u) < 0.4))
    assert any(r.status == FAIL for r in room.check_pcd(spec, pts[keep], 0.05))


def test_pcd_point_off_plane_fails(tmp_path):
    spec, files, _ = gen(tmp_path, sim=False)
    pts = room.read_pcd(files['pcd'])
    pts[0, 0] += 0.05
    assert any(r.status == FAIL for r in room.check_pcd(spec, pts, 0.05))


@needs_repo
def test_checker_detects_moved_wall_and_missing_wall(tmp_path):
    spec, files, _ = gen(tmp_path)
    text = open(files['gazebo_sdf']).read()
    # move the east wall box 3 cm
    m = re.search(r'(<model name="room_east">.*?<pose>)([^<]+)(</pose>)', text, re.S)
    x = m.group(2).split()
    x[0] = f'{float(x[0]) + 0.03:.6f}'
    open(files['gazebo_sdf'], 'w').write(text[:m.start(2)] + ' '.join(x) + text[m.end(2):])
    rows = room.run_checks(spec, str(tmp_path), 0.1)
    assert statuses(rows)[('room.sdf', 'east face')] == FAIL
    assert statuses(rows)[('sdf vs mjcf', 'same boxes')] == FAIL
    # drop the ceiling geom from the MJCF: not enclosed any more
    xml = open(files['mujoco_xml']).read()
    xml = re.sub(r'<geom name="room_ceiling"[^>]*/>', '', xml)
    open(files['mujoco_xml'], 'w').write(xml)
    st = statuses(room.run_checks(spec, str(tmp_path), 0.1), 'room_world.xml')
    assert st[('room_world.xml', 'enclosed')] == FAIL and st[('room_world.xml', 'box count')] == FAIL


def test_scene_check_flags_outward_normal(tmp_path):
    spec = room.RoomSpec()
    doc = room.room_scene(spec)
    doc['walls'][0]['normal_outward'] = [1.0, 0.0, 0.0]
    assert any(r.status == FAIL for r in room.check_scene(spec, doc))


def test_scene_model_yaml(tmp_path):
    spec, files, _ = gen(tmp_path, sim=False)
    objs = yaml.safe_load(open(files['scene_model']))['objects']
    assert len(objs) == 5 and all(o['type'] == 'box' and o['role'] == 'contact_surface' for o in objs)


@needs_repo
def test_cli_gen_then_check(tmp_path, capsys):
    assert room.main(['gen', EX, str(tmp_path)]) == 0
    capsys.readouterr()
    assert room.main(['check', EX, str(tmp_path), '--step', '0.05']) == 0
    assert 'FAIL' not in capsys.readouterr().out
    assert json.load(open(tmp_path / 'room_manifest.json'))['points'] > 1000


def test_cli_bad_spec(tmp_path):
    p = tmp_path / 'r.yaml'
    p.write_text('length: -1\n')
    assert room.main(['gen', str(p), str(tmp_path / 'o')]) == 2
