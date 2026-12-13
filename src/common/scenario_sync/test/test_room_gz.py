"""Tests of scenario_sync.room_gz: the Gazebo room pass's files (no ROS, no simulator)."""
import json
import os
import re
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from scenario_sync import room, room_gz  # noqa: E402
from scenario_sync.scenario_gen import find_repo  # noqa: E402

REPO = find_repo()
needs_repo = pytest.mark.skipif(REPO is None, reason='no source tree with the simulator generators')


def plan_for(spec, pad, stands):
    """A room_plan.json dict: the padded room's faces and the given stands ({id, faces: [(patch_id, u0, u1, v0, v1)]})."""
    faces = []
    for f in room_gz.padded_spec(spec, pad).faces():
        faces.append({'patch_id': f.id, 'name': f.name, 'kind': f.kind, 'origin': list(f.origin), 'u': list(f.u),
                      'v': list(f.v), 'normal': list(f.n)})
    out = []
    for st in stands:
        out.append({'id': st['id'], 'faces': [
            {'patch_id': pid, 'columns': [{'u_min': u0, 'u_max': u1, 'v_min': v0, 'v_max': v1}]}
            for pid, u0, u1, v0, v1 in st['faces']]})
    return {'format': 'room_plan/1', 'faces': faces, 'stands': out}


def test_padded_spec_moves_every_face_out():
    s = room.RoomSpec(length=4.0, width=3.0, height=2.6)
    p = room_gz.padded_spec(s, 0.065)
    assert (p.length, p.width, p.height) == pytest.approx((4.13, 3.13, 2.665))
    for f, g in zip(s.faces(), p.faces()):
        assert float(g.n @ (g.origin - f.origin)) == pytest.approx(-0.065)   # behind the face (normal points into the room)


def test_spawn_info_needs_the_origin_inside_with_a_margin():
    assert room_gz.spawn_info(room.RoomSpec())['inside']
    assert not room_gz.spawn_info(room.RoomSpec(center=(1.8, 0.0)))['inside']
    assert room_gz.spawn_info(room.RoomSpec())['min_wall_gap_m'] == pytest.approx(1.5)


def test_stand_cloud_patch_at_the_tcp_plane_rest_in_front_of_the_face():
    s = room.RoomSpec()
    pad = 0.065
    faces = {f.name: f for f in s.faces()}
    east = faces['east']
    # a patch of the padded east face: u -0.5..0.5, v (down from the top) 0.8..1.8
    plan = plan_for(s, pad, [{'id': 0, 'faces': [(0, -0.5, 0.5, 0.8, 1.8)]}])
    pts = room_gz.stand_cloud(s, plan['stands'][0], plan['faces'], pad=pad, step=0.05, rim=0.05)
    assert set(np.unique(pts[:, 3])) == {0, 1, 2, 3}           # no ceiling in stage 1
    e = pts[pts[:, 3] == 0]
    on = e[np.isclose(e[:, 0], 2.0 + pad)]
    off = e[np.isclose(e[:, 0], 2.0 - 0.03)]
    assert len(on) + len(off) == len(e) and len(on) > 0 and len(off) > len(on)
    # the patch covers y in -0.5..0.5 and z in (padded top 2.665 - v): 0.865..1.865, plus the 5 cm rim
    assert on[:, 1].min() >= -0.55 - 1e-6 and on[:, 1].max() <= 0.55 + 1e-6
    assert on[:, 2].min() >= 0.865 - 0.05 - 0.06 and on[:, 2].max() <= 1.865 + 0.05 + 0.06
    # every other wall is entirely in front of its face
    n = pts[pts[:, 3] == 1]
    assert np.allclose(n[:, 1], 1.5 - 0.03)
    # the scene is the room: no point outside the physical box
    assert pts[:, 0].min() >= -2.0 - pad and pts[:, 0].max() <= 2.0 + pad


def test_stand_cloud_with_ceiling_and_two_faces_at_a_corner():
    s = room.RoomSpec()
    pad = 0.065
    plan = plan_for(s, pad, [{'id': 1, 'faces': [(0, 0.8, 1.5, 0.5, 2.0), (1, 1.4, 2.0, 0.5, 2.0)]}])
    pts = room_gz.stand_cloud(s, plan['stands'][0], plan['faces'], pad=pad, step=0.05, ceiling=True, rim=0.05)
    assert 4 in set(np.unique(pts[:, 3]))
    c = pts[pts[:, 3] == 4]
    assert np.allclose(c[:, 2], 2.6 - 0.03)
    assert (np.isclose(pts[pts[:, 3] == 0][:, 0], 2.0 + pad)).any()
    assert (np.isclose(pts[pts[:, 3] == 1][:, 1], 1.5 + pad)).any()


def test_write_stand_scenes_one_pcd_per_stand_and_rejects_foreign_json(tmp_path):
    s = room.RoomSpec()
    plan = plan_for(s, 0.065, [{'id': 0, 'faces': [(0, -0.5, 0.5, 0.8, 1.8)]}, {'id': 1, 'faces': [(2, -0.5, 0.5, 0.8, 1.8)]}])
    pp = tmp_path / 'room_plan.json'
    pp.write_text(json.dumps(plan))
    paths = room_gz.write_stand_scenes(s, str(pp), str(tmp_path / 'o'), step=0.1)
    assert [os.path.basename(p) for p in paths] == ['scene_stand_0.pcd', 'scene_stand_1.pcd']
    a, b = (room.read_pcd(p) for p in paths)
    assert len(a) == len(b) > 100 and not np.array_equal(a, b)
    pp.write_text(json.dumps({'format': 'other'}))
    with pytest.raises(room.RoomError):
        room_gz.write_stand_scenes(s, str(pp), str(tmp_path / 'o2'))


@needs_repo
def test_generate_gazebo_writes_closed_and_open_top_worlds_and_the_padded_plan_scene(tmp_path):
    s = room.RoomSpec()
    files, man = room_gz.generate_gazebo(s, str(tmp_path), pad=0.065, step=0.1, repo=REPO)
    closed = open(files['gazebo_sdf']).read()
    walls = open(files['gazebo_sdf_walls']).read()
    assert len(re.findall(r'<model name="room_', closed)) == 5
    assert len(re.findall(r'<model name="room_', walls)) == 4 and 'room_ceiling' not in walls
    plan = json.load(open(files['plan_scene']))
    east = next(w for w in plan['walls'] if w['name'] == 'east')
    assert east['origin_xyz'][0] == pytest.approx(2.065)
    assert json.load(open(files['spawn']))['inside'] is True
    assert man['pad_depth_m'] == 0.065
    # the closed world still passes the room check
    assert room.verdict(room.run_checks(s, str(tmp_path), step=0.1), True) == 0


def test_cli_stand_scenes_and_bad_arguments(tmp_path, capsys):
    s = room.RoomSpec()
    pp = tmp_path / 'p.json'
    pp.write_text(json.dumps(plan_for(s, 0.065, [{'id': 0, 'faces': [(0, -0.5, 0.5, 0.8, 1.8)]}])))
    assert room_gz.main(['stand-scenes', str(tmp_path / 'out'), str(pp), '--step', '0.1']) == 0
    assert os.path.exists(tmp_path / 'out' / 'scene_stand_0.pcd')
    assert room_gz.main(['stand-scenes', str(tmp_path / 'out'), str(tmp_path / 'missing.json')]) == 2


def test_ceiling_patch_of_a_ceiling_stand_is_at_the_tcp_plane_above_the_slab():
    s = room.RoomSpec()
    pad = 0.065
    plan = plan_for(s, pad, [{'id': 3, 'faces': [(4, -0.5, 0.5, -0.4, 0.4)]}])
    pts = room_gz.stand_cloud(s, plan['stands'][0], plan['faces'], pad=pad, step=0.05, ceiling=True, rim=0.05)
    c = pts[pts[:, 3] == 4]
    on = c[np.isclose(c[:, 2], 2.6 + pad)]       # behind the slab's face, as the walls' patches are
    off = c[np.isclose(c[:, 2], 2.6 - 0.03)]
    assert len(on) + len(off) == len(c) and len(on) > 0 and len(off) > len(on)
    assert on[:, 0].min() >= -0.55 - 1e-6 and on[:, 0].max() <= 0.55 + 1e-6
    assert on[:, 1].min() >= -0.45 - 1e-6 and on[:, 1].max() <= 0.45 + 1e-6
    # the walls of that stand have no patch: all in front of their faces
    e = pts[pts[:, 3] == 0]
    assert np.allclose(e[:, 0], 2.0 - 0.03)


def test_default_rim_covers_the_tool_mount_beyond_the_stroke_ends():
    assert room_gz.PATCH_RIM_M >= 0.04 + 0.04      # mount radius plus a margin
    s = room.RoomSpec()
    plan = plan_for(s, 0.065, [{'id': 0, 'faces': [(0, -0.5, 0.5, 0.8, 1.8)]}])
    pts = room_gz.stand_cloud(s, plan['stands'][0], plan['faces'], step=0.01)
    on = pts[(pts[:, 3] == 0) & np.isclose(pts[:, 0], 2.065)]
    assert on[:, 1].max() == pytest.approx(0.5 + room_gz.PATCH_RIM_M, abs=0.011)
    assert on[:, 2].min() == pytest.approx(2.665 - 1.8 - room_gz.PATCH_RIM_M, abs=0.011)
