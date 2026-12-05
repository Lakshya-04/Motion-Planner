"""Enclosed room in the MuJoCo scene: the files of a room run, the spawn frame, the geoms and (with the mujoco python
package) the compiled model: closed on all six sides, robot inside and not touching, contact properties."""
import importlib.util
import json
import math
import pathlib
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from sim_mujoco import room_world as rw
from sim_mujoco import wall_world as ww
from sim_mujoco.generate import generate

try:
    import mujoco
except ImportError:  # the build image has no MuJoCo python package
    mujoco = None
needs_mujoco = pytest.mark.skipif(mujoco is None, reason='mujoco python package not installed')

HERE = pathlib.Path(__file__).parent
DATA = HERE / 'data'
spec = importlib.util.spec_from_file_location('make_scenario_scene', HERE.parent / 'scripts' / 'make_scenario_scene.py')
mss = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mss)

try:
    rw.load_room_module()
    HAVE_ROOM = True
except ImportError:
    HAVE_ROOM = False
needs_room = pytest.mark.skipif(not HAVE_ROOM, reason='scenario_sync.room is not importable')

PROFILE = {'robot': {}, 'joints': {'lift': 'lift_joint', 'arm': ['joint1', 'joint2']},
           'home': {'lift_joint': 0.2, 'joint1': 0.1, 'joint2': -0.4},
           'frames': {'tool_mount': 'tool_mount_link', 'tcp': 'tcp_link'}}
FACES = ['east', 'north', 'west', 'south', 'ceiling']


def room_files(tmp_path, spawn=(0.0, 0.0, 0.0), floor=False, stands=None):
    ry = tmp_path / 'room.yaml'
    ry.write_text(yaml.safe_dump({'length': 4.0, 'width': 3.0, 'height': 2.6, 'thickness': 0.1, 'floor': floor}))
    out = tmp_path / 'out'
    info = rw.build(str(ry), str(out), spawn, stands, step=0.1)
    return out, info


def model_of(out, tmp_path, **kw):
    path, skipped = generate(PROFILE, (DATA / 'test_arm.urdf').read_text(), tmp_path / 'mj',
                             scene=str(out / 'room_scene.json'), urdf_dir=DATA, base_motion=False, **kw)
    assert not skipped
    return path


# ------------------------------------------------------------------ frames
def test_spawn_to_scene_puts_the_spawn_at_the_origin_facing_x():
    for sp in [(0, 0, 0), (-1.0, 0.5, 0.3), (0.7, -0.4, -2.0), (1.0, 1.0, math.pi / 2)]:
        yaw, tx, ty = rw.spawn_to_scene(sp)
        assert rw._point((yaw, tx, ty), [sp[0], sp[1], 0.0]) == pytest.approx([0, 0, 0], abs=1e-12)
        # a point 1 m ahead of the robot (along its heading) is at (1, 0)
        ahead = [sp[0] + math.cos(sp[2]), sp[1] + math.sin(sp[2]), 0.0]
        assert rw._point((yaw, tx, ty), ahead) == pytest.approx([1, 0, 0], abs=1e-12)


@needs_room
def test_scene_in_spawn_frame_keeps_every_face_consistent(tmp_path):
    out, info = room_files(tmp_path, spawn=(-1.0, 0.5, 0.3))
    raw = json.loads((out / 'room_frame' / 'room_scene.json').read_text())
    moved = json.loads((out / 'room_scene.json').read_text())
    for a, b in zip(raw['walls'], moved['walls']):
        n, o, u, v = (np.array(b[k]) for k in ('normal_outward', 'origin_xyz', 'basis_u', 'basis_v'))
        assert np.linalg.norm(n) == pytest.approx(1) and np.dot(u, n) == pytest.approx(0, abs=1e-9)
        assert np.cross(u, v) == pytest.approx(n, abs=1e-9)                    # u x v = normal survives the move
        assert b['plane_abcd'][:3] == pytest.approx(n) and np.dot(n, o) + b['plane_abcd'][3] == pytest.approx(0, abs=1e-9)
        assert b['u_range_m'] == a['u_range_m'] and b['v_range_m'] == a['v_range_m']
        # distances to the spawn point are the room-frame ones (a rigid motion)
        d_raw = np.dot(a['normal_outward'], [-1.0, 0.5, 0.0]) + a['plane_abcd'][3]
        assert b['plane_abcd'][3] == pytest.approx(d_raw, abs=1e-9)           # the spawn is the origin: d = distance
    assert moved['room']['spawn'] == {'x': -1.0, 'y': 0.5, 'yaw': 0.3}
    assert info['FACES'] == ','.join(FACES) and info['SPAWN'] == '-1 0.5 0.3'
    with pytest.raises(ValueError, match='already in a spawn frame'):
        rw.to_spawn_frame(moved, (0, 0, 0))


@needs_room
def test_cloud_scene_model_and_stands_follow_the_spawn(tmp_path):
    stands = tmp_path / 'stands.json'
    stands.write_text(json.dumps({'stands': [{'x': 1.0, 'y': 0.0, 'yaw': math.pi, 'faces': ['east']},
                                             {'x': -1.0, 'y': 0.5, 'yaw': 0.3}]}))
    out, info = room_files(tmp_path, spawn=(-1.0, 0.5, 0.3), stands=str(stands))
    st = json.loads((out / 'stands.json').read_text())['stands']
    assert (st[1]['x'], st[1]['y'], st[1]['yaw']) == pytest.approx((0, 0, 0), abs=1e-8) and st[0]['faces'] == ['east']
    assert info['STANDS'] == 2
    # a stand on the spawn is at the origin, so the stand 2.0 m east of it is ... check by distance
    assert math.hypot(st[0]['x'], st[0]['y']) == pytest.approx(math.hypot(2.0, -0.5))
    # every cloud point is on its face plane in the new frame
    moved = json.loads((out / 'room_scene.json').read_text())
    planes = {w['id']: w['plane_abcd'] for w in moved['walls']}
    pts = [ln.split() for ln in (out / 'room_walls.pcd').read_text().split('DATA ascii\n')[1].splitlines()]
    assert len(pts) == info['CLOUD_POINTS'] and {int(p[3]) for p in pts} == set(planes)
    for p in pts[::50]:
        a, b, c, d = planes[int(p[3])]
        assert a * float(p[0]) + b * float(p[1]) + c * float(p[2]) + d == pytest.approx(0, abs=2e-4)
    objs = yaml.safe_load((out / 'room_scene.yaml').read_text())['objects']
    assert len(objs) == 5 and {o['role'] for o in objs} == {'contact_surface'}


@needs_room
def test_spawn_outside_the_room_is_refused(tmp_path):
    with pytest.raises(ValueError, match='not inside the room'):
        room_files(tmp_path, spawn=(2.5, 0.0, 0.0))
    with pytest.raises(ValueError, match='X,Y'):
        rw.parse_spawn('1')


# ------------------------------------------------------------------ geoms
@needs_room
def test_geoms_are_the_six_boxes_with_contact_friction_and_the_spawn_frame_floor(tmp_path):
    out, _ = room_files(tmp_path, spawn=(-1.0, 0.5, 0.3))
    prims, skipped = ww.load_scene(out / 'room_scene.json')
    assert [p.name for p in prims] == [f'room_{f}' for f in FACES] + ['room_floor'] and not skipped
    assert all(p.kind == 'box' and p.role == 'contact_surface' for p in prims)
    geoms = {g.get('name'): g for g in ww.primitives_to_geoms(prims)}
    assert all(g.get('friction') == '1 0.005 0.0001' for g in geoms.values())
    thick = {n: 2 * min(float(s) for s in g.get('size').split()) for n, g in geoms.items()}
    assert all(t == pytest.approx(0.1) for t in thick.values())
    floor = prims[-1]
    # top of the floor box 2 mm under z = 0, and under the room whatever the yaw
    assert floor.pos[2] + floor.size[2] == pytest.approx(-rw.FLOOR_GAP_M)
    assert floor.size[0] == pytest.approx(2.1) and floor.size[1] == pytest.approx(1.6)


@needs_room
def test_a_floor_face_replaces_the_implicit_floor_and_sits_exactly_on_z0(tmp_path):
    out, info = room_files(tmp_path, floor=True)
    prims, _ = ww.load_scene(out / 'room_scene.json')
    names = [p.name for p in prims]
    assert names.count('room_floor') == 1 and info['FLOOR_FACE'] == 1
    floor = prims[names.index('room_floor')]
    assert floor.pos[2] == pytest.approx(-0.05) and floor.size[2] == pytest.approx(0.05)   # top exactly at z = 0


def test_a_wall_scene_without_room_block_is_unchanged():
    scene = json.loads((DATA / 'smoke_wall_scene.json').read_text())
    assert not rw.is_room_scene(scene)
    prims, _ = ww.load_scene(DATA / 'smoke_wall_scene.json')
    assert [p.name for p in prims][0] == 'wall_0'


@needs_room
def test_generate_drops_the_visual_floor_for_a_room(tmp_path):
    out, _ = room_files(tmp_path)
    path = model_of(out, tmp_path)
    names = [g.get('name') for g in ET.parse(path).getroot().find('worldbody').findall('geom')]
    assert 'floor' not in names and names.count('room_floor') == 1


# ------------------------------------------------------------------ compiled model
def compile_model(xml_path):
    """MjModel of an MJCF; mujoco before 3.2 does not know the mesh attribute maxhullvert (an old host install), so it is
    dropped for the compile (a convex-hull size hint, no geometry)."""
    root = ET.parse(xml_path).getroot()
    for mesh in root.iter('mesh'):
        mesh.attrib.pop('maxhullvert', None)
    tmp = pathlib.Path(xml_path).with_name('compiled_' + pathlib.Path(xml_path).name)
    tmp.write_text(ET.tostring(root, encoding='unicode'))
    return mujoco.MjModel.from_xml_path(str(tmp))


@needs_mujoco
@needs_room
@pytest.mark.parametrize('spawn', [(0.0, 0.0, 0.0), (-1.0, 0.5, 0.3), (1.2, -0.8, 2.5)])
def test_compiled_room_is_closed_the_robot_is_inside_and_touches_nothing(tmp_path, spawn):
    out, _ = room_files(tmp_path, spawn=spawn)
    m = compile_model(model_of(out, tmp_path))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    world_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0]
    assert {m.geom(g).name for g in world_geoms} == {f'room_{f}' for f in FACES} | {'room_floor'}
    # the robot's own geoms: no contact with any room geom at the home keyframe
    bad = [(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in d.contact[:d.ncon] if c.dist < 0.0]
    assert bad == [], bad
    # closed: rays from the robot's start (the origin, 1.0 m up) in 600 directions all hit a room geom, within the room's
    # diagonal, none passes through a face or a corner
    rng = np.random.default_rng(3)
    dirs = rng.normal(size=(600, 3))
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    dirs = np.vstack([dirs, [[0, 0, 1], [0, 0, -1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]]])
    origin = np.array([0.0, 0.0, 1.0])
    for g in range(m.ngeom):   # the robot's own geoms out of the ray's way: group 5, masked below
        if m.geom_bodyid[g] != 0:
            m.geom_group[g] = 5
    groups = np.array([1, 1, 1, 1, 1, 0], dtype=np.uint8)
    hit_names = set()
    for dv in dirs:
        gid = np.zeros(1, dtype=np.int32)
        dist = mujoco.mj_ray(m, d, origin, dv, groups, 1, -1, gid)
        assert 0 < dist < 5.5, (dv, dist)
        hit_names.add(m.geom(int(gid[0])).name)
    assert hit_names == {f'room_{f}' for f in FACES} | {'room_floor'}
    # the surfaces in odom: the ceiling is 2.6 m above the floor plane z = 0, whichever the yaw
    c = m.geom('room_ceiling')
    assert d.geom_xpos[c.id][2] - c.size[2] == pytest.approx(2.6, abs=1e-6)
    # contact properties (the default class: contype / conaffinity 1; friction of a contact surface)
    for g in world_geoms:
        assert m.geom_contype[g] == 1 and m.geom_conaffinity[g] == 1
        assert tuple(m.geom_friction[g]) == pytest.approx((1.0, 0.005, 0.0001))


@needs_mujoco
@needs_room
def test_a_body_dropped_into_any_face_is_reported_as_touching_that_face(tmp_path):
    """The face names are what the scorer reads: put a small probe geom through each face and check which geom the contact
    names."""
    out, _ = room_files(tmp_path, spawn=(0.3, -0.2, 0.7))
    root = ET.parse(model_of(out, tmp_path)).getroot()
    wb = root.find('worldbody')
    # place probes in the ROOM frame, map them with the spawn transform
    tf = rw.spawn_to_scene((0.3, -0.2, 0.7))
    pos = {'room_east': [2.0, 0.0, 1.0], 'room_north': [0.0, 1.5, 1.0], 'room_west': [-2.0, 0.0, 1.0],
           'room_south': [0.0, -1.5, 1.0], 'room_ceiling': [0.0, 0.0, 2.6], 'room_floor': [0.0, 0.0, 0.0]}
    for face, p in pos.items():
        b = ET.SubElement(wb, 'body', name=f'probe_{face}', pos=' '.join(f'{v:.6f}' for v in rw._point(tf, p)))
        ET.SubElement(b, 'joint', type='free')
        ET.SubElement(b, 'geom', name=f'probe_geom_{face}', type='sphere', size='0.05', mass='1',
                      contype='1', conaffinity='1')
    for kf in root.findall('keyframe'):   # the free probe joints change the state size
        root.remove(kf)
    xml = tmp_path / 'mj' / 'probes.xml'
    xml.write_text(ET.tostring(root, encoding='unicode'))
    m = compile_model(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    touched = {}
    for c in d.contact[:d.ncon]:
        a, b = m.geom(c.geom1).name, m.geom(c.geom2).name
        if a.startswith('probe_geom_') and b.startswith('room_'):
            touched[a[len('probe_geom_'):]] = b
    assert touched == {f: f for f in pos}, touched


# ------------------------------------------------------------------ the runner script
def test_run_room_pass_is_installed_parses_and_uses_the_scorer_with_the_room_file():
    import os
    import subprocess
    script = HERE.parent / 'scripts' / 'run_room_pass.sh'
    assert os.access(script, os.X_OK)
    assert subprocess.run(['bash', '-n', str(script)], capture_output=True).returncode == 0
    assert 'scripts/run_room_pass.sh' in (HERE.parent / 'CMakeLists.txt').read_text()
    text = script.read_text()
    for needle in ('make_scenario_scene.py', 'room_scene.json', 'room_walls.pcd', 'collision_score.py',
                   '--room-pass "$OUT/data/room_pass.json"', 'ROOM_RUN_CMD', 'scene:=$ROOM_SCENE_JSON'):
        assert needle in text, needle
    assert '/home/' not in text
