"""Enclosed room for the MuJoCo backend: the room scene of `scenario_sync.room` as MuJoCo geoms, and the spawn pose.

`scenario_sync.room` writes one description of a room (room_scene.json: a wall_scene.json with one entry per face, `kind`
wall / ceiling / floor and a `room` block; room_walls.pcd; room_scene.yaml; the planner's stands) in the room frame. The
sim starts the robot at its odom origin, so a robot that starts at the pose (x, y, yaw) in the room needs everything the
sim and the planners read moved into that frame: `to_spawn_frame` does it for the scene, `transform_pcd` for the cloud,
`transform_stands` for the stands. After that the sim, the planner, the planning scene and the scorer share one frame
(odom) and the room frame is only the way the room is described.

Geometry (`room_primitives`, used by wall_world.load_scene for any scene with a `room` block): every face is a static box
whose inner surface lies on the face plane and which extends the room's thickness outward (the wall_world convention); the
box is named `room_<face>` (room_east, room_north, room_west, room_south, room_ceiling, room_floor), friction as every
contact surface. A room without a floor face gets an implicit `room_floor` whose top is FLOOR_GAP_M below z = 0: the base
and wheels stand at z = 0 and the plugin's link scan logs a penetrating contact, so the floor is a collision surface the
arm and the tool can still hit, without the base touching it. With a floor face (`floor: true`) the box is exact.

No ROS imports; needs numpy only for the cloud.
"""
import copy
import json
import math

from sim_mujoco import wall_world as ww

FLOOR_GAP_M = 0.002


# ------------------------------------------------------------------ frames
def spawn_to_scene(spawn):
    """(yaw, tx, ty) of p' = Rz(yaw) p + t that maps a room-frame point into the frame of a robot that starts at
    `spawn` = (x, y, yaw) in the room: p' = Rz(-yaw_s) (p - (x_s, y_s))."""
    sx, sy, syaw = (float(v) for v in spawn)
    c, s = math.cos(-syaw), math.sin(-syaw)
    return -syaw, -(c * sx - s * sy), -(s * sx + c * sy)


def _rz(yaw, v):
    c, s = math.cos(yaw), math.sin(yaw)
    return [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]


def _point(tf, p):
    yaw, tx, ty = tf
    q = _rz(yaw, p)
    return [q[0] + tx, q[1] + ty, q[2]]


def room_transform(scene):
    """The room-frame -> scene-frame transform recorded in a scene (identity for a scene in the room frame)."""
    t = (scene.get('room') or {}).get('to_scene')
    return (float(t['yaw']), float(t['x']), float(t['y'])) if t else (0.0, 0.0, 0.0)


def to_spawn_frame(scene, spawn):
    """Copy of a room_scene.json dict with every face (origin, basis, normal, plane) moved so a robot at `spawn` =
    (x, y, yaw) in the room frame is at the origin facing +x. The `room` block keeps the room's own description and gets
    `spawn` and `to_scene` (yaw, x, y: the room -> scene transform). A scene already moved is refused."""
    out = copy.deepcopy(scene)
    sp = spawn_to_scene(spawn)
    if (scene.get('room') or {}).get('to_scene'):
        raise ValueError('the scene is already in a spawn frame; move the room-frame scene instead')
    for w in out['walls']:
        w['origin_xyz'] = [round(v, 9) for v in _point(sp, w['origin_xyz'])]
        for key in ('basis_u', 'basis_v', 'normal_outward'):
            w[key] = [round(v, 12) for v in _rz(sp[0], w[key])]
        n = w['normal_outward']
        w['plane_abcd'] = [*n, round(-sum(a * b for a, b in zip(n, w['origin_xyz'])), 9)]
    room = out.setdefault('room', {})
    room['spawn'] = {'x': float(spawn[0]), 'y': float(spawn[1]), 'yaw': float(spawn[2])}
    room['to_scene'] = {'yaw': sp[0], 'x': sp[1], 'y': sp[2]}
    return out


def transform_stands(doc, spawn):
    """Stands (`{"stands": [{"x", "y", "yaw", ...}]}`, room frame) in the spawn frame; other keys are kept."""
    sp = spawn_to_scene(spawn)
    out = copy.deepcopy(doc)
    for st in out['stands']:
        x, y, _ = _point(sp, [st['x'], st['y'], 0.0])
        st['x'], st['y'], st['yaw'] = round(x, 9), round(y, 9), round(st.get('yaw', 0.0) + sp[0], 9)
    return out


def transform_pcd(src, dst, spawn):
    """room_walls.pcd (ascii, x y z label) into the spawn frame."""
    sp = spawn_to_scene(spawn)
    header, rows, in_data = [], [], False
    with open(src) as f:
        for line in f:
            if in_data and line.strip():
                p = line.split()
                x, y, z = _point(sp, [float(p[0]), float(p[1]), float(p[2])])
                rows.append(f'{x:.4f} {y:.4f} {z:.4f} {" ".join(p[3:])}\n')
            else:
                header.append(line)
                if line.startswith('DATA'):
                    in_data = True
    with open(dst, 'w') as f:
        f.writelines(header)
        f.writelines(rows)
    return len(rows)


def transform_scene_model(doc, spawn):
    """room_scene.yaml (`objects:` boxes, planning-scene collision objects) into the spawn frame."""
    sp = spawn_to_scene(spawn)
    q = (math.cos(sp[0] / 2), 0.0, 0.0, math.sin(sp[0] / 2))
    out = copy.deepcopy(doc)
    for o in out.get('objects', []):
        pose = o.setdefault('pose', {})
        pose['position'] = [round(v, 9) for v in _point(sp, pose.get('position', [0, 0, 0]))]
        x, y, z, w = pose.get('orientation_xyzw', (0, 0, 0, 1))
        qw, qx, qy, qz = ww.quat_mul(q, (w, x, y, z))
        pose['orientation_xyzw'] = [round(v, 12) for v in (qx, qy, qz, qw)]
    return out


# ------------------------------------------------------------------ geometry
def face_names(scene):
    """{face id: name} of a room scene (`wall_<id>` for an entry without a name)."""
    return {w['id']: w.get('name') or f'wall_{w["id"]}' for w in scene['walls']}


def room_primitives(scene, wall_ids=None, with_obstacles=True):
    """Primitives of a room scene: one box per face (thickness from the room block), plus the implicit floor."""
    room = scene['room']
    t = float(room.get('thickness', 0.1))
    prims = ww.walls_from_scan(scene, t, wall_ids, with_obstacles)
    names = face_names(scene)
    for p in prims:   # wall_<id>[_<piece>] -> room_<face>[_<piece>], the names the Gazebo world uses
        if p.name.startswith('wall_'):
            ident, _, piece = p.name[len('wall_'):].partition('_')
            p.name = f'room_{names[int(ident)]}' + (f'_{piece}' if piece else '')
    if not room.get('floor') and wall_ids is None:
        prims.append(implicit_floor(scene))
    return prims


def implicit_floor(scene):
    """The collision floor of a room with no floor face: a box whose top is FLOOR_GAP_M below z = 0."""
    room = scene['room']
    t = float(room.get('thickness', 0.1))
    cx, cy = room.get('center', (0.0, 0.0))
    yaw, tx, ty = room_transform(scene)
    x, y, _ = _point((yaw, tx, ty), [cx, cy, 0.0])
    q = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
    # a rim of one thickness all round, so the walls stand on it
    size = (room['length'] / 2 + t, room['width'] / 2 + t, t / 2)
    return ww.Primitive('room_floor', 'box', (x, y, -FLOOR_GAP_M - t / 2), q, size, 'contact_surface')


def is_room_scene(path_or_dict):
    if isinstance(path_or_dict, dict):
        return bool(path_or_dict.get('room')) and 'walls' in path_or_dict
    try:
        with open(path_or_dict) as f:
            return is_room_scene(json.load(f))
    except (OSError, ValueError):
        return False


# ------------------------------------------------------------------ data files of one room run
def load_room_module():
    """scenario_sync.room: the installed package, else the source tree next to this one."""
    try:
        from scenario_sync import room
        return room
    except ImportError:
        import pathlib
        import sys
        src = pathlib.Path(__file__).resolve().parents[3] / 'common' / 'scenario_sync'
        if not (src / 'scenario_sync' / 'room.py').is_file():
            raise ImportError('scenario_sync.room is not installed and not found in the source tree') from None
        sys.path.insert(0, str(src))
        from scenario_sync import room
        return room


def build(room_yaml, out_dir, spawn=(0.0, 0.0, 0.0), stands=None, step=0.05):
    """Writes the files of one room run into `out_dir` and returns the `KEY=value` dict the runner script reads.

      room_scene.json   sim scene AND planner input, one entry per face, in the robot's start frame (odom)
      room_walls.pcd    every face sampled, label = face id, odom frame: the planning scene's octomap
      room_scene.yaml   the faces as planning-scene collision boxes, odom frame
      room_world.xml    MuJoCo worldbody fragment of the same boxes (what the sim builds from room_scene.json)
      stands.json       the planner's stands moved to odom (only with `stands`)
      room_frame/       what scenario_sync.room generated, in the room frame, untouched
      room_pass.json    face names and ids, spawn, transform: what the scorer and the runner read
    `spawn` = (x, y, yaw) of the robot in the room frame; it must be inside the room (the base is not checked against
    the walls here: the planner's stand check is the judge of where a stand may be).
    """
    import os
    import xml.etree.ElementTree as ET
    import yaml
    room = load_room_module()
    spec = room.RoomSpec.load(room_yaml)
    lo, hi = spec.lo, spec.hi
    if not (lo[0] < spawn[0] < hi[0] and lo[1] < spawn[1] < hi[1]):
        raise ValueError(f'spawn ({spawn[0]}, {spawn[1]}) is not inside the room x {lo[0]:g}..{hi[0]:g}, '
                         f'y {lo[1]:g}..{hi[1]:g}')
    os.makedirs(out_dir, exist_ok=True)
    raw = os.path.join(out_dir, 'room_frame')
    room.generate(spec, raw, step=step, sim_generators=False)
    with open(os.path.join(raw, 'room_scene.json')) as f:
        scene = json.load(f)
    moved = to_spawn_frame(scene, spawn)
    path = lambda n: os.path.join(out_dir, n)   # noqa: E731
    with open(path('room_scene.json'), 'w') as f:
        json.dump(moved, f, indent=2)
    n_pts = transform_pcd(os.path.join(raw, 'room_walls.pcd'), path('room_walls.pcd'), spawn)
    with open(os.path.join(raw, 'room_scene.yaml')) as f:
        model = yaml.safe_load(f)
    with open(path('room_scene.yaml'), 'w') as f:
        yaml.safe_dump(transform_scene_model(model, spawn), f, sort_keys=False)
    prims = room_primitives(moved)
    mj = ET.Element('mujoco', model=f'{spec.name}_world')
    wb = ET.SubElement(mj, 'worldbody')
    for g in ww.primitives_to_geoms(prims):
        wb.append(g)
    ET.indent(mj)
    with open(path('room_world.xml'), 'w') as f:
        f.write(ET.tostring(mj, encoding='unicode') + '\n')
    n_stands = 0
    if stands:
        with open(stands) as f:
            sd = json.load(f)
        with open(path('stands.json'), 'w') as f:
            json.dump(transform_stands(sd, spawn), f, indent=2)
        n_stands = len(sd['stands'])
    names = face_names(moved)
    info = {'room': spec.as_dict(), 'spawn': list(spawn), 'faces': {str(k): v for k, v in names.items()},
            'to_scene': moved['room']['to_scene'], 'geoms': [p.name for p in prims]}
    with open(path('room_pass.json'), 'w') as f:
        json.dump(info, f, indent=2)
    return {'MODE': 'room', 'ROOM_NAME': spec.name, 'SPAWN': ' '.join(f'{v:g}' for v in spawn), 'FACES': ','.join(names.values()),
            'CLOUD_POINTS': n_pts, 'STANDS': n_stands, 'HEIGHT': spec.height,
            'FLOOR_FACE': int(spec.floor)}


def parse_spawn(text):
    """'x,y,yaw' (yaw in radians, optional) -> (x, y, yaw)."""
    v = [float(c) for c in text.replace(' ', ',').split(',') if c]
    if len(v) == 2:
        v.append(0.0)
    if len(v) != 3 or not all(math.isfinite(c) for c in v):
        raise ValueError(f'spawn wants X,Y[,YAW] in metres and radians, got {text!r}')
    return tuple(v)
