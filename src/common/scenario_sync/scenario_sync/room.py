#!/usr/bin/env python3
"""room: one enclosed-room description for Gazebo, MuJoCo and the planning scene. No ROS imports.

    python3 -m scenario_sync.room gen   [room.yaml] OUT_DIR [--step 0.05] [--no-sim-generators]
    python3 -m scenario_sync.room check [room.yaml] GEN_DIR [--strict]

A room is an axis-aligned box, x in [cx - length/2, cx + length/2], y likewise with `width`, z in [0, height]. Its
faces are planar patches, the tool works from the inside, so every normal points INTO the room:

    id  name     kind     normal   u        v     u range (m)   v range (m)
    0   east     wall     -x       +y       -z    width         height   (origin: top centre of the face)
    1   north    wall     -y       -x       -z    length        height
    2   west     wall     +x       -y       -z    width         height
    3   south    wall     +y       +x       -z    length        height
    4   ceiling  ceiling  -z       +x       -y    length        width    (origin: centre, z = height)
    5   floor    floor    +z       +x       +y    length        width    (only with `floor: true`)

u x v = normal on every face and, for the walls, u = normal x up and v points down from the origin (the
wall_scene.json convention), so a wall of the room is read by the coverage planner like a single wall. The Gazebo ground
plane is the floor when `floor` is false (MuJoCo then needs the scene's own floor).

`gen` writes, all from the same RoomSpec:
    room_scene.json    wall_scene.json with one entry per face (the planner's input, `kind` marks wall/ceiling/floor)
    room_scene.yaml    scene_model `objects:` boxes (contact_surface), collision objects for the planning scene
    room_walls.pcd     ascii cloud x y z label (label = face id) of every face's surface, `step` m apart
    room.sdf           Gazebo world: closed, door-free, collision + visual, each face a box `thickness` behind its plane
    room_world.xml     MuJoCo <mujoco><worldbody> fragment with the same boxes (include it in a scene)
    room_manifest.json spec, files, point counts
`check` reads those files back (not through the generators) and compares them with the spec: normals into the room,
plane position, extents, the SDF and MJCF boxes against each other, point cloud coverage per face, and that rays from the
room centre in all directions hit a box (enclosed).
"""
import argparse
import json
import math
import os
import sys

import numpy as np

from .check_sync import FAIL, PASS, SKIP, Check, render, verdict
from .scenario_gen import _r, _write_json, find_repo, load_module

KEYS = {'name', 'frame_id', 'length', 'width', 'height', 'thickness', 'center', 'floor'}
UP = np.array([0.0, 0.0, 1.0])


class RoomError(ValueError):
    pass


class RoomSpec:
    def __init__(self, length=4.0, width=3.0, height=2.6, thickness=0.1, center=(0.0, 0.0), floor=False,
                 name='room', frame_id='odom'):
        self.length, self.width, self.height, self.thickness = (float(length), float(width), float(height),
                                                                float(thickness))
        self.center = (float(center[0]), float(center[1]))
        self.floor, self.name, self.frame_id = bool(floor), str(name), str(frame_id)
        bad = [k for k in ('length', 'width', 'height', 'thickness')
               if not (math.isfinite(getattr(self, k)) and getattr(self, k) > 0.0)]
        if bad:
            raise RoomError(f'{", ".join(bad)} must be finite and > 0')
        if not all(math.isfinite(c) for c in self.center):
            raise RoomError('center must be finite')
        if self.thickness > min(self.length, self.width, self.height):
            raise RoomError('thickness must not exceed the smallest room dimension')
        if not self.name or not self.frame_id:
            raise RoomError('name and frame_id must not be empty')

    @classmethod
    def from_dict(cls, d):
        d = dict(d or {})
        unknown = sorted(set(d) - KEYS)
        if unknown:
            raise RoomError(f'unknown key(s) {unknown}; allowed: {sorted(KEYS)}')
        c = d.pop('center', (0.0, 0.0))
        if not isinstance(c, (list, tuple)) or len(c) != 2:
            raise RoomError('center must be [x, y]')
        return cls(center=c, **d)

    @classmethod
    def load(cls, path=None):
        if path is None:
            return cls()
        import yaml
        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f))

    def as_dict(self):
        return {'name': self.name, 'frame_id': self.frame_id, 'length': self.length, 'width': self.width,
                'height': self.height, 'thickness': self.thickness, 'center': list(self.center), 'floor': self.floor}

    @property
    def centre3(self):
        return np.array([self.center[0], self.center[1], self.height / 2.0])

    @property
    def lo(self):
        return np.array([self.center[0] - self.length / 2, self.center[1] - self.width / 2, 0.0])

    @property
    def hi(self):
        return np.array([self.center[0] + self.length / 2, self.center[1] + self.width / 2, self.height])

    def faces(self):
        cx, cy = self.center
        L, W, H = self.length, self.width, self.height
        spec = [  # name, kind, origin, normal, u, v, u half, v range
            ('east', 'wall', (cx + L / 2, cy, H), (-1, 0, 0), W, H),
            ('north', 'wall', (cx, cy + W / 2, H), (0, -1, 0), L, H),
            ('west', 'wall', (cx - L / 2, cy, H), (1, 0, 0), W, H),
            ('south', 'wall', (cx, cy - W / 2, H), (0, 1, 0), L, H),
        ]
        out = []
        for i, (nm, kind, o, n, ulen, vlen) in enumerate(spec):
            n = np.array(n, float)
            u = np.cross(n, UP)
            out.append(Face(i, nm, kind, np.array(o, float), u, -UP, n, (-ulen / 2, ulen / 2), (0.0, vlen)))
        out.append(Face(4, 'ceiling', 'ceiling', np.array([cx, cy, H]), np.array([1.0, 0, 0]),
                        np.array([0, -1.0, 0]), np.array([0, 0, -1.0]), (-L / 2, L / 2), (-W / 2, W / 2)))
        if self.floor:
            out.append(Face(5, 'floor', 'floor', np.array([cx, cy, 0.0]), np.array([1.0, 0, 0]),
                            np.array([0, 1.0, 0]), UP.copy(), (-L / 2, L / 2), (-W / 2, W / 2)))
        return out


class Face:
    """One planar patch: origin on the plane, right-handed (u, v, n), n into the room, extents in (u, v)."""

    def __init__(self, ident, name, kind, origin, u, v, n, u_range, v_range):
        self.id, self.name, self.kind = ident, name, kind
        self.origin, self.u, self.v, self.n = origin, u, v, n
        self.u_range, self.v_range = tuple(u_range), tuple(v_range)

    def point(self, pu, pv):
        return self.origin + self.u * pu + self.v * pv

    @property
    def area(self):
        return (self.u_range[1] - self.u_range[0]) * (self.v_range[1] - self.v_range[0])

    def corners(self):
        return [self.point(a, b) for a in self.u_range for b in self.v_range]


# ------------------------------------------------------------------ scene files
def room_scene(spec):
    walls = []
    for f in spec.faces():
        walls.append({
            'id': f.id, 'name': f.name, 'kind': f.kind,
            'plane_abcd': [_r(x) for x in list(f.n) + [-float(f.n @ f.origin)]],
            'origin_xyz': [_r(x) for x in f.origin], 'basis_u': [_r(x) for x in f.u],
            'basis_v': [_r(x) for x in f.v], 'normal_outward': [_r(x) for x in f.n],
            'u_range_m': [_r(x) for x in f.u_range], 'v_range_m': [_r(x) for x in f.v_range],
            'observed_area_m2': _r(f.area, 4), 'observed_fraction': 1.0})
    return {'frame_id': spec.frame_id, 'units': 'meters',
            'note': f'Generated by scenario_sync.room from room {spec.name!r}; do not edit, change the room spec. '
                    'Normals point into the room (the tool side).',
            'room': spec.as_dict(), 'walls': walls, 'obstacles': []}


def face_boxes(spec):
    """(face, centre, rotation columns u v n, size (su, sv, thickness)) of the box behind each face."""
    out = []
    for f in spec.faces():
        cu, cv = sum(f.u_range) / 2, sum(f.v_range) / 2
        c = f.point(cu, cv) - f.n * spec.thickness / 2
        out.append((f, c, np.column_stack([f.u, f.v, f.n]),
                    (f.u_range[1] - f.u_range[0], f.v_range[1] - f.v_range[0], spec.thickness)))
    return out


def scene_model(spec):
    from .geometry import quat_from_matrix
    objs = []
    for f, c, R, size in face_boxes(spec):
        q = quat_from_matrix([R[:, 0], R[:, 1], R[:, 2]])   # (x, y, z, w)
        objs.append({'id': f'room_{f.name}', 'type': 'box', 'role': 'contact_surface',
                     'size': [_r(s) for s in size],
                     'pose': {'position': [_r(x) for x in c], 'orientation_xyzw': [_r(x, 9) for x in q]}})
    return {'frame_id': spec.frame_id, 'objects': objs}


def surface_points(spec, step=0.05):
    """(N, 4) array x y z label, the face surfaces sampled every `step` metres with both edges included."""
    rows = []
    for f in spec.faces():
        nu = max(1, int(round((f.u_range[1] - f.u_range[0]) / step)))
        nv = max(1, int(round((f.v_range[1] - f.v_range[0]) / step)))
        for a in np.linspace(*f.u_range, nu + 1):
            for b in np.linspace(*f.v_range, nv + 1):
                rows.append(list(f.point(a, b)) + [f.id])
    return np.array(rows)


def write_pcd(path, pts):
    with open(path, 'w') as fh:
        fh.write('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z label\nSIZE 4 4 4 4\n'
                 f'TYPE F F F U\nCOUNT 1 1 1 1\nWIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 f'POINTS {len(pts)}\nDATA ascii\n')
        for p in pts:
            fh.write(f'{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {int(p[3])}\n')


def read_pcd(path):
    rows, data = [], False
    with open(path) as fh:
        for line in fh:
            if data and line.strip():
                rows.append([float(x) for x in line.split()])
            elif line.startswith('DATA'):
                data = True
    return np.array(rows)


# ------------------------------------------------------------------ simulator generators (by path)
def _sim_dir(repo, sim, mod):
    return os.path.join(repo, 'src', 'simulation', sim, mod, 'wall_world.py')


def gazebo_sdf(repo, scene, spec, out_path, kinds=None):
    """room.sdf; `kinds` (e.g. ('wall',)) keeps only the faces of those kinds (None = every face)."""
    wg = load_module(_sim_dir(repo, 'sim_gazebo', 'sim_gazebo'), '_room_gz_wall_world')
    wg.WALL_THICKNESS = spec.thickness
    shapes = []
    for f in spec.faces():
        if kinds is not None and f.kind not in kinds:
            continue
        s = wg.wall_scene_shapes(scene, f.id)[0]
        s.name = f'room_{f.name}'
        shapes.append(s)
    with open(out_path, 'w') as fh:
        fh.write(wg.build_world_sdf(shapes, world_name=spec.name))
    return len(shapes)


def mujoco_world(repo, scene, spec, out_path):
    import xml.etree.ElementTree as ET
    mw = load_module(_sim_dir(repo, 'sim_mujoco', 'sim_mujoco'), '_room_mj_wall_world')
    prims = mw.walls_from_scan(scene, thickness=spec.thickness)
    names = {f.id: f'room_{f.name}' for f in spec.faces()}
    for p in prims:
        p.name = names[int(p.name.split('_')[1])]
    root = ET.Element('mujoco', model=f'{spec.name}_world')
    wb = ET.SubElement(root, 'worldbody')
    for g in mw.primitives_to_geoms(prims):
        wb.append(g)
    ET.indent(root)
    with open(out_path, 'w') as fh:
        fh.write(ET.tostring(root, encoding='unicode') + '\n')
    return len(prims)


def generate(spec, out_dir, step=0.05, repo=None, sim_generators=True):
    import yaml
    os.makedirs(out_dir, exist_ok=True)
    p = lambda n: os.path.join(out_dir, n)   # noqa: E731
    scene = room_scene(spec)
    files = {'scene': p('room_scene.json'), 'scene_model': p('room_scene.yaml'), 'pcd': p('room_walls.pcd')}
    _write_json(files['scene'], scene)
    with open(files['scene_model'], 'w') as fh:
        yaml.safe_dump(scene_model(spec), fh, sort_keys=False)
    pts = surface_points(spec, step)
    write_pcd(files['pcd'], pts)
    skipped = []
    repo = (repo or find_repo()) if sim_generators else None
    if repo:
        files['gazebo_sdf'], files['mujoco_xml'] = p('room.sdf'), p('room_world.xml')
        gazebo_sdf(repo, scene, spec, files['gazebo_sdf'])
        mujoco_world(repo, scene, spec, files['mujoco_xml'])
    else:
        skipped = ['room.sdf', 'room_world.xml']
    manifest = {'room': spec.as_dict(), 'files': {k: os.path.basename(v) for k, v in files.items()},
                'faces': [f.name for f in spec.faces()], 'points': int(len(pts)), 'step_m': step, 'skipped': skipped}
    files['manifest'] = p('room_manifest.json')
    _write_json(files['manifest'], manifest)
    return files, manifest


# ------------------------------------------------------------------ readers (independent of the generators)
def _boxes_from_sdf(path):
    import xml.etree.ElementTree as ET
    from .geometry import matrix_from_rpy
    out = []
    for m in ET.parse(path).getroot().iter('model'):
        col = m.find('link/collision/geometry/box/size')
        pose = m.find('pose')
        if col is None or pose is None:
            continue
        x = [float(t) for t in pose.text.split()]
        size = [float(t) for t in col.text.split()]
        vis = m.find('link/visual/geometry/box/size')
        out.append({'name': m.get('name'), 'centre': np.array(x[:3]), 'R': matrix_from_rpy(*x[3:6]),
                    'size': np.array(size), 'visual_ok': vis is not None and vis.text.split() == col.text.split()})
    return out


def _boxes_from_mjcf(path):
    import xml.etree.ElementTree as ET
    from .geometry import matrix_from_quat_xyzw
    out = []
    for g in ET.parse(path).getroot().iter('geom'):
        if g.get('type') != 'box':
            continue
        w, x, y, z = (float(t) for t in g.get('quat').split())
        out.append({'name': g.get('name'), 'centre': np.array([float(t) for t in g.get('pos').split()]),
                    'R': matrix_from_quat_xyzw((x, y, z, w)),
                    'size': 2 * np.array([float(t) for t in g.get('size').split()]), 'visual_ok': True})
    return out


def _front_face(box, room_centre):
    """(normal into the room, plane offset n.p, u axis, v axis, u range, v range) of a thin box's room-side face."""
    k = int(np.argmin(box['size']))
    n = box['R'][:, k]
    if n @ (room_centre - box['centre']) < 0:
        n = -n
    others = [i for i in range(3) if i != k]
    half = box['size'][k] / 2
    p0 = box['centre'] + n * half
    return n, float(n @ p0), box['R'][:, others[0]], box['R'][:, others[1]], p0, box['size'][others[0]], \
        box['size'][others[1]], box['size'][k]


def _match_boxes(spec, boxes, label, tol):
    """One row set: every face matched by exactly one box (plane, extents, thickness), no extra boxes."""
    rows, c = [], spec.centre3
    faces = spec.faces()
    rows.append(Check(label, 'box count', PASS if len(boxes) == len(faces) else FAIL,
                      f'{len(boxes)} boxes for {len(faces)} faces'))
    used = set()
    for f in faces:
        best, err = None, None
        for i, b in enumerate(boxes):
            n, off, ua, va, p0, su, sv, th = _front_face(b, c)
            if abs(float(n @ f.n) - 1.0) > 1e-6:
                continue
            e = abs(off - float(f.n @ f.origin))
            if err is None or e < err:
                best, err = (i, b, p0, su, sv, th), e
        if best is None:
            rows.append(Check(label, f'{f.name} face', FAIL, 'no box with that inward normal'))
            continue
        i, b, p0, su, sv, th = best
        used.add(i)
        fc = f.point(sum(f.u_range) / 2, sum(f.v_range) / 2)
        in_plane = float(np.linalg.norm((p0 - fc) - f.n * float((p0 - fc) @ f.n)))
        dims = sorted([su, sv])
        want = sorted([f.u_range[1] - f.u_range[0], f.v_range[1] - f.v_range[0]])
        ext = max(abs(a - b2) for a, b2 in zip(dims, want))
        ok = err <= tol and in_plane <= tol and ext <= tol and abs(th - spec.thickness) <= tol
        rows.append(Check(label, f'{f.name} face', PASS if ok else FAIL,
                          f'plane off {err * 1000:.2f} mm, centre off {in_plane * 1000:.2f} mm, extent err '
                          f'{ext * 1000:.2f} mm, thickness {th:.3f} m ({b["name"]})'))
    if len(used) != len(boxes) and len(boxes) >= len(faces):
        rows.append(Check(label, 'extra boxes', FAIL, f'{len(boxes) - len(used)} box(es) match no face'))
    bad = [b['name'] for b in boxes if not b['visual_ok']]
    if bad:
        rows.append(Check(label, 'visual = collision', FAIL, f'visual box differs or is missing: {bad}'))
    return rows


def _ray_hits(box, o, d):
    """Distance to the first hit of the ray o + t d with an oriented box, or None."""
    lo, hi = -box['size'] / 2, box['size'] / 2
    ol, dl = box['R'].T @ (o - box['centre']), box['R'].T @ d
    t0, t1 = 0.0, math.inf
    for k in range(3):
        if abs(dl[k]) < 1e-12:
            if ol[k] < lo[k] or ol[k] > hi[k]:
                return None
        else:
            a, b = (lo[k] - ol[k]) / dl[k], (hi[k] - ol[k]) / dl[k]
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    return t0 if t0 <= t1 else None


def _enclosed(spec, boxes, label, n_dirs=400):
    rng = np.random.default_rng(0)
    dirs = rng.normal(size=(n_dirs, 3))
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    axes = np.vstack([np.eye(3), -np.eye(3)])
    dirs = np.vstack([dirs, axes])
    if not spec.floor:
        dirs = dirs[dirs[:, 2] >= -1e-9]      # the Gazebo ground plane / the scene's floor closes the bottom
    o = spec.centre3
    misses = sum(1 for d in dirs if all(_ray_hits(b, o, d) is None for b in boxes))
    return Check(label, 'enclosed', PASS if misses == 0 else FAIL,
                 f'{len(dirs) - misses}/{len(dirs)} rays from the room centre hit a wall'
                 + ('' if spec.floor else ' (downward rays skipped: no floor face)'))


def check_scene(spec, doc, tol=1e-4):
    L, rows, faces = 'room_scene.json', [], spec.faces()
    walls = doc.get('walls', [])
    rows.append(Check(L, 'frame', PASS if doc.get('frame_id') == spec.frame_id else FAIL,
                      f'{doc.get("frame_id")!r} vs {spec.frame_id!r}'))
    rows.append(Check(L, 'face count', PASS if len(walls) == len(faces) else FAIL,
                      f'{len(walls)} walls for {len(faces)} faces'))
    c = spec.centre3
    for f in faces:
        w = next((x for x in walls if x.get('id') == f.id), None)
        if w is None:
            rows.append(Check(L, f'{f.name}', FAIL, 'missing'))
            continue
        n, u, v, o = (np.array(w[k], float) for k in ('normal_outward', 'basis_u', 'basis_v', 'origin_xyz'))
        into = float(n @ (c - o))
        hand = float(np.linalg.norm(np.cross(u, v) - n))
        ok_n = np.allclose(n, f.n, atol=tol) and into > 0
        ok_p = abs(float(n @ o) - float(f.n @ f.origin)) <= tol
        ext = max(abs(a - b) for a, b in zip(list(w['u_range_m']) + list(w['v_range_m']),
                                             list(f.u_range) + list(f.v_range)))
        # the extent also has to span the room: the four corners must lie on the room box
        corners_ok = all(np.all(p >= spec.lo - 1e-3) and np.all(p <= spec.hi + 1e-3)
                         for p in (np.array(w['origin_xyz']) + u * a + v * b
                                   for a in w['u_range_m'] for b in w['v_range_m']))
        ok = ok_n and ok_p and ext <= tol and hand <= tol and corners_ok and w.get('kind') == f.kind
        rows.append(Check(L, f'{f.name} face', PASS if ok else FAIL,
                          f'normal into room {into:.2f} m from the centre, u x v = n err {hand:.1e}, extent err '
                          f'{ext * 1000:.3f} mm, kind {w.get("kind")}, corners on room box {corners_ok}'))
    return rows


def check_pcd(spec, pts, step, label='room_walls.pcd'):
    rows = []
    faces = {f.id: f for f in spec.faces()}
    labels = set(int(x) for x in pts[:, 3])
    rows.append(Check(label, 'labels', PASS if labels == set(faces) else FAIL, f'{sorted(labels)} vs {sorted(faces)}'))
    for f in faces.values():
        p = pts[pts[:, 3] == f.id][:, :3]
        if not len(p):
            rows.append(Check(label, f'{f.name} points', FAIL, 'no points'))
            continue
        d = np.abs((p - f.origin) @ f.n).max()
        uu, vv = (p - f.origin) @ f.u, (p - f.origin) @ f.v
        slack = 1e-3
        inside = (uu.min() >= f.u_range[0] - slack and uu.max() <= f.u_range[1] + slack and
                  vv.min() >= f.v_range[0] - slack and vv.max() <= f.v_range[1] + slack)
        gap_u, gap_v = np.diff(np.unique(np.round(uu, 3))).max(initial=0), np.diff(np.unique(np.round(vv, 3))).max(initial=0)
        spans = (abs(uu.min() - f.u_range[0]) <= slack and abs(uu.max() - f.u_range[1]) <= slack and
                 abs(vv.min() - f.v_range[0]) <= slack and abs(vv.max() - f.v_range[1]) <= slack)
        ok = d <= 1e-3 and inside and spans and max(gap_u, gap_v) <= step * 1.5
        rows.append(Check(label, f'{f.name} points', PASS if ok else FAIL,
                          f'{len(p)} points, off plane {d * 1000:.2f} mm, spans the face {spans}, largest gap '
                          f'{max(gap_u, gap_v) * 100:.1f} cm'))
    return rows


def run_checks(spec, gen_dir, step=0.05, tol=1e-3):
    p = lambda n: os.path.join(gen_dir, n)   # noqa: E731
    rows = check_scene(spec, json.load(open(p('room_scene.json'))))
    rows += check_pcd(spec, read_pcd(p('room_walls.pcd')), step)
    boxes = {}
    for label, fname, reader in (('room.sdf', 'room.sdf', _boxes_from_sdf),
                                 ('room_world.xml', 'room_world.xml', _boxes_from_mjcf)):
        if not os.path.exists(p(fname)):
            rows.append(Check(label, 'file', SKIP, 'not generated (no simulator generators)'))
            continue
        boxes[label] = reader(p(fname))
        rows += _match_boxes(spec, boxes[label], label, tol)
        rows.append(_enclosed(spec, boxes[label], label))
    if len(boxes) == 2:
        a, b = boxes['room.sdf'], boxes['room_world.xml']
        worst = 0.0
        for x in a:
            y = min(b, key=lambda q: np.linalg.norm(q['centre'] - x['centre']), default=None)
            if y is not None:
                worst = max(worst, float(np.linalg.norm(x['centre'] - y['centre'])),
                            float(np.abs(np.sort(x['size']) - np.sort(y['size'])).max()))
        rows.append(Check('sdf vs mjcf', 'same boxes', PASS if worst <= tol and len(a) == len(b) else FAIL,
                          f'{len(a)} vs {len(b)} boxes, worst centre/size difference {worst * 1000:.3f} mm'))
    if os.path.exists(p('room_scene.yaml')):
        import yaml
        objs = yaml.safe_load(open(p('room_scene.yaml')))['objects']
        want = {f'room_{f.name}': s for f, _, _, s in face_boxes(spec)}
        ok = {o['id'] for o in objs} == set(want) and all(
            np.allclose(o['size'], want[o['id']], atol=1e-5) for o in objs)
        rows.append(Check('room_scene.yaml', 'collision objects', PASS if ok else FAIL,
                          f'{len(objs)} boxes, ids and sizes {"match" if ok else "differ from"} the spec'))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('gen', 'check'):
        s = sub.add_parser(name)
        s.add_argument('args', nargs='+', help='[room.yaml] DIR')
        s.add_argument('--step', type=float, default=0.05)
        s.add_argument('--repo')
        s.add_argument('--no-sim-generators', action='store_true')
        s.add_argument('--strict', action='store_true')
        s.add_argument('--format', default='text')
    a = ap.parse_args(argv)
    try:
        spec = RoomSpec.load(a.args[0] if len(a.args) > 1 else None)
    except (RoomError, OSError, TypeError) as e:
        print(f'room: {e}', file=sys.stderr)
        return 2
    d = a.args[-1]
    if a.cmd == 'gen':
        files, man = generate(spec, d, a.step, a.repo, not a.no_sim_generators)
        print(json.dumps(man, indent=2))
        return 0
    rows = run_checks(spec, d, a.step)
    print(render(rows, a.format))
    return verdict(rows, a.strict)


if __name__ == '__main__':
    sys.exit(main())
