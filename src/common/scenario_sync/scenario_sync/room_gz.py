#!/usr/bin/env python3
"""room_gz: the Gazebo room pass's files from one RoomSpec. No ROS imports.

    python3 -m scenario_sync.room_gz gen          [room.yaml] OUT_DIR [--pad 0.065] [--step 0.05]
    python3 -m scenario_sync.room_gz stand-scenes [room.yaml] OUT_DIR PLAN_JSON [--pad 0.065] [--step 0.02]
                                                  [--clearance 0.03] [--rim 0.10] [--ceiling]

`gen` runs scenario_sync.room.generate (room.sdf, room_scene.json, ... the physical room, closed) and adds

    room_walls.sdf        the same world without the ceiling slab (the stage-1 wall pass runs in it; the arm and the lift
                          may then pass the ceiling plane, the manager does not know about the ceiling yet)
    plan/room_scene.json  the room the coverage planner sees: every face moved `pad` metres out of the room (the
                          tool's tcp plane is `pad` behind the physical face: the tool tip ends 6.5 cm short of the tcp,
                          docs/sim_gazebo.md), same layout as room_scene.json
    spawn.json            the robot's spawn pose (the world origin, yaw 0) and whether it is inside the room

`stand-scenes` writes, for every stand of a room_plan.json (coverage_planner room_plan_tool), the point cloud MoveIt's
planning scene gets while the base stands there, scene_stand_<id>.pcd in the world frame, 1 grid step apart: every face
of the room at `clearance` in front of its physical face, except the contact patch of the faces the stand works on
(the extent of its columns plus `rim`, 0.10 m), which is at the tcp plane. The same convention as walls_scene.pcd of the
single-wall pass (shift_wall_scene.py): the patch keeps the plane the plan uses so docking is unchanged, everything
else keeps the arm's free-space approaches off the physical face.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

from . import room as _room

TCP_PAST_FACE_M = 0.065      # the tcp plane lies this far behind the physical face (tool tip 6.5 cm short of the tcp)
APPROACH_CLEARANCE_M = 0.03  # planning-scene wall in front of the physical face, off the contact patch
PATCH_RIM_M = 0.10          # the contact patch extends this far beyond the stand's columns: the tool mount cylinder (radius 4 cm, its end on the
                             # physical face at contact) must stay inside it, 5 cm left it in the scene plane at the lowest stroke ends (first runs)
SPAWN_MARGIN_M = 0.6         # the origin must be at least this far from every wall (the robot starts there)


def padded_spec(spec, pad):
    """The room of the plan: every face `pad` m further out (the ceiling too, the floor stays at z = 0)."""
    return _room.RoomSpec(length=spec.length + 2 * pad, width=spec.width + 2 * pad, height=spec.height + pad,
                          thickness=spec.thickness, center=spec.center, floor=spec.floor, name=spec.name,
                          frame_id=spec.frame_id)


def spawn_info(spec, margin=SPAWN_MARGIN_M):
    """The robot spawns at the world origin; True when that is inside the room by `margin` from every wall."""
    lo, hi = spec.lo, spec.hi
    gaps = [-lo[0], hi[0], -lo[1], hi[1]]
    return {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'frame': spec.frame_id, 'min_wall_gap_m': round(min(gaps), 4),
            'inside': bool(min(gaps) >= margin), 'margin_m': margin}


def generate_gazebo(spec, out_dir, pad=TCP_PAST_FACE_M, step=0.05, repo=None):
    files, manifest = _room.generate(spec, out_dir, step=step, repo=repo)
    os.makedirs(os.path.join(out_dir, 'plan'), exist_ok=True)
    plan_scene = os.path.join(out_dir, 'plan', 'room_scene.json')
    _room._write_json(plan_scene, _room.room_scene(padded_spec(spec, pad)))
    files['plan_scene'] = plan_scene
    if 'gazebo_sdf' in files:
        scene = _room.room_scene(spec)
        files['gazebo_sdf_walls'] = os.path.join(out_dir, 'room_walls.sdf')
        _room.gazebo_sdf(repo or _room.find_repo(), scene, spec, files['gazebo_sdf_walls'], kinds=('wall',))
    files['spawn'] = os.path.join(out_dir, 'spawn.json')
    _room._write_json(files['spawn'], spawn_info(spec))
    manifest['pad_depth_m'] = pad
    manifest['gz_files'] = {k: os.path.relpath(v, out_dir) for k, v in files.items()}
    return files, manifest


def _grid(lo, hi, step):
    n = max(1, int(round((hi - lo) / step)))
    return np.linspace(lo, hi, n + 1)


def stand_cloud(spec, stand, plan_faces, pad=TCP_PAST_FACE_M, step=0.02, clearance=APPROACH_CLEARANCE_M, rim=PATCH_RIM_M,
                ceiling=False):
    """(N, 4) x y z label for one stand. `stand` is a room_plan.json stand, `plan_faces` its top-level `faces`."""
    by_id = {int(f['patch_id']): f for f in plan_faces}
    rows = []
    for f in spec.faces():
        if f.kind == 'ceiling' and not ceiling:
            continue
        # the extents of this stand's columns on this face, in the physical face's (u, v)
        boxes = []
        for sf in stand.get('faces', []):
            if int(sf['patch_id']) != f.id:
                continue
            pf = by_id[f.id]
            o, u, v = (np.array(pf[k], float) for k in ('origin', 'u', 'v'))
            for c in sf['columns']:
                pts = [o + u * a + v * b for a in (c['u_min'], c['u_max']) for b in (c['v_min'], c['v_max'])]
                pu = [float((p - f.origin) @ f.u) for p in pts]
                pv = [float((p - f.origin) @ f.v) for p in pts]
                boxes.append((min(pu) - rim, max(pu) + rim, min(pv) - rim, max(pv) + rim))
        gu, gv = np.meshgrid(_grid(*f.u_range, step), _grid(*f.v_range, step), indexing='ij')
        on_patch = np.zeros(gu.shape, bool)
        for u0, u1, v0, v1 in boxes:
            on_patch |= (gu >= u0) & (gu <= u1) & (gv >= v0) & (gv <= v1)
        off = np.where(on_patch, -pad, clearance)   # on the patch: the tcp plane, behind the face; else in front of it
        xyz = (f.origin[None, None, :] + gu[..., None] * f.u + gv[..., None] * f.v + off[..., None] * f.n)
        rows.append(np.column_stack([xyz.reshape(-1, 3), np.full(gu.size, f.id)]))
    return np.vstack(rows)


def write_stand_scenes(spec, plan_path, out_dir, pad=TCP_PAST_FACE_M, step=0.02, clearance=APPROACH_CLEARANCE_M,
                       rim=PATCH_RIM_M, ceiling=False):
    with open(plan_path) as fh:
        plan = json.load(fh)
    if plan.get('format') != 'room_plan/1':
        raise _room.RoomError(f'{plan_path}: not a room_plan/1 file')
    os.makedirs(out_dir, exist_ok=True)
    paths = []
    for st in plan['stands']:
        path = os.path.join(out_dir, f'scene_stand_{int(st["id"])}.pcd')
        _room.write_pcd(path, stand_cloud(spec, st, plan['faces'], pad, step, clearance, rim, ceiling))
        paths.append(path)
    return paths


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('gen')
    g.add_argument('args', nargs='+', help='[room.yaml] OUT_DIR')
    g.add_argument('--step', type=float, default=0.05)
    g.add_argument('--repo')
    s = sub.add_parser('stand-scenes')
    s.add_argument('args', nargs='+', help='[room.yaml] OUT_DIR PLAN_JSON')
    s.add_argument('--step', type=float, default=0.02)
    s.add_argument('--clearance', type=float, default=APPROACH_CLEARANCE_M)
    s.add_argument('--rim', type=float, default=PATCH_RIM_M)
    s.add_argument('--ceiling', action='store_true')
    for p in (g, s):
        p.add_argument('--pad', type=float, default=TCP_PAST_FACE_M)
    a = ap.parse_args(argv)
    need = 2 if a.cmd == 'gen' else 3
    try:
        spec = _room.RoomSpec.load(a.args[0] if len(a.args) == need else None)
        if len(a.args) not in (need - 1, need) or not math.isfinite(a.pad) or a.pad < 0:
            raise _room.RoomError('bad arguments')
        if a.cmd == 'gen':
            files, man = generate_gazebo(spec, a.args[-1], a.pad, a.step, a.repo)
            print(json.dumps(man, indent=2))
            return 0 if spawn_info(spec)['inside'] else 3
        paths = write_stand_scenes(spec, a.args[-1], a.args[-2], a.pad, a.step, a.clearance, a.rim, a.ceiling)
        print(f'{len(paths)} stand scene(s) in {a.args[-2]}')
        return 0
    except (_room.RoomError, OSError, TypeError, KeyError) as e:
        print(f'room_gz: {e}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
