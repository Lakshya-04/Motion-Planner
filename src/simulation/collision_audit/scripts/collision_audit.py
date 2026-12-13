#!/usr/bin/env python3
"""Offline collision audit of a sim run: replays the recorded joint states against the planning model.

    collision_audit.py RUN_DIR [--urdf F --srdf F | --profile P] [--wall-scene F | --scene-pcd F] [--joint-log F]
                       [--padding M] [--target-regex RE] [--out FILE] [-- extra collision_audit options]

Finds the run's files, writes RUN_DIR/collision_audit_segments.json (the contact-stage windows, from manager.log with
sim_mujoco's collision_score.py: one definition of the allowed rule) and runs the `collision_audit` binary (moveit_core
PlanningScene + FCL, the SRDF's allowed-collision matrix). Output RUN_DIR/collision_audit.json.
Exit code of the binary: 0 clean and verified, 1 collisions, 3 clean but not verified, 2 bad input.
See docs/collision_audit.md.
"""
import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

JOINT_LOG_NAMES = ('joint_track.csv', 'joint_states.csv')
SCENE_NAMES = ('room_scene.json', os.path.join('data', 'smoke_wall_scene.json'),
               os.path.join('data', 'wall_pass_coverage_scene.json'), 'wall_scene.json')


def _import_collision_score():
    try:
        from sim_mujoco import collision_score as cs
        return cs
    except ImportError:
        src = os.path.abspath(os.path.join(HERE, '..', '..', 'sim_mujoco'))   # source tree
        sys.path.insert(0, src)
        from sim_mujoco import collision_score as cs
        return cs


def first_file(run_dir, names):
    for n in names:
        p = os.path.join(run_dir, n)
        if os.path.isfile(p):
            return p
    return None


def npz_to_joint_log(npz_path, out_csv, run_dir):
    """MuJoCo run_film.npz (render_run.py record: t, q, names, ft, base) -> the joint-log CSV + sidecar.
    t is the sim stamp minus the first force stamp, which is the t = 0 of run.csv (its wall_start is the sidecar's)."""
    import numpy as np
    d = np.load(npz_path, allow_pickle=False)
    t, q, names = d['t'], d['q'], [str(n) for n in d['names']]
    if len(t) == 0:
        raise SystemExit('collision_audit: %s holds no joint states' % npz_path)
    t0 = float(d['ft'][0, 0]) if 'ft' in d.files and len(d['ft']) else float(t[0])
    base = d['base'] if 'base' in d.files else np.zeros((0, 4))
    with open(out_csv, 'w') as f:
        cols = ['t'] + names + (['base_x', 'base_y', 'base_yaw'] if len(base) else [])
        f.write(','.join(cols) + '\n')
        if len(base):
            yaw = np.unwrap(base[:, 3])
            bx, by = (np.interp(t, base[:, 0], base[:, k]) for k in (1, 2))
            byaw = np.interp(t, base[:, 0], yaw)
        for i in range(len(t)):
            row = ['%.4f' % (t[i] - t0)] + ['%.6f' % v for v in q[i]]
            if len(base):
                row += ['%.5f' % bx[i], '%.5f' % by[i], '%.5f' % byaw[i]]
            f.write(','.join(row) + '\n')
    side = os.path.join(run_dir, 'run.csv.start.json')
    if os.path.isfile(side):
        with open(side) as s, open(out_csv + '.start.json', 'w') as o:
            o.write(s.read())
    return out_csv


def write_segments(run_dir, out, target_regex, stages, margin, bridge, trail):
    cs = _import_collision_score()
    mlog = os.path.join(run_dir, 'manager.log')
    if not os.path.isfile(mlog):
        segs, windows = [], []
    else:
        segs, _ = cs.parse_manager_log(cs.load_lines(mlog))
        windows = cs.stage_windows(segs, stages, bridge, trail, default_target=target_regex)
    doc = {'margin_s': margin,
           'segments': [{k: s.get(k) for k in ('label', 'stage', 'face', 't_start', 't_end')} for s in segs],
           'windows': [{'start': w[0], 'end': w[1], 'target': w[2]} for w in windows]}
    with open(out, 'w') as f:
        json.dump(doc, f, indent=1)
    return len(segs), len(windows)


def unwrap_scene(path, run_dir):
    """A scene published on /wall_detector/wall_scene is {"data": "<json>"}; write the inner JSON next to the run."""
    with open(path) as f:
        d = json.load(f)
    if isinstance(d, dict) and isinstance(d.get('data'), str):
        inner = os.path.join(run_dir, 'collision_audit_scene.json')
        with open(inner, 'w') as f:
            f.write(d['data'])
        return inner
    return path


def xacro_files(args, run_dir):
    import xacro
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('mobile_manipulator_description')
    except Exception:  # noqa: BLE001
        share = os.path.abspath(os.path.join(HERE, '..', '..', '..', 'description', 'mobile_manipulator_description'))
    mappings = dict(a.split(':=', 1) for a in args.xacro_args)
    if args.profile:
        mappings['profile'] = args.profile
    out = []
    for sub, name, ext in (('urdf', 'mobile_manipulator.urdf.xacro', 'urdf'), ('srdf', 'mobile_manipulator.srdf.xacro', 'srdf')):
        p = os.path.join(run_dir, 'collision_audit_robot.' + ext)
        with open(p, 'w') as f:
            f.write(xacro.process_file(os.path.join(share, sub, name), mappings=mappings).toxml())
        out.append(p)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--urdf')
    ap.add_argument('--srdf')
    ap.add_argument('--profile', help='mobile_manipulator_description profile for the xacro (when no --urdf/--srdf)')
    ap.add_argument('--xacro-args', nargs='*', default=[], metavar='K:=V', help='more xacro arguments (arm:=ur10e ...)')
    ap.add_argument('--wall-scene', help='wall scene JSON (default: room_scene.json, data/smoke_wall_scene.json, ... in RUN_DIR)')
    ap.add_argument('--scene-pcd', help='ASCII pcd of the scene instead of a wall scene JSON')
    ap.add_argument('--joint-log', help='joint-log CSV (default RUN_DIR/joint_track.csv, or made from run_film.npz)')
    ap.add_argument('--out', help='default RUN_DIR/collision_audit.json')
    ap.add_argument('--target-regex', default='^wall_',
                    help='object the pad may touch in a stage whose label names no room face (single wall: wall_<id>)')
    ap.add_argument('--stages', default=None, help='comma separated contact stages (default: collision_score\'s)')
    ap.add_argument('--stage-margin-s', type=float, default=1.0)
    ap.add_argument('--bridge-gap-s', type=float, default=5.0)
    ap.add_argument('--exit-trail-s', type=float, default=3.0)
    ap.add_argument('--binary', default=os.path.join(HERE, 'collision_audit'))
    ap.add_argument('extra', nargs=argparse.REMAINDER, help='after --: options passed to the binary (--padding M ...)')
    a = ap.parse_args(argv)
    d = a.run_dir
    cs = _import_collision_score()
    stages = tuple((a.stages or ','.join(cs.DEFAULT_STAGES)).split(','))

    jl = a.joint_log or first_file(d, JOINT_LOG_NAMES)
    if jl is None:
        npz = os.path.join(d, 'run_film.npz')
        if not os.path.isfile(npz):
            print('collision_audit: no joint_track.csv or run_film.npz in %s (Gazebo: GZ_PASS_JOINT_LOG=1; MuJoCo: '
                  'MULTI_STAND_FILM=1)' % d, file=sys.stderr)
            return 2
        jl = npz_to_joint_log(npz, os.path.join(d, 'joint_track.csv'), d)
    scene = None
    if not a.scene_pcd:
        scene = a.wall_scene or first_file(d, SCENE_NAMES)
        if scene is None:
            print('collision_audit: no scene (room_scene.json, data/smoke_wall_scene.json) in %s; pass --wall-scene or '
                  '--scene-pcd' % d, file=sys.stderr)
            return 2
        scene = unwrap_scene(scene, d)
    urdf, srdf = a.urdf, a.srdf
    if not (urdf and srdf):
        urdf, srdf = xacro_files(a, d)
    seg_json = os.path.join(d, 'collision_audit_segments.json')
    nseg, nwin = write_segments(d, seg_json, a.target_regex, stages, a.stage_margin_s, a.bridge_gap_s, a.exit_trail_s)
    print('collision_audit: %d manager segments, %d contact-stage windows' % (nseg, nwin))
    cmd = [a.binary, '--urdf', urdf, '--srdf', srdf, '--joint-log', jl, '--segments', seg_json,
           '--out', a.out or os.path.join(d, 'collision_audit.json')]
    cmd += ['--wall-scene', scene] if scene else ['--scene-pcd', a.scene_pcd]
    cmd += [x for x in a.extra if x != '--']
    return subprocess.call(cmd)


if __name__ == '__main__':
    sys.exit(main())
