#!/usr/bin/env python3
"""Counts the collisions of a wall run (anything but the tool pad on the target during a contact stage).

    collision_score.py RUN_DIR [--max-collisions N] [--merge-verify] [--out FILE] [--target-regex RE] [--json]

Reads RUN_DIR/manager.log, sim_launch.log, run.csv (or run.csv.contacts.csv from the Gazebo recorder) and collision_audit.json (offline geometric audit) when present.
--merge-verify adds `collisions` to RUN_DIR/verify_result.json (every existing field stays; `passed_overall` is added).
Exit code 0 when the count is within --max-collisions (default 0) and the score is verified, 1 over the limit, 3 within
the limit but not verified (no stage windows, unknown target, clock only fitted and ambiguous; see
`unverified_reasons`), 2 on no input at all.
See docs/collision_scorer.md.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from sim_mujoco import collision_score as cs  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--max-collisions', type=int, default=0)
    ap.add_argument('--merge-verify', action='store_true', help='write collisions into RUN_DIR/verify_result.json')
    ap.add_argument('--out', help='write the collisions JSON here (default RUN_DIR/collisions.json)')
    ap.add_argument('--target-regex', help='surface the tool may touch in a stage whose label names no room face '
                    '(room_east, room_north, room_west, room_south, room_ceiling); e.g. ^wall_0 for the single wall')
    ap.add_argument('--wall-start', type=float, help='wall clock of the run.csv t = 0 (default: RUN_DIR/run.csv.start.json)')
    ap.add_argument('--allow-unverified', action='store_true', help='exit 0 when within the limit even if not verified')
    ap.add_argument('--stages', default=','.join(cs.DEFAULT_STAGES), help='segment stages where tool-on-target is allowed')
    ap.add_argument('--stage-margin-s', type=float, default=1.0)
    ap.add_argument('--bridge-gap-s', type=float, default=5.0, help='stage windows closer than this are one window')
    ap.add_argument('--exit-trail-s', type=float, default=3.0, help='extra time after retract/unload segments')
    ap.add_argument('--min-force-n', type=float, default=2.0)
    ap.add_argument('--step-s', type=float, default=0.01, help='sim scan period behind the summary step counts')
    ap.add_argument('--run-csv')
    ap.add_argument('--json', action='store_true', help='print the full JSON instead of the table')
    a = ap.parse_args(argv)
    d = a.run_dir

    def path(name, override=None):
        p = override or os.path.join(d, name)
        return p if os.path.isfile(p) else None
    mlog, slog = path('manager.log'), path('sim_launch.log')
    csv_path = path('run.csv', a.run_csv)
    contacts = path('run.csv.contacts.csv')
    if not (mlog or slog or csv_path or contacts):
        print(f'collision_score: no manager.log, sim_launch.log or run.csv in {d}', file=sys.stderr)
        return 2
    wall_start = a.wall_start
    start_clock = 'wall' if a.wall_start is not None else 'sim'  # a sidecar without a clock key is an old Gazebo one
    sidecar = os.path.join(d, 'run.csv.start.json')
    if wall_start is None and os.path.isfile(sidecar):
        with open(sidecar) as f:
            side = json.load(f)
            wall_start = float(side['wall_start'])
            start_clock = side.get('clock', 'sim')
    audit = None
    ap_ = path('collision_audit.json')
    if ap_:
        with open(ap_) as f:
            audit = json.load(f)
    res = cs.score(cs.load_lines(mlog) if mlog else None, cs.load_lines(slog) if slog else None, csv_path, contacts,
                   target_regex=a.target_regex, allowed_stages=tuple(a.stages.split(',')),
                   stage_margin_s=a.stage_margin_s, min_force_n=a.min_force_n, step_s=a.step_s,
                   max_collisions=a.max_collisions, wall_start=wall_start, start_clock=start_clock, bridge_gap_s=a.bridge_gap_s, exit_trail_s=a.exit_trail_s, audit=audit)
    with open(a.out or os.path.join(d, 'collisions.json'), 'w') as f:
        f.write(cs.dumps(res) + '\n')
    if a.merge_verify:
        vp = path('verify_result.json')
        if vp:
            with open(vp) as f:
                v = json.load(f)
            with open(vp, 'w') as f:
                f.write(cs.dumps(cs.merge_into_verify(v, res)) + '\n')
        else:
            print('collision_score: no verify_result.json to merge into', file=sys.stderr)
    if a.json:
        print(cs.dumps(res))
    else:
        print('collisions: %d (limit %d) -> %s; %.2f s, max penetration %.4f m, max force %.1f N, planner truncation '
              'warnings %d' % (res['count'], a.max_collisions, ('PASS' if res['passed'] else 'FAIL') + (', verified' if res['verified'] else ', NOT VERIFIED'),
                               res['total_duration_s'], res['max_penetration_m'], res['max_force_n'],
                               res['planner_truncation_warnings']))
        for k, v in sorted(res['by_link_pair'].items()):
            print('  %-60s n=%d %.2f s depth %.4f m force %.1f N' % (k, v['count'], v['duration_s'], v['max_depth_m'],
                                                                      v['max_force_n']))
        for k, v in sorted(res['by_segment'].items()):
            print('  segment %-40s %d' % (k, v))
        al = res['alignment']
        print('  clock fit: %s offset %s inside %s of %d force samples' % (al['method'], al['offset_s'],
                                                                         al['inside_fraction'], al['force_samples']))
        for n in res['unverified_reasons']:
            print('  unverified:', n)
        if res['unmeasured']:
            print('  unmeasured:', ', '.join(res['unmeasured']))
        for n in res['notes']:
            print('  note:', n)
    if not res['passed']:
        return 1
    return 0 if (res['verified'] or a.allow_unverified) else 3


if __name__ == '__main__':
    sys.exit(main())
