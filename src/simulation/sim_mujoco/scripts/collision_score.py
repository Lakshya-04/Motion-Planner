#!/usr/bin/env python3
"""Counts the collisions of a wall run (anything but the tool pad on the target during a contact stage).

    collision_score.py RUN_DIR [--max-collisions N] [--merge-verify] [--out FILE] [--target-regex RE] [--json]

Reads RUN_DIR/manager.log, sim_launch.log, run.csv (or run.csv.contacts.csv from the Gazebo recorder) when present.
--merge-verify adds `collisions` to RUN_DIR/verify_result.json (every existing field stays; `passed_overall` is added).
Exit code 0 when the count is within --max-collisions (default 0), 1 when it is not, 2 on no input at all.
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
    ap.add_argument('--target-regex', default=None,
                    help='name of the surface the tool may touch (default ^wall_0; with a room: any face of it)')
    ap.add_argument('--room-pass', metavar='FILE', help='room_pass.json of a room run (default: RUN_DIR/room_pass.json or '
                    'RUN_DIR/data/room_pass.json when there is one): the tool may touch only the face a segment names')
    ap.add_argument('--target-rule', action='append', default=[], metavar='LABEL_RE=TARGET_RE',
                    help='segment label regex = allowed target regex, first match wins (before the room\'s own rules)')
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
    rules = []
    for r in a.target_rule:
        if '=' not in r:
            ap.error(f'--target-rule wants LABEL_RE=TARGET_RE, got {r!r}')
        rules.append(tuple(r.split('=', 1)))
    room_file = a.room_pass or path('room_pass.json') or path(os.path.join('data', 'room_pass.json'))
    target_regex = a.target_regex
    if room_file:
        with open(room_file) as f:
            names = {int(k): v for k, v in json.load(f)['faces'].items()}
        rules += cs.face_rules(names)
        target_regex = target_regex or cs.room_target_regex(names)
    target_regex = target_regex or r'^wall_0'
    res = cs.score(cs.load_lines(mlog) if mlog else None, cs.load_lines(slog) if slog else None, csv_path, contacts,
                   target_regex=target_regex, target_rules=rules, allowed_stages=tuple(a.stages.split(',')),
                   stage_margin_s=a.stage_margin_s, min_force_n=a.min_force_n, step_s=a.step_s,
                   max_collisions=a.max_collisions, bridge_gap_s=a.bridge_gap_s, exit_trail_s=a.exit_trail_s)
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
              'warnings %d' % (res['count'], a.max_collisions, 'PASS' if res['passed'] else 'FAIL',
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
        for n in res['notes']:
            print('  note:', n)
    return 0 if res['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
