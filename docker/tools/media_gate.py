#!/usr/bin/env python3
"""Gate for publishing a run's media (stdlib only, no ROS): PASS only for a run proven good.

    media_gate.py RUN_DIR [--min-coverage 80]

Reads RUN_DIR/verify_result.json and prints `PASS` (exit 0) only when ALL hold, else `FAIL: <reasons>` (exit 1; exit 2 when the
file is missing or not JSON):
  - the verify result passed (`passed_overall` when present, else `passed`; a missing flag fails),
  - `coverage_percent` (0..100) >= --min-coverage (default 80),
  - the `collisions` block (collision scorer, docs/collision_scorer.md) is present with `count` == 0. A missing block means the
    run was never collision-scored, so it is NOT proven collision-free and fails.
"""
import argparse
import json
import os
import sys


def check(verify, min_coverage=80.0):
    """-> list of reasons the run fails the gate (empty = PASS)."""
    why = []
    flag = verify.get('passed_overall', verify.get('passed'))
    if flag is not True:
        why.append('verify did not pass (%s=%r)' % ('passed_overall' if 'passed_overall' in verify else 'passed', flag))
    cov = verify.get('coverage_percent')
    if isinstance(cov, bool) or not isinstance(cov, (int, float)):
        why.append('coverage_percent missing')
    elif cov < min_coverage:
        why.append('coverage %.1f%% < %.1f%%' % (cov, min_coverage))
    col = verify.get('collisions')
    if not isinstance(col, dict) or isinstance(col.get('count'), bool) or not isinstance(col.get('count'), int):
        why.append('no collisions block: not proven collision-free')
    elif col['count'] != 0:
        why.append('%d collision(s)' % col['count'])
    return why


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--min-coverage', type=float, default=80.0)
    args = ap.parse_args(argv)
    path = os.path.join(args.run_dir, 'verify_result.json')
    try:
        with open(path) as f:
            verify = json.load(f)
        if not isinstance(verify, dict):
            raise ValueError('not an object')
    except (OSError, ValueError) as e:
        print('FAIL: cannot read %s (%s)' % (path, e))
        return 2
    why = check(verify, args.min_coverage)
    print('FAIL: ' + '; '.join(why) if why else 'PASS')
    return 1 if why else 0


if __name__ == '__main__':
    sys.exit(main())
