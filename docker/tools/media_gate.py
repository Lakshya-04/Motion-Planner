#!/usr/bin/env python3
"""Gate for publishing a run's media (stdlib only, no ROS): PASS only for a run proven good.

    media_gate.py RUN_DIR [--min-coverage 80]

Reads RUN_DIR/verify_result.json and prints `PASS` (exit 0) only when ALL hold, else `FAIL: <reasons>` (exit 1; exit 2 when the
file is missing or not JSON):
  - the verify result passed (`passed` and `passed_overall` (= passed and collisions verified) must each be true when present; neither present fails),
  - `coverage_percent` (0..100) >= --min-coverage (default 80),
  - the `collisions` block (collision scorer) is present with `count` == 0 and `verified` true. A missing
    block means the run was never collision-scored, so it is NOT proven collision-free and fails,
  - `collisions.unmeasured` (contact classes the scorer cannot see, e.g. arm_links) is empty, except for entries named with
    --allow-unmeasured NAME (repeatable; default none). A missing `unmeasured` key counts as empty only if `verified` is true.
"""
import argparse
import json
import os
import sys


def check(verify, min_coverage=80.0, allow_unmeasured=()):
    """-> list of reasons the run fails the gate (empty = PASS)."""
    why = []
    flags = {k: verify[k] for k in ('passed', 'passed_overall') if k in verify}
    if not flags:
        why.append('verify has neither passed nor passed_overall')
    for k, v in flags.items():
        if v is not True:
            why.append('verify did not pass (%s=%r)' % (k, v))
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
    if isinstance(col, dict):
        if col.get('verified') is not True:
            why.append('collisions not verified' + ''.join('; ' + str(r) for r in col.get('unverified_reasons') or []))
        un = col.get('unmeasured') or []
        left = [u for u in un if u not in allow_unmeasured] if isinstance(un, list) else [un]
        if left:
            why.append('unmeasured: ' + ', '.join(map(str, left)))
    return why


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--min-coverage', type=float, default=80.0)
    ap.add_argument('--allow-unmeasured', action='append', default=[], metavar='NAME',
                    help='accept this collisions.unmeasured entry (repeatable; default none)')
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
    why = check(verify, args.min_coverage, args.allow_unmeasured)
    print('FAIL: ' + '; '.join(why) if why else 'PASS')
    return 1 if why else 0


if __name__ == '__main__':
    sys.exit(main())
