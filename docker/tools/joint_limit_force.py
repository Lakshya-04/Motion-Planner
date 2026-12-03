#!/usr/bin/env python3
"""Do contact-force bursts coincide with a joint sitting near its limit?

ROS-free (numpy + stdlib). Inputs:
  * a joint log CSV (t, one column per joint, radians): sim_gazebo/scripts/joint_track_log.py (GZ_PASS_JOINT_LOG,
    t = seconds since the logger started) or mp_rviz/scripts/mp_joint_logger.py (t = wall clock, sorted columns);
  * run.csv (t,x,y,z,force,active[,tilt_deg]) of the pass recorder, t = seconds since the recording started;
  * the arm's xacro/URDF, for the position limits. `<xacro:sa_joint ... n= lower= upper=>` calls (the repo's serial
    arms, joint name = prefix + 'joint' + n) and plain `<joint><limit lower= upper=>` elements are read; the
    ${...} expressions may use pi only.

The joint log is rebased to its first sample, then shifted by --joint-offset seconds (the logger and the recorder
start at different moments; the offset is NOT measured, pass it if you know it) and linearly interpolated onto the
run.csv times. Samples of run.csv outside the joint log's span are dropped. A contact stroke is a maximal run of
consecutive samples with active == 1. Per stroke: force median / p95 / peak, the fraction of samples with any joint
within --margin rad of a limit (and which joint), and the Pearson and Spearman correlation between the distance to
the nearest limit and the force (a negative value = force rises as a joint nears its limit). Distances are taken
over the joints present in both the log and the limits (joints with a +-2 pi range are included; pass
--ignore-wide to skip ranges of 2 pi or more).

usage: joint_limit_force.py JOINTS.csv RUN.csv --urdf ARM.xacro [--margin 0.05] [--joint-offset 0] [--json]
"""
import argparse
import ast
import csv
import json
import math
import re
import sys

import numpy as np


def _eval(expr):
    """Evaluate a ${...} arithmetic expression over numbers and pi (no names, calls or attributes)."""
    expr = expr.strip()
    m = re.fullmatch(r'\$\{(.*)\}', expr)
    if m:
        expr = m.group(1)

    def ev(n):
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)):
            return float(n.value)
        if isinstance(n, ast.Name) and n.id == 'pi':
            return math.pi
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.USub, ast.UAdd)):
            v = ev(n.operand)
            return -v if isinstance(n.op, ast.USub) else v
        if isinstance(n, ast.BinOp) and isinstance(n.op, (ast.Add, ast.Sub, ast.Mult, ast.Div)):
            a, b = ev(n.left), ev(n.right)
            return {ast.Add: a + b, ast.Sub: a - b, ast.Mult: a * b, ast.Div: a / b if b else math.nan}[type(n.op)]
        raise ValueError('unsupported expression: %r' % expr)
    return ev(ast.parse(expr, mode='eval').body)


def _attrs(tag):
    return dict(re.findall(r'([\w:]+)\s*=\s*"([^"]*)"', tag))


def parse_limits(path, prefix='arm_'):
    """{joint name: (lower, upper)} from an xacro/URDF. `prefix` resolves ${prefix} in sa_joint calls."""
    text = open(path, encoding='utf-8').read()
    text = re.sub(r'<!--.*?-->', '', text, flags=re.S)
    limits = {}
    for tag in re.findall(r'<xacro:sa_joint\b[^>]*?/?>', text, flags=re.S):
        a = _attrs(tag)
        if {'n', 'lower', 'upper'} <= a.keys():
            pre = a.get('prefix', '${prefix}').replace('${prefix}', prefix)
            limits['%sjoint%s' % (pre, a['n'])] = (_eval(a['lower']), _eval(a['upper']))
    for m in re.finditer(r'<joint\b([^>]*)>(.*?)</joint>', text, flags=re.S):
        a = _attrs(m.group(1))
        lim = re.search(r'<limit\b[^>]*>', m.group(2))
        if lim and a.get('type') in ('revolute', 'prismatic') and 'name' in a:
            la = _attrs(lim.group(0))
            if 'lower' in la and 'upper' in la and '${' not in a['name']:
                limits[a['name']] = (_eval(la['lower']), _eval(la['upper']))
    return limits


def load_joints(path):
    with open(path, newline='') as f:
        rows = list(csv.reader(f))
    head, body = rows[0], [r for r in rows[1:] if len(r) == len(rows[0])]
    arr = np.array([[float(x) for x in r] for r in body]) if body else np.empty((0, len(head)))
    return head[1:], arr[:, 0], arr[:, 1:]


def load_run(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in ('t', 'force', 'active')}


def rank(a):
    order = np.argsort(a, kind='mergesort')
    r = np.empty(len(a))
    r[order] = np.arange(len(a))
    for v in np.unique(a):          # average ranks of ties
        idx = a == v
        if idx.sum() > 1:
            r[idx] = r[idx].mean()
    return r


def corr(x, y):
    if len(x) < 3 or np.std(x) == 0 or np.std(y) == 0:
        return math.nan
    return float(np.corrcoef(x, y)[0, 1])


def strokes(active):
    """[(start, stop)) index ranges of maximal runs with active > 0.5."""
    a = np.asarray(active) > 0.5
    d = np.diff(np.concatenate(([0], a.astype(int), [0])))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def analyse(names, jt, jq, run, limits, margin=0.05, joint_offset=0.0, ignore_wide=False):
    use = [i for i, n in enumerate(names) if n in limits
           and not (ignore_wide and limits[n][1] - limits[n][0] >= 2 * math.pi - 1e-9)]
    if not use:
        raise SystemExit('no joint column matches a limit from the URDF (columns: %s)' % ', '.join(names))
    jn = [names[i] for i in use]
    lo = np.array([limits[n][0] for n in jn])
    hi = np.array([limits[n][1] for n in jn])
    t = jt - jt[0] + joint_offset
    ok = (run['t'] >= t[0]) & (run['t'] <= t[-1])
    q = np.column_stack([np.interp(run['t'], t, jq[:, i]) for i in use])
    dist = np.minimum(q - lo, hi - q)              # per joint, negative = beyond the limit
    nearest = np.argmin(dist, axis=1)
    dmin = dist[np.arange(len(dist)), nearest]
    out = {'joints': jn, 'margin_rad': margin, 'joint_offset_s': joint_offset, 'strokes': []}
    for k, (s, e) in enumerate(strokes(run['active'])):
        sel = np.zeros(len(ok), bool)
        sel[s:e] = True
        sel &= ok
        if not sel.any():
            continue
        f, d = run['force'][sel], dmin[sel]
        per_joint = {n: float(np.mean(dist[sel][:, j] <= margin)) for j, n in enumerate(jn)}
        out['strokes'].append({
            'stroke': k, 't0': float(run['t'][sel][0]), 't1': float(run['t'][sel][-1]), 'samples': int(sel.sum()),
            'force_median': float(np.median(f)), 'force_p95': float(np.percentile(f, 95)), 'force_peak': float(f.max()),
            'near_limit_fraction': float(np.mean(d <= margin)), 'near_limit_by_joint': per_joint,
            'min_limit_distance': float(d.min()), 'nearest_joint_at_peak': jn[int(nearest[sel][int(np.argmax(f))])],
            'pearson': corr(d, f), 'spearman': corr(rank(d), rank(f)),
        })
    sel = (run['active'] > 0.5) & ok
    if sel.sum():
        out['all_contact'] = {'samples': int(sel.sum()), 'near_limit_fraction': float(np.mean(dmin[sel] <= margin)),
                              'pearson': corr(dmin[sel], run['force'][sel]),
                              'spearman': corr(rank(dmin[sel]), rank(run['force'][sel]))}
    return out


def fmt(x):
    return 'nan' if x != x else '%.2f' % x


def report(res):
    lines = ['joints: %s' % ', '.join(res['joints']),
             'margin %.3f rad, joint offset %.2f s' % (res['margin_rad'], res['joint_offset_s']),
             'stroke  t0..t1 (s)  n  median  p95  peak  near-limit  min-dist  peak-joint  pearson spearman']
    for s in res['strokes']:
        lines.append('%6d %7.1f..%-7.1f %4d %7.1f %6.1f %6.1f %6.0f%% %9.3f  %s  %s %s' % (
            s['stroke'], s['t0'], s['t1'], s['samples'], s['force_median'], s['force_p95'], s['force_peak'],
            100 * s['near_limit_fraction'], s['min_limit_distance'], s['nearest_joint_at_peak'],
            fmt(s['pearson']), fmt(s['spearman'])))
    a = res.get('all_contact')
    if a:
        lines.append('all contact: n=%d near-limit %.0f%% pearson %s spearman %s' % (
            a['samples'], 100 * a['near_limit_fraction'], fmt(a['pearson']), fmt(a['spearman'])))
    else:
        lines.append('no contact samples inside the joint log span (check --joint-offset)')
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('joints')
    ap.add_argument('run')
    ap.add_argument('--urdf', required=True, help='arm xacro or URDF with the joint limits')
    ap.add_argument('--prefix', default='arm_', help='value of ${prefix} in sa_joint calls (default arm_)')
    ap.add_argument('--margin', type=float, default=0.05, help='rad from a limit that counts as near (default 0.05)')
    ap.add_argument('--joint-offset', type=float, default=0.0, help='seconds added to the rebased joint log times')
    ap.add_argument('--ignore-wide', action='store_true', help='skip joints whose limit range is 2 pi or more')
    ap.add_argument('--json', action='store_true')
    a = ap.parse_args(argv)
    names, jt, jq = load_joints(a.joints)
    res = analyse(names, jt, jq, load_run(a.run), parse_limits(a.urdf, a.prefix), a.margin, a.joint_offset,
                  a.ignore_wide)
    print(json.dumps(res, indent=1) if a.json else report(res))


if __name__ == '__main__':
    sys.exit(main())
