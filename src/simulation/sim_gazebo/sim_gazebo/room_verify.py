#!/usr/bin/env python3
"""Measured coverage per room face from a recorded Gazebo run (no ROS imports).

    room_verify.py --plan room_plan.json --run run.csv [--verify verify_result.json] [--swath 0.14] [--band 0.02]
                   [--min-force 1.0] [--cell 0.02] [--min-coverage 0.95] [--out room_coverage.json]

The recorder (record_run.py --frame odom) writes the tool point in the world frame and the contact force along the tool.
A sample works a face when it lies within `band` m of the face's plane (the plan's plane, the tcp plane `pad` behind
the physical face) and the force is at least `min-force` N; it covers the cells of the face's (u, v) raster within half a
swath of it (the pad's footprint, the same footprint score_run uses). Coverage of a face is covered cells over the cells
of its extent (the plan's u/v range, already cut to the height band). The total is over all cells of all faces.

This is a measurement of where the tool pressed, independent of what the manager believed it did (the verify result's
`room` block is the manager's own account from column outcomes). Samples are at the ground-truth rate, so a stroke
faster than one cell per sample leaves holes the footprint (swath/2 radius) closes; that is the same assumption as the
single-wall score.

With --verify the result is merged into that file as `room_measured` (every existing key stays) and `room_coverage_passed`
is added: every face at or above --min-coverage. Exit code 0 when it passed, 1 when not, 2 on bad input.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np


class RoomVerifyError(ValueError):
    pass


def load_plan(path):
    with open(path) as fh:
        plan = json.load(fh)
    if plan.get('format') != 'room_plan/1':
        raise RoomVerifyError(f'{path}: not a room_plan/1 file')
    return plan


def load_samples(path):
    """(N, 5) array t x y z force from a record_run.py CSV."""
    rows = []
    with open(path, newline='') as fh:
        for r in csv.DictReader(fh):
            rows.append([float(r[k]) for k in ('t', 'x', 'y', 'z', 'force')])
    return np.array(rows).reshape(-1, 5)


def face_coverage(face, samples, swath=0.14, band=0.02, min_force=1.0, cell=0.02):
    """Coverage of one plan face (a dict of the plan's `faces`) by the samples."""
    o, u, v, n = (np.array(face[k], float) for k in ('origin', 'u', 'v', 'normal'))
    u0, u1 = face['u_range_m']
    v0, v1 = face['v_range_m']
    nu, nv = max(1, int(round((u1 - u0) / cell))), max(1, int(round((v1 - v0) / cell)))
    cu = u0 + (np.arange(nu) + 0.5) * (u1 - u0) / nu
    cv = v0 + (np.arange(nv) + 0.5) * (v1 - v0) / nv
    covered = np.zeros((nu, nv), bool)
    working = 0
    if len(samples):
        rel = samples[:, 1:4] - o
        dist = rel @ n
        mask = (np.abs(dist) <= band) & (samples[:, 4] >= min_force)
        working = int(mask.sum())
        r2 = (swath / 2.0) ** 2
        for p in rel[mask]:
            pu, pv = float(p @ u), float(p @ v)
            iu = np.nonzero(np.abs(cu - pu) <= swath / 2.0)[0]
            iv = np.nonzero(np.abs(cv - pv) <= swath / 2.0)[0]
            if not len(iu) or not len(iv):
                continue
            d2 = (cu[iu, None] - pu) ** 2 + (cv[None, iv] - pv) ** 2
            covered[np.ix_(iu, iv)] |= d2 <= r2
    cells, hit = nu * nv, int(covered.sum())
    return {'patch_id': int(face['patch_id']), 'name': face.get('name', ''), 'kind': face.get('kind', 'wall'),
            'cells': cells, 'covered_cells': hit, 'coverage_percent': round(100.0 * hit / cells, 3),
            'working_samples': working, 'area_m2': round((u1 - u0) * (v1 - v0), 4),
            'full_area_m2': round(float(face.get('full_area_m2', (u1 - u0) * (v1 - v0))), 4)}


def measure(plan, samples, swath=0.14, band=0.02, min_force=1.0, cell=0.02, min_coverage=0.95):
    faces = [face_coverage(f, samples, swath, band, min_force, cell) for f in plan['faces']]
    cells = sum(f['cells'] for f in faces)
    hit = sum(f['covered_cells'] for f in faces)
    total = round(100.0 * hit / cells, 3) if cells else 0.0
    # of the whole faces: the band the plan was cut to (z_band_m) leaves the rest of a wall untouched, that is not hidden here
    for f in faces:
        f['coverage_of_full_face_percent'] = round(f['coverage_percent'] * f['area_m2'] / f['full_area_m2'], 3) if f['full_area_m2'] else 0.0
    full = sum(f['full_area_m2'] for f in faces)
    total_full = round(sum(f['coverage_percent'] / 100.0 * f['area_m2'] for f in faces) / full * 100.0, 3) if full else 0.0
    mn = min((f['coverage_percent'] for f in faces), default=0.0)
    return {'basis': 'tool point within band of the face plane with force >= min_force, footprint swath/2 on the face raster',
            'swath_m': swath, 'band_m': band, 'min_force_n': min_force, 'cell_m': cell, 'samples': int(len(samples)),
            'faces': faces, 'coverage_total_percent': total, 'coverage_min_face_percent': mn,
            'coverage_total_of_full_faces_percent': total_full,
            'min_coverage_percent': round(100.0 * min_coverage, 3),
            'passed': bool(faces) and mn >= 100.0 * min_coverage,
            'z_band_m': plan.get('z_band_m'), 'plan_success': bool(plan.get('success', False))}


def merge_verify(path, block):
    """Adds `room_measured` and `room_coverage_passed` to the verify result (via a temporary file and a rename)."""
    with open(path) as fh:
        doc = json.load(fh)
    doc['room_measured'] = block
    doc['room_coverage_passed'] = block['passed']
    tmp = path + '.tmp'
    with open(tmp, 'w') as fh:
        json.dump(doc, fh, indent=2)
        fh.write('\n')
    os.replace(tmp, path)


def render(block):
    lines = [f"{'face':<10}{'cells':>8}{'covered':>9}{'percent':>9}{'samples':>9}"]
    for f in block['faces']:
        lines.append(f"{f['name']:<10}{f['cells']:>8}{f['covered_cells']:>9}{f['coverage_percent']:>9.2f}{f['working_samples']:>9}")
    lines.append(f"of the whole faces (band {block.get('z_band_m')}): {block['coverage_total_of_full_faces_percent']:.2f} %")
    lines.append(f"total {block['coverage_total_percent']:.2f} %, min face {block['coverage_min_face_percent']:.2f} % "
                 f"(needs {block['min_coverage_percent']:.0f} %): {'PASS' if block['passed'] else 'FAIL'}")
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--plan', required=True)
    ap.add_argument('--run', required=True)
    ap.add_argument('--verify')
    ap.add_argument('--out')
    ap.add_argument('--swath', type=float, default=0.14)
    ap.add_argument('--band', type=float, default=0.02)
    ap.add_argument('--min-force', type=float, default=1.0)
    ap.add_argument('--cell', type=float, default=0.02)
    ap.add_argument('--min-coverage', type=float, default=0.95)
    a = ap.parse_args(argv)
    try:
        if min(a.swath, a.band, a.cell) <= 0 or not 0.0 <= a.min_coverage <= 1.0:
            raise RoomVerifyError('swath, band and cell must be > 0 and min-coverage within 0..1')
        block = measure(load_plan(a.plan), load_samples(a.run), a.swath, a.band, a.min_force, a.cell, a.min_coverage)
        if a.out:
            with open(a.out, 'w') as fh:
                json.dump(block, fh, indent=2)
        if a.verify:
            merge_verify(a.verify, block)
    except (RoomVerifyError, OSError, KeyError, ValueError) as e:
        print(f'room_verify: {e}', file=sys.stderr)
        return 2
    print(render(block))
    return 0 if block['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
