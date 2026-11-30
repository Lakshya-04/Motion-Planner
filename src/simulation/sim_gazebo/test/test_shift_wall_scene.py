"""shift_wall_scene.py sim_wall_pcd: the planner's wall covers the whole sim wall, not the patch only (no ROS)."""
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, 'data')
spec = importlib.util.spec_from_file_location('shift_wall_scene', os.path.join(HERE, '..', 'scripts', 'shift_wall_scene.py'))
sws = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sws)


def points(path):
    lines = open(path).read().splitlines()
    return [tuple(map(float, ln.split()[:3])) for ln in lines[lines.index('DATA ascii') + 1:] if ln.strip()]


def run(tmp_path, dy=0.3, width=0.9):
    old, sys.argv = sys.argv, ['shift_wall_scene.py', DATA, str(tmp_path), '0.0', str(dy), str(width)]
    try:
        sws.main()
    finally:
        sys.argv = old
    return points(tmp_path / 'walls_sim.pcd'), points(tmp_path / 'walls.pcd')


def test_wall_covers_the_swept_region_above_the_patch(tmp_path):
    cloud, patch = run(tmp_path)
    # the stand 1 approach crossed x 0.90..0.96, y 0.7..1.2, z 1.5..1.9: it must be inside the planner's wall now
    for y in (0.7, 0.95, 1.2):
        for z in (1.5, 1.7, 1.9):
            assert any(abs(p[1] - y) < 0.006 and abs(p[2] - z) < 0.006 for p in cloud), (y, z)
    assert max(p[2] for p in cloud) >= sws.CURTAIN_TOP_M - 1e-6   # and over the 2 m top edge


def test_wall_off_the_patch_is_in_front_of_the_physical_face(tmp_path):
    cloud, patch = run(tmp_path)
    ys = [p[1] for p in patch]
    zs = [p[2] for p in patch]
    y0, y1, z0, z1 = min(ys), max(ys), min(zs), max(zs)
    off = [p for p in cloud if not (y0 <= p[1] <= y1 and z0 <= p[2] <= z1)]
    assert off and all(abs(p[0] - (sws.SIM_FACE_X - sws.APPROACH_CLEARANCE_M)) < 1e-6 for p in off)
    assert sws.SIM_FACE_X - sws.APPROACH_CLEARANCE_M < sws.SIM_FACE_X < 0.98


def test_patch_points_are_kept_unchanged_for_docking(tmp_path):
    cloud, patch = run(tmp_path)
    assert set(patch) <= set(cloud)
    assert all(p[0] == 0.98 for p in patch)


def test_header_counts_match(tmp_path):
    cloud, _ = run(tmp_path)
    text = (tmp_path / 'walls_sim.pcd').read_text()
    assert f'POINTS {len(cloud)}\n' in text and f'WIDTH {len(cloud)}\n' in text
