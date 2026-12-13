"""joint_track_log.py row and sidecar formatting without ROS (the format collision_audit reads)."""
import importlib.util
import json
import math
import pathlib

spec = importlib.util.spec_from_file_location(
    'joint_track_log', pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'joint_track_log.py')
jt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(jt)


def test_header_has_base_columns_last():
    assert jt.header_row(['a', 'b']) == ['t', 'a', 'b', 'base_x', 'base_y', 'base_yaw']


def test_row_matches_header_and_reorders_by_name():
    row = jt.format_row(1.23456, ['a', 'b'], {'b': 2.0, 'a': 1.0}, (0.5, -1.0, 0.25))
    assert row == ['1.235', '1.00000', '2.00000', '0.50000', '-1.00000', '0.25000']
    assert len(row) == len(jt.header_row(['a', 'b']))


def test_missing_joint_and_base_are_nan():
    row = jt.format_row(0.0, ['a', 'b'], {'a': 1.0}, (float('nan'),) * 3)
    assert math.isnan(float(row[2])) and all(math.isnan(float(v)) for v in row[3:])


def test_sidecar(tmp_path):
    out = str(tmp_path / 'joint_track.csv')
    jt.write_sidecar(out, 1700000000.5)
    d = json.loads((tmp_path / 'joint_track.csv.start.json').read_text())
    assert d == {'wall_start': 1700000000.5, 'clock': 'wall'}
