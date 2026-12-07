"""Tests for media_gate.py (no docker, no ROS).

    python -m pytest docker/tools/tests/test_media_gate.py
"""
import json
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import media_gate  # noqa: E402

GOOD = {'passed': True, 'passed_overall': True, 'coverage_percent': 92.0,
        'collisions': {'count': 0, 'passed': True, 'verified': True, 'unverified_reasons': [], 'unmeasured': []}}


def run(tmp_path, verify, *args):
    if verify is not None:
        (tmp_path / 'verify_result.json').write_text(verify if isinstance(verify, str) else json.dumps(verify))
    return media_gate.main([str(tmp_path), *args])


def test_pass(tmp_path, capsys):
    assert run(tmp_path, GOOD) == 0
    assert capsys.readouterr().out.strip() == 'PASS'


def test_missing_collisions_block_fails(tmp_path, capsys):
    assert run(tmp_path, {k: v for k, v in GOOD.items() if k != 'collisions'}) == 1
    assert 'not proven collision-free' in capsys.readouterr().out


@pytest.mark.parametrize('col', [{}, {'count': None}, {'count': '0'}, {'count': True}, [], None])
def test_malformed_collisions_fail(tmp_path, col):
    assert run(tmp_path, dict(GOOD, collisions=col)) == 1


def test_collision_count_fails(tmp_path, capsys):
    assert run(tmp_path, dict(GOOD, collisions=dict(GOOD['collisions'], count=2))) == 1
    assert '2 collision' in capsys.readouterr().out


def test_coverage_threshold(tmp_path, capsys):
    assert run(tmp_path, dict(GOOD, coverage_percent=79.9)) == 1
    assert 'coverage 79.9%' in capsys.readouterr().out
    assert run(tmp_path, dict(GOOD, coverage_percent=80.0)) == 0
    assert run(tmp_path, dict(GOOD, coverage_percent=85.0), '--min-coverage', '90') == 1
    assert run(tmp_path, {k: v for k, v in GOOD.items() if k != 'coverage_percent'}) == 1


def test_verify_not_passed_fails(tmp_path):
    assert run(tmp_path, dict(GOOD, passed=False)) == 1
    assert run(tmp_path, {k: v for k, v in GOOD.items() if k != "passed"}) == 0
    assert run(tmp_path, dict(GOOD, passed_overall=False)) == 1
    assert run(tmp_path, dict(GOOD, passed=False, passed_overall=True)) == 1
    assert run(tmp_path, {k: v for k, v in GOOD.items() if k not in ('passed', 'passed_overall')}) == 1
    assert run(tmp_path, {k: v for k, v in GOOD.items() if k != 'passed_overall'}) == 0


def test_unreadable(tmp_path, capsys):
    assert run(tmp_path, None) == 2
    assert run(tmp_path, '{not json') == 2
    assert run(tmp_path, '[1]') == 2
    assert capsys.readouterr().out.count('FAIL') == 3


def col(**kw):
    return dict(GOOD, collisions=dict(GOOD['collisions'], **kw))


def test_unverified_fails_with_reasons(tmp_path, capsys):
    assert run(tmp_path, col(verified=False, unverified_reasons=['no stage windows'])) == 1
    out = capsys.readouterr().out
    assert 'not verified' in out and 'no stage windows' in out
    c = dict(GOOD['collisions'])
    del c['verified']
    assert run(tmp_path, dict(GOOD, collisions=c)) == 1


def test_unmeasured_fails_unless_allowed(tmp_path, capsys):
    assert run(tmp_path, col(unmeasured=['arm_links'])) == 1
    assert 'unmeasured: arm_links' in capsys.readouterr().out
    assert run(tmp_path, col(unmeasured=['arm_links']), '--allow-unmeasured', 'arm_links') == 0
    assert run(tmp_path, col(unmeasured=['arm_links', 'x']), '--allow-unmeasured', 'arm_links') == 1
    assert run(tmp_path, col(unmeasured=['a', 'b']), '--allow-unmeasured', 'a', '--allow-unmeasured', 'b') == 0
