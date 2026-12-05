"""collision_score: allowed tool-on-target in contact stages, everything else counted (no ROS)."""
import json
import pathlib
import subprocess
import sys

import pytest

from sim_mujoco import collision_score as cs

SCRIPT = pathlib.Path(__file__).parent.parent / 'scripts' / 'collision_score.py'
W0 = 1.7e9


def seg(label, end, ms):
    return (f'[mm] [INFO] [{W0 + end:.9f}] [manipulation_manager]: segment_exec id=0 label={label} outcome=completed '
            f'mode=cartesian planner=ompl wp=[0,0] attempted=1 completed=1 ratio=1 reason=none stage=none '
            f'planning_ms=1 execution_ms={ms} fallback=false')


MANAGER = [
    seg('wall_column_4_approach', 30, 20000),
    seg('wall_column_4_press', 40, 4000),
    seg('wall_column_4_contact', 70, 28000),
    seg('wall_column_4_retract', 72, 100),
    "[mm] [WARN] [%.9f] [m]: CartesianPlanner: collision truncation at link pair 'a' <-> 'b'" % (W0 + 5),
]


def csv_text(rows):
    return 't,x,y,z,force,active,tilt_deg\n' + ''.join(f'{t:.4f},0,0,0,{f:.3f},0,0\n' for t, f in rows)


def pressed(start, end, f=10.0, off=0.0):
    return [(t / 10 + off, f if start <= t / 10 + off <= end else 0.0) for t in range(0, 900)]


def test_parse_manager_log_windows_and_truncations():
    segs, trunc = cs.parse_manager_log(MANAGER)
    assert [s['stage'] for s in segs] == ['approach', 'press', 'contact', 'retract']
    assert segs[1]['t_start'] == pytest.approx(W0 + 36) and len(trunc) == 1


def test_stage_windows_bridge_and_trail():
    segs, _ = cs.parse_manager_log(MANAGER)
    win = cs.stage_windows(segs, cs.DEFAULT_STAGES, 5.0, 3.0)
    assert len(win) == 1 and win[0][0] == pytest.approx(W0 + 36) and win[0][1] == pytest.approx(W0 + 75)


def test_clean_run_passes_and_clock_fit_recovers_the_offset(tmp_path):
    rows = [(t / 10, 10.0 if 36 <= t / 10 + 0 <= 72 else 0.0) for t in range(0, 900)]
    res = cs.score(MANAGER, None, _write(tmp_path, rows))
    assert res['count'] == 0 and res['passed']
    assert res['alignment']['offset_s'] == pytest.approx(W0, abs=0.3)
    assert res['alignment']['inside_fraction'] == pytest.approx(1.0)
    assert res['planner_truncation_warnings'] == 1


def _write(tmp_path, rows):
    p = tmp_path / 'run.csv'
    p.write_text(csv_text(rows))
    return str(p)


def test_force_outside_a_contact_stage_is_a_collision(tmp_path):
    rows = [(t / 10, 10.0 if (36 <= t / 10 <= 72 or 15 <= t / 10 <= 17) else 0.0) for t in range(0, 900)]
    res = cs.score(MANAGER, None, _write(tmp_path, rows))
    assert res['count'] == 1 and not res['passed']
    e = res['events'][0]
    assert e['type'] == 'tool_target_outside_stage' and e['segment'] == 'wall_column_4_approach'
    assert e['duration_s'] == pytest.approx(2.0, abs=0.2) and e['force_n'] == pytest.approx(10.0)


def test_max_collisions_allows_some(tmp_path):
    rows = [(t / 10, 10.0 if (36 <= t / 10 <= 72 or 15 <= t / 10 <= 17) else 0.0) for t in range(0, 900)]
    assert cs.score(MANAGER, None, _write(tmp_path, rows), max_collisions=1)['passed']


SIM = [
    '[ros2_control_node-1] [WARN] [%.9f] [MujocoSystemInterface]: UNEXPECTED_CONTACT t=12.000 arm_forearm_link <-> '
    'lift_stage_2_link [self] depth=0.0001' % (W0 + 50),
    '[x] [INFO] [%.9f] [MujocoSystemInterface]: TOOL_CONTACT t=13.000 tool_mount_link <-> obstacle_0 depth=0.0010 '
    'force=12.5' % (W0 + 52),
    '[x] [INFO] [%.9f] [MujocoSystemInterface]: TOOL_CONTACT t=14.000 tool_mount_link <-> wall_0 depth=0.0010 '
    'force=9.0' % (W0 + 55),
    '[x] [INFO] [%.9f] [MujocoSystemInterface]: UNEXPECTED_CONTACT_SUMMARY arm_forearm_link <-> lift_stage_2_link '
    '[self] steps=500 max_depth=0.0012 m; ' % (W0 + 90),
    '[x] [INFO] [%.9f] [MujocoSystemInterface]: TOOL_CONTACT_SUMMARY tool_mount_link <-> obstacle_0 steps=30 '
    'max_depth=0.0030 m max_force=20.0 N; ' % (W0 + 90),
]


def test_sim_log_link_pairs_tool_non_target_and_attribution():
    res = cs.score(MANAGER, SIM)
    assert res['count'] == 2
    by = {e['pair']: e for e in res['events']}
    self_ev = by['arm_forearm_link <-> lift_stage_2_link']
    assert self_ev['type'] == 'self' and self_ev['duration_s'] == pytest.approx(5.0)
    assert self_ev['depth_m'] == pytest.approx(0.0012) and self_ev['segment'] == 'wall_column_4_contact'
    tool = by['obstacle_0 <-> tool_mount_link']
    assert tool['type'] == 'tool_non_target' and tool['force_n'] == 20.0
    assert res['by_link_pair']['obstacle_0 <-> tool_mount_link']['max_force_n'] == 20.0
    assert res['max_penetration_m'] == pytest.approx(0.003) and res['by_segment']['wall_column_4_contact'] == 2


def test_summary_without_onset_line_still_counts():
    res = cs.score(None, [SIM[3]])
    assert res['count'] == 1 and res['events'][0]['source'] == 'sim_log_summary'


def test_gazebo_contacts_csv_other_entity_and_target_outside_stage(tmp_path):
    p = tmp_path / 'run.csv.contacts.csv'
    lines = ['t,force_norm,pairs,points,sum_point_norm,max_point_norm,dup_points,others']
    for t in range(0, 900):
        sec = t / 10
        on = 36 <= sec <= 72
        ents = 'wall_0::link::collision' if on else ''
        f = 10.0 if on else 0.0
        if 20 <= sec <= 21:
            ents, f = 'wall_1::link::collision', 3.0
        lines.append(f'{sec:.4f},{f},1,1,0,0,0,{ents}')
    p.write_text('\n'.join(lines) + '\n')
    res = cs.score(MANAGER, None, None, str(p))
    assert res['count'] == 1 and res['events'][0]['pair'] == 'tool <-> wall_1::link::collision'
    assert res['sources'] == ['contacts_csv']


def test_merge_into_verify_keeps_fields():
    v = dict(passed=True, coverage_percent=97.0, stands=[1])
    out = cs.merge_into_verify(v, cs.score(MANAGER, SIM))
    assert out['coverage_percent'] == 97.0 and out['stands'] == [1] and out['passed'] is True
    assert out['collisions']['count'] == 2 and out['passed_overall'] is False
    assert cs.merge_into_verify(v, cs.score(MANAGER, None))['passed_overall'] is True


def test_cli_exit_codes_and_merge(tmp_path):
    (tmp_path / 'manager.log').write_text('\n'.join(MANAGER) + '\n')
    (tmp_path / 'sim_launch.log').write_text('\n'.join(SIM) + '\n')
    (tmp_path / 'verify_result.json').write_text(json.dumps(dict(passed=True, coverage_percent=100.0)))
    run = [sys.executable, str(SCRIPT), str(tmp_path)]
    assert subprocess.run(run + ['--merge-verify'], capture_output=True).returncode == 1
    v = json.loads((tmp_path / 'verify_result.json').read_text())
    assert v['coverage_percent'] == 100.0 and v['collisions']['count'] == 2 and not v['collisions']['passed']
    assert (tmp_path / 'collisions.json').is_file()
    assert subprocess.run(run + ['--max-collisions', '2'], capture_output=True).returncode == 0
    assert subprocess.run([sys.executable, str(SCRIPT), str(tmp_path / 'nothing')], capture_output=True).returncode == 2


def _gz_link_log(self_collide):
    ln = '[x] [INFO] [%.9f] [link_contact_log]: ' % (W0 + 50)
    return [ln + 'LINK_CONTACT_LOG sensors=30 self_collide=%s' % self_collide,
            ln + 'UNEXPECTED_CONTACT t=1.000 arm_link <-> obstacle_1 [link_world] depth=0.0020',
            ln + 'UNEXPECTED_CONTACT t=9.000 arm_link <-> obstacle_1 [link_world] depth=0.0030',
            ln + 'UNEXPECTED_CONTACT_SUMMARY arm_link <-> obstacle_1 [link_world] steps=100 max_depth=0.0030 m;']


def test_gazebo_link_log_onsets_are_events_and_duration_is_not_doubled():
    res = cs.score(MANAGER, _gz_link_log('true'))
    assert res['count'] == 2 and 'gazebo_link_contacts' in res['sources']
    assert sorted(e['duration_s'] or 0 for e in res['events']) == [0, 1.0]
    assert res['total_duration_s'] == pytest.approx(1.0)
    assert not res['notes']


def test_gazebo_link_log_without_self_collide_says_robot_robot_is_not_measured():
    notes = cs.score(MANAGER, _gz_link_log('false'))['notes']
    assert len(notes) == 1 and 'self_collide' in notes[0]


def test_gazebo_link_log_with_no_contacts_is_a_measured_zero():
    ln = '[x] [INFO] [%.9f] [link_contact_log]: LINK_CONTACT_LOG sensors=30 self_collide=true' % (W0 + 50)
    res = cs.score(MANAGER, [ln])
    assert res['count'] == 0 and res['passed'] and not any('no arm-link' in n for n in res['notes'])


def test_gazebo_tool_lines_replace_the_csv_others_column(tmp_path):
    p = tmp_path / 'run.csv.contacts.csv'
    lines = ['t,force_norm,pairs,points,sum_point_norm,max_point_norm,dup_points,others']
    for t in range(0, 900):
        sec = t / 10
        on = 36 <= sec <= 72
        ents, f = ('wall_0::link::collision', 10.0) if on else ('', 0.0)
        if 20 <= sec <= 21:
            ents, f = 'obstacle_0::link::collision', 3.0
        lines.append(f'{sec:.4f},{f},1,1,0,0,0,{ents}')
    p.write_text('\n'.join(lines) + '\n')
    sim = ['[x] [INFO] [%.9f] [link_contact_log]: TOOL_CONTACT t=2.000 tool_tip_link <-> obstacle_0 depth=0.0010 '
           'force=3.00' % (W0 + 20)]
    res = cs.score(MANAGER, sim, None, str(p))
    assert res['count'] == 1 and res['events'][0]['source'] == 'sim_log'


def _gz_check(self_collide='true', check='injected=30 live=30 silent_sensors=none robot_prefix=ok'):
    ln = '[x] [INFO] [%.9f] [link_contact_log]: ' % (W0 + 50)
    out = [ln + 'LINK_CONTACT_LOG sensors=30 self_collide=%s' % self_collide]
    return out + ([ln + 'LINK_CONTACT_CHECK ' + check] if check else [])


def test_verified_needs_a_live_log_with_self_contact_on():
    assert cs.score(MANAGER, _gz_check())['verified'] is True
    r = cs.score(MANAGER, _gz_check(check=None))
    assert r['verified'] is False and 'liveness' in r['unverified_reasons'][0]
    r = cs.score(MANAGER, _gz_check(check='injected=30 live=28 silent_sensors=/a,/b robot_prefix=ok'))
    assert not r['verified'] and '/a,/b' in r['unverified_reasons'][0]
    r = cs.score(MANAGER, _gz_check(check='injected=30 live=30 silent_sensors=none robot_prefix=mismatch:x'))
    assert not r['verified'] and 'robot_name' in r['unverified_reasons'][0]
    r = cs.score(MANAGER, _gz_check(self_collide='false'))
    assert not r['verified'] and r['unverified_reasons'] == ['robot self-contact not measured (link_contacts_self_collide is off)']
    assert not cs.score(MANAGER, None)['verified']      # no link log at all
    assert cs.score(MANAGER, SIM)['verified'] is True   # MuJoCo link scan
