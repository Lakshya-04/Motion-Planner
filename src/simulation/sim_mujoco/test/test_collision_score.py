"""collision_score: allowed tool-on-target in contact stages, everything else counted (no ROS)."""
import json
import pathlib
import subprocess
import sys

import pytest

from sim_mujoco import collision_score as cs

SCRIPT = pathlib.Path(__file__).parent.parent / 'scripts' / 'collision_score.py'
W0 = 1.7e9


def S(*a, **k):
    k.setdefault('target_regex', '^wall_0')
    return cs.score(*a, **k)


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
    res = S(MANAGER, None, _write(tmp_path, rows))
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
    res = S(MANAGER, None, _write(tmp_path, rows))
    assert res['count'] == 1 and not res['passed']
    e = res['events'][0]
    assert e['type'] == 'tool_target_outside_stage' and e['segment'] == 'wall_column_4_approach'
    assert e['duration_s'] == pytest.approx(2.0, abs=0.2) and e['force_n'] == pytest.approx(10.0)


def test_max_collisions_allows_some(tmp_path):
    rows = [(t / 10, 10.0 if (36 <= t / 10 <= 72 or 15 <= t / 10 <= 17) else 0.0) for t in range(0, 900)]
    assert S(MANAGER, None, _write(tmp_path, rows), max_collisions=1)['passed']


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
    res = S(MANAGER, SIM)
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
    res = S(None, [SIM[3]])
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
    res = S(MANAGER, None, None, str(p))
    assert res['count'] == 1 and res['events'][0]['pair'] == 'tool <-> wall_1::link::collision'
    assert res['sources'] == ['contacts_csv']


def test_merge_into_verify_keeps_fields():
    v = dict(passed=True, coverage_percent=97.0, stands=[1])
    out = cs.merge_into_verify(v, S(MANAGER, SIM))
    assert out['coverage_percent'] == 97.0 and out['stands'] == [1] and out['passed'] is True
    assert out['collisions']['count'] == 2 and out['passed_overall'] is False
    assert cs.merge_into_verify(v, dict(S(MANAGER, None), verified=True))['passed_overall'] is True
    assert cs.merge_into_verify(v, S(MANAGER, None))['passed_overall'] is False  # not verified


def test_cli_exit_codes_and_merge(tmp_path):
    (tmp_path / 'manager.log').write_text('\n'.join(MANAGER) + '\n')
    (tmp_path / 'sim_launch.log').write_text('\n'.join(SIM) + '\n')
    (tmp_path / 'verify_result.json').write_text(json.dumps(dict(passed=True, coverage_percent=100.0)))
    run = [sys.executable, str(SCRIPT), str(tmp_path), '--target-regex', '^wall_0']
    assert subprocess.run(run + ['--merge-verify'], capture_output=True).returncode == 1
    v = json.loads((tmp_path / 'verify_result.json').read_text())
    assert v['coverage_percent'] == 100.0 and v['collisions']['count'] == 2 and not v['collisions']['passed']
    assert (tmp_path / 'collisions.json').is_file()
    assert subprocess.run(run + ['--max-collisions', '2', '--allow-unverified'], capture_output=True).returncode == 0
    assert subprocess.run([sys.executable, str(SCRIPT), str(tmp_path / 'nothing')], capture_output=True).returncode == 2


# ---- review fixes: a score that cannot be checked is not a clean score ----

def burst(t0, t1, f=10.0, n=900):
    return [(t / 10, f if t0 <= t / 10 <= t1 else 0.0) for t in range(n)]


def test_no_stage_windows_judges_unaligned_and_is_unverified(tmp_path):
    csvp = _write(tmp_path, burst(20, 25))
    for mgr in (None, ['unrelated line'], [seg('wall_column_4_approach', 30, 20000)]):
        res = S(mgr, None, csvp)
        assert res['count'] == 1 and not res['passed'] and not res['verified']
        assert res['unverified_reasons']
    quiet = S(None, None, _write(tmp_path, burst(-1, -1)))
    assert quiet['count'] == 0 and quiet['verified'] is False


def test_no_stage_windows_contacts_csv_is_consistent(tmp_path):
    p = tmp_path / 'c.csv'
    p.write_text('t,force_norm,pairs,points,sum_point_norm,max_point_norm,dup_points,others\n'
                 + ''.join(f'{t / 10:.1f},10,1,1,0,0,0,wall_0::link::collision\n' for t in range(100, 130)))
    res = S(None, None, None, str(p))
    assert res['count'] == 0 or not res['verified']
    assert not res['verified']


def test_cli_exits_3_when_unverified(tmp_path):
    (tmp_path / 'run.csv').write_text(csv_text(burst(-1, -1)))
    (tmp_path / 'sim_launch.log').write_text('\n'.join(SIM[:0]) + 'x\n')
    r = subprocess.run([sys.executable, str(SCRIPT), str(tmp_path)], capture_output=True)
    assert r.returncode == 3
    r = subprocess.run([sys.executable, str(SCRIPT), str(tmp_path), '--allow-unverified'], capture_output=True)
    assert r.returncode == 0


def test_lone_burst_cannot_hide_in_a_window_by_fitting(tmp_path):
    # a 5 s 10 N burst; the only allowed window is an approach-free 'press' that the burst does not belong to
    mgr = [seg('wall_column_4_approach', 30, 20000), seg('wall_column_4_press', 400, 4000)]
    res = S(mgr, None, _write(tmp_path, burst(20, 25)))
    assert not res['verified']
    assert any('ambiguous' in r or 'weak' in r for r in res['unverified_reasons'])


def test_wall_start_sidecar_is_not_fitted(tmp_path):
    # burst at recording t 20..25 = wall W0+20..25, inside 'approach' (10..30), no contact stage there
    res = S(MANAGER, None, _write(tmp_path, burst(20, 25) ), wall_start=W0)
    assert res['alignment']['method'] == 'wall_start' and res['count'] == 1
    assert res['events'][0]['segment'] == 'wall_column_4_approach'
    assert res['verified'] is True
    ok = S(MANAGER, None, _write(tmp_path, burst(40, 60)), wall_start=W0)
    assert ok['count'] == 0 and ok['verified']


def test_tool_contact_on_target_outside_stage_from_onset_line():
    line = ('[x] [INFO] [%.9f] [MujocoSystemInterface]: TOOL_CONTACT t=1.000 tool_mount_link <-> wall_0 depth=0.0001 '
            'force=0.4' % (W0 + 15))
    res = S(MANAGER, [line])
    assert res['count'] == 1 and res['events'][0]['type'] == 'tool_target_outside_stage'
    inside = line.replace('%.9f' % (W0 + 15), '%.9f' % (W0 + 50))
    assert S(MANAGER, [inside])['count'] == 0


def test_room_face_is_the_target_per_stage():
    mgr = [seg('room_east_press', 40, 4000), seg('room_east_contact', 70, 28000)]
    on_east = ('[x] [INFO] [%.9f] [m]: TOOL_CONTACT t=1.0 tool_mount_link <-> room_east_0 depth=0.001 force=9.0')
    on_north = on_east.replace('room_east_0', 'room_north_0')
    assert cs.score(mgr, [on_east % (W0 + 50)])['count'] == 0
    res = cs.score(mgr, [on_north % (W0 + 50)])
    assert res['count'] == 1 and res['events'][0]['type'] == 'tool_non_target'
    assert res['verified'] is not None and res['allowed']['targets'] == ['^room_east(?![A-Za-z0-9])']


def test_stage_without_face_needs_a_target_regex():
    res = cs.score(MANAGER, None)
    assert not res['verified'] and any('target' in r for r in res['unverified_reasons'])


def test_nan_force_line_is_kept():
    line = ('[x] [INFO] [%.9f] [m]: TOOL_CONTACT t=1.0 tool_mount_link <-> obstacle_0 depth=0.001 force=nan' % (W0 + 50))
    res = S(MANAGER, [line])
    assert res['count'] == 1 and res['events'][0]['force_n'] is None


def test_verified_field_in_clean_run(tmp_path):
    res = S(MANAGER, SIM[:0] + ['x'], _write(tmp_path, burst(36, 72)), wall_start=W0)
    assert res['count'] == 0 and res['verified'] is True
    assert 'arm_links' in res['unmeasured']


def _gz_link_log(self_collide):
    ln = '[x] [INFO] [%.9f] [link_contact_log]: ' % (W0 + 50)
    return [ln + 'LINK_CONTACT_LOG sensors=30 self_collide=%s' % self_collide,
            ln + 'UNEXPECTED_CONTACT t=1.000 arm_link <-> obstacle_1 [link_world] depth=0.0020',
            ln + 'UNEXPECTED_CONTACT t=9.000 arm_link <-> obstacle_1 [link_world] depth=0.0030',
            ln + 'UNEXPECTED_CONTACT_SUMMARY arm_link <-> obstacle_1 [link_world] steps=100 max_depth=0.0030 m;']


def test_gazebo_link_log_onsets_are_events_and_duration_is_not_doubled():
    res = S(MANAGER, _gz_link_log('true'))
    assert res['count'] == 2 and 'gazebo_link_contacts' in res['sources']
    assert sorted(e['duration_s'] or 0 for e in res['events']) == [0, 1.0]
    assert res['total_duration_s'] == pytest.approx(1.0)
    assert not any('self_collide' in n for n in res['notes'])


def test_gazebo_link_log_without_self_collide_says_robot_robot_is_not_measured():
    r = S(MANAGER, _gz_link_log('false'))
    assert 'arm_links' in r['unmeasured'] and any('self-contact' in x for x in r['unverified_reasons'])


def test_gazebo_link_log_with_no_contacts_is_a_measured_zero():
    res = S(MANAGER, _gz_check())
    assert res['count'] == 0 and res['passed'] and not any('no arm-link' in n for n in res['notes'])
    assert 'arm_links' not in res['unmeasured']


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
    sim = ['[x] [INFO] [%.9f] [link_contact_log]: LINK_CONTACT_LOG sensors=3 self_collide=true' % (W0 + 1),
           '[x] [INFO] [%.9f] [link_contact_log]: TOOL_CONTACT t=2.000 tool_tip_link <-> obstacle_0 depth=0.0010 '
           'force=3.00' % (W0 + 20)]
    res = S(MANAGER, sim, None, str(p))
    assert res['count'] == 1 and res['events'][0]['source'] == 'sim_log'


def _gz_check(self_collide='true', check='injected=30 live=30 silent_sensors=none robot_prefix=ok'):
    ln = '[x] [INFO] [%.9f] [link_contact_log]: ' % (W0 + 50)
    out = [ln + 'LINK_CONTACT_LOG sensors=30 self_collide=%s' % self_collide]
    return out + ([ln + 'LINK_CONTACT_CHECK ' + check] if check else [])


def _clean(tmp_path, sim):
    return S(MANAGER, sim, _write(tmp_path, burst(36, 72)), wall_start=W0)


def test_verified_needs_a_live_log_with_self_contact_on(tmp_path):
    r = _clean(tmp_path, _gz_check())
    assert r['verified'] is True and r['unverified_reasons'] == [] and 'arm_links' not in r['unmeasured']
    r = _clean(tmp_path, _gz_check(check=None))
    assert r['verified'] is False and 'liveness' in r['unverified_reasons'][0] and 'arm_links' in r['unmeasured']
    r = _clean(tmp_path, _gz_check(check='injected=30 live=28 silent_sensors=/a,/b robot_prefix=ok'))
    assert not r['verified'] and '/a,/b' in r['unverified_reasons'][0] and 'arm_links' in r['unmeasured']
    r = _clean(tmp_path, _gz_check(check='injected=30 live=30 silent_sensors=none robot_prefix=mismatch:x'))
    assert not r['verified'] and 'robot_name' in r['unverified_reasons'][0] and 'arm_links' in r['unmeasured']
    r = _clean(tmp_path, _gz_check(self_collide='false'))
    assert not r['verified'] and r['unverified_reasons'] == ['robot self-contact not measured (link_contacts_self_collide is off)']
    assert 'arm_links' in r['unmeasured']


def test_no_link_log_at_all_lists_arm_links(tmp_path):
    r = _clean(tmp_path, ['[x] [INFO] [%.9f] [other]: nothing' % W0])
    assert 'arm_links' in r['unmeasured']
    assert 'arm_links' in S(MANAGER, None)['unmeasured']
    assert _clean(tmp_path, SIM)['verified'] is True   # MuJoCo link scan: no Gazebo reasons


def _audit(events=(), states=500, verified=True, reasons=()):
    return dict(model='planning_scene_acm', count=len(events), checked_states=states, events=list(events),
                verified=verified, unverified_reasons=list(reasons))


def test_audit_makes_self_contact_measured_and_its_events_count(tmp_path):
    base = _clean(tmp_path, _gz_check(self_collide='false'))
    assert not base['verified'] and 'arm_links' in base['unmeasured']
    ev = dict(kind='self', pair='lift_stage_2_link <-> arm_forearm_link', t=W0 + 50, depth_m=0.01)
    r = S(MANAGER, _gz_check(self_collide='false'), _write(tmp_path, burst(36, 72)), wall_start=W0, audit=_audit([ev]))
    assert r['verified'] and 'arm_links' not in r['unmeasured'] and 'collision_audit' in r['sources']
    assert r['count'] == 1 and r['events'][0]['source'] == 'collision_audit' and r['events'][0]['type'] == 'self'
    assert r['events'][0]['segment'] == 'wall_column_4_contact'
    clean = S(MANAGER, _gz_check(self_collide='false'), _write(tmp_path, burst(36, 72)), wall_start=W0, audit=_audit())
    assert clean['verified'] and clean['count'] == 0


def test_unverified_audit_measures_nothing_and_its_reasons_carry_over(tmp_path):
    a = _audit(verified=False, reasons=['joint log has no base pose: the base is assumed at the origin of the scene frame'])
    r = S(MANAGER, _gz_check(self_collide='false'), _write(tmp_path, burst(36, 72)), wall_start=W0, audit=a)
    assert not r['verified'] and 'arm_links' in r['unmeasured']
    assert any('collision audit not verified' in x and 'base pose' in x for x in r['unverified_reasons'])
    ev = dict(kind='self', pair='a <-> b', t=W0 + 50)
    r = S(MANAGER, _gz_check(self_collide='false'), _write(tmp_path, burst(36, 72)), wall_start=W0,
          audit=_audit([ev], verified=False))
    assert r['count'] == 1   # its events still count, only its zero is not trusted


def test_audit_that_checked_nothing_measures_nothing_and_other_gaps_stay(tmp_path):
    r = S(MANAGER, _gz_check(self_collide='false'), _write(tmp_path, burst(36, 72)), wall_start=W0, audit=_audit(states=0))
    assert not r['verified'] and 'arm_links' in r['unmeasured']
    r = S(MANAGER, _gz_check(self_collide='false', check='injected=30 live=20 silent_sensors=/a robot_prefix=ok'),
          _write(tmp_path, burst(36, 72)), wall_start=W0, audit=_audit())
    assert not r['verified'] and any('silent' in x for x in r['unverified_reasons'])
    bad = _audit([dict(kind='self', pair='a <-> b')]); bad['count'] = 3
    assert any('differs' in x for x in S(MANAGER, None, audit=bad)['unverified_reasons'])


def test_cli_reads_collision_audit_json(tmp_path):
    (tmp_path / 'manager.log').write_text('\n'.join(MANAGER) + '\n')
    (tmp_path / 'collision_audit.json').write_text(json.dumps(_audit([dict(kind='link_world', pair='arm_link <-> wall_9')])))
    out = subprocess.run([sys.executable, str(SCRIPT), str(tmp_path), '--target-regex', '^wall_0'], capture_output=True)
    res = json.loads((tmp_path / 'collisions.json').read_text())
    assert out.returncode == 1 and res['count'] == 1 and 'collision_audit' in res['sources']


def test_face_of_knows_the_floor():
    assert cs.face_of('room_floor_column_2_press') == 'room_floor'
    assert cs.face_of('room_ceiling_contact') == 'room_ceiling' and cs.face_of('wall_column_4_press') is None


# ---- Gazebo: the recording runs on sim time, real-time factor 3.5 ----

RTF = 3.5


def gz_manager():
    return [seg('wall_column_4_press', 40 * RTF, 4000), seg('wall_column_4_contact', 120 * RTF, int(75 * RTF * 1000))]


def gz_contacts(tmp_path, with_wall=False, end=100.0):
    lines = ['t,force_norm,pairs,points,sum_point_norm,max_point_norm,dup_points,others' + (',wall' if with_wall else '')]
    for i in range(int(end * 10) + 1):
        t = i / 10
        on = t >= 45
        w = f',{W0 + RTF * t:.3f}' if with_wall else ''
        lines.append(f'{t:.4f},{10.0 if on else 0.0},1,1,0,0,0,{"wall_0::link::collision" if on else ""}{w}')
    p = tmp_path / 'run.csv.contacts.csv'
    p.write_text('\n'.join(lines) + '\n')
    return str(p)


def gz_sim():
    return ['[x] [INFO] [%.9f] [link_contact_log]: TOOL_CONTACT t=%.3f tool_tip_link <-> wall_0 depth=0.0 force=1.4'
            % (W0 + RTF * t, t) for t in (45.0, 100.0)]


def test_gazebo_rtf_burst_inside_the_press_window_is_not_a_collision(tmp_path):
    c = gz_contacts(tmp_path)
    res = cs.score(gz_manager(), gz_sim(), None, c, target_regex='^wall_0', wall_start=W0, start_clock='sim')
    assert res['count'] == 0 and res['verified'] and res['alignment']['method'] == 'sim_wall_anchors'
    # the old reading, the sidecar as a rate-1 shift, put the same force 147 s... of wall time away from its window
    naive = cs.score(gz_manager(), [], None, c, target_regex='^wall_0', wall_start=W0, start_clock='wall')
    assert naive['count'] >= 1


def test_gazebo_sidecar_alone_is_not_a_clock(tmp_path):
    res = cs.score(gz_manager(), [], None, gz_contacts(tmp_path), target_regex='^wall_0', wall_start=W0,
                   start_clock='sim')
    assert not res['verified'] and any('sim time' in r for r in res['unverified_reasons'])


def test_gazebo_samples_after_the_last_anchor_are_not_judged(tmp_path):
    res = cs.score(gz_manager(), gz_sim(), None, gz_contacts(tmp_path, end=110.0), target_regex='^wall_0',
                   wall_start=W0, start_clock='sim')
    assert not res['verified'] and res['alignment']['unjudged_force_samples'] > 0


def test_per_sample_wall_column_is_the_clock(tmp_path):
    res = cs.score(gz_manager(), [], None, gz_contacts(tmp_path, with_wall=True), target_regex='^wall_0')
    assert res['count'] == 0 and res['verified'] and res['alignment']['method'] == 'sample_wall'
    bad = cs.score(gz_manager()[:1], [], None, gz_contacts(tmp_path, with_wall=True, end=100.0), target_regex='^wall_0')
    assert bad['count'] >= 1 or not bad['verified']
