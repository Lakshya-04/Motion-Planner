"""collision_score: a measured collision count for a wall run, from the logs the simulators already write (no ROS).

What is allowed: the tool pad against the target surface while the manager runs a contact-stage segment (contact,
press, connector slide, retract, unload; a margin around each window absorbs the clock fit). Everything else is a
collision: an arm link, the lift, the base or the tool mount against any scene body (and self contact), the tool
against anything but the target, and the tool against the target outside a contact stage.

Inputs (all optional, each one adds a kind of event):
  manager.log      `segment_exec ... label=.. execution_ms=..` lines give the stage windows (wall clock);
                   `collision truncation at link pair` lines are counted as planner warnings, not as collisions.
  sim_launch.log   MuJoCo plugin: `UNEXPECTED_CONTACT t=` (a penetrating robot pair, first sighting) and
                   `UNEXPECTED_CONTACT_SUMMARY` (steps and deepest penetration per pair); `TOOL_CONTACT t=` (the tool
                   against a world geom, one line per touch) and `TOOL_CONTACT_SUMMARY` (steps, depth, peak force).
  run.csv          t,x,y,z,force,...: a force above `min_force_n` outside every stage window is the tool on the wall
                   where it should not be. Used when there is no contacts CSV.
  run.csv.contacts.csv   Gazebo: per sample the force norm and the name of what the tool touches.

Time base. The manager and sim logs are wall clock; the CSVs are seconds from the first sample. `fit_offset` finds the
shift that puts most of the CSV's force samples inside the stage windows and reports the fraction it got.

Limits (they are in the output `notes`): the MuJoCo link scan logs only penetrating pairs and one onset per pair for
the whole run, so a repeat of a pair is in its duration, not a new event. Gazebo: the link contact log
(sim_gazebo scripts/link_contact_log.py) writes the same UNEXPECTED_CONTACT / TOOL_CONTACT lines into sim_launch.log, one
per onset, and a LINK_CONTACT_LOG header that says whether self contact was enabled.
"""
import csv
import json
import re

DEFAULT_STAGES = ('contact', 'press', 'connector', 'retract', 'unload')
_WALL = re.compile(r'\[(\d{9,}\.\d+)\]')
_SEG = re.compile(r'segment_exec id=\d+ label=(\S+) outcome=(\S+).*? execution_ms=(\d+)')
_STAGE = re.compile(r'^(?:wall_column_\d+_)?(.+?)$')
_UNEXP = re.compile(r'UNEXPECTED_CONTACT t=([\d.]+) (\S+) <-> (\S+) \[(\w+)\] depth=([\d.]+)')
_TOOL = re.compile(r'TOOL_CONTACT t=([\d.]+) (\S+) <-> (\S+) depth=([\d.]+) force=(-?[\d.]+)')
_SUMMARY_ITEM = re.compile(r'(\S+) <-> (\S+) (?:\[(\w+)\] )?steps=(\d+) max_depth=([\d.]+) m(?: max_force=([\d.]+) N)?;')
_LINK_LOG = re.compile(r'LINK_CONTACT_LOG sensors=(\d+) self_collide=(true|false)')
_LINK_CHECK = re.compile(r'LINK_CONTACT_CHECK injected=(\d+) live=(\d+|unknown) silent_sensors=(\S+) robot_prefix=(\S+)')
_TRUNC = re.compile(r"collision truncation at link pair '([^']*)' <-> '([^']*)'")


def _wall_time(line):
    m = _WALL.search(line)
    return float(m.group(1)) if m else None


def stage_of(label):
    """'wall_column_4_press' -> 'press'; 'stow' -> 'stow'."""
    m = re.match(r'^wall_column_\d+_(.+)$', label)
    return m.group(1) if m else label


def parse_manager_log(lines):
    """-> (segments, truncations). A segment is dict(label, stage, outcome, t_start, t_end) in wall seconds."""
    segs, trunc = [], []
    for ln in lines:
        w = _wall_time(ln)
        if w is None:
            continue
        m = _SEG.search(ln)
        if m:
            dur = int(m.group(3)) / 1000.0
            segs.append(dict(label=m.group(1), stage=stage_of(m.group(1)), outcome=m.group(2),
                             t_start=w - dur, t_end=w))
            continue
        m = _TRUNC.search(ln)
        if m:
            trunc.append(dict(t=w, a=m.group(1), b=m.group(2)))
    return segs, trunc


def parse_sim_log(lines):
    """-> dict(unexpected=[..], tool=[..], unexpected_summary={pair: ..}, tool_summary={pair: ..}); t is wall seconds,
    sim_t the simulator's own time."""
    out = dict(unexpected=[], tool=[], unexpected_summary={}, tool_summary={})
    for ln in lines:
        w = _wall_time(ln)
        if 'UNEXPECTED_CONTACT_SUMMARY' in ln or 'TOOL_CONTACT_SUMMARY' in ln:
            key = 'tool_summary' if 'TOOL_CONTACT_SUMMARY' in ln else 'unexpected_summary'
            for a, b, kind, steps, depth, force in _SUMMARY_ITEM.findall(ln.split('SUMMARY', 1)[1]):
                out[key][pair_key(a, b)] = dict(kind=kind or 'tool_world', steps=int(steps), max_depth_m=float(depth),
                                                max_force_n=float(force) if force else None)
            continue
        m = _UNEXP.search(ln)
        if m:
            out['unexpected'].append(dict(t=w, sim_t=float(m.group(1)), a=m.group(2), b=m.group(3), kind=m.group(4),
                                          depth_m=float(m.group(5))))
            continue
        m = _TOOL.search(ln)
        if m:
            out['tool'].append(dict(t=w, sim_t=float(m.group(1)), a=m.group(2), b=m.group(3),
                                    depth_m=float(m.group(4)), force_n=float(m.group(5))))
    return out


def pair_key(a, b):
    return ' <-> '.join(sorted((a, b)))


def read_run_csv(path):
    """-> (t[], force[]) from a score_run CSV."""
    t, f = [], []
    with open(path, newline='') as fh:
        for r in csv.DictReader(fh):
            t.append(float(r['t']))
            f.append(abs(float(r['force'])))
    return t, f


def read_contacts_csv(path):
    """-> list of (t, force_norm, [entities]) from the Gazebo recorder's PATH.contacts.csv."""
    rows = []
    with open(path, newline='') as fh:
        for r in csv.DictReader(fh):
            ents = [e for e in re.split(r'[;|,\s]+', r.get('others', '') or '') if e]
            rows.append((float(r['t']), float(r['force_norm']), ents))
    return rows


def fit_offset(times, forces, windows, min_force_n, bin_s=0.1, span_pad_s=60.0):
    """Shift o (wall = t + o) that puts the most force samples inside `windows` [(start, end)] (wall seconds).
    -> (offset, inside_fraction, n_force_samples); (None, None, 0) with no force or no window."""
    hi = [t for t, f in zip(times, forces) if f > min_force_n]
    if not hi or not windows or not times:
        return None, None, len(hi)
    nb = int(max(times) / bin_s) + 2
    cnt = [0] * (nb + 1)
    for t in hi:
        cnt[int(t / bin_s) + 1] += 1
    for i in range(1, nb + 1):
        cnt[i] += cnt[i - 1]

    def inside(o):
        n = 0
        for s, e in windows:
            a = max(0, int((s - o) / bin_s))
            b = min(nb, int((e - o) / bin_s) + 1)
            if b > a:
                n += cnt[b] - cnt[a]
        return n
    w0 = min(s for s, _ in windows)
    w1 = max(e for _, e in windows)
    lo = w0 - max(times) - span_pad_s
    top = w1 + span_pad_s
    best, best_o, o = -1, None, lo
    while o <= top:
        n = inside(o)
        if n > best:
            best, best_o = n, o
        o += bin_s
    return best_o, best / len(hi), len(hi)


def stage_windows(segs, stages, bridge_gap_s, exit_trail_s):
    """Windows where the pad may be on the target: the allowed stages' time spans, retract and unload (the pad leaves the
    wall while the manager's execution time for them is a fraction of the motion) extended by `exit_trail_s`, and
    windows closer than `bridge_gap_s` merged (planning gaps between segments with the pad still pressed)."""
    win = sorted((s['t_start'], s['t_end'] + (exit_trail_s if s['stage'] in ('retract', 'unload') else 0.0))
                 for s in segs if s['stage'] in stages)
    out = []
    for a, b in win:
        if out and a - out[-1][1] <= bridge_gap_s:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return [tuple(w) for w in out]


def _in_windows(t, windows, margin):
    return any(s - margin <= t <= e + margin for s, e in windows)


def _segment_of(t, segs):
    if t is None:
        return None
    hit = [s for s in segs if s['t_start'] <= t <= s['t_end']]
    if hit:
        return min(hit, key=lambda s: s['t_end'] - s['t_start'])['label']
    return 'between_segments'


def _intervals(samples, gap_s):
    """samples: [(t, value)] ascending -> [(t0, t1, max_value)] merged when closer than gap_s."""
    out = []
    for t, v in samples:
        if out and t - out[-1][1] <= gap_s:
            out[-1][1] = t
            out[-1][2] = max(out[-1][2], v)
        else:
            out.append([t, t, v])
    return out


def score(manager_lines=None, sim_lines=None, run_csv=None, contacts_csv=None, *, target_regex=r'^wall_0',
          allowed_stages=DEFAULT_STAGES, stage_margin_s=1.0, min_force_n=2.0, step_s=0.01, merge_gap_s=0.5,
          max_collisions=0, bridge_gap_s=5.0, exit_trail_s=3.0):
    """Classify every contact; see the module docstring. Returns the `collisions` dict."""
    target = re.compile(target_regex)
    segs, trunc = parse_manager_log(manager_lines) if manager_lines is not None else ([], [])
    sim = parse_sim_log(sim_lines) if sim_lines is not None else None
    link_log = None
    for ln in sim_lines or ():
        m = _LINK_LOG.search(ln)
        if m:
            link_log = dict(sensors=int(m.group(1)), self_collide=m.group(2) == 'true')
            break
    stage_win = stage_windows(segs, allowed_stages, bridge_gap_s, exit_trail_s)
    events, notes, sources = [], [], []

    def add(**kw):
        kw.setdefault('t', None)
        kw['segment'] = _segment_of(kw['t'], segs) if segs else None
        events.append(kw)

    # robot links (MuJoCo plugin): every sighting is a collision
    if sim is not None:
        sources.append('sim_log')
        summ = sim['unexpected_summary']
        seen = set()
        for e in sim['unexpected']:
            key = pair_key(e['a'], e['b'])
            st = summ.get(key, {})
            # the summary covers the whole run: its duration goes on the pair's first event (a Gazebo pair can have several)
            add(type=e['kind'], pair=key, t=e['t'], sim_t=e['sim_t'], depth_m=st.get('max_depth_m', e['depth_m']),
                force_n=None, duration_s=round(st['steps'] * step_s, 3) if st and key not in seen else None,
                source='sim_log')
            seen.add(key)
        for key, st in summ.items():  # a summary without its onset line (log truncated)
            if key not in seen:
                add(type=st['kind'], pair=key, depth_m=st['max_depth_m'], force_n=None,
                    duration_s=round(st['steps'] * step_s, 3), source='sim_log_summary')
        # the tool against a world geom: the target is allowed (its timing is judged from the force below), the rest not
        tsum = sim['tool_summary']
        for e in sim['tool']:
            if target.search(e['b']) or target.search(e['a']):
                continue
            key = pair_key(e['a'], e['b'])
            st = tsum.get(key, {})
            add(type='tool_non_target', pair=key, t=e['t'], sim_t=e['sim_t'], depth_m=st.get('max_depth_m', e['depth_m']),
                force_n=st.get('max_force_n', e['force_n']), duration_s=round(st['steps'] * step_s, 3) if st else None,
                source='sim_log')
        if not sim['tool'] and not sim['tool_summary'] and link_log is None:
            notes.append('no TOOL_CONTACT lines in the sim log: the tool against non-target world geoms is not measured')

    # the tool against the target outside a contact stage, and (Gazebo) against anything else
    align = dict(method='none', offset_s=None, inside_fraction=None, force_samples=0)
    series = None
    # Gazebo link contact log (sim_gazebo link_contact_log): its TOOL_CONTACT lines name the tool's partners exactly, so the
    # recorder CSV's `others` column is then not used for tool_non_target (it would count the same touch twice)
    tool_from_sim = sim is not None and bool(sim['tool'] or sim['tool_summary'])
    if contacts_csv:
        rows = read_contacts_csv(contacts_csv)
        series = ([r[0] for r in rows], [r[1] for r in rows])
        sources.append('contacts_csv')
    elif run_csv:
        series = read_run_csv(run_csv)
        sources.append('run_csv')
    if series is not None and series[0]:
        times, forces = series
        off = None
        if stage_win:
            off, frac, nf = fit_offset(times, forces, stage_win, min_force_n)
            align.update(method='force_fit', offset_s=off, inside_fraction=frac, force_samples=nf)
        if off is None:
            notes.append('tool-on-wall timing not judged: no stage windows or no contact force to align the recording')
            if contacts_csv:
                off = 0.0
        if off is not None:
            outside = []
            others = {}
            if contacts_csv:
                for t, f, ents in rows:
                    w = t + off
                    for ent in ents:
                        if not tool_from_sim and not target.search(ent):
                            others.setdefault(ent, []).append((w, f))
                    if f > min_force_n and any(target.search(x) for x in ents) and \
                            not _in_windows(w, stage_win, stage_margin_s):
                        outside.append((w, f))
            else:
                outside = [(t + off, f) for t, f in zip(times, forces)
                           if f > min_force_n and not _in_windows(t + off, stage_win, stage_margin_s)]
            for a, b, f in _intervals(outside, merge_gap_s):
                add(type='tool_target_outside_stage', pair='tool <-> target', t=a, duration_s=round(b - a, 3),
                    depth_m=None, force_n=round(f, 2), source='contacts_csv' if contacts_csv else 'run_csv')
            for ent, smp in others.items():
                for a, b, f in _intervals(smp, merge_gap_s):
                    add(type='tool_non_target', pair='tool <-> ' + ent, t=a, duration_s=round(b - a, 3), depth_m=None,
                        force_n=round(f, 2), source='contacts_csv')
            if align['inside_fraction'] is not None and align['inside_fraction'] < 0.8:
                notes.append('only %.0f%% of the contact force falls inside the stage windows after the clock fit: the '
                             'outside-stage events may be misaligned' % (100 * align['inside_fraction']))
    if link_log is not None:
        sources.append('gazebo_link_contacts')
        if not link_log['self_collide']:
            notes.append('Gazebo link contacts measured against world bodies only: self_collide was off, so robot link '
                         'against robot link (arm, lift, tool mount) is not measured')
    elif sim is None or not any('UNEXPECTED_CONTACT_SUMMARY' in ln for ln in sim_lines):
        notes.append('no arm-link contact log (no MuJoCo link scan, no Gazebo link_contact_log): arm, lift and base '
                     'against the scene are not measured')

    unverified = gazebo_link_log_gaps(link_log, sim_lines)
    events.sort(key=lambda e: (e['t'] is None, e['t'] or 0.0))
    by_pair, by_seg = {}, {}
    for e in events:
        p = by_pair.setdefault(e['pair'], dict(count=0, duration_s=0.0, max_depth_m=0.0, max_force_n=0.0))
        p['count'] += 1
        p['duration_s'] = round(p['duration_s'] + (e['duration_s'] or 0.0), 3)
        p['max_depth_m'] = max(p['max_depth_m'], e['depth_m'] or 0.0)
        p['max_force_n'] = max(p['max_force_n'], e['force_n'] or 0.0)
        if e['segment']:
            by_seg[e['segment']] = by_seg.get(e['segment'], 0) + 1
    return dict(
        count=len(events), passed=len(events) <= max_collisions, max_collisions=max_collisions, events=events,
        total_duration_s=round(sum(e['duration_s'] or 0.0 for e in events), 3),
        max_penetration_m=max([e['depth_m'] or 0.0 for e in events], default=0.0),
        max_force_n=max([e['force_n'] or 0.0 for e in events], default=0.0),
        by_link_pair=by_pair, by_segment=by_seg, planner_truncation_warnings=len(trunc),
        allowed=dict(target_regex=target_regex, stages=list(allowed_stages), margin_s=stage_margin_s,
                     min_force_n=min_force_n, bridge_gap_s=bridge_gap_s, exit_trail_s=exit_trail_s),
        alignment=align, sources=sources, notes=[n for n in notes if n],
        # a zero is only a measured zero when every sensor could report (Gazebo link log); MuJoCo runs have no reasons here
        verified=not unverified, unverified_reasons=unverified)


def gazebo_link_log_gaps(link_log, sim_lines):
    """Reasons a Gazebo run's zero is not proof. link_log: the parsed LINK_CONTACT_LOG header or None. A run with a MuJoCo
    link summary (no header) has none; a run with neither log, or a header without a clean liveness check, does."""
    if link_log is None:
        if any('UNEXPECTED_CONTACT_SUMMARY' in ln for ln in sim_lines or ()):
            return []
        return ['no link contact log (header LINK_CONTACT_LOG absent): arm, lift and base against the scene not measured']
    out = []
    if not link_log['self_collide']:
        out.append('robot self-contact not measured (link_contacts_self_collide is off)')
    check = None
    for ln in sim_lines or ():
        m = _LINK_CHECK.search(ln)
        if m:
            check = m.groups()   # the last one: it is repeated at shutdown
    if check is None:
        out.append('sensor liveness unknown (no LINK_CONTACT_CHECK line)')
    else:
        inj, live, silent, prefix = check
        if live == 'unknown':
            out.append('sensor liveness unknown (gz topic list not available)')
        elif silent != 'none' or int(live) < int(inj):
            out.append(f'silent sensors, {int(inj) - int(live)} of {inj} never bound: {silent}')
        if prefix.startswith('mismatch'):
            out.append(f'robot_name mismatch ({prefix}): contacts are being dropped')
    return out


def merge_into_verify(verify, collisions):
    """Add `collisions` to a verify_result dict; every existing field stays. `passed_overall` is passed and no
    collisions over the limit."""
    out = dict(verify)
    out['collisions'] = collisions
    out['passed_overall'] = bool(verify.get('passed', True)) and collisions['passed']
    return out


def load_lines(path):
    with open(path, errors='replace') as fh:
        return fh.read().splitlines()


def dumps(obj):
    return json.dumps(obj, indent=2, sort_keys=True)
