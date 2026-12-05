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

Rooms. A room has several surfaces, and the pad may touch only the one a segment is working on. `target_rules` is a list of
(segment label regex, target regex): the first rule whose regex matches the label of the manager segment an event falls in
gives the allowed target for that event; with no rule (or between segments) `target_regex` is used. `face_rules` builds
the rules from a room's face names when a label carries the face (`room_east_column_3_press`, `east_...`, `patch_2_...`,
`face_4_...`), so the tool on the ceiling during a segment that belongs to the east wall is a collision, as is the tool on
any face the segment does not name. A label that names no face falls back to `target_regex` (set it to the faces
that may be touched at all, `room_target_regex`).

Time base. The manager and sim logs are wall clock; the CSVs are seconds from the first sample. `fit_offset` finds the
shift that puts most of the CSV's force samples inside the stage windows and reports the fraction it got.

Limits (they are in the output `notes`): the MuJoCo link scan logs only penetrating pairs and one onset per pair for
the whole run, so a repeat of a pair is in its duration, not a new event; Gazebo has no arm-link contact log, only the
tool's.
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


def face_rules(names_by_id):
    """Rules (label regex, target regex) for the faces of a room: {0: 'east', 4: 'ceiling'} ->
    a label that contains the face name as a word (`east`, `room_east_column_3_press`) or `patch_<id>` / `face_<id>` /
    `surface_<id>` / `wall_patch_<id>` allows `^room_<name>(_\\d+)?$` (a wall cut into pieces by an opening has `_1`, `_2`).
    A label that contains two face names or ids matches no rule: it is ambiguous, so the default target applies."""
    rules = []
    for ident, name in names_by_id.items():
        target = r'^room_%s(_\d+)?$' % re.escape(name)
        word = r'(?<![A-Za-z])%s(?![A-Za-z])' % re.escape(name)
        pid = r'(?:patch|face|surface)_?%d(?!\d)' % int(ident)
        rules.append((word + '|' + pid, target))
    return rules


def room_target_regex(names_by_id):
    """Any face of the room: the target when no rule applies."""
    return r'^room_(%s)(_\d+)?$' % '|'.join(re.escape(n) for n in names_by_id.values())


def _rule_for(label, rules):
    """The target regex of the one rule that matches `label`, None for none or for more than one (ambiguous)."""
    hit = [t for rx, t in rules if re.search(rx, label or '')]
    return hit[0] if len(hit) == 1 else None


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
          max_collisions=0, bridge_gap_s=5.0, exit_trail_s=3.0, target_rules=()):
    """Classify every contact; see the module docstring. Returns the `collisions` dict."""
    target = re.compile(target_regex)
    rules = [(rx, tg) for rx, tg in target_rules]
    compiled = {}

    def target_at(t):
        """The allowed target at wall time t: the matching rule of the segment t falls in, else the default."""
        if not rules or t is None:
            return target
        tg = _rule_for(_segment_of(t, segs), rules)
        if tg is None:
            return target
        return compiled.setdefault(tg, re.compile(tg))
    segs, trunc = parse_manager_log(manager_lines) if manager_lines is not None else ([], [])
    sim = parse_sim_log(sim_lines) if sim_lines is not None else None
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
            seen.add(key)
            add(type=e['kind'], pair=key, t=e['t'], sim_t=e['sim_t'], depth_m=st.get('max_depth_m', e['depth_m']),
                force_n=None, duration_s=round(st['steps'] * step_s, 3) if st else None, source='sim_log')
        for key, st in summ.items():  # a summary without its onset line (log truncated)
            if key not in seen:
                add(type=st['kind'], pair=key, depth_m=st['max_depth_m'], force_n=None,
                    duration_s=round(st['steps'] * step_s, 3), source='sim_log_summary')
        # the tool against a world geom: the target is allowed (its timing is judged from the force below), the rest not
        tsum = sim['tool_summary']
        for e in sim['tool']:
            tg = target_at(e['t'])
            if tg.search(e['b']) or tg.search(e['a']):
                continue
            key = pair_key(e['a'], e['b'])
            st = tsum.get(key, {})
            add(type='tool_non_target', pair=key, t=e['t'], sim_t=e['sim_t'], depth_m=st.get('max_depth_m', e['depth_m']),
                force_n=st.get('max_force_n', e['force_n']), duration_s=round(st['steps'] * step_s, 3) if st else None,
                source='sim_log')
        if not sim['tool'] and not sim['tool_summary']:
            notes.append('no TOOL_CONTACT lines in the sim log: the tool against non-target world geoms is not measured')

    # the tool against the target outside a contact stage, and (Gazebo) against anything else
    align = dict(method='none', offset_s=None, inside_fraction=None, force_samples=0)
    series = None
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
                    tg = target_at(w)
                    for ent in ents:
                        if not tg.search(ent):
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
    if sim is None or not any('UNEXPECTED_CONTACT_SUMMARY' in ln for ln in sim_lines):
        notes.append('no arm-link contact log (Gazebo has none): arm, lift and base against the scene are not measured')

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
        allowed=dict(target_regex=target_regex, target_rules=[list(r) for r in rules], stages=list(allowed_stages), margin_s=stage_margin_s,
                     min_force_n=min_force_n, bridge_gap_s=bridge_gap_s, exit_trail_s=exit_trail_s),
        alignment=align, sources=sources, notes=[n for n in notes if n])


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
