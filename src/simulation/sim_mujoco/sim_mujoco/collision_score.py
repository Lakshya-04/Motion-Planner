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
_NUM = r'(-?(?:\d+\.?\d*(?:e[-+]?\d+)?|nan|inf))'
_WALL = re.compile(r'\[(\d{9,}\.\d+)\]')
_SEG = re.compile(r'segment_exec id=\d+ label=(\S+) outcome=(\S+).*? execution_ms=(\d+)')
_STAGE = re.compile(r'^(?:wall_column_\d+_)?(.+?)$')
_UNEXP = re.compile(r'UNEXPECTED_CONTACT t=' + _NUM + r' (\S+) <-> (\S+) \[(\w+)\] depth=' + _NUM)
_TOOL = re.compile(r'TOOL_CONTACT t=' + _NUM + r' (\S+) <-> (\S+) depth=' + _NUM + ' force=' + _NUM)
_SUMMARY_ITEM = re.compile(r'(\S+) <-> (\S+) (?:\[(\w+)\] )?steps=(\d+) max_depth=' + _NUM + r' m(?: max_force=' + _NUM + r' N)?;')
_LINK_LOG = re.compile(r'LINK_CONTACT_LOG sensors=(\d+) self_collide=(true|false)')
_LINK_CHECK = re.compile(r'LINK_CONTACT_CHECK injected=(\d+) live=(\d+|unknown) silent_sensors=(\S+) robot_prefix=(\S+)')
_TRUNC = re.compile(r"collision truncation at link pair '([^']*)' <-> '([^']*)'")


def _num(x):
    """float, or None for nan/inf (a broken sensor value is kept as an unknown, never dropped with its line)."""
    v = float(x)
    return v if v == v and abs(v) != float('inf') else None


def _wall_time(line):
    m = _WALL.search(line)
    return float(m.group(1)) if m else None


def stage_of(label):
    """'wall_column_4_press' -> 'press'; 'room_east_column_2_contact' -> 'contact'; 'stow' -> 'stow'. A label that
    ends in a known stage word keeps that word, anything else is its own stage (and allows nothing)."""
    m = re.match(r'^(?:wall_column_\d+|room_(?:east|north|west|south|ceiling)(?:_column_\d+|_\d+)?)_(.+)$', label)
    if m:
        return m.group(1)
    tail = label.rsplit('_', 1)[-1]
    return tail if tail in DEFAULT_STAGES + ('approach', 'dock') else label


_FACE = re.compile(r'(room_(?:east|north|west|south|ceiling|floor))')


def face_of(label):
    """'room_east_contact' -> 'room_east'; None when the label names no room face."""
    m = _FACE.search(label)
    return m.group(1) if m else None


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
                             face=face_of(m.group(1)), t_start=w - dur, t_end=w))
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
                out[key][pair_key(a, b)] = dict(kind=kind or 'tool_world', steps=int(steps), max_depth_m=_num(depth),
                                                max_force_n=_num(force) if force else None)
            continue
        m = _UNEXP.search(ln)
        if m:
            out['unexpected'].append(dict(t=w, sim_t=float(m.group(1)), a=m.group(2), b=m.group(3), kind=m.group(4),
                                          depth_m=_num(m.group(5))))
            continue
        m = _TOOL.search(ln)
        if m:
            out['tool'].append(dict(t=w, sim_t=float(m.group(1)), a=m.group(2), b=m.group(3),
                                    depth_m=_num(m.group(4)), force_n=_num(m.group(5))))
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
    """-> list of (t, force_norm, [entities]) from the Gazebo recorder's PATH.contacts.csv; the optional `wall` column
    (wall clock of each sample) is left in `read_contacts_csv.walls` as [(t, wall)]."""
    rows, walls = [], []
    with open(path, newline='') as fh:
        for r in csv.DictReader(fh):
            ents = [e for e in re.split(r'[;|,\s]+', r.get('others', '') or '') if e]
            rows.append((float(r['t']), float(r['force_norm']), ents))
            if r.get('wall'):
                walls.append((float(r['t']), float(r['wall'])))
    read_contacts_csv.walls = walls
    return rows


def fit_offset(times, forces, windows, min_force_n, bin_s=0.1, span_pad_s=60.0):
    """Fallback clock fit: every shift o (wall = t + o, grid `bin_s`) that puts the most force samples inside `windows`
    [(start, end)]. -> dict(optima=[o..] all tied optima, best, n_force, chance=mean inside fraction over the whole
    search range). optima is empty with no force or no window. Ties are kept, not resolved: a lone burst fits a
    window at every shift that lands it in one."""
    hi = [t for t, f in zip(times, forces) if f > min_force_n]
    if not hi or not windows or not times:
        return dict(optima=[], best=0, n_force=len(hi), chance=None)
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
    lo = min(s for s, _ in windows) - max(times) - span_pad_s
    top = max(e for _, e in windows) + span_pad_s
    grid, scores = [], []
    k = 0
    while lo + k * bin_s <= top:
        o = lo + k * bin_s
        grid.append(o)
        scores.append(inside(o))
        k += 1
    best = max(scores)
    return dict(optima=[o for o, n in zip(grid, scores) if n == best], best=best, n_force=len(hi),
                chance=sum(scores) / len(scores) / len(hi))


def _target_regex(seg, default):
    if seg['face']:
        return '^' + seg['face'] + r'(?![A-Za-z0-9])'
    return default


def stage_windows(segs, stages, bridge_gap_s, exit_trail_s, default_target=None):
    """Windows where the pad may be on a target: [(start, end, target_regex)] for the allowed stages' time spans, the
    target being the segment's room face (from its label) or `default_target`. retract and unload (the pad leaves the
    wall while the manager's execution time for them is a fraction of the motion) extend by `exit_trail_s`; windows
    on the same target closer than `bridge_gap_s` merge (planning gaps with the pad still pressed)."""
    win = sorted(((s['t_start'], s['t_end'] + (exit_trail_s if s['stage'] in ('retract', 'unload') else 0.0),
                   _target_regex(s, default_target)) for s in segs if s['stage'] in stages),
                 key=lambda w: (w[0], w[1]))
    out = []
    for a, b, tg in win:
        prev = next((w for w in reversed(out) if w[2] == tg), None)
        if prev is not None and a - prev[1] <= bridge_gap_s:
            prev[1] = max(prev[1], b)
        else:
            out.append([a, b, tg])
    return [tuple(w) for w in out]


def _allowed(t, windows, margin, entity=None):
    """The pad may touch `entity` (any surface when None) at wall time t."""
    for s, e, tg in windows:
        if s - margin <= t <= e + margin and (entity is None or (tg is not None and re.search(tg, entity))):
            return True
    return False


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


def piecewise_map(anchors):
    """[(t, wall)] ascending -> f(t): linear between anchors, None outside the first..last anchor. A real-time factor that
    is not 1, and not constant, is why the recording clock cannot be one shift."""
    import bisect
    anchors = sorted(set(anchors))
    ts = [a[0] for a in anchors]

    def f(t):
        if t < ts[0] or t > ts[-1]:
            return None
        i = bisect.bisect_left(ts, t)
        if ts[i] == t:
            return anchors[i][1]
        (t0, w0), (t1, w1) = anchors[i - 1], anchors[i]
        return w0 + (t - t0) * (w1 - w0) / (t1 - t0)
    return f


def _offset_candidates(optima, width_s):
    """Representatives of the tied optima: first, middle and last of each contiguous run (a run is a stretch with
    no gap over 0.5 s), at most 30."""
    runs, cur = [], [optima[0]]
    for o in optima[1:]:
        if o - cur[-1] > 0.5:
            runs.append(cur)
            cur = [o]
        else:
            cur.append(o)
    runs.append(cur)
    reps = []
    for r in runs:
        reps += [r[0], r[len(r) // 2], r[-1]]
    return sorted(set(reps))[:30], (max(optima) - min(optima))


def score(manager_lines=None, sim_lines=None, run_csv=None, contacts_csv=None, *, target_regex=None,
          allowed_stages=DEFAULT_STAGES, stage_margin_s=1.0, min_force_n=2.0, step_s=0.01, merge_gap_s=0.5,
          max_collisions=0, bridge_gap_s=5.0, exit_trail_s=3.0, wall_start=None, start_clock='wall', max_fit_ambiguity_s=4.0, audit=None):
    """Classify every contact; see the module docstring. Returns the `collisions` dict.

    `verified` is False, with `unverified_reasons`, whenever the verdict rests on something not checked: no stage
    windows, a target surface that is not known, a recording clock that is only fitted (or fitted ambiguously).
    Then the count is the worst case over the plausible alignments and nothing is allowed that no window covers.
    `wall_start` is the wall clock of the recording's t = 0 (the recorder's sidecar). `start_clock` says what the
    recording's seconds are: 'wall' (rate 1, MuJoCo) or 'sim' (Gazebo: the real-time factor is not 1 and not constant;
    the map is then piecewise linear through the sidecar start and the TOOL_CONTACT / UNEXPECTED_CONTACT lines, which
    carry both a sim `t=` and a wall stamp, and samples after the last anchor are not judged). A per-sample `wall`
    column in the contacts CSV beats both.
    `audit` is a parsed collision_audit.json (docs/collision_scorer.md): an offline geometric check of the robot
    against itself and the scene. Its events join the count and, when it checked states, robot self contact and arm
    links count as measured (the 'self-contact not measured' reason of the Gazebo link log is dropped).
    `unmeasured` lists contact classes the inputs cannot see (it does not affect `verified`)."""
    segs, trunc = parse_manager_log(manager_lines) if manager_lines is not None else ([], [])
    sim = parse_sim_log(sim_lines) if sim_lines is not None else None
    link_log = None   # the Gazebo link contact log's header (sim_gazebo link_contact_log)
    for ln in sim_lines or ():
        m = _LINK_LOG.search(ln)
        if m:
            link_log = dict(sensors=int(m.group(1)), self_collide=m.group(2) == 'true')
            break
    stage_win = stage_windows(segs, allowed_stages, bridge_gap_s, exit_trail_s, target_regex)
    events, notes, sources, reasons, unmeasured = [], [], [], [], []
    if manager_lines is None:
        reasons.append('no manager log: the contact-stage windows are unknown, nothing is allowed')
    elif not stage_win:
        reasons.append('the manager log has no contact-stage segment (%s): nothing is allowed'
                       % '/'.join(allowed_stages))
    if any(w[2] is None for w in stage_win):
        reasons.append('a contact stage names no room face and no --target-regex is given: the target is unknown')
    known_targets = {w[2] for w in stage_win if w[2]}

    def is_target(entity):
        return any(re.search(tg, entity) for tg in known_targets)

    def add(**kw):
        kw.setdefault('t', None)
        kw['segment'] = _segment_of(kw['t'], segs) if segs else None
        events.append(kw)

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
        tsum = sim['tool_summary']
        for e in sim['tool']:
            if e['t'] is not None and _allowed(e['t'], stage_win, stage_margin_s, e['b']):
                continue
            key = pair_key(e['a'], e['b'])
            st = tsum.get(key, {})
            add(type='tool_target_outside_stage' if is_target(e['b']) else 'tool_non_target', pair=key, t=e['t'],
                sim_t=e['sim_t'], depth_m=st.get('max_depth_m', e['depth_m']),
                force_n=st.get('max_force_n', e['force_n']), duration_s=round(st['steps'] * step_s, 3) if st else None,
                source='sim_log')
        if any(e['force_n'] is None for e in sim['tool']):
            notes.append('a TOOL_CONTACT line has a non-finite force; kept with force unknown')
        if not (sim['tool'] or sim['tool_summary'] or
                any('TOOL_CONTACT_SUMMARY' in ln for ln in sim_lines)):
            unmeasured.append('tool_vs_world_from_sim_log')
        if not (sim['unexpected'] or sim['unexpected_summary'] or
                any('UNEXPECTED_CONTACT_SUMMARY' in ln for ln in sim_lines)):
            unmeasured.append('arm_links')
    else:
        unmeasured.append('arm_links')
    gz_gaps = gazebo_link_log_gaps(link_log, sim_lines)
    if link_log is not None:
        sources.append('gazebo_link_contacts')
        reasons.extend(gz_gaps)
        if not gz_gaps:   # every sensor bound, self contact on: the link log measures the arm, lift and base
            unmeasured = [u for u in unmeasured if u not in ('arm_links', 'tool_vs_world_from_sim_log')]
        elif 'arm_links' not in unmeasured:
            unmeasured.append('arm_links')
    audit_measured = False
    if audit is not None:
        audit_measured = _apply_audit(audit, add, reasons, sources)
        if audit_measured:
            unmeasured = [u for u in unmeasured if u != 'arm_links']
            reasons = [r for r in reasons if r != SELF_REASON]
    tool_from_sim = link_log is not None and sim is not None and bool(sim['tool'] or sim['tool_summary'])
    if sim is None or 'arm_links' in unmeasured:
        notes.append('no arm-link contact record (Gazebo has none; MuJoCo writes its summary on shutdown): arm, lift '
                     'and base against the scene are not measured')

    # the recording: the tool's force against the stage windows
    rows = series = None
    if contacts_csv:
        rows = read_contacts_csv(contacts_csv)
        series = ([r[0] for r in rows], [r[1] for r in rows])
        sources.append('contacts_csv')
    elif run_csv:
        series = read_run_csv(run_csv)
        sources.append('run_csv')
    align = dict(method='none', offset_s=None, inside_fraction=None, force_samples=0, ambiguity_s=None)
    onset_outside = [e for e in events if e['type'] == 'tool_target_outside_stage' and e['source'] == 'sim_log']

    def tool_events(mapf):
        out = []
        times, forces = series
        if rows is not None:
            others = {}
            outside = {}
            for t, f, ents in rows:
                w = mapf(t)
                if w is None:
                    continue
                for ent in ents:
                    if _allowed(w, stage_win, stage_margin_s, ent):
                        continue
                    if is_target(ent):
                        if f > min_force_n:
                            outside.setdefault(ent, []).append((w, f))
                    elif not tool_from_sim:   # the link log's TOOL_CONTACT lines name them; the CSV would count them twice
                        others.setdefault(ent, []).append((w, f))
            for typ, grp in (('tool_target_outside_stage', outside), ('tool_non_target', others)):
                for ent, smp in grp.items():
                    for a, b, f in _intervals(smp, merge_gap_s):
                        out.append(dict(type=typ, pair='tool <-> ' + ent, t=a, duration_s=round(b - a, 3),
                                        depth_m=None, force_n=round(f, 2), source='contacts_csv'))
        else:
            smp = [(mapf(t), f) for t, f in zip(times, forces)
                   if f > min_force_n and mapf(t) is not None and not _allowed(mapf(t), stage_win, stage_margin_s)]
            for a, b, f in _intervals(smp, merge_gap_s):
                if any(a - 1.0 <= e['t'] <= b + 1.0 for e in onset_outside if e['t'] is not None):
                    continue  # the plugin's own onset line already counts this touch
                out.append(dict(type='tool_target_outside_stage', pair='tool <-> target', t=a,
                                duration_s=round(b - a, 3), depth_m=None, force_n=round(f, 2), source='run_csv'))
        return out

    if series is not None and series[0]:
        times, forces = series
        stage_only = [(s, e) for s, e, _ in stage_win]
        n_force = sum(1 for f in forces if f > min_force_n)
        align['force_samples'] = n_force
        offs = None
        walls = getattr(read_contacts_csv, 'walls', []) if rows is not None else []
        anchors = []
        if sim is not None:
            anchors = [(e['sim_t'], e['t']) for e in sim['tool'] + sim['unexpected'] if e['t'] is not None]
        sim_start = None
        if rows is not None and anchors and sim['tool']:
            edge = next((r[0] for r in rows if r[2]), None)
            if edge is not None:
                sim_start = min(e['sim_t'] for e in sim['tool']) - edge
        if len(walls) > 1:
            offs = [piecewise_map(walls)]
            align.update(method='sample_wall', offset_s=None, anchors=len(walls))
        elif wall_start is not None and start_clock == 'wall':
            align.update(method='wall_start', offset_s=wall_start)
            offs = [lambda t, o=wall_start: t + o]
        elif wall_start is not None and sim_start is not None and len(anchors) >= 2:
            pts = [(0.0, wall_start)] + [(sa - sim_start, w) for sa, w in anchors if sa - sim_start > 0]
            offs = [piecewise_map(pts)]
            span = max(a[0] for a in pts)
            rate = (pts[-1][1] - pts[0][1]) / span if span > 0 else None
            align.update(method='sim_wall_anchors', offset_s=None, anchors=len(pts) - 1, sim_start_s=round(sim_start, 3),
                         mean_rate_wall_per_sim=round(rate, 3) if rate else None)
            if len(pts) < 3:
                reasons.append('only %d sim/wall anchor line(s) for the recording clock; at least 2 are needed'
                               % (len(pts) - 1))
        elif wall_start is not None:
            reasons.append('the recording runs on sim time (real-time factor not 1) and there are fewer than 2 '
                           'TOOL_CONTACT / UNEXPECTED_CONTACT lines with a sim and a wall clock to map it; the '
                           'sidecar start alone is not a clock')
            offs = [lambda t, o=wall_start: t + o]
            align.update(method='wall_start_unreliable', offset_s=wall_start)
        elif stage_win and n_force:
            fit = fit_offset(times, forces, stage_only, min_force_n)
            frac = fit['best'] / fit['n_force']
            offs, amb = _offset_candidates(fit['optima'], 0)
            offs = [lambda t, o=o: t + o for o in offs]
            align.update(method='force_fit', offset_s=fit['optima'][0], inside_fraction=round(frac, 4),
                         ambiguity_s=round(amb, 2), chance_fraction=round(fit['chance'], 4))
            bursts = len(_intervals([(t, f) for t, f in zip(times, forces) if f > min_force_n], 2.0))
            if bursts < 3:
                reasons.append('only %d force burst(s): too few to fit the recording clock to the stage windows'
                               % bursts)
            if amb > max_fit_ambiguity_s:
                reasons.append('the recording clock is ambiguous: %d tied alignments spread over %.0f s; the worst case '
                               'is scored' % (len(fit['optima']), amb))
            elif frac < 0.9 or frac - fit['chance'] < 0.25:
                reasons.append('the recording clock fit is weak (%.0f%% inside, %.0f%% expected by chance)'
                               % (100 * frac, 100 * fit['chance']))
            notes.append('the recording clock is fitted to the stage windows (no wall-start sidecar)')
        elif stage_win:
            offs = [lambda t: t]  # no force to align: the offset cannot matter for force events, contact names still need it
            if rows is not None:
                reasons.append('no contact force to align the recording with the stage windows')
        else:
            offs = [lambda t: t]
        worst = None
        for o in offs:
            ev = tool_events(o)
            key = (len(ev), sum(e['duration_s'] or 0.0 for e in ev))
            if worst is None or key > worst[0]:
                worst = (key, ev, o)
        for e in worst[1]:
            add(**e)
        unjudged = sum(1 for t, f in zip(times, forces) if f > min_force_n and worst[2](t) is None)
        if unjudged:
            align['unjudged_force_samples'] = unjudged
            reasons.append('%d force sample(s) fall outside the recording clock anchors and were not judged' % unjudged)
        if len(offs) > 1:
            notes.append('count is the worst of %d candidate alignments' % len(offs))
    elif run_csv or contacts_csv:
        reasons.append('the recording is empty')
    else:
        reasons.append('no run.csv or contacts CSV: the tool on the target is not measured')
    if rows is None and series is not None:
        notes.append('run.csv has no surface names: a touch of the wrong surface during a stage is not seen there '
                     '(MuJoCo TOOL_CONTACT lines name it)')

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
    reasons = list(dict.fromkeys(reasons))
    if rows is not None:
        unmeasured = [u for u in unmeasured if u != 'tool_vs_world_from_sim_log']  # the contacts CSV names them
    return dict(
        count=len(events), passed=len(events) <= max_collisions, verified=not reasons, unverified_reasons=reasons,
        unmeasured=unmeasured, max_collisions=max_collisions, events=events,
        total_duration_s=round(sum(e['duration_s'] or 0.0 for e in events), 3),
        max_penetration_m=max([e['depth_m'] or 0.0 for e in events], default=0.0),
        max_force_n=max([e['force_n'] or 0.0 for e in events], default=0.0),
        by_link_pair=by_pair, by_segment=by_seg, planner_truncation_warnings=len(trunc),
        allowed=dict(target_regex=target_regex, stages=list(allowed_stages), margin_s=stage_margin_s,
                     min_force_n=min_force_n, bridge_gap_s=bridge_gap_s, exit_trail_s=exit_trail_s,
                     targets=sorted(known_targets)),
        alignment=align, sources=sources, notes=[n for n in notes if n])


SELF_REASON = 'robot self-contact not measured (link_contacts_self_collide is off)'


def _apply_audit(audit, add, reasons, sources):
    """Add the offline audit's events; -> True when it checked states (so it measured self and arm-link contact)."""
    sources.append('collision_audit')
    states = audit.get('checked_states')
    if not isinstance(states, (int, float)) or states <= 0:
        reasons.append('collision_audit.json checked no states: it measures nothing')
        return False
    if audit.get('verified') is not True:
        # the audit itself says its verdict rests on something unchecked (no stage windows, base assumed at the
        # origin, ...): its zero is not proof, so it measures nothing for the scorer
        for r in audit.get('unverified_reasons') or ['collision_audit.json is not verified']:
            reasons.append('collision audit not verified: %s' % r)
        for e in audit.get('events') or []:
            add(type=e.get('kind') or 'self', pair=e.get('pair') or '%s <-> %s' % (e.get('a'), e.get('b')), t=e.get('t'),
                depth_m=e.get('depth_m'), force_n=None, duration_s=None, source='collision_audit')
        return False
    evs = audit.get('events') or []
    if audit.get('count') is not None and int(audit['count']) != len(evs):
        reasons.append('collision_audit.json count (%s) differs from its %d listed events' % (audit['count'], len(evs)))
    for e in evs:
        add(type=e.get('kind') or 'self', pair=e.get('pair') or '%s <-> %s' % (e.get('a'), e.get('b')), t=e.get('t'),
            depth_m=e.get('depth_m'), force_n=None, duration_s=None, source='collision_audit')
    return True


def gazebo_link_log_gaps(link_log, sim_lines):
    """Gazebo-specific reasons a zero is not proof (empty: the link log measures the arm, lift and base). link_log is the
    parsed LINK_CONTACT_LOG header, None without one."""
    if link_log is None:
        return []
    out = []
    if not link_log['self_collide']:
        out.append(SELF_REASON)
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
    """Add `collisions` to a verify_result dict; every existing field stays. `passed_overall` needs passed, no
    collisions over the limit and a verified score."""
    out = dict(verify)
    out['collisions'] = collisions
    out['passed_overall'] = bool(verify.get('passed', True)) and collisions['passed'] and collisions['verified']
    return out


def load_lines(path):
    with open(path, errors='replace') as fh:
        return fh.read().splitlines()


def dumps(obj):
    return json.dumps(obj, indent=2, sort_keys=True)
