"""Summarize Jetson JSONL runs offline. Times are milliseconds unless labeled."""
import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import mean


def check(ok, message):
    if not ok:
        raise ValueError(message)


def stats(values):
    data = sorted(values)
    if not data:
        return {'n': 0}

    def percentile(p):
        pos = (len(data) - 1) * p / 100
        lo = data[math.floor(pos)]
        return round(lo + (data[math.ceil(pos)] - lo) * (pos % 1), 3)

    return dict(n=len(data), mean=round(mean(data), 3), median=percentile(50),
                p95=percentile(95), p99=percentile(99), max=round(data[-1], 4))


def read_log(path):
    events = defaultdict(list)
    cores = None
    samples, sections = [], []
    with Path(path).open() as stream:
        for line in stream:
            row = json.loads(line)
            tag = row[0]
            check(tag not in ('halt', 'failure'), 'run failed')
            if tag == 'e':
                events[row[2]].append([row[1], *row[3:]])
            elif tag == 'r':
                samples.extend(row[1])
            elif tag in ('begin', 'end'):
                sections.append(row)
                if tag == 'end':
                    check(row[4] == 0, 'nonzero driver exit')
            elif tag == 'system':
                cores = row[2]
            elif tag == 'profile':
                events['profile'].append(row[1:])
            elif tag == 'complete':
                check(not stream.read().strip(), 'trailing records')
                break
        else:
            raise ValueError('incomplete log')
    check(type(cores) is int and cores > 0, 'invalid CPU count')
    check([r[0] for r in sections] == ['begin', 'end'] * 3, 'missing sections')
    for start, end in zip(sections[::2], sections[1::2]):
        check(start[2] == end[2] and start[1] < end[1], 'section mismatch')
    check(sections[0][2] == sections[4][2] == 'baseline', 'baseline missing')
    check(len(samples) == sum(r[-1] for r in sections[1::2]), 'missing resource samples')
    stages = ('start', 'ready', 'exercise', 'post', 'stop', 'done')
    for name in (*stages, 'dds_anchor'):
        check(len(events[name]) == 1, 'missing or duplicate ' + name)
    timeline = [events[name][0][0] for name in stages]
    check(timeline == sorted(timeline) and sections[2][1] <= timeline[0] < timeline[-1] <= sections[3][1],
          'out-of-order run markers')
    expected = 11 if events['command'] else 10
    cleanup = events['cleanup']
    check(len(cleanup) == len({r[3] for r in cleanup}) == expected
          and all(r[-1] == 0 for r in cleanup), 'incomplete child cleanup')
    check(events['pass'] and not events['failure'], 'driver failure or no pass event')
    return events, samples, [r[1] for r in sections], cores


def clocks(events):
    anchor, first, wall = events['dds_anchor'][0]
    origin = anchor - (int(wall) - int(first)) / 1e9
    exact = [x for _, group in events['dds_exact'] for x in group]
    callback = [t + us / 1e6 for t, group in events['times'] for us in group]
    lag = [v for _, group, _ in events['delays'] for v in group]
    rx = [v for _, _, group in events['delays'] for v in group]
    check(len(exact) == len(callback) == len(lag) == len(rx) >= 2, 'missing DDS samples')
    check(all(isinstance(row, list) and len(row) == 3 for row in exact), 'missing DDS fields')
    check(int(first) > 0 and exact[0][0] == 0, 'invalid DDS anchor')
    for i, (s, r, c) in enumerate(exact):
        check(all(type(x) is int for x in (s, r, c)) and 0 <= s <= r <= c,
              f'invalid DDS timestamps at {i}')
        check(round((c-s)/1000) == lag[i] and round((r-s)/1000) == rx[i],
              f'misaligned DDS delays at {i}')
        check(abs(origin + c/1e9 - callback[i]) < .025, f'callback clock mismatch at {i}')
    intervals = []
    for i, (a, b) in enumerate(zip(exact, exact[1:])):
        delta = [(y-x)/1e6 for x, y in zip(a, b)]
        check(min(delta) > 0, f'out-of-order DDS timestamps at {i}')
        dt = (callback[i+1] - callback[i])*1000
        # Historical estimates only. Do not substitute them for direct timestamps.
        intervals.append([*delta, dt, dt-(lag[i+1]-lag[i])/1000, dt-(rx[i+1]-rx[i])/1000])
    return [origin + x[0]/1e9 for x in exact], intervals


COMPLETED = {'tensorrt_native': ('NO_DETECTION', 'DETECTED'), 'segment1': ('ok', 'NO_SEGMENT')}


def vision_warnings(groups, ready):
    # Callback offsets also cover unstamped errors outside the main input window.
    result = {phase: {backend: Counter() for backend in COMPLETED}
              for phase in ('before_ready', 'after_ready')}
    for t, group in groups:
        for offset, backend, reason, *_ in group:
            if reason not in COMPLETED[backend]:
                phase = 'before_ready' if t + offset / 1e6 < ready else 'after_ready'
                result[phase][backend][reason] += 1
    return result


def vision(inputs, observations, version=1):
    selected = set(inputs)
    check(len(inputs) == len(selected) > 0, 'missing or duplicate RGB inputs')
    out = {}
    for backend, normal in COMPLETED.items():
        rows = []
        for x in observations:
            if x[1] != backend:
                continue
            stamp = x[5]
            if (version == 1 and backend == 'segment1' and x[2] == 'RGBD_OR_MASK_TIMEOUT'
                    and stamp == 'None'):
                stamp = None  # Legacy dump applied str() even to unstamped timeouts.
            if stamp is None and x[2] not in ('ok', 'NO_SEGMENT', 'DETECTED', 'NO_DETECTION'):
                continue
            check(str(stamp).isdecimal() and int(stamp) > 0, 'invalid vision source stamp')
            if int(stamp) in selected:
                rows.append(x)
        check(len({int(x[5]) for x in rows}) == len(rows), 'duplicate return ' + backend)
        processed = [x for x in rows if x[2] in normal]
        calls = [x[3] for x in processed if x[3] >= 0]
        if backend == 'segment1' and version < 2 and not any(calls):
            calls = []  # Legacy logs used 0 for an unmeasured segmentation call.
        fields = dict(returned=len(rows), processed=len(processed), missing=len(inputs)-len(rows),
                      ontime=sum(0 <= x[4] < 250 for x in rows),
                      end_to_end_ms=stats(x[4] for x in rows),
                      inference_ms=stats(calls) if calls else None,
                      reasons=Counter(x[2] for x in rows))
        if backend == 'segment1':
            for i, name in enumerate(('position', 'low_confidence', 'board_valid',
                                      'board_position_valid'), 6):
                fields[name] = sum(x[i] for x in rows)
        out[backend] = fields
    return out


def resources(rows, windows, cores):
    data = [r for r in rows if any(a <= r[0] < b for a, b in windows)]
    cpu = Counter()
    pss = []
    for row in data:
        pss.append(sum(v[1] for k, v in row[-1].items() if k != 'input'))
        for k, (pct, _) in row[-1].items():
            if k != 'input':
                cpu[k] += pct / len(data)

    def values(index, scale=1):
        return [r[index]/scale for r in data if r[index] is not None]

    def average(values):
        return round(mean(values), 3) if values else None

    power = values(8, 1000)
    return dict(seconds=round(sum(b-a for a, b in windows), 3), samples=len(data),
                system_cpu_pct=average(values(2)),
                ros_cpu_pct=round(sum(cpu.values())/cores, 3) if data else None,
                peak_ros_pss_mib=round(max(pss)) if pss else None, gpu_pct=average(values(7)),
                mean_w=average(power), peak_w=max(power, default=None),
                peak_tj_c=max(values(11), default=None),
                process_cpu_pct_one_core={k: round(v, 2) for k, v in cpu.most_common()})


def entry_peaks(events, source, intervals):
    starts, cuts, prepared = {}, {}, set()
    for t, run, mode, state, message, *_ in events['mode']:
        if mode == 'climb' and state == 'running' and not message:
            starts.setdefault(run, t)
        if mode == 'climb' and state == 'preempted' and message == 'preempted by home':
            cuts[run] = t
        if mode == 'climb' and state == 'running' and message == 'climb:prep':
            prepared.add(run)

    def peaks(markers, clock):
        result = []
        for run, t in markers.items():
            selected = [d[clock] for s, d in zip(source, intervals) if t-.05 <= s <= t+.12]
            check(selected, f'no DDS intervals near run {run}')
            result.append(max(selected))
        return dict(summary_ms=stats(result), peaks_ms=[round(v, 4) for v in result],
                    over_50ms=sum(v > 50 for v in result))

    if events['entry']:
        check(len(events['entry']) == len(starts) == 20 and starts.keys() == cuts.keys() == prepared,
              'incomplete entry20')
    return {label: {name: peaks(markers, i)
                    for i, name in enumerate(('source', 'received', 'take'))}
            for label, markers in (('climb', starts), ('home_preemption', cuts))}


def control_stats(window):
    labels = ('source', 'received', 'take', 'callback', 'old_callback_estimate', 'old_rx_estimate')
    control = {}
    for j, name in enumerate(labels):
        vals = [d[j] for d in window]
        control[name] = dict(**stats(vals), over_50ms=sum(v > 50 for v in vals))
    return control


def entry_control(events, first, window):
    result = {'control_ms_includes_home_preemptions': True, 'continuous_control_ms': None}
    if not events['profile'] or events['profile'][0][0] < 3:
        return result  # Legacy callback stamps cannot identify the crossing interval.
    origin = int(events['dds_anchor'][0][1])
    source = [origin + x[0] for _, group in events['dds_exact'] for x in group]
    runs = [run for _, run, mode, state, msg, *_ in events['mode']
            if (mode, state, msg) == ('climb', 'preempted', 'preempted by home')]
    cuts = events['home_cut_dds']
    check(runs and [run for _, run, _ in cuts] == runs, 'missing or misaligned home cut stamps')
    crossing = set()
    for _, run, stamp in cuts:
        stamp = int(stamp)
        i = bisect_left(source, stamp) - 1
        check(first <= i < first+len(window) and source[i] < stamp < source[i+1]
              and i not in crossing, f'ambiguous home cut for run {run}')
        crossing.add(i)
    result['home_crossing_ms'] = control_stats([window[i-first] for i in sorted(crossing)])
    result['continuous_control_ms'] = control_stats(
        [d for i, d in enumerate(window, first) if i not in crossing])
    return result


def summarize(path):
    ev, rows, bounds, cores = read_log(path)
    source, intervals = clocks(ev)
    rgb = [int(st) for _, group in ev['rgb_inputs'] for st in group]
    check(rgb == sorted(set(rgb)) and rgb and rgb[0] > 0, 'invalid RGB sequence')
    observations = [x for _, group in ev['vision_times'] for x in group]
    phases = defaultdict(list)
    phases['idle'] = [bounds[:2], bounds[-2:]]
    start, ready, exercise, post = [ev[k][0][0] for k in ('start', 'ready', 'exercise', 'post')]
    phases['startup'].append((start, ready))
    phases['wait'].append((ready, exercise))
    last = ev['pass'][-1]
    if ev['command']:
        begin, end, abort = [x for x in ev['command'] if x[1] in ('RECOVER', 'RELEASE')]
        check(last[1] == 'PASS release, abort and four PTYs', 'mission incomplete')
        phases['release'].append((end[0], abort[0]))
        phases['abort'].append((abort[0], post))
        main = 'recover'
        lo, hi = begin[2], end[2]
        indices = list(range(next(x[2] for x in ev['pass'] if x[1] == 'PASS recovery')))
    else:
        if ev['entry']:
            check(last[1] == 'entry20', 'entry20 incomplete')
            main = 'entry20'
            begin, end = ev['entry'][0], last
            lo, hi = begin[3], last[3]['front_input']
        else:
            check(last[1] == 'walk20', 'walk20 incomplete')
            actions = {x[1]: x for x in ev['activity']}
            begin, end = actions['walk_hold'], actions['finishWalk']
            main = 'walk'
            lo, hi = begin[2], end[2]
        indices = [i for i, t in enumerate(source) if begin[0] <= t < end[0]]
    check(0 <= lo < hi <= len(rgb) and len(indices) >= 2 and indices[-1] < len(source),
          'missing main window samples')
    phases[main].append((begin[0], end[0]))
    starts = {}
    for t, run, mode, state, *_ in ev['mode']:
        if begin[0] <= t < end[0] and state == 'running':
            starts.setdefault(run, t)
        if run in starts and state in ('success', 'preempted') and mode != main:
            phases[mode].append((starts.pop(run), t))
    window = intervals[indices[0]:indices[-1]]
    detail = entry_control(ev, indices[0], window) if main == 'entry20' else {}
    return dict(main=main, frames=hi-lo, control_ms=control_stats(window), **detail,
                hz=round(1000/mean(d[0] for d in window), 3),
                resources={k: resources(rows, v, cores) for k, v in phases.items()},
                vision=vision(rgb[lo:hi], observations, ev['profile'][0][0] if ev['profile'] else 1),
                vision_warnings=vision_warnings(ev['vision_times'], ready),
                entries=entry_peaks(ev, source, intervals))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', type=Path, nargs='+')
    for path in parser.parse_args().logs:
        try:
            print(json.dumps({'file': str(path), **summarize(path)}, allow_nan=False))
        except (ValueError, KeyError, IndexError, TypeError, OSError, StopIteration) as exc:
            parser.error(f'{path}: invalid profile: {exc}')
