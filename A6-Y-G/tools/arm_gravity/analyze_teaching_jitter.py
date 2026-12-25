#!/usr/bin/env python3
"""Offline analysis of native A6Y teaching snapshots. No ROS or serial access."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy import signal


def read_arm_rows(path, roles):
    """Stream the wide log, without creating a Python object for each cell."""
    sample = ('position', 'velocity', 'feedback_receive_time', 'sent_position',
              'sent_velocity_limit', 'send_complete_time', 'position_valid',
              'enabled', 'fault', 'sent_mode')
    chunks = {name: [] for name in roles}
    with path.open('rb') as stream:
        header = stream.readline().decode().strip().split(',')
        if header[0] != 'role':
            raise ValueError('step_arms.csv 首列应为 role')
        idx = np.array([[header.index(f'{k}_j{i}') - 1 for k in sample] for i in range(1, 8)])
        names = {name.encode(): name for name in roles}
        for line in stream:
            role, body = line.rstrip().split(b',', 1)
            if role not in names:
                continue
            # The first column after the role is a timestamp. The last error
            # field is empty in MIT. Empty cells must remain missing, not 0.
            body += b','
            while b',,' in body:
                body = body.replace(b',,', b',nan,')
            data = np.fromstring(body[:-1], sep=',')
            if data.size != len(header)-1:
                raise ValueError('Incomplete row in ' + str(path))
            chunks[names[role]].append(data[idx])
    return {role: dict(zip(sample, np.stack(chunks[role]).transpose(2, 1, 0)))
            for role in roles}


def read_data(folder, pair=0):
    session = json.loads((folder/'session.json').read_text())
    quality = json.loads((folder/'step_quality.json').read_text())
    if not 0 <= pair < len(session['pairs']):
        raise ValueError(f"配对编号超出范围，本次会话共有 {len(session['pairs'])} 组，从 0 编号")
    if not quality.get('complete'):
        raise ValueError('请使用已完成跟随采集的会话目录')
    roles = session['pairs'][pair]
    leader, follower = roles
    t0 = quality['following_start_monotonic']
    duration = quality['following_stop_monotonic'] - t0
    if not np.isfinite(duration) or duration <= 0:
        raise ValueError('无有效跟随时段')
    result = json.loads((folder/'result.json').read_text())
    arm_dir = Path(result['arms'][follower]['directory']).name
    model = json.loads((folder.parent/'arms'/arm_dir/'model.json').read_text())
    scale = [abs(model['joints'][key]['position_scale']) for key in session['joint_order']]
    rows = read_arm_rows(folder/'step_arms.csv', roles)
    cmds = {'raw': [], 'safe': []}
    with (folder/'step_targets.csv').open(newline='') as f:
        for r in csv.DictReader(f):
            if [r['leader'], r['follower']] == roles and r['kind'] in cmds:
                t = float(r['receive_monotonic']) - t0 + (float(r['source_ros_time']) - float(r['receive_wall']))
                cmds[r['kind']].append([t]+[float(r[f'q_j{i}']) for i in range(1, 8)])
    if any(len(rows) < 2 for rows in cmds.values()):
        raise ValueError('step_targets.csv 缺少所选配对的 raw 或 safe 目标序列')
    commands = {name: np.asarray(data).T for name, data in cmds.items()}
    axes = []
    for i in range(7):
        factor = 1000 if i == 6 else 1
        axis = {}
        for role, key in zip(roles, ['master', 'actual']):
            arm = {k: v[i] for k, v in rows[role].items()}
            t = arm['feedback_receive_time'] - t0
            valid = (arm['position_valid'] == 1) & (arm['enabled'] == 1) & (arm['fault'] == 0)
            valid &= np.isfinite(t + arm['position'] + arm['velocity']) & (t >= 0) & (t <= duration)
            valid &= np.r_[True, np.diff(t) > 0]
            axis[key] = np.array([t[valid], arm['position'][valid]*factor, arm['velocity'][valid]*factor])
            if role == follower:
                st = arm['send_complete_time'] - t0
                ok = (arm['sent_mode'] == 2) & (arm['fault'] == 0) & (arm['enabled'] == 1)
                ok &= np.isfinite(st + arm['sent_position'] + arm['sent_velocity_limit'])
                ok &= np.r_[True, np.diff(st) > 0] & (st >= 0) & (st <= duration)
                axis['sent'] = np.array([st[ok], arm['sent_position'][ok]*factor,
                                         arm['sent_velocity_limit'][ok]*scale[i]*factor])
        for name, data in commands.items():
            t, q = data[0], data[i+1]*factor
            dt = np.diff(t)
            # Signed slope between two published position samples. This
            # derivative is not a speed command, and is never used as feedback.
            v = np.r_[np.nan, np.divide(np.diff(q), dt, out=np.full_like(dt, np.nan),
                                       where=(dt > 0) & (dt < .03))]
            axis[name] = np.array([t, q, v])
        for key, series in axis.items():
            if series.shape[1] < 2 or not np.isfinite(series[:2]).all() or np.any(np.diff(series[0]) <= 0):
                raise ValueError(f'J{i+1} {key} time series missing or not monotonic')
        axes.append(axis)
    return axes, quality, roles, duration


ROOT = Path(__file__).resolve().parents[3]


def hold_windows(axis, duration):
    """Select up to two separate holds by J4 excursion, without presuming oscillation."""
    sent, target, _ = axis['sent']
    time, actual, _ = axis['actual']
    # Evaluate 0.6 s windows every 50 ms. Keep one maximum per continuous hold.
    candidates = []
    last = -np.inf
    for start in np.arange(0., duration - .6 + 1e-9, .05):
        end = min(start + .6, duration)
        i, j = sent.searchsorted([start, end])
        if j-i < 2 or np.ptp(target[i:j]) > .0004:
            continue
        a, b = time.searchsorted([start, end])
        if (b-a < 2 or np.max(np.diff(np.r_[start, sent[i:j], end])) >= .025
                or np.max(np.diff(np.r_[start, time[a:b], end])) >= .025):
            continue
        excursion = np.ptp(actual[a:b])
        if start-last >= .6:
            candidates.append((excursion, start, end))
        elif excursion > candidates[-1][0]:
            candidates[-1] = (excursion, start, end)
        last = start
    largest = sorted(candidates, key=lambda r: r[0], reverse=True)[:2]
    return [(f'J4 指令保持 {n}', a, b) for n, (_, a, b) in enumerate(largest, 1)]


def subset(series, a, b):
    t = series[0]
    return series[:, t.searchsorted(a):t.searchsorted(b)]


def error_series(axis):
    """Compare actual feedback to the last *observed* send, never a future one."""
    ts, qs, _ = axis['sent']
    t, q, _ = axis['actual']
    idx = np.searchsorted(ts, t, side='right')-1
    valid = (idx >= 0) & ((t - ts[idx]) < .025)
    return np.array([t[valid], qs[idx[valid]] - q[valid]])


def write_summary(out, axes, windows):
    hold_results = {}
    errors = [error_series(axis) for axis in axes]
    with (out/'metrics.csv').open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow(['window', 'start_s', 'end_s', 'joint', 'unit', 'master_pp', 'raw_pp',
                    'safe_pp', 'sent_pp', 'actual_pp', 'sent_n', 'actual_n', 'actual_min',
                    'actual_max', 'actual_speed_min', 'actual_speed_max', 'speed_limit',
                    'abs_error_p95', 'abs_error_max', 'j4_peak_interval_ms', 'j4_peak_hz'])
        for label, start, end in windows:
            for i, data in enumerate(axes, 1):
                d = {k: subset(v, start, end) for k, v in data.items()}
                if any(x.shape[1] < 2 for x in d.values()):
                    continue
                t, q, v = d['actual']
                error = np.abs(subset(errors[i-1], start, end)[1])
                period, hz = '', ''
                if i == 4 and label.startswith('J4 指令保持'):
                    idx = signal.find_peaks(q, prominence=.004)[0]
                    if len(idx) >= 3:
                        dt = np.median(np.diff(t[idx]))
                        period, hz = dt*1000, 1/dt
                    hold_results[label] = (np.degrees(np.ptp(q)), hz)
                w.writerow([label, start, end, f'J{i}', 'mm' if i == 7 else 'rad',
                            *[np.ptp(d[k][1]) for k in ('master','raw','safe','sent','actual')],
                            len(d['sent'][0]), len(t), min(q), max(q), min(v), max(v),
                            np.median(d['sent'][2]), np.percentile(error, 95) if error.size else '',
                            np.max(error) if error.size else '', period, hz])
    return hold_results


def write_viewer(out, axes, windows, folder, roles):
    """Store every native sample in a portable HTML file, no CDN or backend."""
    import base64
    import gzip
    template = Path(__file__).with_name('jitter_viewer.html').read_text()
    # All reported statistics use the original float64 data, not this display copy.
    packed = []
    lengths = []
    for i, axis in enumerate(axes):
        series = {k: a.astype('<f4') for k, a in axis.items()}
        lengths.append({k: a.shape[1] for k, a in series.items()})
        buf = b''.join(a.tobytes() for a in series.values())
        raw = base64.b64encode(gzip.compress(buf, compresslevel=3, mtime=0)).decode('ascii')
        # Keep script tokens small for WebKit even on long captures.
        for j in range(0, len(raw), 65536):
            packed.append(f'<script type="application/octet-stream" class="joint{i}">'+raw[j:j+65536]+'</script>')
    meta = dict(windows=windows, labels=roles, session=folder.name)
    template = template.replace('@@META@@', json.dumps(meta, ensure_ascii=False).replace('<', r'\u003c'))
    template = template.replace('@@LENGTHS@@', json.dumps(lengths))
    template = template.replace('@@DATA@@', '\n'.join(packed))
    (out/'viewer.html').write_text(template)


def report(axes, quality, roles, duration, folder, out):
    from jitter_figures import draw_figures
    from jitter_timing import timing_summary
    out.mkdir(parents=True, exist_ok=True)
    windows = [('全程', 0., duration)] + hold_windows(axes[3], duration)
    holds = write_summary(out, axes, windows)
    write_viewer(out, axes, windows, folder, roles)
    draw_figures(axes, windows, out, folder.name, roles, holds)
    timing_summary(folder, roles, quality, out, windows[1:])
    print('Saved', out)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='离线分析主从示教七轴位置与速度')
    parser.add_argument('folder', type=Path, help='已完成的示教会话目录，包含 session.json 和 step_*.csv')
    parser.add_argument('--pair', type=int, default=0, help='session.json 中的配对序号，从 0 开始')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    path = args.folder.resolve()
    target = args.out or ROOT/'diagnostics'/'jitter_reports'/(path.name + (f'_pair{args.pair}' if args.pair else ''))
    try:
        report(*read_data(path, args.pair), path, target.resolve())
    except (OSError, KeyError, TypeError, ValueError, IndexError) as exc:
        parser.error(str(exc))
