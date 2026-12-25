#!/usr/bin/env python3
"""Compare J4 ring-down after motion using only recorded POS_VEL samples."""
import argparse
import csv
from functools import partial
import json
from pathlib import Path

import numpy as np
from scipy import signal

from analyze_teaching_jitter import ROOT, read_arm_rows, read_data

REPORTS = ROOT / 'diagnostics/arm_teaching_reports'
ROLE = 'motion_right'
BASE_SPEED_P, TRIAL_SPEED_P = .008, .01


def verified_loops(session, proof, speed_p):
    """Only the new trial writes speed P. The baseline proves it by snapshot."""
    enabled = session.get('j4_damping')
    apply = proof.get('apply', {})
    changes = apply.get('changes', {})
    kp = 84. if enabled else 80.
    if type(enabled) is not bool or proof.get('trial') != kp:
        return False
    expected = {'KP_APR': (27, kp), 'KI_ASR': (26, .0018)}
    if 'KP_ASR' in changes:
        if enabled:
            return False
        expected['KP_ASR'] = (25, TRIAL_SPEED_P)
    actual_p = TRIAL_SPEED_P if 'KP_ASR' in changes else BASE_SPEED_P
    if set(changes) != set(expected) or (speed_p is not None and speed_p != actual_p):
        return False
    for key, (rid, value) in expected.items():
        entry = changes[key]
        if (entry.get('rid') != rid or entry.get('ack') is not True or
                entry.get('readbacks') != [float(np.float32(value))]*2):
            return False
    after = apply.get('after', {})
    return all(after.get(k) == float(np.float32(v)) for k, v in
               [('KP_APR', kp), ('KI_ASR', .0018), ('KP_ASR', actual_p)])


def metadata(folder, *, damping=None, p80=False, loops=False, speed_p=None):
    session = json.loads((folder/'session.json').read_text())
    quality = json.loads((folder/'step_quality.json').read_text())
    if session.get('mock') is not False or not any(f == ROLE for _, f in session['pairs']):
        raise ValueError('需要包含运动右臂的真机记录')
    if not session['roles'][ROLE]['port'].startswith('/dev/serial/by-id/'):
        raise ValueError('对比要求使用真机 USB 身份路径，排除虚拟串口')
    if damping is not None and session.get('j4_damping', False) is not damping:
        raise ValueError('记录的 J4 阻尼开关与所选对比模式不符')
    start = quality['following_start_monotonic']
    if not quality.get('complete') or not quality['following_stop_monotonic'] > start:
        raise ValueError('跟随记录未结束或不完整')
    verified = False
    if session.get('j4_position_trial') is True:
        result = json.loads((folder/'result.json').read_text())
        arm = Path(result['arms'][ROLE]['directory']).name
        evidence = folder.parent/'arms'/arm/'j4_position_trial.json'
        proof = json.loads(evidence.read_text())
        # Both position-only and the new dual-loop trials use P=80.
        verified = proof.get('applied_verified') is True and session.get('j4_loops', False) is loops
        if p80:
            verified &= proof.get('trial') == 80 and proof.get('apply', {}).get('readbacks') == [80, 80]
        if loops:
            verified &= (verified_loops(session, proof, speed_p) and
                         (session['j4_damping'] or not (folder/'j4_damping.csv').exists()))
    return start, quality['following_stop_monotonic'], verified


def latest_trial(root, baseline, damping=False, *, loops=False):
    for p in sorted(root.glob('teaching_*/session.json'), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            if (p.parent != baseline and (p.parent/'step_arms.csv').is_file()
                    and (not (damping or loops) or (p.parent/'step_targets.csv').is_file())
                    and metadata(p.parent, damping=damping, p80=damping and not loops, loops=loops,
                                 speed_p=TRIAL_SPEED_P if loops else None)[2]):
                return p.parent
        except (OSError, KeyError, TypeError, ValueError):
            continue


def samples(folder):
    start, stop, verified = metadata(folder)
    rows = {k: v[3] for k, v in read_arm_rows(folder/'step_arms.csv', [ROLE])[ROLE].items()}
    ok = (rows['position_valid'] == 1) & (rows['fault'] == 0)
    ok &= (rows['enabled'] == 1) & (rows['sent_mode'] == 2)
    st, cmd = rows['send_complete_time'], rows['sent_position']
    ft, pos = rows['feedback_receive_time'], rows['position']
    ok &= np.isfinite(st + cmd + ft + pos) & (st >= start) & (ft <= stop) & (ft >= st)
    ok &= (ft-st < .025) & np.r_[True, np.diff(ft) > 0] & np.r_[True, np.diff(st) > 0]
    if ok.sum() < 2 or np.any(np.diff(ft[ok]) <= 0) or np.any(np.diff(st[ok]) <= 0):
        raise ValueError('没有有效的运动右臂 J4 位置跟随样本')
    return st[ok]-start, cmd[ok], ft[ok]-start, pos[ok], verified


def hold_ranges(st, cmd, ft=None):
    # With paired native rows, also stop when the paired feedback has a gap.
    i = st.searchsorted(2.2)  # Exclude the 1.2 s startup ramp from the 1 s lead-in.
    while i < len(st):
        t = st[i]
        k, j = st.searchsorted([t-1., t+.6])
        if j >= len(st):
            break
        # At most one encoder step across the hold. Do not bridge logging gaps.
        span = np.ptp(cmd[k:i+1])
        if span < .025 or np.ptp(cmd[i:j]) > .0004 or np.max(np.diff(st[k:j+1])) > .025:
            i += 1
            continue
        end = j
        while (end < len(st) and st[end] < t+3 and st[end]-st[end-1] <= .025
               and (ft is None or ft[end]-ft[end-1] <= .025)
               and np.ptp(cmd[i:end+1]) <= .0004):
            end += 1
        yield i, end, span
        i = max(end, st.searchsorted(t+1.))


def measure(st, cmd, ft, pos):
    """Each row pairs a received position with the preceding observed send."""
    err = np.abs(cmd-pos)
    lag = np.searchsorted(st, st-.05)
    speed = np.abs(cmd-cmd[lag]) / np.maximum(st-st[lag], 1e-6)
    moving = (st >= 1.2) & (st-st[lag] >= .035) & (speed >= .05)
    cost = (np.percentile(speed[moving], 95), np.degrees(np.percentile(err[moving], 95))) if moving.any() else None
    holds = []
    for i, end, span in hold_ranges(st, cmd, ft):
        t = st[i]
        a, b = ft.searchsorted([t, t+.6])
        if b-a >= 2 and np.max(np.diff(ft[a:b])) < .025:
            outside = np.flatnonzero(err[a:end] > np.radians(.2))
            last = a + outside[-1] + 1 if outside.size else a
            settled = ft[last]-t if last < end and ft[end-1]-ft[last] >= .2 else None
            holds.append((t, cmd[i], span, np.degrees(np.ptp(pos[a:b])), settled))
    return holds, cost


def report(folder, reference=None):
    st, cmd, ft, pos, verified = samples(folder)
    holds, cost = measure(st, cmd, ft, pos)
    print(f'\n{folder.name}  试调回读{"已确认" if verified else "未确认或未启用"}')
    print('运动期指令速度 P95 %.3f rad/s，绝对跟踪误差 P95 %.3f°' % cost if cost else '无足够运动样本')
    print('开始(s)   停点(rad)   前1s范围(rad)   前0.6s峰峰值(°)   稳定时间(s)   工况')
    for t, q, span, pp, settled in holds:
        match = '基线'
        if reference is not None:
            same = [r for r in reference if abs(r[1]-q) < .05 and abs(span/r[2]-1) <= .25]
            match = '无近似工况'
            if same:
                ref = min(same, key=lambda r: abs(r[1]-q))
                match = f'近似基线 {ref[0]:.2f}s，峰峰值差 {pp-ref[3]:+.3f}°'
        stamp = '未确认' if settled is None else f'{settled:.3f}'
        print(f'{t:7.2f} {q:11.4f} {span:13.4f} {pp:16.3f} {stamp:>12}   {match}')
    if not holds:
        print('没有满足条件的保持段，无法判断余振变化。')
    return holds


def band_peak(ft, velocity, duration):
    # Same 250 Hz grid, zero-phase filter and edge guard as plot_j4_comparison.
    if duration < 3 or len(ft)<2 or np.max(np.diff(ft)) >= .025 or ft[0] > .1 or duration-ft[-1] > .1:
        return None
    grid = np.arange(0, duration, .004)
    filt = signal.butter(4, [4, 8], btype='bandpass', fs=250, output='sos')
    band = signal.sosfiltfilt(filt, np.interp(grid, ft, velocity))
    energy = np.convolve(band**2, np.ones(150)/150, 'valid')
    i = int(np.argmax(energy[300:-300])) + 300
    return grid[i], float(np.sqrt(energy[i]))


def damping_trace(folder):
    """Verify that the requested profile actually had fresh velocity input."""
    valid = total = corrected = 0
    peak = 0.
    with (folder/'j4_damping.csv').open(newline='') as stream:
        for row in csv.DictReader(stream):
            total += 1
            delta = float(row['offset_rad'])
            fresh = float(row['valid']) == 1.
            if fresh:
                age = float(row['time_s'])-float(row['feedback_s'])
                if not 0 <= age < .016:
                    raise ValueError('反馈年龄超出 J4 阻尼配置')
                valid += 1
            if delta:
                if not fresh or not abs(delta) <= .002 or not delta*float(row['velocity_rad_s']) <= 0:
                    raise ValueError('J4 阻尼修正记录异常，请检查方向、幅值和反馈有效性')
                corrected += 1
                peak = max(peak, abs(delta))
    if not valid:
        raise ValueError('没有有效的 J4 阻尼反馈，不能判断试调效果')
    return total, valid, corrected, peak


def damping_metrics(axis, duration):
    # Raw targets are upstream of damping. Never use the corrected POS_VEL target
    # to identify stops or to reward corrections that move the reference itself.
    st, cmd, _ = axis['raw']
    ft, pos, vel = axis['actual']
    idx = st.searchsorted(ft, side='right')-1
    lag = st.searchsorted(st-.05)
    dt = st-st[lag]
    speed = abs(cmd-cmd[lag])/np.maximum(dt, 1e-6)
    moving = (idx >= 0) & (ft-st[idx] < .025) & (st[idx] >= 1.2) & (dt[idx] >= .035) & (speed[idx] >= .05)
    error = abs(pos-cmd[idx])
    cost = (np.percentile(speed[idx[moving]], 95),
            np.degrees(np.percentile(error[moving], 95))) if moving.any() else None
    holds = []
    for i, _, span in hold_ranges(st, cmd):
        t = st[i]
        a, b = ft.searchsorted([t+.2, t+.6])
        if b-a < 2 or np.max(np.diff(np.r_[t+.2, ft[a:b], t+.6])) >= .025:
            continue
        holds.append((t, cmd[i], span, np.degrees(np.ptp(pos[a:b])), np.sqrt(np.mean(vel[a:b]**2))))
    return holds, cost, band_peak(ft, vel, duration)


def fitted_lag(axis):
    """Same 0–250 ms shift search as the seven-axis report, without future sends."""
    r, raw, _ = axis['raw']
    t, q, _ = axis['actual']
    s, cmd, _ = axis['sent']
    idx = r.searchsorted(t, 'right')-1
    prev = r.searchsorted(r-.05)
    dt = r-r[prev]
    speed = abs(raw-raw[prev])/np.maximum(dt, 1e-6)
    moving = ((idx>=0) & (t-r[idx]<.025) & (r[idx]>=1.2) & (dt[idx]>=.035) &
              (speed[idx]>=.05) & (t<axis['master'][0][-1]))
    x, y = t[moving], q[moving]
    if len(x)<25:
        return None
    def error(ms):
        return cmd[s.searchsorted(x-ms/1000, 'right')-1]-y
    left, right = s.searchsorted([x[0]-.25, x[-1]], 'right')
    if not left or np.max(np.diff(np.r_[s[left-1:right], x[-1]])) >= .025:
        return None
    lag = int(np.argmin([np.mean(error(ms)**2) for ms in range(251)]))
    return lag, np.degrees(np.percentile(abs(error(0)),95)), np.degrees(np.percentile(abs(error(lag)),95))


def damping_report(folder, reference=None, *, loops=False):
    trial = reference is not None
    enabled = trial and not loops
    speed_p = TRIAL_SPEED_P if trial else BASE_SPEED_P
    if not metadata(folder, damping=enabled, p80=not loops, loops=loops,
                    speed_p=speed_p if loops else None)[2]:
        raise ValueError('缺少所选 J4 试调参数的回读证据')
    if loops:
        import yaml
        config = yaml.safe_load((folder/'motion_right_teleop.yaml').read_text())
        if 'j4_damping' in config:
            raise ValueError('两轮双环对照均要求关闭软件阻尼')
    pairs = json.loads((folder/'session.json').read_text())['pairs']
    pair = next(i for i, (_, f) in enumerate(pairs) if f == ROLE)
    axes, _, _, duration = read_data(folder, pair)
    holds, cost, peak = damping_metrics(axes[3], duration)
    label = f'位置 P = 80、速度 P = {speed_p:g}、速度 I = 0.0018' if loops else '位置 P = 80'
    print(f'\n{folder.name}  {label} 已回读，软件阻尼{"开启" if enabled else "关闭"}，跟随 {duration:.2f} s')
    if loops:
        fit = fitted_lag(axes[3])
        print('等效滞后 %d ms，实发位置误差 P95 %.3f°，对齐后 %.3f°' % fit if fit else '无法可靠估计滞后')
        if holds:
            print('停后摆幅中位数 %.3f°（%d 个停点）' % (np.median([h[3] for h in holds]),len(holds)))
    if enabled:
        total, valid, corrected, max_offset = damping_trace(folder)
        print(f'阻尼记录共 {total} 拍，反馈有效 {valid} 拍，非零修正 {corrected} 拍，最大请求偏移 {max_offset:.6f} rad。')
        if not corrected:
            print('本轮没有触发非零修正，无法据此评价阻尼效果。')
    print('运动期 raw 速度 P95 %.3f rad/s，相对 raw 的绝对跟踪误差 P95 %.3f°' % cost if cost else '无足够运动样本')
    if peak is None:
        print('跟随太短或有采样缺口，无法比较频带峰值。')
    else:
        print(f'4–8 Hz 实测速度 RMS 最大窗口 {peak[0]:.3f}–{peak[0]+.6:.3f} s，{peak[1]:.4f} rad/s')
        if trial and reference[1] is not None:
            print(f'相对基线最强窗口差值 {peak[1]-reference[1][1]:+.4f} rad/s，两次运动工况可能不同。')
    print('开始(s)   停点(rad)   前1s范围(rad)   峰峰值(°)   速度RMS(rad/s)   工况')
    for t, q, span, pp, rms in holds:
        match = '基线'
        if trial:
            same = [r for r in reference[0] if abs(r[1]-q) < .05 and abs(span/r[2]-1) <= .25]
            match = '无近似工况'
            if same:
                ref = min(same, key=lambda r: abs(r[1]-q))
                match = f'近似基线 {ref[0]:.2f}s，差值 {pp-ref[3]:+.3f}°、{rms-ref[4]:+.4f} rad/s'
        print(f'{t:7.2f} {q:11.4f} {span:13.4f} {pp:11.3f} {rms:16.4f}   {match}')
    if not holds:
        print('没有满足条件的保持段，无法判断余振变化。')
    return holds, peak


def main():
    parser = argparse.ArgumentParser(description='离线比较运动右臂 J4 余振，省略试调目录则查找最新回读已确认记录')
    parser.add_argument('trial', nargs='?', type=Path)
    parser.add_argument('--baseline', type=Path, required=True, help='基线会话目录或报告目录中的会话名')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--damping', action='store_true', help='按 raw 目标比较 P = 80 无阻尼与有阻尼的真机记录')
    modes.add_argument('--loops', action='store_true', help='对比 J4 速度 P 0.008 和 0.01，固定位置 P 80、速度 I 0.0018，关闭软件阻尼')
    args = parser.parse_args()
    def locate(path):
        return (path if path.is_dir() else REPORTS/path).resolve()
    base = locate(args.baseline)
    trial = locate(args.trial) if args.trial else latest_trial(base.parent, base, args.damping, loops=args.loops)
    print('保持段要求前 1 s 指令范围 ≥0.025 rad，随后至少 0.6 s 范围 ≤0.0004 rad。')
    if args.damping or args.loops:
        print('按 raw 目标找停点，统计停车后 0.2–0.6 s 未滤波反馈。4–8 Hz 分析跳过首尾各 1.2 s。')
    else:
        print('稳定时间按误差进入 ±0.2° 后保持到段尾计，至少观察 0.2 s，最长观察 3 s。')
    print('运动段按约 50 ms 指令斜率绝对值 ≥0.05 rad/s 筛选。')
    try:
        compare = partial(damping_report, loops=args.loops) if args.damping or args.loops else report
        if not (args.damping or args.loops):
            base_session = json.loads((base/'session.json').read_text())
            if base_session.get('j4_position_trial') or base_session.get('j4_damping'):
                parser.error('基线请使用未试调的记录')
        reference = compare(base)
        if trial is None:
            label = '双环试调（位置 P 80、速度 P 0.01、速度 I 0.0018、关闭软件阻尼）' if args.loops else 'P = 80 开启阻尼' if args.damping else '无阻尼试调'
            print(f'尚无回读已确认的{label}真机记录，当前仅有基线，无法判断改善。')
        else:
            if trial == base or not metadata(trial, damping=args.damping, loops=args.loops,
                                             speed_p=TRIAL_SPEED_P if args.loops else None)[2]:
                parser.error('对比记录须与基线不同，并有试调参数生效的回读证据')
            compare(trial, reference)
            print('近似工况仅按 J4 停点相差 <0.05 rad、前 1 s 指令范围相差 ≤25% 筛选。请另核对其他轴、负载和速度。')
    except (OSError, KeyError, TypeError, ValueError, IndexError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
