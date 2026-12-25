#!/usr/bin/env python3
"""Offline right J4 comparison of two P=80 teaching trials."""
import json

import numpy as np
from scipy import signal

from analyze_teaching_jitter import read_data, write_viewer
from compare_j4_holds import ROLE, damping_metrics, damping_trace, metadata
from plot_j4_comparison import BLUE, HIGHLIGHT, ORANGE, SECONDARY, canvas, plot_args, plt, rms, traces

LABELS = ('加阻尼前', '加阻尼后')
FS = 250
N = 150  # 0.6 s
TEAL = '#14675F'


def verify_offsets(folder, start, sent, peak_time):
    total, valid, corrected, max_offset = damping_trace(folder)
    trace = np.genfromtxt(folder/'j4_damping.csv', delimiter=',', names=True)
    trace['time_s'] -= start
    nz = trace[trace['offset_rad'] != 0]
    t, q, _ = sent
    matched = 0
    for row in nz:
        left, right = t.searchsorted([row['time_s'], row['time_s'] + .018])
        unchanged = abs(row['base_rad'] + row['offset_rad'] - row['safe_rad']) < 1e-9
        if unchanged and np.any(abs(q[left:right] - row['safe_rad']) < 1e-7):
            matched += 1
    inside = (trace['time_s'] >= peak_time) & (trace['time_s'] < peak_time + .6)
    return dict(total=total, valid=valid, corrected=corrected, matched_send_18ms=matched,
                max_abs_offset_rad=max_offset, peak_window_samples=int(inside.sum()),
                peak_window_corrected=int(np.count_nonzero(trace['offset_rad'][inside])))


def load(folder, enabled, out):
    name = folder.name
    start, _, verified = metadata(folder, damping=enabled, p80=True)
    if not verified:
        raise ValueError(f'{name} missing verified P=80 readback')
    pairs = json.loads((folder/'session.json').read_text())['pairs']
    pair = next(i for i, (_, role) in enumerate(pairs) if role == ROLE)
    axes, _, roles, duration = read_data(folder, pair)
    axis = axes[3]
    holds, cost, peak = damping_metrics(axis, duration)
    if not holds or not cost or not peak:
        raise ValueError(f'{name} lacks a valid motion peak, tracking data or settled samples')
    t, q, v = axis['actual']
    tt, _, tv = axis['master']
    st, cmd, _ = axis['sent']
    rt, raw, _ = axis['raw']
    for times in (tt, st, rt):
        if times[0] > .1 or duration-times[-1] > .1 or np.max(np.diff(times)) >= .025:
            raise ValueError(f'{name} 的目标或反馈存在采样缺口，无法比较频带波动')
    grid = np.arange(0, duration, 1/FS)
    sos = signal.butter(4, [4, 8], btype='bandpass', fs=FS, output='sos')
    speed = np.interp(grid, t, v)
    band_v = signal.sosfiltfilt(sos, speed)
    band_q = signal.sosfiltfilt(sos, np.interp(grid, t, q))
    band_tv = signal.sosfiltfilt(sos, np.interp(grid, tt, tv))
    energy = np.sqrt(np.convolve(band_v**2, np.ones(N)/N, 'valid'))
    starts = grid[:len(energy)]
    good = (starts >= 1.2) & (starts + .6 <= duration - 1.2)
    left, right = rt.searchsorted(starts), rt.searchsorted(starts + .6)
    span = np.array([np.ptp(raw[a:b]) if b > a else 0. for a, b in zip(left, right)])
    moving = good & (span >= .025)
    if not moving.any():
        raise ValueError(f'{name} 没有完整的运动窗口')
    # damping_metrics checks the full trace. A stationary window can win there,
    # so select the strongest moving interval independently for this plot.
    i = np.argmax(np.where(moving, energy, -np.inf))
    block = slice(i, i+N)
    f, power = signal.periodogram(speed[i-FS:i+N+FS], fs=FS, window='hann',
                                  detrend='linear', nfft=8192)
    keep = (f >= 4) & (f <= 8)
    x, y = grid[i], grid[i+N]
    # Sensitivity check: omit every window that touches the five seconds
    # centered on this run's strongest 0.6 s, including partial overlaps.
    center = (x+y)/2
    rest = moving & ((starts+.6 <= center-2.5) | (starts >= center+2.5))
    sent_window = cmd[(st >= x) & (st < y)]
    motion = dict(start_s=x, end_s=y, band_peak_hz=f[keep][np.argmax(power[keep])],
                  band_v_rms_rad_s=energy[i], band_q_pp_deg=np.degrees(np.ptp(band_q[block])),
                  teacher_band_v_rms_rad_s=rms(band_tv[block]), sent_span_rad=np.ptp(sent_window),
                  sent_first_rad=sent_window[0], sent_last_rad=sent_window[-1])
    record = dict(session=name, duration_s=duration, p_readback=80, damping=enabled,
                  sent_range_rad=[min(cmd), max(cmd)], raw_speed_p95_rad_s=cost[0],
                  abs_tracking_error_p95_deg=cost[1], strongest=motion,
                  moving_v_rms_median_rad_s=np.median(energy[moving]),
                  moving_v_rms_p95_rad_s=np.percentile(energy[moving], 95),
                  excluded_interval_s=[center-2.5, center+2.5],
                  other_moving_v_rms_p95_rad_s=np.percentile(energy[rest], 95) if rest.any() else None,
                  other_moving_v_rms_median_rad_s=np.median(energy[rest]) if rest.any() else None,
                  hold_pp_median_deg=np.median([h[3] for h in holds]),
                  hold_v_rms_median_rad_s=np.median([h[4] for h in holds]),
                  holds=[dict(start_s=h[0], raw_rad=h[1], prev_span_rad=h[2], pp_deg=h[3],
                              rms_rad_s=h[4]) for h in holds])
    if enabled:
        record['offset_check'] = verify_offsets(folder, start, axis['sent'], x)
        windows = [('跟随全程', 0., duration), ('最强波动', x-1, y+1)]
        windows += [(f'停点 {n+1}', h[0]-.15, h[0]+.6) for n, h in enumerate(holds)]
        write_viewer(out, axes, windows, folder, roles)
    return dict(axis=axis, record=record, worst=max(holds, key=lambda h: h[3]),
                band=(grid, band_v, band_tv), rolling=(starts[good]+.3, energy[good]))


def save(out, fig, name, footer):
    fig.text(.045, .035, footer, fontsize=10.8, color=SECONDARY)
    fig.savefig(out / name, dpi=160, facecolor='white')
    plt.close(fig)


def heading(panel, label):
    panel.set_title(label, loc='left', fontsize=13, pad=11, weight='bold')


def motion_view(data, out):
    fig, ax = canvas('J4 运动中抖动最强的片段',
                     '两次位置环 P 均为 80。浅色区标出各自 4～8 Hz 速度均方根最大的 0.6 秒。前两行显示原始信号，末行只保留该频带。', 3)
    for j, d in enumerate(data):
        m = d['record']['strongest']
        a, b = m['start_s'], m['end_s']
        for p in ax[:, j]:
            p.axvspan(a, b, color=HIGHLIGHT, zorder=0)
        traces(ax[:, j], d['axis'], a-1, b+1, lw=1.45)
        z, v, w = d['band']
        sel = (z >= a-1) & (z < b+1)
        ax[2, j].plot(z[sel], w[sel], color=BLUE, lw=1.3)
        ax[2, j].plot(z[sel], v[sel], color=ORANGE, lw=1.65)
        heading(ax[0, j], f"{LABELS[j]}     {a:.2f}～{b:.2f} s     频带内主峰 {m['band_peak_hz']:.1f} Hz")
        ax[2, j].set_xlabel('跟随时间（s）')
        ax[2, j].text(.98, .96, f"运动臂均方根  {m['band_v_rms_rad_s']:.3f} rad/s",
                      fontsize=11.3, color=TEAL, weight='bold', transform=ax[2, j].transAxes,
                      ha='right', va='top')
    ax[0, 0].set_ylabel('位置（rad）')
    ax[1, 0].set_ylabel('速度（rad/s）')
    ax[2, 0].set_ylabel('4～8 Hz 速度（rad/s）')
    spans = [d['record']['strongest']['sent_span_rad'] for d in data]
    save(out, fig, 'j4_motion.png', f'浅色区内，实发位置的变化范围分别为 {spans[0]:.3f} 和 {spans[1]:.3f} rad。对比阻尼效果时还需核对动作幅度、速度和负载。')


def full_view(data, out):
    fig, ax = canvas('J4 全程位置与速度',
                     '左右两列从各自开始跟随时计时，纵轴刻度相同。浅色区对应最强抖动的放大片段，竖虚线标出停后摆幅最大的停点。', 3)
    for j, d in enumerate(data):
        r = d['record']
        m = r['strongest']
        for p in ax[:, j]:
            p.axvspan(m['start_s']-1, m['end_s']+1, color='#CDEAE6', zorder=0)
            p.axvline(d['worst'][0], color='#718698', lw=1.1, ls='--', zorder=5)
        traces(ax[:, j], d['axis'], 0, r['duration_s'], lw=.98)
        z, e = d['rolling']
        ax[2, j].plot(z, e, color=ORANGE, lw=1.35)
        ax[2, j].fill_between(z, 0, e, color=ORANGE, alpha=.08)
        ax[2, j].set_xlabel('跟随时间（s）')
        ax[2, j].text(.025, .96, f"运动窗口 P95  {r['moving_v_rms_p95_rad_s']:.3f} rad/s",
                      fontsize=11.3, color=TEAL, weight='bold', transform=ax[2, j].transAxes,
                      ha='left', va='top')
        heading(ax[0, j], f"{LABELS[j]}     P = 80     跟随 {r['duration_s']:.2f} s")
    ax[0, 0].set_ylabel('位置（rad）')
    ax[1, 0].set_ylabel('速度（rad/s）')
    ax[2, 0].set_ylabel('振动速度均方根（rad/s）')
    save(out, fig, 'j4_full.png', '末行为运动臂 4～8 Hz 速度在 0.6 秒内的均方根，按窗口中心标时。P95 仅统计原始目标位置变化范围至少为 0.025 rad 的窗口。')


def stop_view(data, out):
    fig, ax = canvas('J4 停下后的摆动',
                     '取每轮停后摆幅最大的停点，放大目标停止变化后 0.2～0.6 秒。上图以停点初始目标为零，下图为未滤波的实测速度。')
    for j, d in enumerate(data):
        h = d['worst']
        traces(ax[:, j], d['axis'], h[0]+.2, h[0]+.6, relative=True, origin=h[1], lw=1.55)
        heading(ax[0, j], f"{LABELS[j]}     停点 {h[0]:.2f} s     运动臂峰峰值 {h[3]:.3f}°")
        ax[1, j].set_xticks(np.arange(5)/10, [f'{i/10:.1f}' for i in range(2, 7)])
        ax[1, j].set_xlim(0, .4)
        ax[1, j].set_xlabel('目标停止变化后的时间（s）')
    ax[0, 0].set_ylabel('相对位置（°）')
    ax[1, 0].set_ylabel('速度（rad/s）')
    a, b = [d['record'] for d in data]
    save(out, fig, 'j4_stops.png', f"两轮分别有 {len(a['holds'])}、{len(b['holds'])} 个合格停点。运动臂位置峰峰值中位数分别为 {a['hold_pp_median_deg']:.3f}° 和 {b['hold_pp_median_deg']:.3f}°。停后摆幅包含跟随误差的收敛过程。")


def main():
    base, trial, out = plot_args('离线比较右运动臂 J4 软件阻尼关闭和开启的记录', 'j4_damping')
    out.mkdir(parents=True, exist_ok=True)
    data = [load(base, False, out), load(trial, True, out)]
    before, after = [d['record'] for d in data]
    similar = [(a['start_s'], b['start_s']) for a in before['holds'] for b in after['holds']
               if abs(a['raw_rad']-b['raw_rad']) < .05 and
               abs(b['prev_span_rad']/a['prev_span_rad']-1) <= .25]
    summary = dict(before=before, after=after, similar_hold_start_pairs_s=similar,
                   method=dict(grid_hz=FS, band_hz=[4, 8], filter='Butterworth 4, forward-backward',
                               window_s=.6, step_s=1/FS, exclude_each_end_s=1.2,
                               moving_min_raw_span_rad=.025, peak_frequency_context_s=2.6,
                               hold_measure_after_s=[.2, .6], hold_max_raw_span_rad=.0004,
                               hold_min_preceding_1s_span_rad=.025,
                               match_max_hold_delta_rad=.05, match_max_prev_span_rel_diff=.25))
    (out/'j4_metrics.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    motion_view(data, out)
    full_view(data, out)
    stop_view(data, out)
    print(out)


if __name__ == '__main__':
    try:
        main()
    except (OSError, KeyError, TypeError, ValueError, IndexError) as exc:
        raise SystemExit(f'无法生成阻尼对照图，{exc}') from None
