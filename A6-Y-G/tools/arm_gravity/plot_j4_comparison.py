#!/usr/bin/env python3
"""Compare right J4 position-loop trials offline, without ROS or serial access."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np
from scipy import signal

from analyze_teaching_jitter import ROOT, read_data, write_viewer
from compare_j4_holds import ROLE, measure, metadata, samples

INK, SECONDARY, GRID = '#142D46', '#475F77', '#DDE5EB'
ORANGE, BLUE, DARK = '#C34B22', '#036C98', '#29384A'
HIGHLIGHT = '#E4F4F2'
plt.rcParams.update({'font.family':'Noto Sans CJK JP', 'font.size':12, 'axes.unicode_minus':False,
                     'text.color':INK, 'axes.labelcolor':INK, 'axes.labelpad':10,
                     'xtick.color':SECONDARY, 'ytick.color':SECONDARY, 'path.simplify':False})
TITLES = ('基线', '试调  ·  P = 80')


def rms(x):
    return float(np.sqrt(np.mean(x*x)))


def plot_args(description, prefix):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--baseline', type=Path, required=True, help='基线会话目录')
    parser.add_argument('--trial', type=Path, required=True, help='试验会话目录')
    parser.add_argument('--out', type=Path, help='输出目录，默认在 diagnostics/jitter_reports 下')
    args = parser.parse_args()
    base, trial = args.baseline.resolve(), args.trial.resolve()
    if base == trial:
        parser.error('基线和试验必须使用不同的会话目录')
    for path in (base, trial):
        if not (path/'session.json').is_file():
            parser.error(f'{path} 中没有找到 session.json')
    out = args.out or ROOT/'diagnostics/jitter_reports'/f'{prefix}_{base.name}_vs_{trial.name}'
    return base, trial, out.resolve()


def load(folder, is_trial):
    session = json.loads((folder/'session.json').read_text())
    if not is_trial and session.get('j4_position_trial'):
        raise ValueError('基线必须是未试调的记录')
    if metadata(folder, damping=False, p80=is_trial)[2] != is_trial:
        raise ValueError('请提供未试调的基线和具有位置 P=80 回读证据的试验记录')
    st, cmd, ft, pos, verified = samples(folder)
    pair = session['pairs'].index(['teaching_right', ROLE])
    axes, quality, roles, duration = read_data(folder, pair)
    axis = axes[3]
    if not np.all(axis['sent'][2] == 5.):
        raise ValueError('Check the speed limit before using this figure template.')
    # Reuse the existing paired-frame definition to locate holds, but measure
    # each hold with ALL valid feedback frames on the receive time axis.
    stops, cost = measure(st, cmd, ft, pos)
    if not stops or cost is None or duration < 3:
        raise ValueError(f'{folder.name} 缺少有效运动段、保持段或足够长的跟随记录')
    lag = st.searchsorted(st-.05)
    speed = abs(cmd-cmd[lag])/np.maximum(1e-6, st-st[lag])
    selected = (st >= 1.2) & (st-st[lag] >= .035) & (speed >= .6) & (speed < .8)
    report = dict(session=folder.name, duration_s=duration, feedback_count=len(axis['actual'][0]),
                  snapshots_skipped=quality['cycles'][ROLE]['skipped'], gain_verified=verified,
                  moving_speed_p95_rad_s=cost[0], moving_abs_error_p95_deg=cost[1],
                  speed_06_to_08_count=int(selected.sum()),
                  speed_06_to_08_abs_error_median_deg=(float(np.degrees(np.median(abs(cmd-pos)[selected])))
                                                      if selected.any() else None))
    if verified:
        result = json.loads((folder/'result.json').read_text())
        proof = folder.parent/'arms'/Path(result['arms'][ROLE]['directory']).name/'j4_position_trial.json'
        gain = json.loads(proof.read_text())
        if (gain['apply']['readbacks'] != [80., 80.] or gain['apply']['before']['KP_APR'] != 100.
                or not gain['restored_verified'] or gain['restore']['readbacks'] != [100., 100.]):
            raise ValueError('位置环 P 的原值、试调或恢复回读不符合试验条件')
        report.update(gain_record=str(proof), restored_verified=True)
    return axis, stops, report, axes, roles


def analyze(axis, stops, report):
    t, q, v = axis['actual']
    s, u, _ = axis['sent']
    tt, _, w = axis['master']
    rows = report['stops'] = []
    for a, target, span, _, settled in stops:
        initial = (t >= a) & (t < a+.6)
        tail = (t >= a+.2) & initial
        tx = (s >= a) & (s < a+.6)
        if (not tx.any() or np.ptp(u[tx]) > .0004 or tail.sum() < 2
                or np.max(np.diff(np.r_[a, t[initial], a+.6])) >= .025):
            raise ValueError('保持段的实发位置变化过大或反馈记录不完整')
        rows.append(dict(start_s=a, target_at_start_rad=target, preceding_range_rad=span,
                         target_range_rad=np.ptp(u[tx]), initial_offset_deg=np.degrees(q[initial][0]-target),
                         full_pp_deg=np.degrees(np.ptp(q[initial])), pp_deg=np.degrees(np.ptp(q[tail])),
                         v_rms_rad_s=rms(v[tail]), count=int(tail.sum()), settled_s=settled))
    report['median_pp_deg'] = float(np.median([r['pp_deg'] for r in rows]))
    report['median_v_rms_rad_s'] = float(np.median([r['v_rms_rad_s'] for r in rows]))
    report['largest_stop'] = max(rows, key=lambda r:r['pp_deg'])
    # Uniform grid only for the bandpass. Do not smooth the time-domain plots.
    for ts in (t,s,tt):
        if np.max(np.diff(ts)) >= .025 or ts[0] > .1 or report['duration_s']-ts[-1] > .1:
            raise ValueError('Gap >= 25 ms. Split the log before frequency analysis.')
    z = np.arange(0, report['duration_s'], .004)
    filt = signal.butter(4, [4,8], btype='bandpass', fs=250, output='sos')
    band = lambda x:signal.sosfiltfilt(filt, x)
    vgrid = np.interp(z,t,v)
    fv, fw = band(vgrid), band(np.interp(z,tt,w))
    fu = band(np.gradient(np.interp(z,s,u), .004))
    # Strongest sliding 600 ms of 4-8 Hz feedback speed. Exclude both edges.
    energy = np.convolve(fv*fv, np.ones(150)/150, 'valid')
    i = int(np.argmax(energy[300:-300])+300)
    block = slice(i,i+150)
    f, power = signal.periodogram(vgrid[i-250:i+400], fs=250, window='hann',
                                  detrend='linear', nfft=8192)
    k = (f >= 4) & (f <= 8)
    report['motion'] = dict(start_s=z[i], end_s=z[i+150], peak_hz=f[k][np.argmax(power[k])],
                            v_rms_rad_s=rms(fv[block]), teacher_v_rms_rad_s=rms(fw[block]),
                            command_slope_rms_rad_s=rms(fu[block]),
                            command_range_rad=np.ptp(u[(s>=z[i]) & (s<z[i+150])]))
    return dict(axis=axis, report=report, filtered=(z, fv, fw, fu))


def canvas(title, note, n=2, legend=True):
    fig, ax = plt.subplots(n,2,figsize=(14.8, 8.45 if n==2 else 10.5), sharex='col',sharey='row')
    fig.subplots_adjust(left=.085, right=.975, bottom=.15 if n==2 else .135,
                        top=.735 if n==2 else .78, hspace=.22, wspace=.10)
    fig.text(.044,.942,title, fontsize=22, weight='bold')
    fig.text(.045,.892 if n==2 else .902,note, fontsize=12.4,color=SECONDARY)
    if legend:
        keys = [Line2D([],[],c=c,lw=2.5,ls=ls,label=label) for c,ls,label in [
            (ORANGE,'-','运动臂实测'), (BLUE,'-','示教臂实测'), (DARK,'--','运动臂实发位置')]]
        fig.legend(handles=keys, loc='center left', bbox_to_anchor=(.034,.84 if n==2 else .86),
                   ncol=3, frameon=False, handlelength=2.5, fontsize=11.5, columnspacing=2.3)
    for p in ax.flat:
        p.grid(True,color=GRID,linewidth=.75)
        p.spines[:].set_visible(False)
        p.tick_params(length=0,pad=6,labelsize=10.5)
        p.yaxis.set_major_locator(MaxNLocator(5,min_n_ticks=3))
        p.axhline(0,c='#9FAFBB', lw=.85,zorder=1)
        p.margins(x=0, y=.09)
    return fig,ax


def traces(plots,axis,a,b,relative=False,origin=0.,lw=1.25):
    for k,c,z in [('master',BLUE,2),('actual',ORANGE,3),('sent',DARK,4)]:
        times,position,velocity=axis[k]
        m=(times>=a)&(times<b)
        t=times[m]-a if relative else times[m]
        y=np.degrees(position[m]-origin) if relative else position[m]
        if k=='sent':
            plots[0].step(t,y,where='post',c=c,lw=lw*.87,ls=(0,(5,3)),zorder=z)
        else:
            plots[0].plot(t,y,color=c,lw=lw,zorder=z)
            plots[1].plot(t,velocity[m],color=c,lw=lw,zorder=z)
    plots[0].set_xlim((0,b-a) if relative else (a,b))


def save(out, fig, filename, footer):
    fig.text(.045,.035,footer,fontsize=10.8,color=SECONDARY)
    fig.savefig(out/filename,dpi=160,facecolor='white')
    plt.close(fig)


def holds_view(data, out):
    fig,ax=canvas('J4 停住后的摆动  /  两次记录中各自摆幅最大的停点',
        '从实发位置基本不变时开始计时。位置以各自停点的指令为零，浅色区为 0.2～0.6 s，避开最初的追赶过程。')
    for j,d in enumerate(data):
        stop=d['report']['largest_stop']
        a=stop['start_s']
        for p in ax[:,j]:
            p.axvspan(.2,.6,color=HIGHLIGHT,zorder=0)
            p.axvline(.2,color='#60958D',lw=1,ls='--')
        traces(ax[:,j],d['axis'],a,a+.6,True,stop['target_at_start_rad'],1.65)
        ax[0,j].set_title(f"{TITLES[j]}     {a:.3f} s  ·  停点 {stop['target_at_start_rad']:+.3f} rad",
                          loc='left',pad=12,fontsize=13,weight='bold')
        for p,label in zip(ax[:,j],[f"位置峰峰值  {stop['pp_deg']:.3f}°",
                                   f"速度均方根  {stop['v_rms_rad_s']:.3f} rad/s"]):
            p.text(.975,.97,label,transform=p.transAxes,ha='right',va='top',
                   fontsize=11.5,color='#165F59',weight='bold')
        ax[1,j].set_xlabel('目标保持时间（s）')
        ax[1,j].set_xticks(np.arange(7)/10)
    ax[0,0].set_ylabel('相对停点的位置（°）')
    ax[1,0].set_ylabel('速度（rad/s）')
    counts = [len(d['report']['stops']) for d in data]
    save(out,fig,'j4_stops.png',f'基线和试调分别有 {counts[0]}、{counts[1]} 个停点。图中速度均为原始反馈，请结合姿态和接近停点时的速度比较。')


def motion_view(data, out):
    fig,ax=canvas('J4 速度波动  /  各次记录中 4～8 Hz 分量最强的片段',
                  '浅色区是各次记录中 4～8 Hz 速度均方根最大的 0.6 s。频率用图中 2.6 s 数据估计。前两行是原始记录，末行只保留该频带。',3)
    for j,d in enumerate(data):
        mo=d['report']['motion']
        x,y=mo['start_s'],mo['end_s']
        for p in ax[:,j]:
            p.axvspan(x,y,color=HIGHLIGHT,zorder=0)
        traces(ax[:,j],d['axis'],x-1,y+1,lw=1.45)
        z,fv,fw,fu=d['filtered']
        m=(z>=x-1)&(z<y+1)
        for val,c,ls in [(fv,ORANGE,'-'),(fw,BLUE,'-'),(fu,DARK,'--')]:
            ax[2,j].plot(z[m],val[m],color=c,lw=1.35 if c!=DARK else 1.05,ls=ls)
        ax[0,j].set_title(f"{TITLES[j]}     {x:.2f}～{y:.2f} s  ·  频带内峰值 {mo['peak_hz']:.1f} Hz",
                         loc='left', fontsize=13, pad=11, weight='bold')
        ax[2,j].set_xlabel('跟随时间（s）')
        ax[2,j].text(.97,.96,f"运动臂均方根  {mo['v_rms_rad_s']:.3f} rad/s",
                     fontsize=11.4,weight='bold',transform=ax[2,j].transAxes,ha='right',va='top',color='#165F59')
    ax[0,0].set_ylabel('位置（rad）')
    ax[1,0].set_ylabel('速度（rad/s）')
    ax[2,0].set_ylabel('4～8 Hz 速度（rad/s）')
    spans = [d['report']['motion']['command_range_rad'] for d in data]
    save(out,fig,'j4_motion.png',f'末行虚线为相同频带的实发位置变化率。浅色区内的实发位置范围分别为 {spans[0]:.3f} 和 {spans[1]:.3f} rad。')


def overview(data, out):
    fig,ax=canvas('J4 全程位置与速度  /  右侧主从示教',
                  '两列独立计时，纵轴刻度相同。浅色区标出4～8 Hz 速度波动最强的片段，灰色虚线标出余振最大的停点。')
    for j,d in enumerate(data):
        r=d['report']
        mo=r['motion']
        for p in ax[:,j]:
            p.axvspan(mo['start_s']-1,mo['end_s']+1,color='#BCE4DD',zorder=0)
            p.axvline(r['largest_stop']['start_s'],color='#677C90',lw=1.25,ls='--',zorder=5)
        traces(ax[:,j],d['axis'],0,r['duration_s'],lw=.88 if not j else 1.12)
        ax[0,j].set_title(f"{TITLES[j]}     {r['duration_s']:.2f} s",loc='left',fontsize=13,pad=12,weight='bold')
        ax[1,j].set_xlabel('跟随时间（s）')
    ax[0,0].set_ylabel('位置（rad）')
    ax[1,0].set_ylabel('速度（rad/s）')
    save(out,fig,'j4_full.png','只含跟随阶段，已排除退出回零。速度取电机反馈，未对位置差分，未作平滑。')


def main():
    base, trial, out = plot_args('离线比较右运动臂 J4 位置环试调前后的记录', 'j4')
    out.mkdir(parents=True,exist_ok=True)
    data=[]
    for folder in (base, trial):
        axis,stops,report,axes,roles=load(folder, folder == trial)
        d=analyze(axis,stops,report)
        data.append(d)
        if folder == trial:
            x=report['motion']['start_s']
            windows=[('全程',0.,report['duration_s']),('频带波动',x-1,x+1.6)]
            windows += [('保持 '+str(i+1),r['start_s']-.15,r['start_s']+.6) for i,r in enumerate(report['stops'])]
            write_viewer(out,axes,windows,folder,roles)
        del axes
    pairs=[(a['start_s'],b['start_s']) for a in data[0]['report']['stops'] for b in data[1]['report']['stops']
           if abs(a['target_at_start_rad']-b['target_at_start_rad'])<.05 and
           abs(b['preceding_range_rad']/a['preceding_range_rad']-1)<=.25]
    results = dict(baseline=data[0]['report'],trial=data[1]['report'],matched_stops_s=pairs,
        methods=dict(time='seconds from start of following. Log timestamps are host measurements.',
                     stops='Prior 1 s command span >=0.025 rad, then <=0.0004 rad for 0.6 s. '
                           'Use unfiltered position peak-to-peak and RMS feedback velocity over [0.2, 0.6) s.',
                     pairs='Endpoint within 0.05 rad and 1 s approach span within 25% of baseline.',
                     motion='250 Hz linear resampling, order 4 Butterworth bandpass 4-8 Hz, forward and reverse. '
                            'Max RMS in 150 samples, excluding edge 1.2 s each. Peak by Hann periodogram '
                            'of detrended feedback speed over surrounding 2.6 s within this band.',
                     tracking='Observed command slope over about 50 ms, paired send and feedback within 25 ms. '
                              '0.6 to 0.8 rad/s bin uses absolute command slope. Excludes first 1.2 s.'))
    (out/'j4_metrics.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    holds_view(data, out)
    motion_view(data, out)
    overview(data, out)
    print(out)


if __name__=='__main__':
    try:
        main()
    except (OSError, KeyError, TypeError, ValueError, IndexError) as exc:
        raise SystemExit(f'无法生成位置环对照图，{exc}') from None
