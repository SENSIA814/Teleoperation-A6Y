"""Read-only static views of native teaching trajectories."""
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator, ScalarFormatter
import numpy as np

INK = '#142f44'
SUB = '#47647a'
GRID = '#dde6ec'
COLORS = dict(master='#2474a6', raw='#9167a6', safe='#0b876f', sent='#b96b00', actual='#cf4437')
LABELS = dict(master='示教实测', raw='示教映射 raw', safe='运动目标 safe',
              sent='驱动实发位置', actual='运动实测')
STYLES = dict(master='-', raw=(0, (1, 2)), safe=(0, (5, 2)), sent=(0, (8, 3)), actual='-')


def style(ax):
    ax.spines[:].set_visible(False)
    ax.grid(True, color=GRID, lw=.65)
    ax.tick_params(colors=SUB, length=0, labelsize=9, pad=4)
    ax.yaxis.set_major_locator(MaxNLocator(4, min_n_ticks=3))
    ax.yaxis.set_major_formatter(ScalarFormatter(useOffset=False))
    ax.xaxis.set_major_formatter(ScalarFormatter(useOffset=False))
    ax.margins(x=0, y=.1)


def add_legend(fig, y):
    items = [Line2D([], [], color=COLORS[k], lw=2, ls=STYLES[k], label=LABELS[k]) for k in COLORS]
    fig.legend(handles=items, ncol=5, frameon=False, loc='center left',
               bbox_to_anchor=(.033, y), fontsize=10.5, handlelength=3, columnspacing=2.0)


def trace(ax, d, a, b, field, decimate=True):
    style(ax)
    for key, color in COLORS.items():
        if field == 2 and key == 'sent':
            continue
        series = d[key]
        left, right = series[0].searchsorted([a, b])
        t, v = series[0, left:right], series[field, left:right]
        if not len(t):
            continue
        # Preserve local excursions in long overviews.
        if decimate and len(t) > 8000:
            step = len(t)//2400
            count = len(t)//step
            chunks = np.nan_to_num(v[:step*count]).reshape(count, step)
            idx = np.sort(np.column_stack((chunks.argmin(1), chunks.argmax(1))), axis=1)
            idx = (idx+np.arange(count)[:, None]*step).ravel()
            idx = np.r_[0,idx,len(t)-1]
            t, v = t[idx], v[idx]
        ax.plot(t, v, c=color, lw=1.05 if decimate else (1.8 if key=='actual' else 1.45),
                ls=STYLES[key], alpha=.93 if key=='actual' else .86,
                drawstyle='steps-post' if field==1 and key in ('raw','safe','sent') else 'default')
    ax.set_xlim(a,b)


def overview(axes, a, b, out, session, roles, compact=False):
    fig, grid = plt.subplots(7, 2, figsize=(15.4, 16.8), sharex=True)
    fig.subplots_adjust(top=.873, bottom=.077, left=.118, right=.97, hspace=.27, wspace=.15)
    title = '七轴跟随记录' if not compact else 'J4 指令保持时的七轴反馈'
    fig.text(.038,.963, title, size=24, weight='bold')
    fig.text(.964,.968, f'{a:.2f} – {b:.2f} s', size=15, ha='right', color=SUB)
    fig.text(.039,.94, f'A6Y   /   {session}      {roles[0]}  →  {roles[1]}        各轴纵坐标独立，重合曲线可在交互图中分开查看。', size=11, color=SUB)
    add_legend(fig,.915)
    for i, data in enumerate(axes):
        for j in range(2):
            ax = grid[i,j]
            trace(ax, data, a, b, j+1, not compact)
            if i==0:
                ax.set_title(['位置    /    J1–J6  rad      J7  mm','速度    /    J1–J6  rad/s      J7  mm/s'][j],
                             loc='left', size=12, weight='bold', pad=12)
            if i==6:
                ax.set_xlabel('跟随时间（s）', color=SUB, fontsize=10)
            if compact and i == 3:
                ax.set_facecolor('#fff4ee')
        y=grid[i,0].get_position().y0+grid[i,0].get_position().height/2
        fig.text(.038,y+.002,f'J{i+1}',size=16,weight='bold',color=COLORS['actual'] if i==3 else INK)
        if i==6:
            fig.text(.038,y-.015,'单指',size=10,color=SUB)
    fig.text(.039,.032,'速度实测取自电机反馈。raw 和 safe 的速度按相邻发布位置差分估算。POS_VEL 下发的速度字段是正限幅，可在交互图中单独显示。',size=10.5,color=SUB)
    fig.savefig(out, dpi=150, facecolor='white')
    plt.close(fig)


def detail(data, windows, out, holds):
    fig, grid = plt.subplots(3, len(windows), figsize=(15.4,10), squeeze=False)
    fig.subplots_adjust(top=.806,bottom=.1,left=.085,right=.965,hspace=.45,wspace=.16)
    fig.text(.039,.942,'J4   /   实发位置保持区间',size=22,weight='bold')
    fig.text(.04,.901,'在实发位置范围不超过 0.0004 rad 的 0.6 秒窗口中，按实测位置峰峰值选取片段。时间从进入跟随计。',color=SUB, size=11)
    add_legend(fig,.861)
    for j, (name,a,b) in enumerate(windows):
        pp, hz = holds[name]
        subtitle = f'实测峰峰值 {pp:.3f}°'
        if hz:
            subtitle += f'   ·   峰间频率约 {hz:.2f} Hz'
        for i in (0,1):
            ax=grid[i,j]
            trace(ax,data,a,b,i+1,False)
            if i==0:
                ax.set_title(name+'     '+subtitle,loc='left', pad=9,size=12,weight='bold')
            ax.set_ylabel(['位置（rad）','速度（rad/s）'][i], color=SUB, fontsize=10)
            ax.xaxis.set_major_locator(MaxNLocator(6))
        ax=grid[2,j]
        t,q,_=data['actual']
        ts,qs,_=data['sent']
        c,d=max(0.,a-1.),min(t[-1],b+1.)
        take=(t>=c)&(t<d)
        idx=np.searchsorted(ts,t[take],side='right')-1
        good=(idx>=0)&(t[take]-ts[idx]<.025)
        err=np.where(good,qs[idx]-q[take],np.nan)
        style(ax)
        ax.axvspan(a,b,color='#e3f0ee',zorder=-1)
        ax.plot(t[take],err,c='#4f5895',lw=1.15)
        ax.set_xlim(c,d)
        ax.set_title('保持区间前后的跟踪误差    /    浅色区对应上图',loc='left',size=11,pad=9)
        ax.set_xlabel('跟随时间（s）',color=SUB,fontsize=10)
        ax.set_ylabel('实发 − 实测（rad）',color=SUB,fontsize=10)
    fig.text(.04,.025,'速度图中 raw 和 safe 为位置差分值。至少检测到三个突出度达到 0.004 rad 的位置峰时，按峰间隔中位数估算频率。',size=10.5,color=SUB)
    fig.savefig(out, dpi=155, facecolor='white')
    plt.close(fig)


def draw_figures(axes, windows, out, session, roles, holds):
    with plt.rc_context({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'text.color':INK,'axes.titlecolor':INK,'path.simplify':False}):
        overview(axes,*windows[0][1:],out/'seven_axes.png',session,roles)
        selected = [w for w in windows if w[0] in holds]
        if selected:
            overview(axes,*selected[0][1:],out/'seven_axes_hold.png',session,roles,True)
            detail(axes[3],selected,out/'j4_detail.png',holds)
