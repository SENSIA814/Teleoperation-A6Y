# 七轴跟随曲线与 J4 余振分析

以下工具读取已经完成的[动力示教](TEACHING.md)会话。它们不启动 ROS、不打开串口，也不写入电机参数。请使用本地采集的日志，仓库不附带实机记录。

## 生成一组机械臂的七轴曲线

在仓库根目录运行。系统 Python 需要 NumPy、SciPy 和 Matplotlib，中文图表建议安装 `fonts-noto-cjk`。先列出可用会话，再将示例中的 `teaching_XXXXXXXXXX` 换成实际目录名。

```bash
ls -d diagnostics/arm_teaching_reports/teaching_*/

SESSION=diagnostics/arm_teaching_reports/teaching_XXXXXXXXXX
/usr/bin/python3 A6-Y-G/tools/arm_gravity/analyze_teaching_jitter.py "$SESSION" --pair 0
```

`--pair` 按 `session.json` 的 `pairs` 数组从 0 编号。一组记录使用 `0`，两组记录的第二组使用 `1`。编号取决于实际配对顺序。可用 `--out` 指定独立输出目录，避免覆盖同名报告。

输入应保留[日志目录结构](../../docs/how-to/inspect-teaching-logs.md)。会话目录需要 `session.json`、`result.json`、`step_quality.json`、`step_arms.csv` 和 `step_targets.csv`。分析程序还会根据 `result.json` 查找同级 `arms/<运动臂会话目录>/model.json`，用于换算比例。仅复制 CSV 文件无法复现分析。

默认报告目录位于 `diagnostics/jitter_reports/`。终端显示实际保存路径。

| 输出 | 用途 |
| --- | --- |
| `seven_axes.png` | 同时查看七轴位置和速度，识别明显的跟随偏差及振荡 |
| `viewer.html` | 用浏览器在本地查看曲线，按关节和信号分开比较 |
| `metrics.csv` | 查看位置峰峰值、速度范围、有效样本数和跟随误差 |
| `timing.csv` | 查看控制周期分位数、超时计数和主机未记录的周期数 |

## 如何解释曲线

- 各曲线以进入跟随状态为时间零点。J1～J6 的位置和速度单位为 rad、rad/s，J7 为单指模型位移和速度，单位为 mm、mm/s。
- 先比较示教实测、映射目标 `raw` 和限幅目标 `safe`。随后比较驱动实发位置和运动臂反馈，判断偏差出现在哪一步。
- `raw` 和 `safe` 的速度来自相邻位置样本差分。POS_VEL 的实发速度字段表示正的速度上限，运动方向和速度应看反馈曲线。
- 跟随误差使用该时刻之前最近的实发位置减去实测位置。仅匹配时间差小于 25 ms 的记录。串口写入结束时间只反映主机侧发送，无法直接给出电机执行时刻。
- 主机漏记观察样本与 CAN 丢帧需要分开判断。若时间戳不连续、数据不全或会话未进入跟随，先检查 `step_quality.json`，不要用零补齐缺失样本。

## 比较右运动臂 J4 的两次试验

[compare_j4_holds.py](compare_j4_holds.py) 只接受包含 `motion_right` 的完整真机会话。它会校验试调记录和参数回读。普通示教日志、模拟日志或仅记录固化参数的运行，应分别使用上面的七轴分析工具。

```bash
BASE=diagnostics/arm_teaching_reports/teaching_BASELINE
TRIAL=diagnostics/arm_teaching_reports/teaching_TRIAL
/usr/bin/python3 A6-Y-G/tools/arm_gravity/compare_j4_holds.py "$TRIAL" --baseline "$BASE"
```

将两条路径替换为不同的本地会话。保留 `arms/` 下对应的 `j4_position_trial.json`。以下模式只用于与脚本预设相符的对照试验，表中的增益用于识别记录，不能直接作为其他设备的控制参数。

| 附加选项 | 基线与试验条件 |
| --- | --- |
| 无 | 未试调的基线，对比有位置环试调回读、未启用软件阻尼的记录 |
| `--damping` | 两次位置 P 均为 80，分别关闭、开启软件阻尼。启用时需保留 `j4_damping.csv` |
| `--loops` | 两次位置 P 均为 80、速度 I 均为 0.0018，速度 P 依次为 0.008 和 0.01。均关闭软件阻尼，保留 `motion_right_teleop.yaml` |

比较时尽量保持起始姿态、负载、速度和其他关节动作一致。脚本查找前 1 秒指令范围至少 0.025 rad、随后 0.6 秒范围不超过 0.0004 rad 的保持段。没有符合条件的停点时，无法据此判断停后余振。

`--damping` 和 `--loops` 会比较停后 0.2～0.6 秒的反馈摆幅与 4～8 Hz 速度波动。对照时还要检查运动段跟随误差和目标变化速度。拟合滞后包含控制器及机械响应，不能将其直接解释为通信延迟。

### 生成专项对照图

两个工具都需要完整的基线和试验目录，并检查对应的参数记录。按实际试验类型选择其中一条命令，分别设置上文的 `BASE` 和 `TRIAL`。

```bash
# 位置环对比。右侧配对，位置 P 由 100 临时调整为 80，并确认退出恢复
/usr/bin/python3 A6-Y-G/tools/arm_gravity/plot_j4_comparison.py --baseline "$BASE" --trial "$TRIAL"

# 软件阻尼对比。两轮位置 P 均为 80，基线关闭阻尼，试验开启阻尼
/usr/bin/python3 A6-Y-G/tools/arm_gravity/plot_j4_damping.py --baseline "$BASE" --trial "$TRIAL"
```

专项图需要有效的运动段和保持段。若记录不符合预设工况，先查看七轴全程图和采样质量，勿通过修改日志来跳过检查。

## 试调功能的适用范围

`--j4-trial`、`--j4-damping`、`--j4-loops` 是示教启动器的专项试验选项。它们绑定特定硬件身份、固件、控制模式和寄存器基线。公开配置使用示例身份。**常规示教无需启用这些选项，也不要为绕过校验而修改身份或基线。**

试调成功时只临时修改对应电机的 RAM。正常退出并确认失能后，程序按会话记录恢复原参数。若恢复未确认，请先支撑机械臂、停止控制并保留 `diagnostics/j4_position_reports/pending.json`。在设备身份、供电和现场状态核对完成前，不要重新使能。恢复流程见 [j4_position_trial.py](j4_position_trial.py)。
