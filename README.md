# Teleoperation-A6Y

A6Y 机械臂的 ROS 2 遥操作工程。操作者用手引导**示教臂**，**运动臂**跟随它的关节角度和夹爪开度。可以使用一组机械臂，也可以同时控制左右两组。没有硬件时，可在桌面上完成配置检查、模拟跟随和停止流程。

[离线入门](A6-Y-G/docs/tutorials/first-offline-run.md) · [硬件配置](A6-Y-G/docs/how-to/replace-usb-can-adapter.md) · [真机示教](A6-Y-G/docs/how-to/run-power-teaching.md) · [曲线分析](A6-Y-G/tools/arm_gravity/JITTER_ANALYSIS.md) · [文档目录](A6-Y-G/docs/README.md)

## 第一次运行

以下命令使用 Bash。下载后，所有相对路径都以仓库根目录为起点。建议使用不含空格的工作路径，并保留 `A6-Y-G/` 和 `diagnostics/` 的相邻关系。

### 1. 下载工程并准备环境

```bash
git clone https://github.com/SENSIA814/Teleoperation-A6Y.git
cd Teleoperation-A6Y
```

| 使用场景 | 需要准备 |
| --- | --- |
| 仅检查 USB2CAN 或扫描电机 | Linux、系统 Python 3、PySerial、python-can、PyYAML、psmisc。桌面窗口另需 PyQt5 |
| 运行动力示教 | Ubuntu 22.04、[ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)、colcon、ros2_control、Cyclone DDS、Pinocchio 4.0 或更高版本，以及项目的 Python 依赖 |
| 使用实体设备 | 每条臂各用一块有唯一序列号的 CANable2 / SLCAN 适配器，CAN 总线速率为 1 Mbit/s |

新环境请先按[依赖安装与版本检查](A6-Y-G/docs/reference/runtime-and-configuration.md#已安装-ros-2-humble-后的依赖准备)安装所需软件包。启动脚本加载 `/opt/ros/humble`，使用 `/usr/bin/python3`。Pinocchio 的 C++ 库和 Python 绑定都需要满足版本要求。

### 2. 不接机械臂，检查配置

```bash
bash A6-Y-G/scripts/run_arm_scan.bash --cli --arms all --dry-run
bash A6-Y-G/scripts/run_arm_teaching.bash --check
```

第一条命令列出四个角色和以 `EXAMPLE` 开头的示例序列号，最后显示“没有打开串口”。第二条命令首次运行会自动构建示教所需的 ROS 包，随后检查模型、配对、夹爪端点和速度参数。看到“检查通过；没有连接硬件”即可继续。两项检查都可以在没有图形桌面的终端执行。

### 3. 在桌面体验一次示教

```bash
bash A6-Y-G/scripts/run_arm_teaching.bash
```

1. 保持 **离线模拟**。默认启用左右两组。只体验右侧一组时，取消第 1 组，保留第 2 组。
2. 保持 J4 试调和软件阻尼关闭。点击 **启动：直接跟随示教臂**，等待所选组进入跟随状态。观察关节读数、夹爪开度和日志。
3. 点击 **停止示教 · 回零并失能**，等待会话结束。在“本次日志”中查看退出结果。

离线模拟用于检查配置和操作流程。跟随滞后、振荡和夹持力需要在实际机构与负载下测量。

## 工作原理

示教臂的 J1～J6 用 MIT 模式进行重力补偿，操作者可以手动引导关节。系统以 100 Hz 发布目标，底层控制循环配置为 250 Hz。运动臂使用 POS_VEL 模式跟随六个关节的绝对角度。J7 是夹爪电机，按两端各自标定的行程换算开度。

运动夹爪检测到接触时，系统向对应的示教夹爪反馈阻力。该反馈仅作用于 J7。详见[动力示教与夹爪反馈](A6-Y-G/docs/explanation/power-teaching-and-gripper-feedback.md)。

<details>
<summary>查看双组配对与信号方向</summary>

![示教臂向运动臂发送位置和开度，运动夹爪向示教夹爪反馈接触阻力](assets/readme/teaching-loop.svg)

</details>

## 连接实体机械臂

> [!WARNING]
> **启动时运动臂会直接跟随示教臂，正常停止时会回零。** 启动前让两臂姿态接近，清空跟随与回零路径，确认急停可用。失能会撤去力矩支撑，请先托住机械臂并接住夹持物。

### 绑定设备

先停止其他占用串口的程序，逐条确认适配器对应的机械臂。

```bash
ls -l /dev/serial/by-id/
```

[角色配置](diagnostics/arm_roles.yaml)中的序列号和路径均为示例。请按[首次接线与标定指南](A6-Y-G/docs/how-to/replace-usb-can-adapter.md)核对电机 ID 与量程，同步角色、关节映射、重力参数和夹爪端点。只修改 USB 路径不足以完成新设备标定。未使用的角色保留示例配置，在界面中取消对应组。

| 配对 | 示教臂 | 运动臂 |
| --- | --- | --- |
| 第 1 组，默认左侧 | `teaching_left` | `motion_left` |
| 第 2 组，默认右侧 | `teaching_right` | `motion_right` |

### 只读扫描与真机启动

完成配置后，以下命令会访问右侧两条臂，查询状态，不使能电机。左侧配对可改用 `teaching_left motion_left`。

```bash
bash A6-Y-G/scripts/run_arm_scan.bash --cli --arms teaching_right motion_right --passes 5
```

确认每条臂的 7 台电机均稳定响应、状态均为 0，并用[只读模型窗口](A6-Y-G/tools/arm_visualization/README.md)核对方向和姿态。关闭扫描及模型工具，再运行示教启动命令，选中已核验的配对，切换到 **真机动力示教**。首次运行按[真机操作和停止流程](A6-Y-G/docs/how-to/run-power-teaching.md)空载、小幅、低速检查跟随。

常规示教无需 J4 试调选项或 Flash 写入。试调工具依赖特定的硬件身份、固件与寄存器基线。请勿直接套用其他设备的增益或标定值。

## 常用入口

| 用途 | 仓库根目录下的命令 | 说明 |
| --- | --- | --- |
| USB2CAN 扫描窗口 | `bash A6-Y-G/scripts/run_arm_scan.bash` | [选择角色和只读扫描](A6-Y-G/tools/arm_diagnostics/README.md) |
| 对照实物与 RViz 模型 | `bash A6-Y-G/scripts/run_arm_rviz.bash` | [关节映射](A6-Y-G/tools/arm_visualization/README.md) |
| 动力示教 | `bash A6-Y-G/scripts/run_arm_teaching.bash` | [单组、双组与夹爪](A6-Y-G/tools/arm_gravity/TEACHING.md) |
| 独立重力补偿 | `bash A6-Y-G/scripts/run_arm_gravity.bash` | [六轴补偿与参数配置](A6-Y-G/tools/arm_gravity/README.md) |
| 运动规划 | `bash A6-Y-G/scripts/run_arm_moveit.bash` | [MoveIt 独立构建与执行](A6-Y-G/tools/arm_moveit/README.md) |
| 离线回归测试 | `bash A6-Y-G/scripts/test_arm_teaching.bash` | [虚拟串口与故障场景](A6-Y-G/docs/how-to/run-offline-tests.md) |

VR 遥操作涉及手柄网关、证书和独立启动流程，详见 [VR 指南](A6-Y-G/docs/VR遥操作/README.md)。底层开发请先看[构建说明](A6-Y-G/docs/how-to/develop-and-test.md)，主工程与 MoveIt 使用各自的驱动构建目录。

## 查看跟随效果

会话在 `diagnostics/arm_teaching_reports/` 下生成本地记录。先在界面确认报告已生成。保留会话目录及同级的 `arms/` 目录，按[日志说明](A6-Y-G/docs/how-to/inspect-teaching-logs.md)检查采样质量。

```bash
ls -d diagnostics/arm_teaching_reports/teaching_*/
# 将下一行的目录名替换为待分析的会话
SESSION=diagnostics/arm_teaching_reports/teaching_XXXXXXXXXX
/usr/bin/python3 A6-Y-G/tools/arm_gravity/analyze_teaching_jitter.py "$SESSION" --pair 0
```

`--pair 0` 指该次会话的第一组配对。输出目录包含七轴位置与速度曲线 `seven_axes.png` 和可在本地浏览器打开的 `viewer.html`。**POS_VEL 下发的速度字段是速度上限**，判断实际速度和方向时请看反馈曲线。指标定义及 J4 对照方法见[曲线分析指南](A6-Y-G/tools/arm_gravity/JITTER_ANALYSIS.md)。

## 常见问题

| 现象 | 优先检查 |
| --- | --- |
| 找不到 Python 模块或 Pinocchio | 按[环境自检](A6-Y-G/docs/tutorials/first-offline-run.md)核对系统 Python、CMake 和 ROS 包路径 |
| Qt 提示无法连接显示器 | 在图形桌面打开窗口。纯终端可使用 `--dry-run` 或示教的 `--check` |
| 设备身份不符或串口被占用 | 逐一核对 by-id、USB 序列号、串口权限和其他控制进程，避免按 `ttyACM` 编号猜测角色 |
| 只接了一对机械臂却提示另一侧缺失 | 保留四个角色的模型配置，关闭未接入的组，并检查所选示教臂与运动臂是否配对正确 |

## 代码结构

- [A6-Y-G/scripts](A6-Y-G/scripts) 提供启动、构建和测试脚本。
- [A6-Y-G/src](A6-Y-G/src) 包含机械臂模型、ROS 2 驱动、控制器、跟随节点与消息定义。
- [A6-Y-G/tools](A6-Y-G/tools) 包含桌面界面、通信诊断、标定、日志分析及独立 MoveIt 工程。
- [A6-Y-G/vr_gateway](A6-Y-G/vr_gateway) 提供 VR 手柄输入网关，依赖和第三方资源见[网关说明](A6-Y-G/vr_gateway/NOTICE.md)。
- [diagnostics](diagnostics) 保存角色配置与本地生成的诊断数据。分享日志前请检查设备标识和路径。

本项目基于 [SENSIA814/Sensia_Robotics_Arm_A6Y](https://github.com/SENSIA814/Sensia_Robotics_Arm_A6Y) 整理，保留工程中的第三方说明与各 ROS 包的许可信息。
