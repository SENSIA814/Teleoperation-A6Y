# VR 实机控制检查

请先完成[虚拟模型的手柄方向检查](../虚拟机械臂/VR_RVIZ_USAGE.md)，确认[关节方向、零位、TCP 和夹爪行程](../../标定与验证/S0_CALIBRATION.md)。本页命令在 `A6-Y-G/` 目录执行，依赖[VR 主工程构建和网关环境](../README.md#准备构建与网关)。

## 选择控制模式

| 后端 | 入口 | 用途 |
| --- | --- | --- |
| 原生位置 | [run_vr_position.bash](../../../scripts/run_vr_position.bash) | 默认只读预览。电机内部位置环负责跟随 |
| 关节阻抗 | [run_vr_real.bash](../../../scripts/run_vr_real.bash) | 默认只读预览。接管后使用关节阻抗和重力补偿 |
| 完整位置试运行 | [run_vr_position_full.bash](../../../scripts/run_vr_position_full.bash) | 面向已完成现场评估的设备，使用额外的旋转和夹爪输入，不执行 CAD 碰撞检查 |

三个入口共用单臂设备和控制资源，一次只运行一个。VR 使用单独的电机、映射、工作空间和控制器配置。不能将动力示教的角色绑定、夹爪标定和反馈力矩上限直接当作 VR 配置。

## 输出前检查与本地操作

1. 支撑机械臂，清空工作空间并确认硬件急停有效。退出其他使用串口的工具。核对 [VR 节点配置](../../../src/a6_y_vr_teleop/config/) 和 [控制器配置](../../../src/a6_y_controllers/config/)，尤其是电机身份、方向、量程和限位。
2. 先在主机上运行下列验收记录检查。它不访问硬件，`issues` 列出缺项，`commissioning_stages` 分别报告保持、跟随阶段条件。退出码 2 表示仍有未满足项。只修改验收状态或哈希不能替代实测。

```bash
source scripts/environment.bash
a6y_load_install
/usr/bin/python3 tools/vr_preflight.py
```

3. 打开稳定设备路径并进入位置只读模式。它会连接实体设备，退出时驱动可能发出失能指令。先托住机械臂。

```bash
ls -l /dev/serial/by-id/
read -r -p '目标机械臂的 by-id 路径 ' A6Y_VR_CAN
bash scripts/run_vr_position.bash mode:=readonly can_channel:="$A6Y_VR_CAN"
```

4. 观察关节反馈和 TCP 姿态，核对手柄各方向、输入时效及参考限幅。只读模式禁止 PREPARE。若要改测阻抗后端，先结束前一个会话，再用 `run_vr_real.bash` 指定同一条已核对的路径。
5. 仅在完成相应阶段的实物检查后，按[控制与退出顺序](../README.md)进行支撑下的保持和受限跟随。`PREPARE` 可能立即使能电机。`stage:=hold` 用于保持，拒绝 ARM。进入跟随前先确认反馈新鲜、保持稳定、手柄握把已释放和周围无人。

## 停止与失联

松开握把结束当前跟随，PAUSE 保留当前位置保持。托住机械臂和夹持物后才可 DISARM。断开头显或关闭网页仅会中断输入，不能证明控制器已经失能。

失联、反馈异常、跟踪误差过大或控制超时后，先保持安全支撑并检查状态及事件记录。根据具体模式，恢复输入后手柄松开可能恢复跟随许可。确认故障已解决、工作区安全后再尝试接管。VR 退出不会执行动力示教的六轴回零。
