# 电机 CAN ID 与反馈地址

每条机械臂占用独立总线。先核对电机型号、实际接线和固件协议，再对照表中的地址。仅更换 USB2CAN 时，通常只需更新[角色绑定](../how-to/replace-usb-can-adapter.md)。无需改写电机 ID。

## 地址对应关系

| 名称 | YAML 字段 | 用途 |
| --- | --- | --- |
| `ESC_ID`，寄存器 8 | `slave_id` | 电机接收命令的 ID |
| `MST_ID`，寄存器 7 | `master_id` | 电机发送反馈的 CAN 帧 ID |

`--current-id` 是当前访问地址；`--current-master-id` 是对现有反馈 ID 的期望检查值，**不会修改它**。设置目标编号使用 `--new-id` 和 `--new-master-id`。

按当前 [a5_motors.yaml](../../src/a6_y_controllers/config/a5_motors.yaml) 设置：

| 实体关节 | 配置关节名 | 电机型号 | 目标 ESC_ID | 目标 MST_ID |
| --- | --- | --- | --- | --- |
| J1 | `joint1` | DM4340P | `0x01` | `0x11` |
| J2 | `joint2` | DM4340P | `0x02` | `0x12` |
| J3 | `joint3` | DM4340P | `0x03` | `0x13` |
| J4 | `joint4` | DM4310 | `0x04` | `0x14` |
| J5 | `joint5` | DM4310 | `0x05` | `0x15` |
| J6 | `joint6` | DM4310 | `0x06` | `0x16` |
| 夹爪 | `gripper_finger_joint1` | DM3507 | `0x07` | `0x17` |

本项目约定 `MST_ID = ESC_ID + 0x10`。`0x10` 是十六进制的 16，因此 `0x11` 是十进制的 17。ID 工具支持接收 ID `0x01..0x0F`；目标反馈 ID 范围为 `0x10..0x7FE`，旧反馈 ID 为零时可以读取并迁移。

## 只读检查

从仓库根目录执行。先停用所有对该总线的控制、扫描和显示会话，确保机械臂受到支撑。若存在多台地址相同的新电机，必须断电后逐台隔离，确认总线上只有一台目标电机再上电。同 ID 的设备无法靠软件可靠区分。

以下示例以 `0x04` 为当前接收地址，只读取 ID、控制模式与状态。目标地址未知时可先参考[通信检查](../../tools/arm_diagnostics/README.md)核对总线，使用厂家资料确认出厂地址。

```bash
read -r -p '已确认的 by-id 路径 ' A6Y_ADAPTER
/usr/bin/python3 A6-Y-G/src/a6_y_ros2_control/tools/damiao_set_id.py \
  --channel "$A6Y_ADAPTER" --current-id 0x04 --diagnose
```

出现无应答、多个身份、故障或状态未知时，先检查供电、总线速率、接线、终端电阻和设备占用。使用 `--trace` 可以查看收发帧。扫描只能发现有应答的地址，不能替代物理隔离。

## 地址变更与确认

以下是**离线预览**，展示如何描述当前地址与目标地址，不会打开串口。实际地址必须以现场回读和关节编号为准。

```bash
/usr/bin/python3 A6-Y-G/src/a6_y_ros2_control/tools/damiao_set_id.py \
  --current-id 0x01 --new-id 0x04 --new-master-id 0x14 --dry-run
```

[ID 工具](../../src/a6_y_ros2_control/tools/damiao_set_id.py)的 `--write` 路径会确认或执行失能、修改 ID、回读并保存 Flash。只允许在机械臂有可靠支撑、物理隔离单台目标电机并核实持久化范围后使用。工具不会修改主机 YAML。若通信中断，先在隔离状态下读取新旧地址，确认实际生效的值，不要连续重试写入。

已完成设置的设备需要在安全条件下重新给电机上电，再用 `--verify` 确认。以下示例检查 J4 预期的收发 ID。

```bash
/usr/bin/python3 A6-Y-G/src/a6_y_ros2_control/tools/damiao_set_id.py \
  --channel "$A6Y_ADAPTER" --current-id 0x04 --current-master-id 0x14 --verify
```

核对成功后记录实体关节标签。断电再换接下一台，整臂接好后按[适配器与七电机检查](../how-to/replace-usb-can-adapter.md)复核。地址正确仅说明 CAN 映射成立，电机方向、零位和夹爪行程仍需标定。
