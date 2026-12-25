# 读取电机参数与保存设置

从仓库根目录运行下列命令。主从示教通常只需要核对实机读数和主机配置。修改寄存器、写入零位、修改 ID 和保存 Flash 是不同的维护操作，不属于常规启动步骤。

| 工具 | 作用 | 需要注意 |
| --- | --- | --- |
| [read_motor_params.py](../../src/a6_y_ros2_control/tools/read_motor_params.py) | 按关节或 CAN ID 读取寄存器 | `--dry-run` 仅检查命令和目标 |
| [read_motor_position_params.py](../../tools/read_motor_position_params.py) | 将单电机的身份、状态、参数值和原始报文存入 JSON | 读取方法见[首次接线指南](../how-to/replace-usb-can-adapter.md) |
| [write_motor_params_temp.py](../../src/a6_y_ros2_control/tools/write_motor_params_temp.py) | 修改 RAM 并逐项回读 | 写入会立即改变控制行为，失败前已写入的参数可能仍生效 |
| [save_motor_params_flash.py](../../src/a6_y_ros2_control/tools/save_motor_params_flash.py) | 失能所选电机并保存当前参数 | **会保存该电机全部可持久化参数**。`--params` 仅选择回读字段 |

## 预览与只读检查

先检查关节、型号和 ID。以下预览不接串口。

```bash
/usr/bin/python3 A6-Y-G/src/a6_y_ros2_control/tools/read_motor_params.py \
  --config A6-Y-G/src/a6_y_controllers/config/a5_motors.yaml \
  --all --params ESC_ID,MST_ID,CTRL_MODE,PMAX,VMAX,TMAX --dry-run
```

确认机械臂有支撑，停止控制和其他诊断会话。下列命令需要输入已经核对的适配器路径，示例读取 J4。将 `joint4` 改成需要核对的关节。

```bash
read -r -p '目标适配器的 by-id 路径 ' A6Y_ADAPTER
/usr/bin/python3 A6-Y-G/src/a6_y_ros2_control/tools/read_motor_params.py \
  --channel "$A6Y_ADAPTER" \
  --config A6-Y-G/src/a6_y_controllers/config/a5_motors.yaml \
  --joints joint4 --params ESC_ID,MST_ID,CTRL_MODE,KP_APR,KI_APR,KP_ASR,KI_ASR,PMAX,VMAX,TMAX
```

`KP_APR`、`KI_APR` 是电机位置环增益，`KP_ASR`、`KI_ASR` 是速度环增益。`PMAX`、`VMAX`、`TMAX` 决定协议量程，必须与对应驱动的解码配置匹配。ROS 跟随限速与电机内部增益分别生效。

## 维护前后检查

1. 按[电机 ID 表](MOTOR_ID_SETUP.md)核对目标，确认无控制程序占用端口。支撑所有可能失去力矩的部件及夹持物，检查全部电机失能。
2. 保存原始读数和标定资料，按厂家说明核对安全工作范围。只改已经在当前设备上验证过的项目，逐项独立回读。
3. 仅在需要持久化且已核对整套电机参数后执行保存。保存过程中保持供电和通信。未收到确认时，不要盲目重发。
4. 在机械臂可靠支撑且控制程序全部退出后，重新给电机上电，先只读检查寄存器，再继续运行。保存应答和立即回读只反映当时状态，掉电后还需要复核。

以下命令仅显示维护工具的选项，不连接硬件。

```bash
/usr/bin/python3 A6-Y-G/src/a6_y_ros2_control/tools/write_motor_params_temp.py --help
/usr/bin/python3 A6-Y-G/src/a6_y_ros2_control/tools/save_motor_params_flash.py --help
```

示教界面中的 J4 试调功能带有特定设备身份和寄存器检查。普通示教保持这些选项关闭。隐去实际序列号的示例配置不代表任何电机的现有参数。
