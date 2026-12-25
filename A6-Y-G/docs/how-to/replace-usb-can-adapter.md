# 首次接线与更换 USB2CAN

本指南适用于每条机械臂使用一块独立 CANable2／SLCAN 适配器的 A6Y 系统。命令从仓库根目录执行。**本页的检查只查询状态和参数，不使能、不写零、不保存 Flash。**

仓库提供四个带 `EXAMPLE` 的示例身份。每块适配器需要唯一的 USB 序列号。单对示教需要两块适配器，双对需要四块。

| 角色 | 对应设备 | 单对示例 |
| --- | --- | --- |
| `teaching_right` | 右侧示教臂，手动引导 | 接入 |
| `motion_right` | 右侧运动臂，跟随示教臂 | 接入 |
| `teaching_left` | 左侧示教臂 | 保留示例配置，取消左组 |
| `motion_left` | 左侧运动臂 | 保留示例配置，取消左组 |

窗口会加载四个角色的模型，即使只启用其中一组。**保留未使用角色的全部示例配置，不要删除条目，也不要让两个角色共用一块适配器。**

## 1. 确认适配器和接线

先支撑机械臂和夹持物，停止占用串口的进程，确认电机失能。断电后核对 CAN 接线、终端电阻和供电。每次确认一条机械臂，沿 CAN 线核对适配器实际连接的设备。在主机上运行

```bash
ls -l /dev/serial/by-id/
id -nG
```

选择对应的完整 `/dev/serial/by-id/…` 路径。将它粘贴到下列命令的提示处，读取 USB 身份。不同终端需要重新设置变量。

```bash
read -r -p 'USB2CAN by-id 路径 ' A6Y_ADAPTER
udevadm info --query=property --name="$A6Y_ADAPTER" | grep '^ID_SERIAL_SHORT='
ls -lL "$A6Y_ADAPTER"
```

- 角色文件中的 `usb_serial` 填写 `ID_SERIAL_SHORT` 的值，按字符串加引号保存。`by_id` 填写完整路径，当前加载器要求文件名以该序列号和 `-if00` 结尾。
- 切勿用 `ttyACM0` 的编号判断左右。设备不枚举、序列号冲突、处于 DFU 模式或路径不匹配时，先解决设备识别问题。
- 若串口属于 `dialout` 组且当前账号没有串口读写权限，可由管理员执行 `sudo usermod -aG dialout "$USER"`，重新登录后确认组权限。不要放宽所有串口设备的权限。
- 总线使用 1 Mbit/s，串口配置为 115200 baud。程序直接访问串口，运行期间不要让其他工具占用同一设备。

## 2. 用临时配置只读扫描

在同一终端创建工作副本。用文本编辑器打开打印出的临时文件，填写本次使用的两个角色各自的 `usb_serial` 和 `by_id`，保留另外两个角色。右侧单对示例使用

```bash
A6Y_ROLES=$(mktemp)
cp diagnostics/arm_roles.yaml "$A6Y_ROLES"
printf '%s\n' "$A6Y_ROLES"
```

按上一步的实际接线填写并保存后执行

```bash
bash A6-Y-G/scripts/run_arm_scan.bash --cli --roles "$A6Y_ROLES" \
  --arms teaching_right motion_right --passes 5
```

先核对每台电机的响应次数 `5/5` 和失能状态 `[0]`，每条臂应有 `7/7` 台响应。未建立对应的 PMAX 缓存时，角度可能不可用。缺少反馈时先检查供电、线序、ID、波特率和端口占用，不要靠反复使能排查。

## 3. 逐臂读取协议量程

每次填入一条已核对的 by-id 路径。确认使用与[电机清单](../电机调试/MOTOR_ID_SETUP.md)一致的关节名和 ID，再分别读取示教臂、运动臂。

```bash
read -r -p '当前机械臂的 by-id 路径 ' A6Y_ADAPTER
A6Y_READBACK_DIR=$(mktemp -d)
printf '%s\n' "$A6Y_READBACK_DIR"
for A6Y_JOINT in joint1 joint2 joint3 joint4 joint5 joint6 gripper_finger_joint1; do
  /usr/bin/python3 A6-Y-G/tools/read_motor_position_params.py \
    --channel "$A6Y_ADAPTER" --joint "$A6Y_JOINT" \
    --config A6-Y-G/src/a6_y_controllers/config/a5_motors.yaml \
    --output "$A6Y_READBACK_DIR/$A6Y_JOINT.json" || break
done
```

检查每条臂是否生成了七份报告，各份应满足 `complete=true`、`errors` 为空、`state_before` 和 `state_after` 均为 0。按电机 ID 记录 `parameters` 下的寄存器 `value`。特别核对 `ESC_ID`、`MST_ID`、`CTRL_MODE` 和 `PMAX/VMAX/TMAX`。把报告与所属机械臂一起归档在本地。**协议量程用于编码和解码，不能替代机械限位。**

## 4. 同步角色配置并完成标定

备份已有配置，逐项更新。下列路径相对于仓库根目录。先检查差异，避免将本地序列号、测量文件或实机配置提交到公共仓库。

| 文件 | 需要核对与填写的内容 |
| --- | --- |
| [diagnostics/arm_roles.yaml](../../../diagnostics/arm_roles.yaml) | 将已验证的 `usb_serial` 和 `by_id` 填回对应角色 |
| [joint_mapping.yaml](../../tools/arm_visualization/joint_mapping.yaml) | 角色身份及 `overrides` 中的电机 ID、正反向、比例和零偏 |
| [motor_position_limits.yaml](../../tools/arm_diagnostics/motor_position_limits.yaml) | 在 `adapters` 下用新序列号作键，按 ID 填写七台电机实读的 PMAX |
| [motor_limits.json](../../tools/arm_gravity/motor_limits.json) | 对应臂的 `usb_serial`、`port` 及七台电机的实读寄存器，保持原字段名和数值类型 |
| [profiles/](../../tools/arm_gravity/profiles/) | 已有角色文件要同步 `usb_serial`，按安装方向与负载核对补偿参数。没有角色文件时继承[默认重力配置](../../src/a6_y_controllers/config/a5_gravity_controllers.yaml) |
| [teaching_gripper_limits.yaml](../../tools/arm_gravity/teaching_gripper_limits.yaml) | 角色身份、J7 的 `pmax_rad`、实测闭合角 `closed_motor_rad` 和张开角 `open_motor_rad`，角度单位为电机弧度 |

**新机械臂**需要在失能并可靠支撑的条件下核实安装方向、关节零位、正反向、实际可动范围和夹爪端点。用已核实的 PMAX 解码位置，分别记录可安全达到的夹爪开闭位置，不向机械硬限位加力。示例配置只用于展示格式和离线运行。在[只读模型窗口](../../tools/arm_visualization/README.md)核对实物与模型，并按[标定指南](../标定与验证/S0_CALIBRATION.md)检查变换。若设备型号、量程或安全范围不受现有驱动支持，请先完成驱动适配与验证。

**仅更换同一台机械臂的适配器**时，确认电机、传动、零位和量程均未变化后，可以保留已验证的标定值。若更换电机或重新标零，应重新测量。不要全仓库替换序列号，J4 试调包含面向特定设备和固件的额外保护。

## 5. 重新核验

关闭旧窗口，用正式角色文件复查。此示例只访问右侧一对。

```bash
bash A6-Y-G/scripts/run_arm_scan.bash --cli --arms teaching_right motion_right --passes 5
bash A6-Y-G/scripts/run_arm_teaching.bash --check
```

第一条命令检查实际通信，第二条检查配置。两者都通过并完成机械标定后，继续阅读[运行动力示教](run-power-teaching.md)。
