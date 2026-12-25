# 软件验证与实物验收边界

验证对象为三个包：`a5_description`、`a6_y_ros2_control`、`a6_y_controllers`。
所有下列检查均不访问真实电机；离线通过不代表实物标定或重力补偿效果已验收。

## 执行方法

先按[开发指南](../how-to/develop-and-test.md)构建主工程。后续命令在 `A6-Y-G/` 目录运行。

```bash
source scripts/environment.bash
a6y_load_install
export ROS_LOG_DIR="$PWD/validation/ros_logs"
export ROS_DOMAIN_ID=193
export ROS_LOCALHOST_ONLY=1
mkdir -p "$ROS_LOG_DIR"
ctest --test-dir build/a6_y_ros2_control --output-on-failure
ctest --test-dir build/a6_y_controllers --output-on-failure
/usr/bin/python3 tools/validate_bundle.py
/usr/bin/python3 tools/derive_a5_tcp.py
/usr/bin/python3 tools/test_s0.py
/usr/bin/python3 tools/verify_s0.py
/usr/bin/python3 tools/verify_dry_run.py
```

## 检查范围

| 检查 | 内容 | 报告 |
| --- | --- | --- |
| 驱动 CTest | 协议、有效位置接收、伪终端反馈采样、电机 ID 写入/保存模拟与伪终端核对 | 构建目录的 CTest 输出 |
| 控制器 CTest | 力输出合成、零力命令、七轴重力、连续摩擦补偿与生命周期 | 构建目录的 CTest 输出 |
| `validate_bundle.py` | 网格、模型、配置、32 姿态重力与势能梯度 | `validation/model_check.json` |
| `derive_a5_tcp.py` | 两指 STL 包围盒中心、三种开度的 TCP 一致性 | `validation/tcp_geometry.json` |
| `test_s0.py` | 六项几何与标定记录回归 | 终端 unittest 输出 |
| `verify_s0.py` | 独立 FK、模型/驱动限位、实测记录一致性 | `validation/s0_check.json` |
| `verify_dry_run.py` | ROS 启停、七轴消息、28 命令接口、TCP TF、重力输出与禁用状态 | `validation/dry_run_check.json` |

完整启动检查默认使用 domain 193、localhost 通信和不可用设备路径，显式指定 `dry_run=true`、`auto_enable=false`。可通过 `A6Y_TEST_ROS_DOMAIN_ID` 修改测试 domain。日志输出到 `validation/ros_logs/` 和 `validation/dry_run_launch.log`。

连续摩擦补偿的单元测试覆盖静止噪声死区、持续拖动、输出幅值及渐增速度、减速/停动/换向、非法输入和长控制周期。控制器集成测试覆盖关节数组映射、重力与摩擦叠加后的总力矩限幅、禁用输出、异常状态清零、重新激活时的补偿重置，以及非法参数和模式冲突。dry-run 检查实际加载的摩擦参数，并验证零速度下没有附加摩擦力矩。这些检查不代表已经测量真实摩擦或验证实机手感。

## 实物记录

`a5_calibration.yaml` 中的安装方向、电机映射、夹爪间距和 TCP 测量仍需现场填写。只修改 `verified` 标志不能替代实际观测。

```bash
/usr/bin/python3 tools/verify_s0.py --require-field-calibration
```

未完成或不一致的实测记录使严格检查退出 2；普通模式在软件一致性通过时退出 0，并列出待测项。具体方法见 [模型与标定](S0_CALIBRATION.md)。
