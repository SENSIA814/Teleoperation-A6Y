# A6Y 使用与开发文档

[项目首页](../../README.md) · [工程目录](../README.md) · [功能与源码索引](reference/feature-coverage.md)

如果还没有连接机械臂，先完成[依赖安装](reference/runtime-and-configuration.md)和[第一次离线运行](tutorials/first-offline-run.md)。命令默认从仓库根目录执行。VR 和底层开发指南会明确说明何时切换到 `A6-Y-G/`。

## 按使用顺序阅读

| 要完成的工作 | 指南 | 预期结果 |
| --- | --- | --- |
| 准备 Ubuntu、ROS 和 Python | [运行环境与配置](reference/runtime-and-configuration.md) | Python 和 CMake 均能找到 Pinocchio 4.0 或更高版本 |
| 检查示例配置 | [第一次离线运行](tutorials/first-offline-run.md) | 不接串口即可打开示教窗口 |
| 连接 USB2CAN，核对角色和量程 | [首次接线与更换适配器](how-to/replace-usb-can-adapter.md) | 每个使用中的角色均能独立收到 7 台电机的反馈 |
| 核对角度、零位与夹爪行程 | [只读模型](../tools/arm_visualization/README.md) · [模型与实物标定](标定与验证/S0_CALIBRATION.md) | 按实际机构确认模型映射和工作范围 |
| 选择一组或两组机械臂 | [运行动力示教](how-to/run-power-teaching.md) | 了解启动、跟随、回零和失能的顺序 |
| 理解跟随与夹爪接触 | [动力示教与夹爪反馈](explanation/power-teaching-and-gripper-feedback.md) | 区分角度、夹爪开度和电机力矩 |
| 复核跟随延迟与振荡 | [读取日志](how-to/inspect-teaching-logs.md) · [曲线分析](../tools/arm_gravity/JITTER_ANALYSIS.md) | 对照映射目标、发送值与实际反馈 |

## 其他入口

- [通信与标定](../tools/arm_diagnostics/README.md)介绍只读扫描、通信状态和单独的写零操作。
- [重力补偿](../tools/arm_gravity/README.md)用于独立控制六轴，夹爪只读。
- [MoveIt](../tools/arm_moveit/README.md)用于模型预览、运动规划和执行。
- [VR 遥操作](VR遥操作/README.md)介绍虚拟机械臂、手柄网关、实机控制和停止方式。

## 开发与验证

| 主题 | 参考 |
| --- | --- |
| 构建、离线测试与验收 | [底层开发](how-to/develop-and-test.md) · [离线回归](how-to/run-offline-tests.md) · [实物验收](标定与验证/VALIDATION.md) |
| 电机与驱动 | [电机 ID](电机调试/MOTOR_ID_SETUP.md) · [参数读取与持久化](电机调试/MOTOR_PARAMETERS.md) |
| 控制算法 | [控制器接口](../src/a6_y_controllers/README.md) · [关节阻抗](阻抗控制/JOINT_IMPEDANCE.md) · [笛卡尔阻抗](阻抗控制/CARTESIAN_IMPEDANCE.md) |
| VR 输入与状态 | [虚拟模型与回放](VR遥操作/虚拟机械臂/VR_RVIZ_USAGE.md) · [实机检查](VR遥操作/实机控制/VR_REAL_ROBOT_USAGE.md) |
