# 固定末端位姿阻抗控制

`a6_y_controllers/A6YCartesianImpedanceController` 在激活后的首次有效反馈中捕获夹爪中心 `tool_tcp` 的位姿。手推时允许偏移，外力减小后朝捕获的位姿恢复。坐标轴与 `base_link` 对齐。控制器使用七台电机的反馈计算动力学，夹爪输出保持零力矩。

[笛卡尔阻抗 YAML](../../src/a6_y_controllers/config/a5_impedance_controllers.yaml) 提供 125 Hz 的参考更新率、位置和姿态刚度、阻尼、各方向力与力矩上限。[重力配置](../../src/a6_y_controllers/config/a5_gravity_controllers.yaml) 提供补偿系数、力矩方向、关节阻尼和总力矩上限。参数修改后需重新加载。

## 控制行为

控制器根据当前惯性矩阵和控制周期做隐式一步预测。平移部分采用位置误差，转动部分采用相对旋转的对数映射。

```text
e = [目标位置 - 当前位置; log(R_target * R_current^T)]
Kq = J^T K J
Dq = J^T D J + B
(M + h Dq + h² Kq) a = J^T K e - (Dq + h Kq) dq
v_predict = dq + h a
wrench = K (e - h J v_predict) - D J v_predict
tau_task = J^T wrench - B v_predict
输出 = 限幅后的实时重力补偿 + scale * tau_task
```

`h` 是当前控制周期；`M` 为 Pinocchio 计算的六轴惯性子矩阵，夹爪开度视为已测得的固定坐标；`J` 为 TCP 原点处、以基坐标系轴向表达的六轴雅可比；`B` 为导入的关节阻尼。`K` 包含启动渐增系数。姿态使用最短旋转误差，其时间预测为目标附近的局部近似。

每周期重新计算重力，夹爪及联动第二手指的质量和当前开度都参与模型；夹爪输出保持零力。启动时弹簧项在 2 秒内渐增，重力补偿立即完整给出。用一个共同的 `scale` 缩放整组任务力矩，满足末端各分量限幅、各轴附加力矩上限及重力之外的剩余总力矩空间；避免逐关节削波改变耦合阻尼的方向。`scale < 1` 表示限幅正在削弱任务输出。

持续外力、重力模型误差、摩擦和限幅都可能造成稳态位姿偏差。此模式没有恒定接触力控制或环境避障。

## 离线检查与日志

在[底层开发指南](../how-to/develop-and-test.md)的构建环境中，从 `A6-Y-G/` 目录运行

```bash
/usr/bin/python3 tools/verify_impedance_dry_run.py
```

检查 `Impedance status` 中的字段。它们用于解释控制器的输出，不代表实测接触力。

- `xyz_error_mm`：相对启动目标的三个位置误差，mm。
- `rotation_error_deg`：朝向误差角度。
- `joint_speed_norm`：六轴关节速度向量的范数，rad/s。
- `task_scale`：共同限幅系数；长期远小于 1 时，单独增加刚度通常不能解决偏移。
- `period_ms`：该次控制更新的实际周期。
- `limit`：决定共同缩放系数的最严格限制。`wrench:Z` 表示末端 Z 力，`wrench:Rx/Ry/Rz` 表示旋转力矩，`joint_task:jointN` 表示附加关节力矩，`joint_total:jointN` 表示重力补偿后该方向的剩余总力矩空间；`none:none` 表示未缩小任务输出。多个限制并列时显示遍历中最先遇到的一个。
- `limit_requested_abs` / `limit_available`：对应限制的请求绝对值与可用幅值；平移分量单位为 N，其余为 N·m。这里的请求值在共同缩放之前。

当反馈无效、过期、控制周期异常或计算结果非有限时，控制器请求零力矩和失能。阻抗、重力补偿和示教不能同时占用同一机械臂。实机必须具备独立停机手段，退出前先托住机械臂及夹持物。
