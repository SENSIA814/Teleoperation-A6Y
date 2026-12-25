# 固定关节角度阻抗控制

`a6_y_controllers/A6YJointImpedanceController` 在激活后的首次有效反馈中捕获 J1～J6 的角度。外力推动关节时允许偏移，外力减小后产生回到初始角度的恢复力矩。夹爪开度参与动力学计算，夹爪输出为零力矩。每次激活会重新捕获目标。

## 参数与工作范围

[关节阻抗 YAML](../../src/a6_y_controllers/config/a5_joint_impedance_controllers.yaml) 中六项数组对应六个旋转关节。参考配置使用 125 Hz 更新率。刚度在启动时渐增，重力补偿和各轴阻尼还会读取[重力配置](../../src/a6_y_controllers/config/a5_gravity_controllers.yaml)。

- `joint_stiffness` 决定关节角误差对应的弹性力矩，单位 N·m/rad。
- `joint_damping` 表示关节阻尼，单位 N·m·s/rad，与导入的重力阻尼相加。
- `spring_error_limits` 只截断弹簧计算中的角度误差，不能替代机械限位。
- `joint_integral_gains` 与 `integral_torque_limits` 决定低速回位补偿，六轴积分增益全为零时关闭积分。
- `impedance_torque_limits` 限制附加阻抗力矩，积分和 PD 共用额度。求解还受重力补偿后的剩余力矩限制。

当启动渐增完成、误差超过死区、速度足够低且输出没有同向饱和时，才累积积分项。误差反向越过死区时丢弃旧方向的积分。停用、故障或重新捕获目标时清零积分。参数修改后需重新配置控制器。

## 控制公式与限幅

连续时间的基本思路为 `tau = K(q_target - q) - D*dq + G(q)`。实现采用实际周期 `h` 和 Pinocchio 的六轴惯性子矩阵进行隐式一步计算，考虑夹爪当前开度但不控制其加速度：

```text
e = q_target - q
I_memory = previous_integral
if abs(e) > deadband and e*I_memory < 0: I_memory = 0  # 逐轴
I = clamp(I_memory, lower, upper)
e_spring = clamp(e, -spring_error_limits, +spring_error_limits) # 逐轴，值为0则不截断
v_next = dq + h * inverse(M) * tau_pd
tau_pd = clamp(K*(e_spring - h*v_next) - D*v_next, lower-I, upper-I)
tau_impedance = I + tau_pd
command = gravity_clamped + tau_impedance
I_next = clamp(I + h*Ki*clamp(e, -window, window), -integral_limit, integral_limit)
# 仅在上述累积条件满足时；反向时先清零旧补偿，死区内保持记忆
```

`spring_error_limits` 只限制送入弹簧求解的偏差，不移动捕获目标，不限制实际运动范围，也不冻结积分。大偏差下恢复力不再按完整误差继续增长；进入设定范围后恢复较强的局部弹簧作用。由于仍经过隐式求解，`K` 不是实测静态刚度，实际输出还与姿态、阻尼、周期和限幅有关。

`K` 包含启动渐增系数；`D` 是关节与重力配置的总阻尼。各轴 `lower/upper` 同时满足附加力矩上限和重力补偿之后的总力矩余量。积分项是缓慢建立的静态平衡偏置，先预留其力矩额度，再用剩余额度求解弹簧/阻尼；移位后的上下界仍包含零。隐式预测只用于 PD 增量，假设积分项补偿静态负载；实际负载与估计不匹配时仍会产生加速度，因此该设计不是速度限制器。六个关节是有界旋转关节，误差直接按测得角度相减，不跨机械限位做 ±π 环绕。

令 `A=D+h*K`，将此问题化为六变量带上下界的严格凸二次优化：`H=h*inverse(M)+inverse(A)`，`b=inverse(A)*K*e_spring-dq`，最小化 `0.5*tau_pdᵀ*H*tau_pd-bᵀ*tau_pd`，边界为上述 `lower-I/upper-I`。零刚度且零阻尼的轴固定 PD 增量为零；配置校验禁止零刚度轴启用积分。求解器使用定长矩阵和最多 96 次活动集迭代；无解/数值异常/未收敛时不输出中间结果，控制器锁定失能。

力矩约束参与求解，不使用输出历史变化率限制，也不使用“最紧腕关节决定整组共同缩放系数”。惯性耦合仍存在，不代表各关节物理上解耦。真实重力误差、静摩擦、饱和及采样会影响回位精度和手感；模型计算不等于实机稳定性证明。

## 状态日志与故障行为

每两秒输出 `Joint impedance status`：

- `error_deg`：目标角度减实测角度，按 joint1～joint6 排列。
- `dq_rad_s`：六轴速度。
- `impedance_nm`：实际求解出的六轴附加阻抗力矩指令，不含重力，不是传感器实测力矩。
- `integral_nm`：当前使用的积分回位力矩，已包含在 `impedance_nm` 内。
- `saturated`：各轴是否因上下界限制而偏离其隐式弹簧阻尼请求；1 表示受限。
- `period_ms` / `solver_iterations`：当前更新周期和求解迭代次数。

任何一个关节（包括夹爪）的反馈无效/过旧、周期不在 `(0, max_control_period]`、接口错序或数值求解失败，都会清零力矩并写 `motor_enable=0`，故障锁定直到重新激活。这个软件行为不能替代硬件急停或机械限位。

## 离线检查

按[底层开发指南](../how-to/develop-and-test.md)构建并加载主工程，在 `A6-Y-G/` 目录中依次运行

```bash
/usr/bin/python3 tools/verify_joint_impedance_dry_run.py
/usr/bin/python3 tools/verify_joint_impedance_return.py
```

第一项核对启动和接口，第二项用模拟负载检查回位。离线结果不能证明实机稳定。阻抗、重力补偿和示教会占用同一批硬件接口，不可并行控制。停止实机控制会撤去支撑，先妥善托住机械臂及夹持物。
