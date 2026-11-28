# 七轴机械臂与夹爪控制函数包

j0～j6 和夹爪各占一个槽位，按需独立注册、读取反馈、使能、控制和失能。只接一台电机即可跑该轴 PD。七轴 FK、雅可比、标准 DH、质心、质量矩阵、重力项及逆动力学沿用 11.25 模型。关节顺序为大 yaw、大 pitch、中 pitch、大 roll、小 pitch、小 yaw、小 roll。

## 接入 Heavy

1. 根据 [硬件记录模板](integration/hardware.template.json) 填写每台电机的 CAN 口、控制 ID、反馈 ID、发送周期、MIT 的 P/V/T、输出轴零位和关节传动比。编号 `0～6` 对应七个关节，`ARM_RC_GRIPPER` 对应夹爪。型号是选型记录，实测项留空待填。
2. 编译本包 C 核心，或链接 `build/cortex_m4/libarm_joint_rc.a` 和 `libm`。同时编译 `integration/arm_rc_dm.c`。CAN BSP 需提供 `CANTransmitTry()`，可用 `integration/driver/bsp_can.c` 替换固件构建中的同名源文件。初始化板上的 CAN 和 DWT 后再注册电机。同一个 CAN 电机只登记到一个驱动入口。v5 位姿规划包与本包有同名数学符号，按构建目标分别链接。
3. 用静态 `ArmRcDm` 保存各轴状态。在同一任务中注册并频繁调用 `arm_rc_dm_service()`，注册但未使能的轴周期发送 DM 的失能帧 `FD`。收到本轴反馈后，可按编号请求 `arm_rc_dm_enable()`。服务发出 `FC` 并收到新的运行状态反馈后，按该轴实际角度初始化参考。
4. 摇杆持续用 `arm_rc_dm_jog()` 更新各轴的归一化速度指令，传入实测 `dt_s`。摇杆归中时传 0，参考速度逐步回零并保持最后的参考角。夹爪按键走 `arm_rc_dm_target()`，传入实测开闭角。计算各轴力矩用 `arm_rc_dm_step()`，由 `arm_rc_dm_service()` 按每轴配置周期发包。同总线第 4 台遇到邮箱忙时会在后续 service 调用重试，因此 service 周期应短于配置的发送周期。
5. 通过 `arm_rc_dm_read()` 读该轴角度、速度、输出轴力矩、原始状态字、接收时间和帧计数。`ARM_FEEDBACK_LOST` 表示本轴尚无反馈。将 `ignore_feedback_status` 置 1 时，适配层保留原始状态字，发出使能命令后用新反馈作为进入软件控制的条件。显式停止该轴用 `arm_rc_dm_disable()`，该调用撤掉该轴保持力矩。

例如只接一台关节电机时，可按下面方式从 application 接入。 `cfg` 由实测参数填好。使能操作发生在收到反馈之后。代码片段中的注册、使能和周期调用分属不同阶段。

```c
static ArmRcDm arm;
const unsigned axis = 1;  /* j1，大 pitch */

/* 初始化时调用一次，并检查返回值。 */
arm_rc_axis_defaults(axis, &cfg.control);
ArmResult registered = arm_rc_dm_register(&arm, axis, &cfg);

/* 收到本轴反馈后，在操作者发出使能请求时调用一次。 */
ArmResult enabled = arm_rc_dm_enable(&arm, axis);

/* 在周期任务中重复执行。ARM_BUSY 表示该轴尚未进入控制。 */
arm_rc_dm_service(&arm);
if (arm_rc_dm_jog(&arm, axis, stick, dt_s) == ARM_OK)
    arm_rc_dm_step(&arm, axis, 0.f);  /* 单轴 PD */
arm_rc_dm_service(&arm);
```

七轴联调时，可以用 `arm_rc_dm_gravity(&arm, &model, g, &workspace)` 每个控制周期求一次完整 `g(q)`。反馈统一到 11.25 装配参考姿态后，将对应电机配置的 `pose_calibrated` 置 1。七个关节均有标定后的反馈即可算重力项，未使能关节也可提供角度。函数失败时输出清零，仍可独立运行各轴 PD。夹爪使用自己的开闭角与增益。它的控制力矩不加七轴重力项。

## 控制律与单位

C 板计算 `τ_joint = g(q) + Kp(q_ref − q) + Kd(qd_ref − qd)`。DM 的 MIT 报文将 Kp/Kd 字段置零，只发送输出轴力矩。发送时按该电机的协议 T 量程编码。角度 rad、角速度 rad/s、时间 s、力矩 N·m。发送周期和反馈时间戳以 µs 计。

独立控制要求一台电机对应一个独立机械关节。`joint_per_shaft = a` 是带符号的外部传动比，换算用 `q = a*(φ − φ0)`、`qd = a*φd`、`τ_DM = a*τ_joint`。`φ` 是 DM 减速器输出轴的角度。`φ0` 是 11.25 装配参考姿态对应的输出轴读数。机械零位和编码器读数需要实测。旧的全矩阵映射运算仍在 `arm_io` 中。

| 轴 | Kp (N·m/rad) | Kd (N·m·s/rad) | 点动加速度 (rad/s²) |
|---|---:|---:|---:|
| j0 | 39.6 | 5.44 | 0.65 |
| j1 | 92.4 | 12.8 | 0.65 |
| j2 | 66 | 7.68 | 0.80 |
| j3 | 1.43 | 0.240 | 1.00 |
| j4 | 1.584 | 0.248 | 1.00 |
| j5 | 0.506 | 0.104 | 1.20 |
| j6 | 0.143 | 0.0288 | 1.50 |

七轴默认点动速度 0.05 rad/s，归一化死区 0.05。夹爪增益和开闭角需单独填写。增益是名义模型值。此版无关节软限位、碰撞拦截、跟踪误差锁存、力矩变化率限制、摇杆回中联锁、遥控或反馈超时。没有新反馈时，计算仍使用最后一次反馈。收到某轴退出运行的状态后，只改变该轴控制状态。

## 验证

验证结果见 `reports/`。MuJoCo 用同一份 C 控制代码检查名义模型的点动和保持，反馈理想、仿真步长 1 ms、夹爪固定。DM mock 单独覆盖夹爪、八轴各自的使能和回报，以及邮箱忙后重试。整车 application 的接线、CAN 实测和实物验收待完成。

在 WSL 从本目录执行以下命令，Python 环境需安装 NumPy、SciPy、Pinocchio 和 MuJoCo。

```sh
mkdir -p build
gcc -std=c11 -O2 -fPIC -shared -Iinclude src/*.c -lm -o build/libarm_joint_rc.so
gcc -std=c11 -O2 -Iinclude src/*.c tests/native.c -lm -o build/native_test
gcc -std=c11 -O2 -Itests/stubs -Iinclude -Iintegration src/*.c integration/arm_rc_dm.c tests/dm_mock.c -lm -o build/dm_mock
build/native_test
build/dm_mock
python -B tests/verify_model.py
python -B sim/validate_control.py
```

在 Windows 上用 `python -B tests/build_verify_m4.py` 重建 M4 库并用现有 Heavy HAL/BSP 头文件检查适配层的交叉编译。
