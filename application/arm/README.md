# Heavy 云台板机械臂固件

在工程根目录构建，产物为 `build/heavy_arm_gimbal/Heavy_Arm_Gimbal.elf`、`.hex` 和 `.bin`。

```powershell
cmake -S . -B build/heavy_arm_gimbal -G Ninja -DHEAVY_ARM_GIMBAL=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/heavy_arm_gimbal --parallel 8
```

此目标支持云台板独立运行。DR16 接 USART3，机械臂使用本板 CAN1、CAN2。云台板控制 j1～j6 与独立夹爪。台架上机械固定 j0，在 `heavy_arm_home.fixed_j0_rad` 中填写它相对 11.25 装配零位的角度，单位 rad，初值为 0。模型仍使用七维坐标，重力计算取固定的 j0 角度。

`_GimbalTask` 每 1 ms 调度一次，计算关节参考和 `g(q)+PD`，再由关节遥控函数包更新各轴 CAN。用 `heavy_arm_debug.period_us` 和 `max_execution_us` 查看调度间隔与执行耗时。周期超过 20 ms 时按 1 ms 推进一次参考。调试器暂停内核时 IWDG 同步暂停。

遥控代码在 [application/cmd](../cmd/)。`heavy_arm_uart.c` 接收 DR16，`heavy_arm_cmd.c` 解析拨杆、分配摇杆和处理拨轮。机械臂目录负责两段回零参考及电机控制。

## CAN1 三台电机反馈检查

只接 j1～j3 时，可单独构建反馈检查固件。该版本只登记 CAN1 电机，周期发送失能帧。可在 Ozone 中查看 `heavy_arm_debug.registered_mask`（三台均登记时为 `0x0E`）、`frames[1..3]`、`feedback_age_us[1..3]` 和 `shaft_position[1..3]`。

```powershell
cmake -S . -B build/heavy_arm_can1_feedback -G Ninja -DHEAVY_ARM_GIMBAL=ON -DHEAVY_ARM_CAN1_FEEDBACK_ONLY=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/heavy_arm_can1_feedback --parallel 8
```

### CAN1 遥控点动

台架点动版使用正式控制器的位置 PD 和 MIT 力矩输出。j3 台架增益为 Kp = 4.3 N·m/rad、Kd = 0.42 N·m·s/rad。点动满杆参考速度为 0.10 rad/s。使用 j1～j3 的电机输出轴坐标，使能时以实测角为目标起点。支架承担重力，台架点动时重力前馈取零。

本次点动测试直接用截图里的 MIT `Tmax` 作为命令限幅，j1、j2、j3 分别为 120、27、7 N·m。正式联调使用实测配置中的 `shaft_torque_limit_nm`。保持 `require_home = false`，三轴反馈就绪后，左中右上点动，左中右中和左中右下减速保持，双下失能。用 `shaft_position[]` 的增减和实际转动方向确定正式配置中的符号。

```powershell
cmake -S . -B build/heavy_arm_can1_jog -G Ninja -DHEAVY_ARM_GIMBAL=ON -DHEAVY_ARM_CAN1_JOG=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/heavy_arm_can1_jog --parallel 8
```

## 台架遥控

`heavy_arm_home.require_home = false` 时走直接点动。左拨杆在中位，右拨杆三个档都可进入机械臂模式。首次使能仍检查关节配置、反馈和停稳。

| DR16 拨杆 | 动作 |
|---|---|
| 双下 | 本板所有已注册 DM 请求失能 |
| 左中、右上 | 左纵 j1、右纵 j2、右横 j3，左横空置 |
| 左中、右中 | 左纵 j4、左横 j5、右横 j6 |
| 左中、右下 | 六轴减速后保持目标角度 |

切组时，未选中的关节减速保持。右上和右中可用拨轮控制夹爪，正向开、反向合，阈值 ±330，回中 ±100 内重新接受事件。夹爪未配齐时独立屏蔽。

## 反馈中断与恢复

- 云台固件只记录 DM 的反馈首字节 `data[0]`。即使状态字变化，也继续执行当前的点动、保持或夹爪指令。软件在发出使能命令并收到新反馈后标为就绪，实际使能与故障由现场看驱动器灯态确认。
- 运行中，关节默认超过 30 ms 没有有效反馈才暂停摇杆积分，可按电机用 `feedback_timeout_us` 覆盖。反馈仍有效的关节锁定当时实测角，继续做重力补偿和 PD。反馈中断但仍处于软件使能的关节只发送最后可靠姿态对应的限幅重力力矩，位置闭环暂停。
- 六轴反馈恢复后观察至少 20 ms，每轴还须有新帧。恢复时用最新实测角更新保持目标。摇杆全部回到 ±5% 死区后恢复点动。
- 夹爪独立判断，默认 60 ms。反馈中断时停止执行原开闭目标，发送零力矩，反馈恢复后保持实测位置并等待拨轮回中。
- 持续失联保持等待，现场人工判断和下电。双下、DR16 掉线和首次使能超时仍按原逻辑处理。用 `feedback_paused_mask` 和 `feedback_age_us[]` 查看收包情况，`status[]` 保存原始首字节。

## 实物拿到后填这里

集中编辑 `heavy_arm_config.c`。j1～j6 和夹爪的 P/V/T 及控制/反馈 ID 已从 `docs/motor` 转录。CAN1 为 j1～j3，CAN2 为 j4～j6 和夹爪，六个关节目标频率各 1 kHz，夹爪 100 Hz。每轮先将关节帧排入 CAN 邮箱，夹爪可在 CAN2 释放邮箱后补发。在 1 Mbps 下，按每次命令对应一帧反馈、每帧保守估算 135 bit，CAN1 预算 81%，CAN2 预算 83.7%。

1. 六轴和夹爪先以失能状态登记。用 `heavy_arm_debug.frames[]`、`feedback_age_us[]` 和 `shaft_position[]` 核对 CAN 通信。逐台核对 CAN ID、反馈频率及 MIT 量程后填写 `protocol_verified`。
2. 填 `joint_per_shaft`、`shaft_zero`、`shaft_wrap`、`pose_calibrated` 和实际输出轴力矩上限 `shaft_torque_limit_nm`。角度反馈为 `q=a*(phi-phi0)`。模型零点对应 11.25 装配姿态。实测回零点可与模型零点不同。
3. 先在失能状态验证 DR16 和 DM 反馈，再从有支撑的姿态逐轴低速点动确认方向，观察 `q_ref[]` 和 `q[]`。`heavy_arm_stick_sign[]` 调整操作者的摇杆方向，`joint_per_shaft` 定义实物相对模型的关节方向。`shaft_nm[]` 是下发前的限幅后力矩。另填夹爪开闭角、速度、增益及力矩上限。
4. 以后接入自动回零时，再填索引 1～6 的 `extended[]`、`home[]`、回零速度和加速度，以及位置与停稳速度容差。确认两段回零路径后设置 `calibrated` 和 `require_home`。

## 底盘板 j0

底盘板的独立目标只注册 j0 的 DM4340，控制/反馈 ID 为 `0x33/0x43`。当前发送失能帧并接收反馈，调试变量为 `heavy_arm_yaw_debug`。确认 j0 插在底盘板的哪一路 CAN，然后在构建参数中选择 1 或 2。以下以 CAN1 为例。

```powershell
cmake -S . -B build/heavy_arm_chassis -G Ninja -DHEAVY_ARM_CHASSIS=ON -DHEAVY_ARM_CHASSIS_YAW_CAN=1 -DCMAKE_BUILD_TYPE=Release
cmake --build build/heavy_arm_chassis --parallel 8
```

整车启用 j0 时还需接入底盘板上的 yaw 控制、遥控指令和失能逻辑。

## 验证

主机回归覆盖原始 DR16 帧、回零和两组映射，以及独立的板间协议测试。函数包 DM 模拟测试覆盖 MIT 组包、使能和邮箱重试。CAN 实际频率、断点恢复、两段回零及负载动作留待上板测量。
