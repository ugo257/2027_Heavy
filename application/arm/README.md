# Heavy 云台板机械臂固件

在工程根目录构建，产物为 `build/heavy_arm_gimbal/Heavy_Arm_Gimbal.elf`、`.hex` 和 `.bin`。

```powershell
cmake -S . -B build/heavy_arm_gimbal -G Ninja -DHEAVY_ARM_GIMBAL=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/heavy_arm_gimbal --parallel 8
```

此目标支持云台板独立运行。DR16 接 USART3，机械臂使用本板 CAN1、CAN2。机械臂的使能和回零由本板决定，USART1 留给以后的板间通信。

`_GimbalTask` 每 1 ms 调度一次，计算关节参考和 `g(q)+PD`，再由关节遥控函数包更新各轴 CAN。用 `heavy_arm_debug.period_us` 和 `max_execution_us` 查看调度间隔与执行耗时。周期超过 20 ms 时按 1 ms 推进一次参考。调试器暂停内核时 IWDG 同步暂停。

遥控代码在 [application/cmd](../cmd/)。`heavy_arm_uart.c` 接收 DR16，`heavy_arm_cmd.c` 解析拨杆、分配摇杆和处理拨轮。机械臂目录负责两段回零参考及电机控制。

## 已接好的行为

| DR16 拨杆 | 动作 |
|---|---|
| 双下 | 本板所有已注册 DM 请求失能，清除本轮回零完成状态 |
| 左中、右上，未回零 | 七轴就绪后，从实际姿态同步运动到实测伸展点，再到实测零位 |
| 左中、右上，已回零 | 左横 j0、左纵 j1、右纵 j2、右横 j3 |
| 左中、右中，已回零 | 左纵 j4、左横 j5、右横 j6 |

两段采用五次参考，时间取同时满足各轴配置速度、加速度的最短段时长。每个点实际到达后再切下一阶段。双下取消回零。手动切组直接按拨杆映射，未选关节减速保持。拨轮暂按正向开、反向合，阈值 ±330，回中 ±100 内重新接受事件。第八台未配齐时独立屏蔽。

## 实物拿到后填这里

集中编辑 `heavy_arm_config.c`。j0～j5 的 P/V/T 及控制/反馈 ID 已从 `docs/motor` 转录。CAN1 为 j0～j3，CAN2 为 j4～j6 和夹爪，调度目标为七轴各 500 Hz、夹爪 100 Hz。

1. 现有六轴先以失能状态登记，`heavy_arm_debug.frames[]`、`status[]`、`shaft_position[]` 等可用于读反馈。补齐 j6 和夹爪的地址与量程。逐台核对实际 MIT 状态字和反馈频率后才填写 `protocol_verified`。旧 DM4340 台架出现过首字节状态歧义，现场应结合原始状态字和驱动器实际状态核对。
2. 填 `joint_per_shaft`、`shaft_zero`、`shaft_wrap`、`pose_calibrated` 和实际输出轴力矩上限 `shaft_torque_limit_nm`。角度反馈为 `q=a*(phi-phi0)`。模型零点对应 11.25 装配姿态。实测回零点可与模型零点不同。
3. 填伸展点 `extended[]` 和零位 `home[]` 的七个模型关节角，以及回零速度、加速度、位置容差、停稳速度容差。现场确认允许从起始姿态经过两段关节空间直线，再设 `heavy_arm_home.calibrated`。填夹爪开闭角、速度、增益及力矩上限。
4. 先在失能状态验证 DR16 和 DM 反馈，再从有支撑的姿态低速试两段，观察 `fresh_mask`、`active_mask`、`q_ref[]` 和实际反馈。`shaft_nm[]` 是下发前的限幅后力矩。

旧板间报文的编解码保存在 `heavy_arm_link.h/.c`，供以后开发串口通信时复用。

## 验证

主机回归覆盖原始 DR16 帧、回零和两组映射，以及独立的板间协议测试。函数包 DM 模拟测试覆盖 MIT 组包、使能和邮箱重试。CAN 实际频率、断点恢复、两段回零及负载动作留待上板测量。
