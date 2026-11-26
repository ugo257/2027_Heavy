# 七轴机械臂 C11 函数包 v0.5

当前重点为**理想运动学、目标位置/姿态到位和路径完整性**：假定关节精确执行C核心的q(t)，MuJoCo只用mj_forward显示和独立核对FK，不调用mj_step或电机控制器。控制参数本轮冻结。同一份可移植C核心继续用于MuJoCo与DJI C板；Pinocchio只作电脑端数值参考。

800例固定取点检查中，零位出发512/512、跨区域128/128、原固定目标32/32通过IK、路径、时间参数化和理想到位；固定CAD朝向组64/128通过，另64例局部IK失败，不代表已证明全局不可达。详见 `reports/理想运动学检查.md`。这些是当前模型和有限样本的结果，不是实际电机控制验收。

机械臂为j0…j6七个位姿关节＋独立夹爪电机，夹爪开度固定，车体基座固定。关节顺序 `[大yaw,大pitch,中pitch,大roll,小pitch,小yaw,小roll]`。参考零位是11.25 CAD保存姿态，不是编码器零位。

## 当前入口

| 入口 | 用途 |
|---|---|
| `include/arm_core.h`、`src/` | 正逆运动学、6×7雅可比、7×7质量矩阵、动力学、轨迹与控制 |
| `include/arm_planner.h` | 增量有界IK、多解、路网搜索、时间参数化与统计 |
| `include/arm_io.h` | 电机/关节映射、协议量程、停止与轨迹电机侧检查 |
| `src/arm_roadmap.c` | 1280节点/9546条边的只读C路网，固件运行无需外部文件 |
| `config/control_profile.json` | 暂定限位、力矩和PD参数；非实物额定参数 |
| `config/hardware_calibration.template.json` | 待填A、编码器零位、回绕、实际P/V/T和建议CAN分配 |
| `config/standard_dh.csv`、`dh_reference.json` | 七轴标准DH和基座/TCP变换 |
| `integration/infantry/` | 增量application适配、DM/BSP overlay和可选补丁 |
| `tests/data/acceptance_v03.json` | 固定22个已知有解目标、32个分散目标及15个旧控制失败用例 |
| `sim/ideal.py`、`查看理想运动学.bat` | 同一C代码的理想q(t)播放、目标TCP与路径显示 |
| `reports/ideal_kinematics.json`、`理想运动学检查.md` | 当前800例理想分层验收、全部路径/误差/失败 |
| `reports/ideal_kinematics_cases.csv`、`ideal_workspace.png` | 逐例索引和覆盖图 |
| `reports/planner_only.json` | 当前22例已知有解IK与32例带暂定电机映射的规划回归 |
| `reports/planner_acceptance.json`、`controller_regression.json` | v0.4闭环历史，保留失败证据；本轮未重调控制 |
| `reports/workspace.json` | v0.3历史132例基线，非本轮最终结果 |
| `build/cortex_m4/libarm_core.a` | Cortex-M4 hard-float库；移植优先源码重编译并链接-lm |

当前归档为 `../arm_core_v0.5_ideal_kinematics.zip`。旧版归档保留历史；C结构ABI已变化，旧.so/.a与新头文件或ctypes不得混用。

## 使用和查看

双击 `查看理想运动学.bat` 查看理想运动。蓝线是参考TCP路径，橙色球及RGB坐标轴是目标位置和朝向，绿色球是当前TCP；运动结束后保持最终构型。WSL heavy-arm环境中：

```bash
cd /mnt/d/2027_Heavy/2027_Heavy/tools/arm_core
~/.venvs/heavy-arm/bin/python -B sim/ideal.py --case 2
~/.venvs/heavy-arm/bin/python -B sim/ideal.py --broad-id zero_222
~/.venvs/heavy-arm/bin/python -B sim/ideal.py --target X Y Z QW QX QY QZ
```

`--case`对应固定32目标的零起始编号0…31，默认2。自定义目标相对基座，位置m、四元数wxyz。`--speed 2`只加速播放；`--headless`做无窗口检查；`--line`指定TCP直线，不会静默改成绕障路径。`python/`只负责ctypes调用C，没有另写规划算法。旧`sim/viewer.py`与`查看C核心仿真.bat`仍为力矩闭环入口，留作后续控制工作。

## 实时集成

所有对象静态存储。规划和控制各用工作区，活动Plan整个执行期不可修改，规划用另一缓冲区。固定模型、映射和路网在一个请求内不可变。

```c
// 初始化取得合法七轴反馈后：
arm_model_default(&model);
arm_control_init(&model, &controller, &state, &control_work);
arm_motor_control_options(&model, &mapping, &options);
arm_control_configure(&controller, &options);

// 低优先级任务：发起TCP目标，返回ARM_IN_PROGRESS。
arm_planner_begin(&model, arm_roadmap_default(), &mapping,
                  state.q, &target, 500000, &staging_plan, &planner);
// 每个低优先级调度片：
r = arm_planner_step(&model, &planner, 8, &planning_work);
// r==ARM_IN_PROGRESS：让出；r==ARM_OK：复核最新起点后提交。
// 指定七关节构型用arm_planner_configuration_begin；直线用arm_planner_line_begin。

// 高优先级实时任务始终运行，实际dt以秒计：
arm_step(&model, &controller, &state, dt, &out, &control_work);
```

`ArmPlanner`含固定大小数组，M4上20720字节，编译期限制≤32KB；路网112652字节，限制≤128KB。工作区、模型、控制器、双计划和任务栈另计。`step`预算是有界运算单元数，不能当微秒；一轮LM最多64轮坐标更新，路网扫描最多1280节点。默认总预算500000单元，可配置。没有板端DWT/WCET测量。

配套适配入口：`ArmApplication_Target`、`ArmApplication_Configuration`发起请求；低优先级任务调用`ArmApplication_PlanStep`；控制任务持续调用`ArmApplication_Update`。`ArmApplication_Stop`在低优先级任务构建并检查停止路径，再核对当前参考漂移后提交；若返回BUSY需重试，不能当作已经停止。单个规划拥有者负责这些请求，禁止并发调用。

运动中拒绝新目标，先受控停止再规划。正常停止继续保持力矩；急停/故障输出失能不提供重力保持。启动时标定标志为false会拒绝使能。未接入当前application，未烧录、未整固件链接。

## 算法与边界

- 保留原已验证FK/J/逆动力学/重力/质心数学，精度对照不推倒重写。
- 有界LM子问题内部同时处理关节边界、规划余量和信赖域；末端误差下降才接受。精度3e-5m、3e-4rad不变。单种子`arm_ik`保留，增量`arm_ik_begin/step`可直接调用。
- 多初值由当前构型、128个最近任务位姿和最多128个分散库节点组织，不依赖随机重试。最多8个合格不同解；位姿精度是硬条件，关节距离/限位余量只对合格解排序。
- 直接连接优先；失败后在半径2.5rad内分别选起点/各目标的64个最近路网节点。连接边在每个请求内检查并缓存；Dijkstra联合目标解和路径选择。有限候选、接入半径和路网覆盖都可能造成搜索失败，不是全局不可达证明。
- 不可变离线路网按每轴最大0.005rad检查，在线连接边同样检查；搜索时复用离线边，选中整条路径再按每轴最大0.001rad复核。候选失败后换合格逆解或屏蔽该边重搜，不把一次候选失败当作整个请求不可达。路网每条边独立五次时间律，途经节点速度/加速度为0，C2连接并保留原几何边；没有未经检查的空间圆滑或时间最优保证。
- 时间参数化每段至少128个分区，并按五次时间律导数上界加密到单步关节变化约≤0.001rad；检查速度、加速度、逆动力学力矩及传入映射时的电机P/V/T，整体延时。保留15%预测力矩余量。本次理想800例未传电机映射，另有planner_only.json保留32例暂定映射回归。
- 理想验收独立用每轴最大0.0005rad、每段至少1024分区检查全部几何路径，每段257个非均匀时间点检查C/MuJoCo FK和参考运动学。碰撞/动力学检查仍是有限采样，不是连续安全证明。旧同步`arm_plan_joint`等兼容入口保留原检查策略；新任务使用增量`arm_planner_*`入口。
- TCP直线为33个近种子IK节点，仍检查插值后的TCP误差、碰撞和动态约束。复杂直线失败不会返回一条非直线绕障轨迹。
- `arm_step`为PD＋重力＋可选受限保持积分，附力矩和斜率限制。量化位置死区来自P协议分辨率经A传播；速度反馈不放宽0.03rad/s阈值。积分只在HOLD/SETTLED、误差/速度较小时更新，最大20%暂定关节力矩并带饱和防积累；设置积分增益为0可关闭。参数均需实机重验证。
- NaN/Inf轨迹在采样、启动和执行期拒绝，故障锁存、输出失能。预算耗尽、局部IK失败、路网不连接、碰撞、限位、容量与模型指纹错误分开返回。

公共单位m、rad、rad/s、s、kg、kg·m²、N·m；目标相对基座、四元数wxyz。雅可比行序vx,vy,vz,wx,wy,wz，按基座方向表达，原点在TCP。Pinocchio的nq=14仅在电脑端转换，C始终七个角度。

## 电机和CAN

```text
q = A * (phi - phi0)
qd = A * phi_dot
tau_DM = transpose(A) * tau_joint
```

phi与tau_DM为达妙减速电机输出轴量，不重复除内部减速比。MIT报文Kp=Kd=0，由C板控制器输出力矩。P/V/T逐电机配置并与固件实际协议量程一致；规划、停止和实时力矩转换都需检查。夹爪不进入七维算法循环。

旧力矩仿真使用同一C算法、映射和DM实际编解码，500Hz反馈/输出、2ms反馈延迟、1kHz控制；仿真A=I与P=12.5、V=30、暂定T是明确假设。当前理想入口不运行此反馈/控制流程。CAN排队仅由独立mock验证，未加入物理总线仿真。

配套driver包含DMmotor.c/h与bsp_can.c。`CANTransmitTry`区分1已进邮箱、2忙需重试、0硬错误；DM轮转重试最新报文，成功后才更新时间戳，持续忙3ms或硬错误锁存故障。应由单个CAN发送任务持续服务（目标1kHz或更快），500Hz电机周期。进入邮箱不等于总线ACK，失能报文也不能保证在总线故障时到达。

BSP所有CAN过滤器字段先清零，16位列表四槽都填预期标准ID。CAN1/CAN2各四电机、三邮箱、延迟重试、超时、硬错误和过滤器配置均有mock。当前固件DM/BSP未覆盖。`tools/prepare_infantry_patch.py`只从评审的overlay生成补丁，不再重写overlay；`git apply --check`可查可应用性，实际接入时统一使用配套版本。

## 机构确认

平行4、平行13为启用的CAD锁姿配合，分别跨j3、j4。旋转相应关节10°会破坏其平行约束，不能只凭文件证明它们应被排除。本轮按用户明确的七个物理自由度开发，保持该差异公开，见`reports/mechanism_audit.json`。j4/j6轴线相距100.5mm，未采用球形手腕解析假设。

缺失yaw电机、主动链轮传动比/方向、编码器零位、DM实际P/V/T、真实限位、转子/反射惯量、材料质量和实物TCP仍待标定。没有填造这些数据。

## 复现

WSL heavy-arm解释器：

```bash
python -B tools/build_host.py
python -B tools/run_native.py
python -B tests/numerical.py
python -B tests/dh_check.py
python -B tests/component_dynamics.py
python -B tests/seven_axis.py
python -B tests/planner_acceptance.py
python -B tests/ideal_kinematics.py --workers 3
python -B tests/ideal_kinematics.py --regression-only
python -B tools/ideal_report.py
```

路网再生成：模型参数改变后，先build_host，再`tools/generate_roadmap.py`，再build_host；路网带模型指纹。生成路网时不读取验收目标。CAD模型生成顺序见`../arm_description/README.md`。

Windows运行`tools/build_arm.py`和`tools/check_infantry_arm.py`检查M4库和overlay。`tools/summarize.py`更新当前理想报告、摘要和源码清单，`tools/optimization_report.py`为兼容报告入口，已有理想结果时同样生成理想报告；`tools/package_release.py`更新v0.5归档。host耗时不代表M4耗时，静态单函数栈不代表RTOS峰值。

原大范围力矩闭环检查保留在 `reports/大范围工作空间检查.md`、`broad_workspace.json`和CSV中，原22/32/15固定回归也保留。它们记录旧库和旧采样策略的结果。本版复用其中全部768个目标，再加入32个固定目标，形成当前ideal_kinematics.json，未删除任何旧失败目标。原闭环低速抖动、量化和质量误差问题不因理想播放通过而视为解决。
