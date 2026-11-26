# 11.25 重装机械臂模型（七轴）

源装配：`D:\2027_Heavy\27sw_11.25\27重装机械臂11.25\11.25-整车-27重装-机械臂.SLDASM`。
本版为 v0.3-7R-20261125。原 SW 只读检查，未保存或修改。

模型为固定车体基座、**7 个位姿转动关节 j0…j6，另有第 8 台独立夹爪电机**。夹爪开度固定在保存姿态。大 yaw 电机未装入 CAD，输出轴可由轴承、内圈夹持件及从动链轮配合确定；没有补造缺失电机的质量或惯量。

## 查看和开发入口

- 双击 `查看机械臂.bat`：Windows MuJoCo 静态预览，可旋转和缩放。
- 双击 `运行Pinocchio示例.bat`：打印 TCP 位姿、6×7 雅可比、7×7 质量矩阵和七维重力力矩。
- 当前理想运动学播放：双击 `../arm_core/查看理想运动学.bat`，关节直接执行同一C核心的参考轨迹。
- 原力矩闭环入口：`../arm_core/查看C核心仿真.bat`，留作后续控制开发。
- 算法和当前结论见 `../arm_core/README.md`、`../arm_core/reports/理想运动学检查.md`；v0.4闭环报告保留历史。

当前解释器：Windows `C:\Users\zhou_\miniconda3\python.exe`；WSL Ubuntu-24.04 `/home/ugo/.venvs/heavy-arm/bin/python`。已验证 MuJoCo 3.7.0、Pinocchio 4.1.0。

## 文件用途

| 文件 | 内容 |
|---|---|
| `heavy_arm.urdf` | 七轴结构、完整惯性张量、TCP 与显示网格引用 |
| `heavy_arm.xml` | 七个 gear=1 力矩执行器的基础 MJCF |
| `meshes/` | 固定基座加七个运动刚体，共八个 STL |
| `model_definition.json` | 零件归属、轴证据、TCP、地面和明确模型近似 |
| `model_config.json` | 导出的轴、连杆惯量、零件属性和质量核对结果 |
| `components.csv` | 143 个有效 CAD 组件到刚体的对应表 |
| `tools/cad_reference/assembly_mates.json` | 新 SW 原生配合与当前重算质量属性快照 |
| `tools/cad_reference/source_manifest.json` | 此次 CAD 输入的 SHA256 |
| `validation_both.json` | MuJoCo/Pinocchio 一致性检查 |
| `validation_sw_mates.json` | 配合几何代入检查，保留未检查项 |

移动目录时保持网格相对路径。旧 v0.1/v0.2 归档对应旧装配，不可混用。

## 坐标、关节和接口

长度 m、角度 rad、速度 rad/s、质量 kg、惯量 kg·m²、关节输出力矩 N·m。`base_link` 是 11.25 CAD 主装配坐标系，+Z 向上。**q=0 是新 CAD 保存姿态，与旧版本不相同，也不是实物编码器零位。**

| 数组索引 / 关节 | 运动 | 电机型号（用户选型） |
|---|---|---|
| 0 / joint_0 | 大 yaw | DM4340，CAD 缺失 |
| 1 / joint_1 | 大 pitch | DM6248P |
| 2 / joint_2 | 中 pitch | DM4340 |
| 3 / joint_3 | 大 roll | DM4310 |
| 4 / joint_4 | 小 pitch | DM4310 |
| 5 / joint_5 | 小 yaw | DM6220 |
| 6 / joint_6 | 小 roll | DM3507 |
| 独立 | 夹爪开合 | DM3507，本模型锁定开度 |

大 yaw 是通过 `[0.05,-0.05,-0.0105] m`、方向 `[0,0,1]` 的**从动链轮轴**。证据为同心274…277。缺失电机轴不一定与其同轴；主动齿数、方向和传动比仍需填入 C 包的电机映射 A。

`tcp` 是两相向主夹持面的面积中心中点。11.25 网格复核每侧约 402 mm²；相对 `tool_mount` 沿 +Z 平移 86.526865671642 mm，绕 +Z 转 90°。固定变换已写入 URDF，不能重复补偿。实物工具中心仍需校准。

MuJoCo `qpos/qvel/ctrl` 均为上表七维；`ctrl` 直接是关节输出端力矩。Pinocchio 的 URDF continuous 关节采用 cos/sin 配置，因此 **nq=14、nv=7**。`demo_pinocchio.configuration()` 或 `pin.integrate(model,pin.neutral(model),angles)` 将七个角转换为配置。URDF continuous 仅表示限位待确认，不表示实机可无限旋转。

## CAD 质量与验证边界

145 个顶层组件中 143 个有效，旧调试架两组件被抑制。当前 SW 重算质量 **4.742232181462895 kg**；导出组件和为 4.742232181462896 kg。总质心误差约 2.25e-16 m。组件聚合惯量与 SW 整装张量最大差 **1.19848e-6 kg·m²**，两组数据及残差均保留，没有强行缩放匹配。

显示网格每刚体最多约 10 万三角面，以满足 MuJoCo STL 加载限制；质量/惯量始终来自 SW 属性，不由简化网格体积计算。

375 项可解析配合在 78 组姿态的几何代入检查通过；这不等于 SW 原生求解器多姿态验收。50 组轴线/URDF/MJCF 位姿、雅可比、质量矩阵、重力项对照及 1000 步重力补偿检查通过。

电机内部转子、轴承内外圈、远置同步带轮自转及反射惯量没有独立建模；yaw 轴承整体归固定侧。材料/质量覆盖与实物的一致性待核实。缺失 yaw 电机、主动链轮/链条的碰撞和动力学贡献未包含。额外抓取负载未包含。

基础 MJCF 关闭碰撞，供模型对照。`arm_core/sim/scene.xml` 才启用共用的 21 个主要结构 OBB、181 对自碰撞代理及地面，3 对参考姿态支承包络重叠明确排除。它不覆盖完整零件、线缆或夹持接触。

## 重建

CAD 默认目录为 `<workspace>/27sw_11.25/27重装机械臂11.25`，也可设置 `HEAVY_ARM_CAD_DIR`。仅运行已有模型不需要 CAD。

同一 CAD 版本的生成顺序：

```text
arm_description/tools/export_arm.py
arm_description/tools/make_mujoco.py
arm_description/tools/validate_sw_mates.py
arm_core/tools/generate_model.py
arm_core/tools/build_host.py
```

导出依赖见 `requirements.txt`。若再次更换 CAD，先运行 Windows `tools/capture_sw_mates.py` 重新读取属性，并复核 `model_definition.json` 的轴、归属和 source_sha256，再更新源文件 manifest、生成和验证。不能把本次质量快照套到下一版 CAD。
