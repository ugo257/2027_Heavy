"""Compatibility report entry; retain the v0.4 control report as history."""
from pathlib import Path
import json,hashlib
ROOT=Path(__file__).resolve().parents[1]
def legacy_main():
    get=lambda name:json.loads((ROOT/'reports'/name).read_text(encoding='utf-8'))
    p=get('planner_acceptance.json');control=get('controller_regression.json');road=get('roadmap.json');audit=get('mechanism_audit.json')
    counts=p['counts'];failed=[x for x in p['from_zero'] if not x.get('closed_loop',{}).get('passed',False)];sizes=get('arm_build.json')['target_static_sizes']
    lines=['# 七轴机械臂优化验收（v0.4）','',
      '本轮已实施优化。原SW、application、根CMake和现有固件DM/BSP文件保持原样；所有驱动更改位于配套overlay及补丁。','',
      '## 机构边界','',
      '- 已复核原生捕获：平行4、平行13都启用且原生错误码0。分别让j3、j4转10°时，其平行面法向偏离10°，因此它们确实会锁住模型中的相应转动。',
      '- CAD不能说明这两项锁姿是否只是装配定位；本轮按用户明确的七个物理自由度开发，并保留机构确认事项，未将排除描述成已经证明合理。',
      f"- j4与j6轴线最短距离{audit['joint4_joint6_axis_distance_m']*1000:.3f}mm，不满足球形手腕假设；未套用该解析逆解。",
      '- 缺失yaw电机/主动链传动、零位、DM P/V/T、真实限位、转子反射惯量仍待确认；hardware_calibrated=false。','',
      '## 已实施','',
      '1. 有界LM：7×7正定子问题，64轮上限的坐标求解；关节、规划余量和信赖域边界在步骤内部处理。实际末端误差下降才接受更新，精度仍为3e-5m和3e-4rad。',
      '2. 初值库：128个最近任务位姿＋最多128个确定性分散构型＋当前构型；每个初值最多240次LM迭代，最多保留8个不同合格解。位姿精度是第一条件，关节距离和限位余量仅对合格解排序。',
      f"3. 离线路网：{road['nodes']}节点、{road['edges']}无向边、每节点最多16邻居，整个路网连通。来自确定性Sobol采样，没有把验收目标的已知关节解注入路网。",
      '4. 在线先按候选顺序查直接边，失败后给起点/多个目标接入路网，用Dijkstra联合选择目标和路径。所有在线边重新按每轴最大0.02rad步长检查限位、代理碰撞、奇异性和静态力矩。',
      '5. 独立时间参数化：路网每条边用五次时间律，节点处速度/加速度为0，避免空间圆滑引入未验证的切角；逐段动力学、速度/加速度和电机映射检查后整体延时。保留15%预测力矩余量，非时间最优，途经节点会停一下。',
      '6. TCP直线有独立增量规划入口，33个近种子节点并验证插值误差，不把失败的直线静默改成绕障路径。',
      '7. 闭环增加按协议分辨率传播到关节的半LSB位置死区、仅保持时启用的受限积分补偿及饱和防积分累积；j5仿真Kd为0.16。保留原始速度反馈和原到位速度阈值，未靠放宽判定通过。',
      '8. NaN轨迹在采样、启动、运行期拒绝并失能输出；application适配新增增量规划、指定七关节目标和检查过的受控停止；停止路径检查电机侧P/V/T。',
      '9. DM发送区分邮箱忙、硬错误，轮转重试最新命令；持续忙3ms锁存故障。BSP过滤器清零初始化并填写全部四个16位ID槽。拥堵/超时/硬错误、CAN1/CAN2和过滤器均有mock。','',
      '## 分层结果','',
      '| 阶段 | 结果 |','|---|---|',
      f"| 原22个已知有解目标，约束IK | {counts['known_IK_success']}/22 |",
      f"| 零位到32个分散TCP目标，IK | {counts['zero_target_IK_success']}/32 |",
      f"| 找到几何路径 | {counts['path_found']}/32 |",
      f"| 时间参数化及电机侧检查可执行 | {counts['trajectory_executable']}/32 |",
      f"| MuJoCo实际C闭环到位并保持1s | {counts['closed_loop_passed']}/32 |",
      f"| 原15个闭环失败用例固定回归 | {control['counts']} |",'',
      '旧132例的71通过/46拒绝/15到位失败保留在reports/workspace.json；本表是单独的固定验收集，不能把两组数相加当作同一成功率。原32例零位出发只有零位到零位通过，本轮包含真实远距离运动。','',
      '## 仍未通过的远距离闭环用例','',
      '| 目标编号（零起始） | 位置mm | 姿态deg | 末2s真实速度峰值 | 反馈速度峰值 | 原因 |','|---|---|---|---|---|---|']
    for x in failed:
        c=x.get('closed_loop',{});lines.append(f"| {x['case']} | {c.get('position_mm','-')} | {c.get('orientation_deg','-')} | {max(c.get('true_speed_peak_last_2s',[0])):.6f} | {max(c.get('decoded_speed_peak_last_2s',[0])):.6f} | {c.get('reason',x['result'])} |")
    lines+=['',
      '失败没有删除。即使最终瞬间速度和TCP误差很小，只要未连续满足SETTLED及真实MuJoCo速度条件，仍判失败。当前仍有部分构型的真实低速抖动/量化判定问题；原15例全通过不等于新32例全通过。',
      '本轮余下4例中，编号9的末2s真实速度峰值低于0.03rad/s，反馈量化峰值却超过该值；其余3例还存在真实瞬时超速。两类问题分别记录，未合并为一个已解决问题。新32例每1ms检查真实仿真速度，原15例保持原测试的10ms检查节奏。',
      '逐例目标、已选关节路径、分段时间、拒绝边计数、迭代预算和最终状态见planner_acceptance.json。controller_regression.json保留原15例全部状态。','',
      '## 预算和接口','',
      f"- M4编译得到ArmPlanner={sizes['planner']}字节，ArmRoadmap={sizes['roadmap']}字节，均有编译期预算断言；电脑端规划对象={p['planner_RAM_bytes']}字节。工作区{sizes['workspace']}、单个计划{sizes['plan']}、控制器{sizes['controller']}、模型{sizes['model']}字节。栈须单独计入固件RAM并上板测量。",
      '- arm_planner_step(model,job,work,workspace)的work是有界LM/位姿扫描/边样本/动力学样本工作单元数量，不是微秒。单次LM内最多64轮坐标求解，Dijkstra节点扫描上限1280。',
      '- 默认总预算500000工作单元，硬件耗时未测；较低优先级任务调用step并让出，控制任务持续独立运行。',
      '- 所有对象由调用者静态持有；模型、映射和路网在一个请求内不变。路网带模型指纹，模型约束修改必须重新生成。',
      '- IN_PROGRESS、BUDGET_EXHAUSTED、LOCAL_IK_FAILED、ROADMAP_DISCONNECTED、LIMIT、COLLISION、CAPACITY、MODEL_MISMATCH分开返回；局部失败或路网未连通都不是全局不可达证明。',
      '- q=A*(phi-phi0)，tau_DM=A^T*tau_joint。phi是DM减速电机输出轴；MIT Kp/Kd=0，没有重复除内部减速比。','',
      '## 回归与实物界限','',
      '- 300组C/Pinocchio数学对照、100组DH、100组逐零件动力学、2048组碰撞对照、±0.5rad纯yaw及附近10例闭环均保留并复测。',
      '- ASan/UBSan、NaN、增量预算、模型指纹、application流程、停止映射、CAN邮箱和过滤器测试通过；Cortex-M4 hard-float核心与真实工程头文件的DM/BSP/application overlay编译通过。',
      '- 未做整固件链接、C板DWT最坏耗时、RTOS栈高水位、真实CAN排队/ACK、实物控制和载荷验收。',
      '- 代理碰撞和离散采样不能保证连续全表面、线缆或接触安全；模型材料、缺失电机及惯量仍要机械核实。','',
      '## 查看与复现','',
      '- sim/viewer.py --case 2：查看已通过的远距离运动；--case编号对应planner_acceptance.json。',
      '- tests/planner_acceptance.py --simulate：22目标IK和32目标路径/闭环；tests/controller_regression.py：原15例；tools/run_native.py：核心及驱动回归。',
      '- 源码/接口详见include/arm_planner.h和README.md。']
    broad_path=ROOT/'reports/broad_workspace_summary.json'
    broad=json.loads(broad_path.read_text()) if broad_path.exists() else None
    if broad and broad.get('complete'):
        lines+=['','## 后续大范围独立检查','',
          '已另用131072组构型筛查、512个位姿目标、128次跨区域运动和128个固定姿态探测扩大验证。下表与前面的22/32/15固定回归分开统计，详细范围、图和全部失败见[大范围工作空间检查.md](大范围工作空间检查.md)。','',
          '| 测试组 | 目标 | IK | 路径 | 轨迹可执行 | 闭环执行/通过 |','|---|---|---|---|---|---|']
        for group,c in broad['groups'].items():lines.append(f"| {group} | {c['targets']} | {c['ik_success']} | {c['path_found']} | {c['trajectory_executable']} | {c['simulations_executed']}/{c['closed_loop_passed']} |")
    (ROOT/'reports/修正与工作空间检查.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    summary={'release':'v0.4-7R-planner-simulation','date':'2026-11-25','acceptance':counts,'controller_regression':control['counts'],
      'planner_RAM_bytes':sizes['planner'],'roadmap_ROM_bytes':sizes['roadmap'],'roadmap_nodes':road['nodes'],'roadmap_edges':road['edges'],'all_requested_closed_loop_cases_passed':not failed,
      'known_remaining_failures':[x['case'] for x in failed],'mechanism_locks_confirmed_for_hardware':False,'hardware_ready':False,'board_WCET_measured':False,'full_firmware_linked':False}
    if broad and broad.get('complete'):summary['broad_workspace']=broad
    (ROOT/'reports/summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
def main():
    if (ROOT/'reports/ideal_kinematics.json').exists():
        from ideal_report import main as ideal_main
        ideal_main()
    else:
        legacy_main()

if __name__=='__main__':main()
