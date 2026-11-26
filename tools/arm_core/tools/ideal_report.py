"""Current ideal-kinematics acceptance; keep earlier torque runs as history."""
from pathlib import Path
import collections,csv,hashlib,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
LABELS={'from_zero':'零位到分散位姿','cross_region':'跨区域运动','fixed_32':'原固定32目标',
        'fixed_CAD_zero_orientation':'相同位置、固定CAD零位朝向'}
ORDER=['from_zero','cross_region','fixed_32','fixed_CAD_zero_orientation']

def main():
    get=lambda p:json.loads((ROOT/'reports'/p).read_text(encoding='utf-8'))
    r=get('ideal_kinematics.json');assert r['complete'] and len(r['cases'])==r['requested']
    for p,h in r['input_sha256'].items():assert hashlib.sha256((ROOT/p).read_bytes()).hexdigest()==h,p
    broad=get('broad_workspace.json');survey=broad['survey'];road=get('roadmap.json')
    known=get('planner_only.json');sizes=get('arm_build.json')['target_static_sizes']
    cases=r['cases'];good=[c for c in cases if c.get('ideal',{}).get('passed')]
    failed=[c for c in cases if not c.get('ideal',{}).get('passed')]
    regression=json.loads((ROOT/'tests/data/geometry_v04_failures.json').read_text())
    ids={c['id'] for c in regression['cases']};reg=[c for c in cases if c['id'] in ids]
    assert len(reg)==5 and all(c.get('ideal',{}).get('passed') for c in reg)
    witness=get('fixed_orientation_witness.json');witness_by_id={c['case']:c for c in witness['cases']}
    actual_ik_failures=[c for c in failed if c['result']=='LOCAL_IK_FAILED']
    witness_counts=dict(collections.Counter(witness_by_id[c['id']]['status'] for c in actual_ik_failures))
    errors={
        'final_position_m':max(c['ideal']['final_position_error_m'] for c in good),
        'final_orientation_rad':max(c['ideal']['final_orientation_error_rad'] for c in good),
        'C_MuJoCo_FK_position_m':max(c['ideal']['max_C_MuJoCo_FK_position_error_m'] for c in good),
        'C_MuJoCo_rotation_matrix':max(c['ideal']['max_C_MuJoCo_rotation_matrix_error'] for c in good)}
    counts=r['groups'];geometry_checks=sum(c['ideal']['geometry_checks'] for c in good)
    fk_checks=sum(c['ideal']['MuJoCo_FK_samples'] for c in good)
    lines=['# 理想运动学与目标位姿检查（v0.5，2026-11-25）','',
        '当前重点是：假定关节精确执行同一份C核心给出的q(t)，检查TCP能否到达指定位置和姿态，以及整条路径是否满足当前模型约束。MuJoCo只做前向运动学显示与独立几何核对；不调用mj_step，不进行力矩闭环，不经过DM反馈量化。',
        '', '控制器和参数本轮冻结。原application、根CMake、CAD及FK/J/动力学数学未改；早期闭环失败保留在原报告中，当前理想结果不能代替电机控制验收。',
        '', '## 分层结果','',
        '| 测试组 | 目标 | 合格IK | 路径找到 | 轨迹就绪 | 理想到位 |',
        '|---|---:|---:|---:|---:|---:|']
    for group in ORDER:
        c=counts[group];lines.append(f"| {LABELS[group]} | {c['targets']} | {c['IK_success']} | {c['path_found']} | {c['trajectory_ready']} | {c['ideal_passed']} |")
    lines+=['',f"原22个已知有解目标单独复测：{known['counts']['known_IK_success']}/22得到合格逆解。该组不并入800条路径统计。",
        '',f"成功轨迹最大末端误差：位置{errors['final_position_m']*1000:.6f}mm、姿态{np.rad2deg(errors['final_orientation_rad']):.6f}°。沿途C/MuJoCo FK最大位置差{errors['C_MuJoCo_FK_position_m']:.3g}m、旋转矩阵元素差{errors['C_MuJoCo_rotation_matrix']:.3g}。",
        '', '固定朝向组把已知可达位置的朝向替换为CAD零位朝向，未预先证明完整位姿可达。64个局部IK失败均保留；追加原位置构型与全部1280个路网构型、每种最多1000次迭代的离线诊断仍未找到合格解。这不能证明全局不可达。部分目标找到数学位姿解后被碰撞约束拒绝，详见fixed_orientation_witness.json。该诊断还保留2个旧预算用例的可达解证据，它们在本版已正常规划通过。',
        '', '## 本次修正','',
        f"- 离线路网仍为{road['nodes']}节点，边加密到每轴最大0.005rad后保留{road['edges']}条无向边，单个连通分量。独立Sobol样本生成，没有插入验收目标的已知解。",
        '- 起点及每个候选逆解在2.5rad关节距离内选最近64个连接节点。已检查的连接边按请求缓存；路径重搜只排除本次发现的不合格连接，不重复采样全部连接。',
        '- 选中路径先按每轴最大0.001rad检查。失败后尝试下一合格逆解或屏蔽该边重新搜索，不直接把一个候选路径失败当成目标不可达。',
        '- 时间参数化按每段至少128个、且五次时间律最大单步关节变化不超过约0.001rad的密度再次检查。每个路网节点速度和加速度归零，保持原几何边；未做会切角的空间圆滑。',
        '- 仍用原关节速度/加速度和85%暂定预测关节力矩包络安排时间；本理想批次未启用电机映射，实际DM P/V/T不在本次验收范围。',
        '- 默认总预算仍为500000工作单元。旧5个几何问题全部通过；加密采样一度造成的5个预算耗尽用例，经连接缓存优化后全部通过，没有放宽精度、限位或碰撞余量。',
        '', '| 原几何问题 | 当前结果 | 轨迹节点 | 工作单元 |','|---|---|---:|---:|']
    for c in sorted(reg,key=lambda x:x['id']):lines.append(f"| {c['id']} | 通过独立加密检查 | {c['knots']} | {c['planner_stats']['work_used']} |")
    old=get('ideal_sampling_budget_baseline.json');new_by_id={c['id']:c for c in cases}
    lines+=['','| 原预算问题 | 缓存后结果 | 工作单元 |','|---|---|---:|']
    for c in old['budget_cases']:
        now=new_by_id[c['id']];lines.append(f"| {c['id']} | {now['result']} | {now['planner_stats']['work_used']} |")
    lines+=['','## 覆盖范围与独立复核','',
        f"沿用之前独立Sobol的{survey['sample_count']}个构型筛查结果（{survey['survey_counts']}），固定原512个分散位姿、128个跨区域目标、128个朝向探测目标，再加原32个固定目标。没有按本轮通过结果重新筛点。512点中384个内部点、128个关节外侧5%边界点。选点时的旧路网连接筛查为0.02rad；本轮所有成功实际路径用更细网格独立复核。",
        '', f"512点XYZ范围m：下界{survey['selected_tcp_bounds_m'][0]}，上界{survey['selected_tcp_bounds_m'][1]}。这是样本包围盒，不表示盒内每个位置、每种朝向都可达。",
        '', f"独立几何复查每段至少1024个分区、每轴最大0.0005rad；合计{geometry_checks}个构型检查。每段另取257个非均匀时间点，合计{fk_checks}次C/MuJoCo FK对照、参考速度/加速度与接触检查。最终位置要求<0.03mm、姿态<0.0003rad，末端参考速度/加速度归零。所有成功轨迹通过，未出现隐藏的1mm代理余量违反。",
        '', '有限采样不是连续碰撞证明；碰撞基于现有OBB代理与选定碰撞对，不含完整车体、线缆、夹持接触或实物误差。当前参考零位仍为11.25 CAD保存姿态，未当作编码器零位。',
        '', '![工作空间与理想结果](ideal_workspace.png)',
        '', '## 未通过目标（全部保留）','',
        '| 编号 | 阶段/返回 | 离线诊断 |','|---|---|---|']
    for c in failed:
        diag=witness_by_id.get(c['id'],{});lines.append(f"| {c['id']} | {c['result']} / {c.get('ideal',{}).get('phase','IK')} | {diag.get('status','未做额外诊断')} |")
    lines+=['','## 查看与复现','',
        '双击arm_core中的 `查看理想运动学.bat`。蓝线是参考TCP路径，橙色球及RGB坐标轴是目标位置/朝向，绿色球是当前TCP。末端运动完保持最终姿态，窗口关闭退出。',
        '', 'WSL heavy-arm环境中：','', '```bash',
        'python -B sim/ideal.py --case 2',
        'python -B sim/ideal.py --broad-id zero_222',
        'python -B sim/ideal.py --target X Y Z QW QX QY QZ',
        'python -B tests/ideal_kinematics.py --workers 3',
        'python -B tests/ideal_kinematics.py --regression-only',
        'python -B tools/ideal_report.py','```','',
        '--case编号0…31。自定义目标以基座为参考、m与wxyz为单位约定。--speed只改变播放倍速；--line明确要求TCP直线，失败不会静默改成绕障曲线。',
        '', '全部800个目标、起点、候选结果、路径节点、分段时间与误差见ideal_kinematics.json；表格索引见ideal_kinematics_cases.csv。ideal_sampling_budget_baseline.json和ideal_budget_diagnostic.json保留中间预算失败与更大预算诊断证据。',
        '', '## 编译与尚待确认','',
        f"Cortex-M4编译：ArmPlanner={sizes['planner']}字节，ArmRoadmap={sizes['roadmap']}字节，分别低于32KB/128KB预算。工作区、模型、计划和栈另计。ASan/UBSan及接口mock、300组Pinocchio数值对照、100组DH、100组逐零件动力学/2048组碰撞核对通过；配套overlay按真实固件头文件编译通过。未进行整固件链接或板端耗时测量。",
        '', '机构平行4/平行13的实物意义、yaw传动比/方向、编码器零位、真实机械限位、DM P/V/T、缺失电机/反射惯量和实物TCP仍待确认。控制器真实低速抖动、量化与负载误差问题保留后续处理。现阶段可确认的是当前模型与这些样本上的理想运动学和路径结果。']
    (ROOT/'reports/理想运动学检查.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    with (ROOT/'reports/ideal_kinematics_cases.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['case','group','stratum','x_m','y_m','z_m','qw','qx','qy','qz','result','IK_success','path_found','trajectory_ready','ideal_passed','duration_s','work_units','final_position_m','final_orientation_rad'])
        for c in cases:
            s=c.get('planner_stats',{});i=c.get('ideal',{});w.writerow([c['id'],c['group'],c['stratum'],*c['target_pose'],c['result'],s.get('ik_success',0),s.get('path_found',0),c['result']=='OK',i.get('passed',False),c.get('duration_s',''),s.get('work_used',''),i.get('final_position_error_m',''),i.get('final_orientation_error_rad','')])
    summary={'release':'v0.5-7R-ideal-kinematics','date':'2026-11-25','mode':r['mode'],'complete':True,
        'groups':counts,'known_IK_success':known['counts']['known_IK_success'],'known_IK_total':22,
        'ideal_passed':len(good),'unpassed_targets':len(failed),'unpassed_reasons':dict(collections.Counter(c['result'] for c in failed)),
        'max_errors':errors,'independent_geometry_checks':geometry_checks,'C_MuJoCo_FK_samples':fk_checks,
        'geometry_regressions_passed':len(reg),'default_budget_work_units':500000,
        'planner_RAM_bytes':sizes['planner'],'roadmap_ROM_bytes':sizes['roadmap'],'roadmap_nodes':road['nodes'],'roadmap_edges':road['edges'],
        'fixed_orientation_failure_diagnostic':witness_counts,'controller_tuning_frozen':True,
        'current_main_report':'reports/理想运动学检查.md','historical_control_reports':['reports/planner_acceptance.json','reports/broad_workspace.json','reports/controller_regression.json'],
        'continuous_collision_proven':False,'hardware_ready':False,'board_WCET_measured':False,'full_firmware_linked':False}
    (ROOT/'reports/summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    cloud=np.load(ROOT/'reports/broad_workspace_samples.npz');valid=cloud['position_m'][cloud['status']==0][::3]
    fig=plt.figure(figsize=(14,9),layout='constrained');axes=[fig.add_subplot(221,projection='3d'),fig.add_subplot(222),fig.add_subplot(223),fig.add_subplot(224)]
    ax3,xy,xz,fixed=axes;ax3.scatter(*valid.T,s=1,alpha=.05,c='#8495a1');xy.scatter(valid[:,0],valid[:,1],s=1,alpha=.05,c='#8495a1');xz.scatter(valid[:,0],valid[:,2],s=1,alpha=.05,c='#8495a1')
    for ok,color,label in [(True,'#187d5a','ideal passed'),(False,'#cd4039','not passed')]:
        pts=np.array([c['target_pose'][:3] for c in cases if c['group']=='from_zero' and bool(c.get('ideal',{}).get('passed'))==ok])
        if len(pts):
            ax3.scatter(*pts.T,s=12,c=color,label=label);xy.scatter(pts[:,0],pts[:,1],s=12,c=color,label=label);xz.scatter(pts[:,0],pts[:,2],s=12,c=color,label=label)
        pts=np.array([c['target_pose'][:3] for c in cases if c['group']=='fixed_CAD_zero_orientation' and bool(c.get('ideal',{}).get('passed'))==ok])
        if len(pts):fixed.scatter(pts[:,0],pts[:,2],s=20,c=color,label=label)
    ax3.set(xlabel='X / m',ylabel='Y / m',zlabel='Z / m',title='512 dispersed target poses');xy.set(xlabel='X / m',ylabel='Y / m',title='Top projection');xz.set(xlabel='X / m',ylabel='Z / m',title='Side projection');fixed.set(xlabel='X / m',ylabel='Z / m',title='Same positions, fixed CAD orientation')
    for ax in [xy,xz,fixed]:ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Exact C reference playback: finite model verification, no motor control',fontsize=13);fig.savefig(ROOT/'reports/ideal_workspace.png',dpi=150);plt.close(fig)
    print(json.dumps(summary,indent=2))

if __name__=='__main__':main()
