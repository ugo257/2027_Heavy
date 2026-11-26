"""Readable spatial coverage and separate IK/path/trajectory/control results."""
from pathlib import Path
import collections,csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]

def state(c):
    if not c['ik_success']:return 'IK/search rejected'
    if not c['path_found']:return 'path rejected'
    if not c['trajectory_executable']:return 'trajectory rejected'
    if 'closed_loop' not in c:return 'trajectory only'
    return 'closed loop passed' if c['closed_loop']['passed'] else 'closed loop failed'

def main():
    report=json.loads((ROOT/'reports/broad_workspace.json').read_text());assert report['complete']
    survey=report['survey'];cases=report['cases'];counts=report['counts']
    nominal=[c for c in cases if 'closed_loop' in c];passed=[c for c in nominal if c['closed_loop']['passed']]
    diagnostic_path=ROOT/'reports/broad_workspace_diagnostics.json'
    diagnostic=json.loads(diagnostic_path.read_text()) if diagnostic_path.exists() else None
    failure=[c for c in cases if c['result']!='OK' or not c['trajectory_executable'] or ('closed_loop' in c and not c['closed_loop']['passed'])]
    rows=[]
    for c in cases:
        pose=c['target_pose'];closed=c.get('closed_loop',{})
        rows.append([c['id'],c['group'],c['stratum'],*pose,c['result'],c['ik_success'],c['path_found'],c['trajectory_executable'],c['simulate'],closed.get('passed',''),closed.get('phase',''),closed.get('reason',''),closed.get('position_mm',''),closed.get('orientation_deg',''),c.get('duration_s',''),c.get('dense_audit',{}).get('reason','')])
    with (ROOT/'reports/broad_workspace_cases.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(['case','group','stratum','x_m','y_m','z_m','qw','qx','qy','qz','planning_result','ik_success','path_found','trajectory_executable','simulation_requested','closed_loop_passed','failure_phase','failure_reason','final_position_mm','final_orientation_deg','trajectory_duration_s','dense_audit_reason']);writer.writerows(rows)
    labels={'from_zero':'零位出发，已知可行位姿','cross_region':'跨区域起点/目标，已知可行位姿','fixed_CAD_zero_orientation':'相同位置、固定CAD零位姿态探测'}
    lines=['# 大范围工作空间取点检查（2026-11-25）','',
      '本轮只扩大验证，没有修改模型、约束、逆解、规划器、控制器或到位阈值。结果适用于当前固定底座七轴仿真模型，不等同于实物或连续全工作空间验收。','',
      '## 范围与选点','',
      f"- 独立Sobol序列种子{survey['seed']}，共{survey['sample_count']}个七维构型，覆盖当前完整暂定关节盒。筛查结果：{survey['survey_counts']}。",
      '- 合法构型要求既有0.02rad规划限位余量、1mm碰撞代理余量、既有奇异值阈值和85%静态力矩包络；未依据最终运动是否成功反向筛选。',
      '- 从合法构型中按XYZ和旋转矩阵的距离分散选512个位姿，其中384个内部点、128个任一关节进入外侧5%范围的边界点。均以已知关节解验证能接入原1280节点、与零位连通的路网；该已知解不传给在线IK。',
      f"- 尝试路网接入候选{len(survey['attachment_candidates'])}个，其中接入失败{sum(c['roadmap_connection']<0 for c in survey['attachment_candidates'])}个；失败候选仍保留。",
      f"- 合法构型TCP各轴范围m：下界{survey['valid_tcp_bounds_m'][0]}，上界{survey['valid_tcp_bounds_m'][1]}。",
      f"- 选中512点各轴范围m：下界{survey['selected_tcp_bounds_m'][0]}，上界{survey['selected_tcp_bounds_m'][1]}。",
      f"- 合法构型占据{survey['occupied_4cm_voxels']}个4cm空间格，512个位姿落在{survey['selected_4cm_voxels']}个不同空间格。包围盒内空白不代表可达，点云投影也不构成完整可达体。",'',
      '## 分层统计','',
      '| 测试组 | 目标数 | IK得到合格解 | 路径找到 | 轨迹可执行 | 闭环实际执行 | 持续到位通过 |','|---|---|---|---|---|---|---|']
    for group in ['from_zero','cross_region','fixed_CAD_zero_orientation']:
        c=counts[group];lines.append(f"| {labels[group]} | {c['targets']} | {c['ik_success']} | {c['path_found']} | {c['trajectory_executable']} | {c['simulations_executed']} | {c['closed_loop_passed']} |")
    lines+=['',
      '零位出发512例，其中偶数编号256例预先指定做闭环；跨区域128例，其中偶数编号64例预先指定做闭环。只有可执行轨迹才启动，未启动者不计为闭环通过。固定姿态128例仅验证规划，没有闭环。本次为主动分散的覆盖测试，观察到的比例不能当作全空间成功概率。',
      '前两组目标来自合法构型，因此模型中已知有解且存在已检查的路网连接；固定姿态组把夹爪方向统一成CAD零位方向，未预先证明其姿态可达，局部IK失败不能直接当作全局不可达证明。','',
      '| 测试组/关节边界层 | 目标数 | IK通过 | 路径找到 | 轨迹通过 | 闭环执行/通过 |','|---|---|---|---|---|---|']
    for group in ['from_zero','cross_region']:
        for stratum in ['interior','boundary']:
            cc=[c for c in cases if c['group']==group and c['stratum']==stratum];execs=[c for c in cc if 'closed_loop' in c]
            lines.append(f"| {labels[group]}/{stratum} | {len(cc)} | {sum(x['ik_success'] for x in cc)} | {sum(x['path_found'] for x in cc)} | {sum(x['trajectory_executable'] for x in cc)} | {len(execs)}/{sum(x['closed_loop']['passed'] for x in execs)} |")
    lines+=['','## 失败与拒绝','']
    for group,c in counts.items():lines+=[f"- {labels[group]}规划返回：{c['planner_results']}；闭环未通过：{c['closed_loop_failures']}。"]
    dense=[c for c in cases if c.get('dense_audit',{}).get('passed') is False]
    lines+=[f"- 独立加密复查未通过{len(dense)}例。采用每个轨迹段129个时间点复查原始C约束和电机映射，不重新调时；路径阶段找到不代表加密复查必然通过。",'',
      '闭环条件保持：500Hz反馈/输出、2ms反馈延迟、实际DM报文编解码、C控制器1kHz；TCP误差≤5mm、姿态≤2°、真实各轴速度≤0.03rad/s，并要求C的SETTLED状态持续且再保持1s。每1ms检查，不放宽指标。',
      f"已执行{len(nominal)}例闭环，通过{len(passed)}例。"]
    if passed:lines+=[f"通过用例最差最终误差：位置{max(c['closed_loop']['position_mm'] for c in passed):.4f}mm、姿态{max(c['closed_loop']['orientation_deg'] for c in passed):.4f}°。"]
    if diagnostic:
        lines+=['',f"闭环失败分类：{diagnostic['closed_loop_categories']}。分类基于最后2s的真实/解码速度峰值及最终TCP误差，详细数据见broad_workspace_diagnostics.json。"]
        for entry in diagnostic['dense_collision_rejections']:
            lines+=[f"加密采样拒绝{entry['case']}：零余量C碰撞检查={entry['zero_margin_collision']}，MuJoCo负距离接触数={len(entry['mujoco_negative_contacts'])}。若二者无碰撞，表示未满足规划1mm代理余量，不能误写成实物碰撞。"]
    lines+=['',
      '全部目标、原始已知关节构型、起点、计划关节节点、分段时间、工作预算、加密复查及失败状态在broad_workspace.json；便于评审的逐例索引在broad_workspace_cases.csv。没有删除失败目标，也没有用通过率反向缩小工作空间。',
      '', '| 未通过/被拒绝的用例 | 所处阶段 | 原因 | 最终位置mm | 最终姿态deg |','|---|---|---|---|---|']
    for c in failure:
        cl=c.get('closed_loop',{});phase=cl.get('phase','dense_audit' if c.get('dense_audit',{}).get('passed') is False else 'planning')
        reason=cl.get('reason',c.get('dense_audit',{}).get('reason',c['result']))
        lines.append(f"| {c['id']} | {phase} | {reason} | {cl.get('position_mm','-')} | {cl.get('orientation_deg','-')} |")
    lines+=['','## 如何理解当前可用范围','',
      '当前区域按“现有代理模型合法且有路网连接”定义，能够用于扩大算法仿真检查；它没有包含完整车体、线缆、缺失yaw驱动、夹持接触、真实机械限位和标定误差。内部层与边界层分别统计，单点通过不是邻域或连续运动安全证明。',
      '位置相同而夹爪朝向改变后，IK和路径的结果可能不同，因此不应只给XYZ包围盒就宣称整个空间可任意到达。',
      '此次结果不能替代板端WCET、CAN实测、机构锁姿配合确认和实机调参。原来的22/32/15固定回归结果另见修正与工作空间检查.md。','',
      '复现：WSL heavy-arm环境运行 `tests/broad_workspace.py --workers 3`；中断后源模型/库/测试脚本哈希不变可加`--resume`。运行完成后执行`tools/broad_workspace_report.py`。']
    (ROOT/'reports/大范围工作空间检查.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    cloud=np.load(ROOT/'reports/broad_workspace_samples.npz');valid=cloud['position_m'][cloud['status']==0];valid=valid[::max(1,len(valid)//18000)]
    zero=[c for c in cases if c['group']=='from_zero'];colors={'IK/search rejected':'#b73b55','path rejected':'#9e3d9d','trajectory rejected':'#dc8e20','trajectory only':'#6687a3','closed loop passed':'#18815b','closed loop failed':'#e04c35'}
    fig=plt.figure(figsize=(14,9),layout='constrained');ax3=fig.add_subplot(221,projection='3d');axxy=fig.add_subplot(222);axxz=fig.add_subplot(223);axfixed=fig.add_subplot(224)
    ax3.scatter(valid[:,0],valid[:,1],valid[:,2],s=1,alpha=.06,c='#a4adb5');axxy.scatter(valid[:,0],valid[:,1],s=1,alpha=.08,c='#a4adb5');axxz.scatter(valid[:,0],valid[:,2],s=1,alpha=.08,c='#a4adb5')
    for label,color in colors.items():
        pts=np.array([c['target_pose'][:3] for c in zero if state(c)==label])
        if not len(pts):continue
        ax3.scatter(*pts.T,s=13,c=color,label=label);axxy.scatter(pts[:,0],pts[:,1],s=13,c=color,label=label);axxz.scatter(pts[:,0],pts[:,2],s=13,c=color,label=label)
    ax3.set(xlabel='X / m',ylabel='Y / m',zlabel='Z / m',title='512 dispersed poses: from CAD zero');axxy.set(xlabel='X / m',ylabel='Y / m',title='Top projection');axxz.set(xlabel='X / m',ylabel='Z / m',title='Side projection')
    for ok,color,label in [(True,'#18815b','fixed orientation: executable'),(False,'#e04c35','fixed orientation: rejected')]:
        pts=np.array([c['target_pose'][:3] for c in cases if c['group']=='fixed_CAD_zero_orientation' and c['trajectory_executable']==ok])
        if len(pts):axfixed.scatter(pts[:,0],pts[:,2],s=20,c=color,label=label)
    axfixed.set(xlabel='X / m',ylabel='Z / m',title='Same position region, fixed CAD orientation')
    for ax in [axxy,axxz,axfixed]:ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=7,loc='best')
    fig.suptitle('Independent wide workspace test: finite samples, not hardware acceptance',fontsize=13)
    fig.savefig(ROOT/'reports/broad_workspace.png',dpi=160)
    summary={'survey':survey['survey_counts'],'selected_bounds_m':survey['selected_tcp_bounds_m'],'groups':counts,'all_failures_retained':True,'complete':True}
    if diagnostic:summary['closed_loop_failure_categories']=diagnostic['closed_loop_categories']
    (ROOT/'reports/broad_workspace_summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
