"""Offline PRM from deterministic Sobol configurations, independent of tests.
All node and edge decisions use the same compiled C geometry checks as online.
No acceptance target or its known joint solution is inserted into this library.
"""
from pathlib import Path
import sys,json,ctypes as C,time,collections
import numpy as np
from scipy.stats import qmc
from scipy.spatial import cKDTree
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'python'))
from arm import *
def main():
    a=Arm();lib=a.lib;P=C.POINTER
    lib.arm_configuration_check.argtypes=[P(Model),P(F),F,P(Workspace)]
    lib.arm_edge_check.argtypes=[P(Model),P(F),P(F),F,P(Workspace)]
    lib.arm_planner_model_tag.argtypes=[P(Model)];lib.arm_planner_model_tag.restype=C.c_uint32
    lo=np.array(a.model.q_min)+a.model.planning_limit_margin+.005
    hi=np.array(a.model.q_max)-a.model.planning_limit_margin-.005
    samples=qmc.scale(qmc.Sobol(N,scramble=True,seed=20261125).random_base2(15),lo,hi)
    nodes=[np.zeros(N)];rejections=collections.Counter();start=time.monotonic()
    for q in samples:
        c=lib.arm_configuration_check(C.byref(a.model),arr(q),.001,C.byref(a.work))
        if not c:nodes.append(q)
        else:rejections[a.error(c)]+=1
        if len(nodes)==1280:break
    qs=np.asarray(nodes);tree=cKDTree(qs);adj=[set() for _ in qs];tested=0
    # Full symmetric candidate graph, bounded degree; do not assume kNN implies
    # an edge is collision-free. Sort by length for uniform short connections.
    _,indices=tree.query(qs,k=49);pairs=set()
    for i,row in enumerate(indices):
        for j in row[1:]:pairs.add((min(i,int(j)),max(i,int(j))))
    pairs=sorted(pairs,key=lambda ij:np.linalg.norm(qs[ij[0]]-qs[ij[1]]))
    for i,j in pairs:
        if len(adj[i])>=16 or len(adj[j])>=16:continue
        tested+=1
        c=lib.arm_edge_check(C.byref(a.model),arr(qs[i]),arr(qs[j]),.005,C.byref(a.work))
        if not c:adj[i].add(j);adj[j].add(i)
        if tested%2000==0:print('EDGES',tested,'accepted',sum(map(len,adj))//2,flush=True)
    seen=set();components=[]
    for n in range(len(qs)):
        if n in seen:continue
        stack=[n];seen.add(n);comp=[]
        while stack:
            x=stack.pop();comp.append(x)
            for v in adj[x]:
                if v not in seen:seen.add(v);stack.append(v)
        components.append(comp)
    def lit(v):
        if isinstance(v,(list,tuple,np.ndarray)):return '{'+','.join(lit(x) for x in v)+'}'
        s=f'{float(v):.9g}';return s+('' if '.' in s or 'e' in s else '.0')+'f'
    lines=['/* Deterministic offline PRM; regenerate when model tag changes. */','#include "arm_planner.h"',
      f'static const ArmRoadmap data={{.count={len(qs)},.degree=16,.model_tag={lib.arm_planner_model_tag(C.byref(a.model))}u,.edge_step_rad=.005f,','.q={']
    lines+=[' '+lit(q)+',' for q in qs];lines+=['},.pose={']
    for q in qs:
        p=a.fk(q);lines.append('{'+lit(list(p.p))+','+lit(list(p.quat))+'},')
    lines+=['},.neighbor={']
    for row in adj:lines.append('{'+','.join(map(str,sorted(row)+[65535]*(16-len(row))))+'},')
    lines+=['}};','const ArmRoadmap *arm_roadmap_default(void){return &data;}']
    (ROOT/'src/arm_roadmap.c').write_text('\n'.join(lines)+'\n')
    report={'nodes':len(qs),'edges':sum(map(len,adj))//2,'tested_edges':tested,'degree_max':16,'edge_step_rad':.005,
      'component_sizes':sorted(map(len,components),reverse=True),'zero_component_size':len(next(c for c in components if 0 in c)),
      'node_rejections':dict(rejections),'seed':20261125,'source':'Sobol provisional joint box; acceptance targets excluded',
      'model_tag':lib.arm_planner_model_tag(C.byref(a.model)),'elapsed_s':time.monotonic()-start}
    (ROOT/'reports/roadmap.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
if __name__=='__main__':main()
