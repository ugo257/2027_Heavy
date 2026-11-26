"""Python ABI adapter for the exact incremental C planner (no algorithms)."""
from arm import *
P=C.POINTER
class IKTask(C.Structure):
    _fields_=[('target',Pose),('q',VN),('lambda_',F),('radius',F),('bound_margin',F),('info',IKInfo),('limit',U16),('rejected',U16),('result',C.c_int)]
class Solutions(C.Structure):
    _fields_=[('q',VN*8),('score',F*8)]+[(n,U16) for n in ['count','attempts','local_failures','budget_failures','rejected_constraints']]
class Search(C.Structure):
    _fields_=[('ik',IKTask),('solutions',Solutions),('target',Pose),('start',VN),('seed',U16*257),('seed_count',U16),('seed_cursor',U16),('work_used',C.c_uint32),('work_limit',C.c_uint32),('nearest_score',F*128),('scan',U16),('phase',U8),('result',C.c_int)]
class Stats(C.Structure):_fields_=[(n,C.c_uint32) for n in ['work_used','edge_checks','rejected_edges','phase','ik_solutions','ik_success','path_found','trajectory_feasible']]
class Planner:
    def __init__(self,arm):
        self.arm=arm;self.lib=arm.lib
        self.lib.arm_roadmap_default.restype=C.c_void_p;self.roadmap=self.lib.arm_roadmap_default()
        self.lib.arm_planner_size.restype=C.c_uint32;size=self.lib.arm_planner_size();assert size<=32768
        self.buffer=(C.c_uint64*((size+7)//8))();self.size=size
        sig={'arm_planner_begin':[P(Model),C.c_void_p,C.c_void_p,P(F),P(Pose),C.c_uint32,P(Plan),C.c_void_p],
             'arm_planner_line_begin':[P(Model),C.c_void_p,C.c_void_p,P(F),P(Pose),C.c_uint32,P(Plan),C.c_void_p],
             'arm_planner_configuration_begin':[P(Model),C.c_void_p,C.c_void_p,P(F),P(F),C.c_uint32,P(Plan),C.c_void_p],
             'arm_planner_step':[P(Model),C.c_void_p,U16,P(Workspace)],
             'arm_ik_search_begin':[P(Model),C.c_void_p,P(F),P(Pose),C.c_uint32,P(Search)],
             'arm_ik_search_step':[P(Model),C.c_void_p,P(Search),U16,P(Workspace)]}
        for name,args in sig.items():f=getattr(self.lib,name);f.argtypes=args;f.restype=C.c_int
    def begin(self,start,target,plan,mapping=None,configuration=False,limit=500000,line=False):
        fn=self.lib.arm_planner_configuration_begin if configuration else self.lib.arm_planner_line_begin if line else self.lib.arm_planner_begin
        self.plan=plan;self.mapping=mapping
        return fn(C.byref(self.arm.model),self.roadmap,None if mapping is None else C.byref(mapping),arr(start),arr(target) if configuration else C.byref(target),limit,C.byref(plan),self.buffer)
    def step(self,budget=32):return self.lib.arm_planner_step(C.byref(self.arm.model),self.buffer,budget,C.byref(self.arm.work))
    def solve(self,start,target,plan,mapping=None,configuration=False,limit=500000,line=False):
        r=self.begin(start,target,plan,mapping,configuration,limit,line);calls=0
        while r==13:r=self.step();calls+=1
        return r,calls
    def inverse(self,start,target):
        s=Search();r=self.lib.arm_ik_search_begin(C.byref(self.arm.model),self.roadmap,arr(start),C.byref(target),20000,C.byref(s))
        while r==13:r=self.lib.arm_ik_search_step(C.byref(self.arm.model),self.roadmap,C.byref(s),32,C.byref(self.arm.work))
        return r,s
    def stats(self):
        stats=Stats();self.lib.arm_planner_stats.argtypes=[C.c_void_p,P(Stats)];self.lib.arm_planner_stats.restype=None
        self.lib.arm_planner_stats(self.buffer,C.byref(stats));return {n:getattr(stats,n) for n,_ in stats._fields_}
