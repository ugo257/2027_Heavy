#ifndef ARM_PLANNER_H
#define ARM_PLANNER_H
#include "arm_io.h"
#define ARM_ROADMAP_MAX_NODES 1280
#define ARM_ROADMAP_DEGREE 16
#define ARM_IK_SEEDS 257
#define ARM_IK_SOLUTIONS 8
#define ARM_ATTACH_NODES 64
#define ARM_BLOCKED_EDGES 32
#define ARM_EDGE_STEP_RAD .005f
#define ARM_PATH_STEP_RAD .001f

typedef struct {
    uint16_t count,degree;
    uint32_t model_tag;
    float edge_step_rad;
    float q[ARM_ROADMAP_MAX_NODES][ARM_N];
    ArmPose pose[ARM_ROADMAP_MAX_NODES];
    uint16_t neighbor[ARM_ROADMAP_MAX_NODES][ARM_ROADMAP_DEGREE];
} ArmRoadmap;
const ArmRoadmap *arm_roadmap_default(void);
uint32_t arm_planner_model_tag(const ArmModel *model);

typedef struct {
    float q[ARM_IK_SOLUTIONS][ARM_N],score[ARM_IK_SOLUTIONS];
    uint16_t count,attempts,local_failures,budget_failures,rejected_constraints;
} ArmIKSolutions;

typedef struct {
    ArmIKTask ik;
    ArmIKSolutions solutions;
    ArmPose target;
    float start[ARM_N];
    uint16_t seed[ARM_IK_SEEDS],seed_count,seed_cursor;
    uint32_t work_used,work_limit;
    float nearest_score[128];
    uint16_t scan;
    uint8_t phase;
    ArmResult result;
} ArmIKSearch;
/* Deterministic library seeds plus current state; max_iters applies per seed. */
ArmResult arm_ik_search_begin(const ArmModel *m,const ArmRoadmap *roadmap,const float current[ARM_N],const ArmPose *target,uint32_t max_work,ArmIKSearch *search);
ArmResult arm_ik_search_step(const ArmModel *m,const ArmRoadmap *roadmap,ArmIKSearch *search,uint16_t work,ArmWorkspace *w);
ArmResult arm_configuration_check(const ArmModel *m,const float q[ARM_N],float margin,ArmWorkspace *w);
ArmResult arm_edge_check(const ArmModel *m,const float from[ARM_N],const float to[ARM_N],float step_rad,ArmWorkspace *w);

typedef struct {
    float distance[ARM_ROADMAP_MAX_NODES],to_goal[ARM_ROADMAP_MAX_NODES];
    uint16_t parent[ARM_ROADMAP_MAX_NODES];
    uint8_t closed[ARM_ROADMAP_MAX_NODES],goal_owner[ARM_ROADMAP_MAX_NODES];
    ArmIKSearch search;
    float edge_from[ARM_N],edge_to[ARM_N],ratio;
    ArmPose target;
    ArmPose begin_pose;
    uint16_t attach_start[ARM_ATTACH_NODES],attach_goal[ARM_IK_SOLUTIONS][ARM_ATTACH_NODES];
    float attach_start_cost[ARM_ATTACH_NODES],attach_goal_cost[ARM_IK_SOLUTIONS][ARM_ATTACH_NODES];
    uint16_t route_node[ARM_MAX_KNOTS],blocked[ARM_BLOCKED_EDGES][2];
    uint16_t blocked_count,geometry_count;
    uint8_t direct_candidate,attachments_ready;
    uint32_t used,limit,edge_checks,rejected_edges;
    uint16_t phase,cursor,solution,current,neighbor,edge_sample,edge_count,segment,sample,retime_pass;
    uint16_t best_node,best_solution;
    float best_cost;
    uint8_t edge_active,edge_kind,path_found,trajectory_feasible,ik_success,explicit_goal;
    ArmResult result,last_rejection;
    /* Non-owning pointers. Model/map/roadmap immutable for the whole request. */
    const ArmRoadmap *roadmap;
    const ArmMotorMap *mapping;
    ArmPlan *plan;
} ArmPlanner;
/* Jobs are caller-owned static storage, <32 KB; no heap, no recursive search.
 * step(work) performs at most work expensive LM/edge/dynamics sample units.
 * A unit is bounded arithmetic, not a measured MCU microsecond guarantee. */
ArmResult arm_planner_begin(const ArmModel *m,const ArmRoadmap *roadmap,const ArmMotorMap *mapping,const float current[ARM_N],const ArmPose *target,uint32_t max_work,ArmPlan *plan,ArmPlanner *job);
ArmResult arm_planner_configuration_begin(const ArmModel *m,const ArmRoadmap *roadmap,const ArmMotorMap *mapping,const float current[ARM_N],const float goal[ARM_N],uint32_t max_work,ArmPlan *plan,ArmPlanner *job);
ArmResult arm_planner_line_begin(const ArmModel *m,const ArmRoadmap *roadmap,const ArmMotorMap *mapping,const float current[ARM_N],const ArmPose *target,uint32_t max_work,ArmPlan *plan,ArmPlanner *job);
ArmResult arm_planner_step(const ArmModel *m,ArmPlanner *job,uint16_t work,ArmWorkspace *w);
void arm_planner_cancel(ArmPlanner *job);
uint32_t arm_planner_size(void);
typedef struct {
    uint32_t work_used,edge_checks,rejected_edges,phase;
    uint32_t ik_solutions,ik_success,path_found,trajectory_feasible;
} ArmPlannerStats;
void arm_planner_stats(const ArmPlanner *job,ArmPlannerStats *stats);
#endif
