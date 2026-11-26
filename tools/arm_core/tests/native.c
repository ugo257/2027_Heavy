#include "arm_core.h"
#include "arm_io.h"
#include "arm_planner.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static ArmModel m;static ArmWorkspace w;static ArmController c;static ArmPlan plan;
static ArmPlanner job;
int main(void){
    arm_model_default(&m);float q[ARM_N]={0},v[ARM_N]={0},tau[ARM_N];ArmPose p;ArmIKInfo info;
    assert(!arm_model_validate(&m));float old=m.tau_max[0];m.tau_max[0]=NAN;assert(arm_model_validate(&m)==ARM_BAD_INPUT);m.tau_max[0]=old;
    float old_ixz=m.inertia[0][2];m.inertia[0][2]+=.001f;assert(arm_model_validate(&m)==ARM_BAD_INPUT);m.inertia[0][2]=old_ixz;
    assert(arm_fk(&m,q,&p,&w)==ARM_OK);ArmPose invalid=p;invalid.quat[0]=NAN;
    assert(arm_ik(&m,&invalid,q,v,&info,&w)==ARM_BAD_INPUT);
    ArmPose far=p;far.p[0]=10;ArmResult failed_ik=arm_plan_joint(&m,q,&far,&plan,&w);assert(failed_ik==ARM_LOCAL_IK_FAILED||failed_ik==ARM_BUDGET_EXHAUSTED);assert(!plan.valid);
    ArmState s={.valid=1};assert(!arm_control_init(&m,&c,&s,&w));ArmOutput out;
    s.age_s=.1f;assert(arm_step(&m,&c,&s,.001f,&out,&w)==ARM_FEEDBACK_LOST);assert(!out.enable);
    s.age_s=0;assert(arm_step(&m,&c,&s,.001f,&out,&w)==ARM_FEEDBACK_LOST);
    assert(!arm_control_reset(&m,&c,&s,&w));assert(arm_step(&m,&c,&s,NAN,&out,&w)==ARM_DT_ERROR);
    assert(!arm_control_reset(&m,&c,&s,&w));
    float goalq[ARM_N]={.10f,.12f,-.1f,.08f,.1f,.12f,-.08f};ArmPose goal;assert(!arm_fk(&m,goalq,&goal,&w));
    assert(!arm_plan_joint(&m,s.q,&goal,&plan,&w));assert(!arm_control_start(&m,&c,&s,&plan));
    assert(arm_control_start(&m,&c,&s,&plan)==ARM_BUSY);
    for(int k=0;k<300;k++){assert(!arm_step(&m,&c,&s,.001f,&out,&w));memcpy(s.q,c.ref.q,ARM_N*sizeof(float));memcpy(s.qd,c.ref.qd,ARM_N*sizeof(float));}
    assert(!arm_control_stop(&m,&c,&w));
    ArmMotorMap stop_map={0};stop_map.calibrated=1;
    for(int i=0;i<ARM_N;i++){stop_map.A[i*ARM_N+i]=1;stop_map.protocol_p[i]=12.5f;stop_map.protocol_v[i]=.00001f;stop_map.protocol_t[i]=100;}
    assert(arm_motor_stop_validate(&m,&stop_map,&c,&w)==ARM_LIMIT);
    for(int i=0;i<ARM_N;i++)stop_map.protocol_v[i]=30;
    assert(arm_motor_stop_validate(&m,&stop_map,&c,&w)==ARM_OK);
    for(int k=0;k<1000&&c.mode==ARM_STOPPING;k++){assert(!arm_step(&m,&c,&s,.001f,&out,&w));memcpy(s.q,c.ref.q,ARM_N*sizeof(float));memcpy(s.qd,c.ref.qd,ARM_N*sizeof(float));}
    assert(c.mode!=ARM_STOPPING);for(int i=0;i<ARM_N;i++)assert(fabsf(c.ref.qd[i])<1e-6f);
    ArmMotorMap map={0};ArmMotorTracker tracker={0};for(int i=0;i<ARM_N;i++){map.A[ARM_N*i+i]=1;map.protocol_p[i]=12.5f;map.protocol_v[i]=30;map.protocol_t[i]=10;}
    assert(arm_motor_torque(&map,q,tau)==ARM_NOT_CALIBRATED);map.calibrated=1;map.A[0]=-2;map.A[1]=.5f;
    float phi[ARM_N]={2,1,0,0,0,0},vel[ARM_N]={.3f,.2f,0,0,0,0},jt[ARM_N]={1,2,3,4,5,6,7};
    assert(!arm_motor_state(&map,&tracker,phi,vel,&s));assert(fabsf(s.q[0]+3.5f)<1e-6f);
    assert(!arm_motor_torque(&map,jt,tau));float pm=0,pj=0;for(int i=0;i<ARM_N;i++){pm+=tau[i]*vel[i];pj+=jt[i]*s.qd[i];}assert(fabsf(pm-pj)<1e-6f);
    memset(&tracker,0,sizeof(tracker));map.A[0]=1;map.A[1]=0;map.wrap_period[0]=6.2831853f;phi[0]=3.1f;
    assert(!arm_motor_state(&map,&tracker,phi,vel,&s));assert(fabsf(s.q[0]-3.1f)<1e-6f);
    phi[0]=-3.1f;assert(!arm_motor_state(&map,&tracker,phi,vel,&s));assert(fabsf(s.q[0]-3.1831853f)<1e-5f);
    jt[0]=100;assert(arm_motor_torque(&map,jt,tau)==ARM_TORQUE_LIMIT);for(int i=0;i<ARM_N;i++)assert(tau[i]==0);
    /* A valid joint trajectory must be rejected when actuator mapping exceeds
     * its own torque envelope, before a real-time motion starts. */
    for(int i=0;i<ARM_N;i++){map.protocol_t[i]=40;map.wrap_period[i]=0;}
    assert(arm_motor_plan_validate(&m,&map,&plan,&w)==ARM_OK);
    map.protocol_t[1]=1;assert(arm_motor_plan_validate(&m,&map,&plan,&w)==ARM_TORQUE_LIMIT);
    /* A box around the tool must be detected, not waived as an adjacent pair. */
    m.obstacle_count=1;for(int i=0;i<3;i++){m.obstacles[0].center[i]=p.p[i];m.obstacles[0].half[i]=.1f;}
    assert(arm_collision(&m,q,0,&w)==ARM_COLLISION);
    arm_model_default(&m);memset(q,0,sizeof(q));memset(v,0,sizeof(v));v[0]=.4f;
    assert(!arm_plan_configuration(&m,q,v,&plan,&w));ArmReference end;
    assert(!arm_plan_sample(&plan,plan.duration,&end));
    for(int i=0;i<ARM_N;i++)assert(fabsf(end.q[i]-v[i])<1e-6f&&fabsf(end.qd[i])<1e-6f&&fabsf(end.qdd[i])<1e-6f);
    ArmState zero_state={.valid=1};assert(!arm_control_reset(&m,&c,&zero_state,&w));
    plan.knots[1][6]=NAN;assert(arm_plan_sample(&plan,.1f,&end)==ARM_BAD_INPUT);
    assert(arm_control_start(&m,&c,&zero_state,&plan)==ARM_BAD_INPUT);
    assert(!arm_plan_configuration(&m,q,v,&plan,&w));assert(!arm_control_start(&m,&c,&zero_state,&plan));
    plan.knots[1][6]=NAN;assert(arm_step(&m,&c,&zero_state,.001f,&out,&w)==ARM_BAD_INPUT);assert(!out.enable);
    for(int i=0;i<ARM_N;i++)assert(isfinite(out.tau[i])&&out.tau[i]==0);
    assert(sizeof(job)<=32768&&sizeof(ArmRoadmap)<=131072);
    arm_model_default(&m);memset(q,0,sizeof(q));assert(!arm_fk(&m,q,&p,&w));
    assert(arm_planner_begin(&m,arm_roadmap_default(),NULL,q,&p,1,&plan,&job)==ARM_IN_PROGRESS);
    assert(arm_planner_step(&m,&job,1,&w)==ARM_IN_PROGRESS);assert(job.used==1);
    assert(arm_planner_step(&m,&job,1,&w)==ARM_BUDGET_EXHAUSTED);assert(!plan.valid);
    m.q_max[0]-=.01f;assert(arm_planner_begin(&m,arm_roadmap_default(),NULL,q,&p,100,&plan,&job)==ARM_MODEL_MISMATCH);
    arm_model_default(&m);assert(!arm_fk(&m,goalq,&goal,&w));
    assert(arm_planner_line_begin(&m,arm_roadmap_default(),NULL,q,&goal,20000,&plan,&job)==ARM_IN_PROGRESS);
    ArmResult line=ARM_IN_PROGRESS;while(line==ARM_IN_PROGRESS)line=arm_planner_step(&m,&job,4,&w);assert(line==ARM_OK&&plan.type==ARM_TCP_LINE);
    q[0]=1.49f;assert(arm_planner_begin(&m,arm_roadmap_default(),NULL,q,&goal,20000,&plan,&job)==ARM_IN_PROGRESS);
    assert(arm_planner_step(&m,&job,1,&w)==ARM_LIMIT);q[0]=0;
    float near_limit[ARM_N]={1.49f};assert(arm_planner_configuration_begin(&m,arm_roadmap_default(),NULL,q,near_limit,20000,&plan,&job)==ARM_IN_PROGRESS);
    assert(arm_planner_step(&m,&job,1,&w)==ARM_IN_PROGRESS);assert(arm_planner_step(&m,&job,1,&w)==ARM_LIMIT);
    printf("native tests PASS; model=%zu workspace=%zu plan=%zu controller=%zu bytes\n",sizeof(m),sizeof(w),sizeof(plan),sizeof(c));return 0;
}
