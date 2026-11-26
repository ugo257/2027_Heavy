#include "arm_io.h"
#include "arm_internal.h"
static int valid_map(const ArmMotorMap*m){
    if(!m||!finitev(m->A,ARM_MASS_SIZE)||!finitev(m->phi0,ARM_N)||!finitev(m->wrap_period,ARM_N))return 0;
    for(int i=0;i<ARM_N;i++)if(!isfinite(m->protocol_p[i])||!isfinite(m->protocol_v[i])||!isfinite(m->protocol_t[i])||m->protocol_p[i]<=0||m->protocol_v[i]<=0||m->protocol_t[i]<=0||m->wrap_period[i]<0)return 0;
    /* Reject singular/near-zero transmission definitions before controlling. */
    float A[ARM_MASS_SIZE],b[ARM_N];for(int i=0;i<ARM_N;i++)b[i]=1;memcpy(A,m->A,sizeof(A));return arm_solve_n(A,b,ARM_N);
}
ArmResult arm_motor_state(const ArmMotorMap*m,ArmMotorTracker*t,const float phi[ARM_N],const float v[ARM_N],ArmState*s){
    if(!m||!m->calibrated)return ARM_NOT_CALIBRATED;
    if(!t||!s||!phi||!v||!finitev(phi,ARM_N)||!finitev(v,ARM_N)||!valid_map(m))return ARM_BAD_INPUT;
    for(int i=0;i<ARM_N;i++)if(fabsf(phi[i])>m->protocol_p[i]+1e-4f||fabsf(v[i])>m->protocol_v[i]+1e-4f)return ARM_BAD_INPUT;
    for(int i=0;i<ARM_N;i++){
        if(!t->initialized[i]){t->initialized[i]=1;t->unwrapped[i]=phi[i];}
        else{float d=phi[i]-t->last[i],period=m->wrap_period[i];if(period>0)d-=period*roundf(d/period);t->unwrapped[i]+=d;}
        t->last[i]=phi[i];
    }
    for(int i=0;i<ARM_N;i++){s->q[i]=s->qd[i]=0;for(int j=0;j<ARM_N;j++){s->q[i]+=m->A[ARM_N*i+j]*(t->unwrapped[j]-m->phi0[j]);s->qd[i]+=m->A[ARM_N*i+j]*v[j];}}
    return ARM_OK;
}
ArmResult arm_motor_torque(const ArmMotorMap*m,const float t[ARM_N],float out[ARM_N]){
    if(!m||!m->calibrated)return ARM_NOT_CALIBRATED;
    if(!out||!t||!finitev(t,ARM_N)||!valid_map(m))return ARM_BAD_INPUT;
    for(int j=0;j<ARM_N;j++){out[j]=0;for(int i=0;i<ARM_N;i++)out[j]+=m->A[i*ARM_N+j]*t[i];}
    for(int j=0;j<ARM_N;j++)if(fabsf(out[j])>m->protocol_t[j]){memset(out,0,ARM_N*sizeof(float));return ARM_TORQUE_LIMIT;}
    return ARM_OK;
}
ArmResult arm_motor_reference_validate(const ArmModel*model,const ArmMotorMap*map,const ArmReference*ref,ArmWorkspace*work){
    if(!map||!map->calibrated)return ARM_NOT_CALIBRATED;
    if(!ref||!work||!finitev(ref->q,ARM_N)||!finitev(ref->qd,ARM_N)||!finitev(ref->qdd,ARM_N)||!valid_map(map))return ARM_BAD_INPUT;
    float A[ARM_MASS_SIZE],phi[ARM_N],vel[ARM_N],tau[ARM_N],motor[ARM_N];memcpy(A,map->A,sizeof(A));memcpy(phi,ref->q,sizeof(phi));
    if(!arm_solve_n(A,phi,ARM_N))return ARM_BAD_INPUT;
    memcpy(A,map->A,sizeof(A));memcpy(vel,ref->qd,sizeof(vel));if(!arm_solve_n(A,vel,ARM_N))return ARM_BAD_INPUT;
    for(int i=0;i<ARM_N;i++)if((map->wrap_period[i]==0&&fabsf(phi[i]+map->phi0[i])>map->protocol_p[i])||fabsf(vel[i])>map->protocol_v[i])return ARM_LIMIT;
    ArmResult r=arm_rnea(model,ref->q,ref->qd,ref->qdd,tau,work);if(r)return r;r=arm_motor_torque(map,tau,motor);if(r)return r;
    for(int i=0;i<ARM_N;i++)if(fabsf(motor[i])>.85f*map->protocol_t[i])return ARM_TORQUE_LIMIT;
    return ARM_OK;
}
ArmResult arm_motor_plan_validate(const ArmModel*model,const ArmMotorMap*map,const ArmPlan*plan,ArmWorkspace*work){
    if(!map||!map->calibrated)return ARM_NOT_CALIBRATED;
    if(!plan||!plan->valid||!work||arm_model_validate(model))return ARM_BAD_INPUT;
    for(int k=0;k<=256;k++){
        ArmReference ref;ArmResult r=arm_plan_sample(plan,plan->duration*k/256.0f,&ref);if(r)return r;
        r=arm_motor_reference_validate(model,map,&ref,work);if(r)return r;
    }return ARM_OK;
}
ArmResult arm_motor_stop_validate(const ArmModel*model,const ArmMotorMap*map,const ArmController*c,ArmWorkspace*w){
    if(!c||!w||arm_model_validate(model))return ARM_BAD_INPUT;
    for(int k=0;k<=128;k++){
        ArmReference ref;ArmResult r=arm_control_stop_sample(c,c->stop_T*k/128.f,&ref);if(r)return r;
        r=arm_motor_reference_validate(model,map,&ref,w);if(r)return r;
    }return ARM_OK;
}
ArmResult arm_motor_control_options(const ArmModel*m,const ArmMotorMap*map,ArmControlOptions*o){
    if(!m||!o||!valid_map(map))return ARM_BAD_INPUT;memset(o,0,sizeof(*o));
    for(int i=0;i<ARM_N;i++){
        for(int j=0;j<ARM_N;j++){o->position_resolution[i]+=fabsf(map->A[i*ARM_N+j])*2*map->protocol_p[j]/65535.f;o->velocity_resolution[i]+=fabsf(map->A[i*ARM_N+j])*2*map->protocol_v[j]/4095.f;}
        o->integral_gain[i]=.8f*m->kp[i];o->disturbance_limit[i]=.2f*m->tau_max[i];
    }return ARM_OK;
}
