#include "arm_internal.h"
int arm_kin(const ArmModel*m,const float*q,ArmWorkspace*w){
    if(!m||!q||!w||!finitev(q,ARM_N))return 0;
    const float eye[9]={1,0,0,0,1,0,0,0,1},zero[3]={0};
    for(int i=0;i<ARM_N;i++){
        const float *Rp=i?w->R[i-1]:eye,*pp=i?w->p[i-1]:zero;float r[3],rot[9];
        mv3(Rp,m->offset[i],r);mv3(Rp,m->axis[i],w->z[i]);for(int k=0;k<3;k++)w->p[i][k]=pp[k]+r[k];
        arm_rot(m->axis[i],q[i],rot);mm3(Rp,rot,w->R[i]);mv3(w->R[i],m->com[i],r);
        for(int k=0;k<3;k++)w->pc[i][k]=w->p[i][k]+r[k];
    }return 1;
}
void arm_tcp(const ArmModel*m,const ArmWorkspace*w,float p[3],float R[9]){
    mv3(w->R[ARM_N-1],m->tcp_p,p);for(int k=0;k<3;k++)p[k]+=w->p[ARM_N-1][k];mm3(w->R[ARM_N-1],m->tcp_R,R);
}
void arm_jac(const ArmModel*m,ArmWorkspace*w,float J[ARM_JAC_SIZE]){
    float p[3],R[9];arm_tcp(m,w,p,R);
    for(int i=0;i<ARM_N;i++){float r[3],v[3];for(int k=0;k<3;k++)r[k]=p[k]-w->p[i][k];cross3(w->z[i],r,v);
        for(int k=0;k<3;k++){J[k*ARM_N+i]=v[k];J[(k+3)*ARM_N+i]=w->z[i][k];}}
}
ArmResult arm_fk(const ArmModel*m,const float q[ARM_N],ArmPose*p,ArmWorkspace*w){
    if(!p||!arm_kin(m,q,w))return ARM_BAD_INPUT;float R[9];arm_tcp(m,w,p->p,R);arm_quat(R,p->quat);return ARM_OK;
}
ArmResult arm_jacobian(const ArmModel*m,const float q[ARM_N],float J[ARM_JAC_SIZE],ArmWorkspace*w){if(!J||!arm_kin(m,q,w))return ARM_BAD_INPUT;arm_jac(m,w,J);return ARM_OK;}
ArmResult arm_velocity(const ArmModel*m,const float q[ARM_N],const float qd[ARM_N],float v[6],ArmWorkspace*w){
    float J[ARM_JAC_SIZE];if(!qd||!v||!finitev(qd,ARM_N)||arm_jacobian(m,q,J,w))return ARM_BAD_INPUT;
    for(int i=0;i<6;i++){v[i]=0;for(int j=0;j<ARM_N;j++)v[i]+=J[i*ARM_N+j]*qd[j];}return ARM_OK;
}
ArmResult arm_com(const ArmModel*m,const float q[ARM_N],float c[3],float*mass,ArmWorkspace*w){
    if(!c||!mass||!arm_kin(m,q,w))return ARM_BAD_INPUT;*mass=m->base_mass;
    for(int k=0;k<3;k++)c[k]=m->base_mass*m->base_com[k];
    for(int i=0;i<ARM_N;i++){*mass+=m->mass[i];for(int k=0;k<3;k++)c[k]+=m->mass[i]*w->pc[i][k];}
    if(*mass<=0)return ARM_BAD_INPUT;for(int k=0;k<3;k++)c[k]/=*mass;return ARM_OK;
}
ArmResult arm_singularity(const ArmModel*m,const float q[ARM_N],float*s,ArmWorkspace*w){
    float J[ARM_JAC_SIZE];if(!s||arm_jacobian(m,q,J,w))return ARM_BAD_INPUT;*s=arm_sigma(J,m->orientation_scale);return ARM_OK;
}
/* Box-constrained LM. The QP constrains the step before evaluating FK; no
 * post-update clipping is used as an optimizer. The task objective alone controls
 * acceptance; posture preferences belong to the multi-solution selector. */
static float ik_error(const ArmModel*m,const ArmPose*target,const float*q,float e[6],ArmIKInfo*info,ArmWorkspace*w){
    float p[3],R[9],D[9];arm_pose_rotation(target,D);arm_kin(m,q,w);arm_tcp(m,w,p,R);
    for(int k=0;k<3;k++)e[k]=target->p[k]-p[k];arm_rotation_error(D,R,e+3);
    info->position_error=sqrtf(dot3(e,e));info->orientation_error=sqrtf(dot3(e+3,e+3));
    for(int k=3;k<6;k++)e[k]*=m->orientation_scale;
    float c=0;for(int k=0;k<6;k++)c+=e[k]*e[k];return c;
}
ArmResult arm_ik_begin(const ArmModel*m,const ArmPose*t,const float seed[ARM_N],uint16_t limit,ArmIKTask*j){
    float R[9];if(!j)return ARM_BAD_INPUT;memset(j,0,sizeof(*j));j->result=ARM_BAD_INPUT;
    if(arm_model_validate(m)||!seed||!in_limits(m,seed)||!arm_pose_rotation(t,R)||!limit||limit>1000)return j->result;
    j->target=*t;memcpy(j->q,seed,sizeof(j->q));j->limit=limit;j->lambda=.01f;j->radius=.35f;j->result=ARM_IN_PROGRESS;return j->result;
}
ArmResult arm_ik_step(const ArmModel*m,ArmIKTask*j,uint16_t budget,ArmWorkspace*w){
    if(!m||!j||!w||!budget)return ARM_BAD_INPUT;if(j->result!=ARM_IN_PROGRESS)return j->result;
    while(budget--){
        float e[6],J[ARM_JAC_SIZE],H[ARM_MASS_SIZE]={0},b[ARM_N]={0},d[ARM_N]={0},lo[ARM_N],hi[ARM_N];
        float old=ik_error(m,&j->target,j->q,e,&j->info,w);
        if(j->info.position_error<3e-5f&&j->info.orientation_error<3e-4f){arm_singularity(m,j->q,&j->info.sigma_min,w);return j->result=ARM_OK;}
        if(j->info.iterations>=j->limit)return j->result=ARM_BUDGET_EXHAUSTED;
        j->info.iterations++;arm_jac(m,w,J);for(int k=3;k<6;k++)for(int i=0;i<ARM_N;i++)J[k*ARM_N+i]*=m->orientation_scale;
        for(int i=0;i<ARM_N;i++){
            lo[i]=fmaxf(m->q_min[i]+j->bound_margin-j->q[i],-j->radius);hi[i]=fminf(m->q_max[i]-j->bound_margin-j->q[i],j->radius);
            for(int k=0;k<6;k++)b[i]+=J[k*ARM_N+i]*e[k];
            for(int l=0;l<ARM_N;l++){for(int k=0;k<6;k++)H[i*ARM_N+l]+=J[k*ARM_N+i]*J[k*ARM_N+l];if(i==l)H[i*ARM_N+l]+=j->lambda*j->lambda;}
        }
        /* Cyclic bounded coordinate descent on a positive definite 7x7 QP.
         * Each coordinate minimization satisfies both joint and trust bounds. */
        for(int sweep=0;sweep<64;sweep++){
            float max_change=0;
            for(int i=0;i<ARM_N;i++){
                float residual=b[i];for(int k=0;k<ARM_N;k++)residual-=H[i*ARM_N+k]*d[k];
                float next=clampf(d[i]+residual/H[i*ARM_N+i],lo[i],hi[i]);max_change=fmaxf(max_change,fabsf(next-d[i]));d[i]=next;
            }if(max_change<1e-6f)break;
        }
        float trial[ARM_N],ne[6];ArmIKInfo ni={0};for(int i=0;i<ARM_N;i++)trial[i]=j->q[i]+d[i];
        float cost=ik_error(m,&j->target,trial,ne,&ni,w),pred=0;
        for(int i=0;i<ARM_N;i++){pred+=2*b[i]*d[i];for(int k=0;k<ARM_N;k++)pred-=d[i]*H[i*ARM_N+k]*d[k];}
        if(isfinite(cost)&&cost<old){
            float rho=(old-cost)/fmaxf(pred,1e-12f);memcpy(j->q,trial,sizeof(trial));j->rejected=0;
            if(rho>.6f){j->lambda=fmaxf(.0001f,j->lambda*.6f);j->radius=fminf(.5f,j->radius*1.4f);}
            else if(rho<.1f){j->lambda=fminf(1.f,j->lambda*2);j->radius=fmaxf(.002f,j->radius*.5f);}
        }else{
            j->rejected++;j->lambda=fminf(2.f,j->lambda*3);j->radius=fmaxf(.0001f,j->radius*.5f);
            if(j->rejected>=12)return j->result=ARM_LOCAL_IK_FAILED;
        }
    }return j->result;
}
ArmResult arm_ik(const ArmModel*m,const ArmPose*t,const float seed[ARM_N],float q[ARM_N],ArmIKInfo*info,ArmWorkspace*w){
    if(!q||!info||!m||!w)return ARM_BAD_INPUT;ArmIKTask task;ArmResult r=arm_ik_begin(m,t,seed,m->ik_iterations,&task);
    if(r==ARM_IN_PROGRESS)r=arm_ik_step(m,&task,(uint16_t)(m->ik_iterations+1),w);
    memcpy(q,task.q,sizeof(task.q));*info=task.info;return r;
}
