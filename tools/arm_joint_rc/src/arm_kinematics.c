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
