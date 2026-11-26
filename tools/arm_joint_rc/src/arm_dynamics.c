#include "arm_internal.h"
static ArmResult rnea(const ArmModel*m,const float*q,const float*qd,const float*qdd,float*tau,ArmWorkspace*w,const float*g){
    if(!qd||!qdd||!tau||!finitev(qd,ARM_N)||!finitev(qdd,ARM_N)||!arm_kin(m,q,w))return ARM_BAD_INPUT;
    const float zero[3]={0};
    for(int i=0;i<ARM_N;i++){
        const float *wp=i?w->w[i-1]:zero,*ap=i?w->alpha[i-1]:zero,*vp=i?w->acc[i-1]:zero;
        float zq[3],a[3],r[3],b[3],c[3],rc[3],ac[3],local[3],Ialpha[3],Iw[3];
        for(int k=0;k<3;k++){zq[k]=w->z[i][k]*qd[i];r[k]=w->p[i][k]-(i?w->p[i-1][k]:0);rc[k]=w->pc[i][k]-w->p[i][k];w->w[i][k]=wp[k]+zq[k];}
        cross3(wp,zq,a);for(int k=0;k<3;k++)w->alpha[i][k]=ap[k]+w->z[i][k]*qdd[i]+a[k];
        cross3(ap,r,a);cross3(wp,r,b);cross3(wp,b,c);for(int k=0;k<3;k++)w->acc[i][k]=vp[k]+a[k]+c[k];
        cross3(w->alpha[i],rc,a);cross3(w->w[i],rc,b);cross3(w->w[i],b,c);
        for(int k=0;k<3;k++){ac[k]=w->acc[i][k]+a[k]+c[k];w->force[i][k]=m->mass[i]*(ac[k]-g[k]);}
        mtv3(w->R[i],w->alpha[i],local);mv3(m->inertia[i],local,a);mv3(w->R[i],a,Ialpha);
        mtv3(w->R[i],w->w[i],local);mv3(m->inertia[i],local,a);mv3(w->R[i],a,Iw);
        cross3(w->w[i],Iw,b);cross3(rc,w->force[i],c);for(int k=0;k<3;k++)w->moment[i][k]=Ialpha[k]+b[k]+c[k];
    }
    for(int i=ARM_N-1;i>=0;i--){tau[i]=dot3(w->z[i],w->moment[i]);if(i){float r[3],n[3];for(int k=0;k<3;k++)r[k]=w->p[i][k]-w->p[i-1][k];cross3(r,w->force[i],n);
            for(int k=0;k<3;k++){w->force[i-1][k]+=w->force[i][k];w->moment[i-1][k]+=w->moment[i][k]+n[k];}}}
    return finitev(tau,ARM_N)?ARM_OK:ARM_BAD_INPUT;
}
ArmResult arm_rnea(const ArmModel*m,const float q[ARM_N],const float qd[ARM_N],const float qdd[ARM_N],float tau[ARM_N],ArmWorkspace*w){if(!m)return ARM_BAD_INPUT;return rnea(m,q,qd,qdd,tau,w,m->gravity);}
ArmResult arm_gravity(const ArmModel*m,const float q[ARM_N],float tau[ARM_N],ArmWorkspace*w){const float zero[ARM_N]={0};return arm_rnea(m,q,zero,zero,tau,w);}
ArmResult arm_bias(const ArmModel*m,const float q[ARM_N],const float qd[ARM_N],float tau[ARM_N],ArmWorkspace*w){const float zero[ARM_N]={0};return arm_rnea(m,q,qd,zero,tau,w);}
ArmResult arm_mass_matrix(const ArmModel*m,const float q[ARM_N],float M[ARM_N*ARM_N],ArmWorkspace*w){
    const float zero[ARM_N]={0},g[3]={0};float acc[ARM_N]={0},t[ARM_N];if(!M)return ARM_BAD_INPUT;
    for(int j=0;j<ARM_N;j++){acc[j]=1;ArmResult r=rnea(m,q,zero,acc,t,w,g);acc[j]=0;if(r)return r;for(int i=0;i<ARM_N;i++)M[i*ARM_N+j]=t[i];}return ARM_OK;
}
