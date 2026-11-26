#include "arm_planner.h"
#include "arm_internal.h"
#include <float.h>
_Static_assert(sizeof(ArmPlanner)<=32768,"Planner exceeds the agreed RAM budget");
_Static_assert(sizeof(ArmRoadmap)<=131072,"Roadmap exceeds the agreed ROM budget");
static float distance(const float*a,const float*b){float s=0;for(int i=0;i<ARM_N;i++){float d=a[i]-b[i];s+=d*d;}return sqrtf(s);}
uint32_t arm_planner_size(void){return sizeof(ArmPlanner);}
void arm_planner_stats(const ArmPlanner*j,ArmPlannerStats*s){
    if(!s)return;memset(s,0,sizeof(*s));if(!j)return;
    s->work_used=j->used;s->edge_checks=j->edge_checks;s->rejected_edges=j->rejected_edges;s->phase=j->phase;
    s->ik_solutions=j->search.solutions.count;s->ik_success=j->ik_success;s->path_found=j->path_found;s->trajectory_feasible=j->trajectory_feasible;
}
uint32_t arm_planner_model_tag(const ArmModel*m){
    /* Fingerprint every byte: generated defaults zero-initialize padding. */
    const unsigned char*p=(const unsigned char*)m;uint32_t h=2166136261u;
    for(unsigned i=0;i<sizeof(*m);i++){/* calibration flag is runtime metadata */
        if(i==(unsigned)((const unsigned char*)&m->hardware_calibrated-p))continue;
        h=(h^p[i])*16777619u;
    }return h;
}
ArmResult arm_configuration_check(const ArmModel*m,const float q[ARM_N],float margin,ArmWorkspace*w){
    if(!m||!q||!w||!finitev(q,ARM_N))return ARM_BAD_INPUT;
    for(int i=0;i<ARM_N;i++)if(q[i]<m->q_min[i]+m->planning_limit_margin||q[i]>m->q_max[i]-m->planning_limit_margin)return ARM_LIMIT;
    ArmResult r=arm_collision(m,q,margin,w);if(r)return r;
    float sigma,tau[ARM_N];r=arm_singularity(m,q,&sigma,w);if(r)return r;if(sigma<m->singular_min)return ARM_SINGULAR;
    r=arm_gravity(m,q,tau,w);if(r)return r;
    for(int i=0;i<ARM_N;i++)if(!isfinite(tau[i])||fabsf(tau[i])>.85f*m->tau_max[i])return ARM_TORQUE_LIMIT;
    return ARM_OK;
}
ArmResult arm_edge_check(const ArmModel*m,const float a[ARM_N],const float b[ARM_N],float step,ArmWorkspace*w){
    if(!m||!a||!b||!w||!finitev(a,ARM_N)||!finitev(b,ARM_N)||!isfinite(step)||step<=0)return ARM_BAD_INPUT;
    float max=0;for(int i=0;i<ARM_N;i++)max=fmaxf(max,fabsf(b[i]-a[i]));
    int n=(int)ceilf(max/step);if(n<1)n=1;if(n>2048)return ARM_CAPACITY;
    for(int k=0;k<=n;k++){float q[ARM_N];for(int i=0;i<ARM_N;i++)q[i]=a[i]+(b[i]-a[i])*k/n;ArmResult r=arm_configuration_check(m,q,.001f,w);if(r)return r;}
    return ARM_OK;
}
static float pose_score(const ArmModel*m,const ArmPose*a,const ArmPose*b){
    float A[9],B[9],er[3],s=0;arm_pose_rotation(a,A);arm_pose_rotation(b,B);arm_rotation_error(A,B,er);
    for(int k=0;k<3;k++){float d=a->p[k]-b->p[k];s+=d*d+m->orientation_scale*m->orientation_scale*er[k]*er[k];}return s;
}
ArmResult arm_ik_search_begin(const ArmModel*m,const ArmRoadmap*r,const float q[ARM_N],const ArmPose*t,uint32_t limit,ArmIKSearch*s){
    float R[9];if(!s)return ARM_BAD_INPUT;memset(s,0,sizeof(*s));s->result=ARM_BAD_INPUT;
    if(arm_model_validate(m)||!r||!r->count||r->count>ARM_ROADMAP_MAX_NODES||r->degree>ARM_ROADMAP_DEGREE||!isfinite(r->edge_step_rad)||r->edge_step_rad<=0||!q||!in_limits(m,q)||!arm_pose_rotation(t,R)||!limit)return s->result;
    if(r->model_tag!=arm_planner_model_tag(m))return s->result=ARM_MODEL_MISMATCH;
    s->target=*t;memcpy(s->start,q,sizeof(s->start));s->work_limit=limit;
    /* Nearest task poses plus deterministic samples across the Sobol library. */
    for(int i=0;i<128;i++){s->nearest_score[i]=FLT_MAX;s->seed[i]=UINT16_MAX;}
    arm_ik_begin(m,t,q,240,&s->ik);s->ik.bound_margin=m->planning_limit_margin;s->result=ARM_IN_PROGRESS;return s->result;
}
ArmResult arm_ik_search_step(const ArmModel*m,const ArmRoadmap*r,ArmIKSearch*s,uint16_t work,ArmWorkspace*w){
    if(!m||!r||!s||!w||!work)return ARM_BAD_INPUT;if(s->result!=ARM_IN_PROGRESS)return s->result;
    while(work--){
        if(s->work_used++>=s->work_limit)return s->result=ARM_BUDGET_EXHAUSTED;
        if(!s->phase){
            if(s->scan<r->count){
                float cost=pose_score(m,&s->target,&r->pose[s->scan]);int at=127;
                if(cost<s->nearest_score[at]){while(at>0&&cost<s->nearest_score[at-1]){s->nearest_score[at]=s->nearest_score[at-1];s->seed[at]=s->seed[at-1];at--;}
                    s->nearest_score[at]=cost;s->seed[at]=s->scan;}
                s->scan++;continue;
            }
            s->seed_count=(uint16_t)(r->count<128?r->count:128);
            for(int k=0;k<128;k++){uint16_t n=(uint16_t)((k*53u+17u)%r->count);int duplicate=0;for(int x=0;x<s->seed_count;x++)if(s->seed[x]==n)duplicate=1;if(!duplicate)s->seed[s->seed_count++]=n;}
            s->phase=1;
        }
        ArmResult code=arm_ik_step(m,&s->ik,1,w);
        if(code==ARM_IN_PROGRESS)continue;s->solutions.attempts++;
        if(code==ARM_OK){
            code=arm_configuration_check(m,s->ik.q,.001f,w);
            if(!code){
                int unique=1;for(int n=0;n<s->solutions.count;n++)if(distance(s->solutions.q[n],s->ik.q)<.12f)unique=0;
                if(unique){
                    float score=distance(s->start,s->ik.q);for(int k=0;k<ARM_N;k++){float c=(s->ik.q[k]-m->q_min[k])/(m->q_max[k]-m->q_min[k]);score+=.002f/(.01f+c*(1-c));}
                    int at=s->solutions.count;if(at==ARM_IK_SOLUTIONS)at--;
                    if(s->solutions.count<ARM_IK_SOLUTIONS||score<s->solutions.score[at]){
                        while(at>0&&score<s->solutions.score[at-1]){memcpy(s->solutions.q[at],s->solutions.q[at-1],sizeof(s->ik.q));s->solutions.score[at]=s->solutions.score[at-1];at--;}
                        memcpy(s->solutions.q[at],s->ik.q,sizeof(s->ik.q));s->solutions.score[at]=score;if(s->solutions.count<ARM_IK_SOLUTIONS)s->solutions.count++;
                    }
                }
            }else s->solutions.rejected_constraints++;
        }else if(code==ARM_BUDGET_EXHAUSTED)s->solutions.budget_failures++;else s->solutions.local_failures++;
        if(s->seed_cursor>=s->seed_count||(s->solutions.count==ARM_IK_SOLUTIONS&&s->solutions.attempts>=12))return s->result=s->solutions.count?ARM_OK:ARM_LOCAL_IK_FAILED;
        arm_ik_begin(m,&s->target,r->q[s->seed[s->seed_cursor++]],240,&s->ik);s->ik.bound_margin=m->planning_limit_margin;
    }return s->result;
}
static void edge_begin(ArmPlanner*j,const float*a,const float*b,int kind){
    memcpy(j->edge_from,a,sizeof(j->edge_from));memcpy(j->edge_to,b,sizeof(j->edge_to));float max=0;
    for(int i=0;i<ARM_N;i++)max=fmaxf(max,fabsf(a[i]-b[i]));
    j->edge_count=(uint16_t)ceilf(max/j->roadmap->edge_step_rad);if(!j->edge_count)j->edge_count=1;
    j->edge_sample=0;j->edge_active=1;j->edge_kind=(uint8_t)kind;j->edge_checks++;
}
static void path_ready(ArmPlanner*j){
    j->path_found=0;j->plan->type=ARM_ROADMAP_PATH;j->plan->target=j->target;
    j->phase=8;j->segment=0;j->sample=0;j->geometry_count=0;
}
static void retime_begin(const ArmModel*m,ArmPlanner*j){
    float total=0;for(int k=0;k<j->plan->count-1;k++){total+=fmaxf(.2f,distance(j->plan->knots[k],j->plan->knots[k+1]));j->plan->segment_end[k]=total;}
    j->plan->duration=total;j->phase=6;j->segment=0;j->sample=0;j->ratio=1;j->retime_pass=0;
    j->path_found=1;(void)m;
}
static ArmResult finish(ArmPlanner*j,ArmResult r){j->result=r;if(r!=ARM_OK&&j->plan)j->plan->valid=0;return r;}
static int blocked(const ArmPlanner*j,uint16_t a,uint16_t b){
    for(int k=0;k<j->blocked_count;k++)if((j->blocked[k][0]==a&&j->blocked[k][1]==b)||(j->blocked[k][1]==a&&j->blocked[k][0]==b))return 1;
    return 0;
}
static void attachment_insert(const ArmRoadmap*r,const float*q,uint16_t nodes[ARM_ATTACH_NODES],uint16_t n){
    float cost=distance(q,r->q[n]);if(cost>=2.5f)return;
    int at=ARM_ATTACH_NODES-1;
    if(nodes[at]!=UINT16_MAX&&cost>=distance(q,r->q[nodes[at]]))return;
    while(at>0&&(nodes[at-1]==UINT16_MAX||cost<distance(q,r->q[nodes[at-1]]))){nodes[at]=nodes[at-1];at--;}
    nodes[at]=n;
}
static void graph_restart(ArmPlanner*j){
    for(int n=0;n<j->roadmap->count;n++){j->distance[n]=j->to_goal[n]=FLT_MAX;j->parent[n]=UINT16_MAX;j->closed[n]=0;}
    j->cursor=0;j->phase=3;j->solution=0;j->current=UINT16_MAX;j->plan->valid=0;j->path_found=0;
    if(j->attachments_ready){
        for(int k=0;k<ARM_ATTACH_NODES;k++){
            uint16_t n=j->attach_start[k];if(n<j->roadmap->count&&!blocked(j,UINT16_MAX-1,n))j->distance[n]=j->attach_start_cost[k];
            for(int s=0;s<j->search.solutions.count;s++){
                n=j->attach_goal[s][k];float c=j->attach_goal_cost[s][k];
                if(n<j->roadmap->count&&!blocked(j,n,(uint16_t)(ARM_ROADMAP_MAX_NODES+s))&&c<j->to_goal[n]){j->to_goal[n]=c;j->goal_owner[n]=(uint8_t)s;}
            }
        }
        j->phase=5;j->best_cost=FLT_MAX;j->best_node=UINT16_MAX;
    }
}
static ArmResult reject_candidate(ArmPlanner*j,ArmResult reason){
    j->last_rejection=reason;j->rejected_edges++;j->plan->valid=0;j->path_found=0;
    if(j->direct_candidate){j->phase=2;return ARM_IN_PROGRESS;}
    if(j->blocked_count>=ARM_BLOCKED_EDGES)return finish(j,ARM_CAPACITY);
    uint16_t a=j->route_node[j->segment],b=j->route_node[j->segment+1];
    if(blocked(j,a,b))return finish(j,reason);
    j->blocked[j->blocked_count][0]=a;j->blocked[j->blocked_count++][1]=b;graph_restart(j);return ARM_IN_PROGRESS;
}
ArmResult arm_planner_begin(const ArmModel*m,const ArmRoadmap*r,const ArmMotorMap*map,const float q[ARM_N],const ArmPose*t,uint32_t limit,ArmPlan*p,ArmPlanner*j){
    if(!j||!p)return ARM_BAD_INPUT;memset(j,0,sizeof(*j));memset(p,0,sizeof(*p));j->plan=p;j->roadmap=r;j->mapping=map;j->limit=limit;j->result=ARM_BAD_INPUT;
    if(!limit)return j->result;ArmResult c=arm_ik_search_begin(m,r,q,t,limit,&j->search);if(c!=ARM_IN_PROGRESS)return finish(j,c);
    if(r->edge_step_rad>ARM_EDGE_STEP_RAD+1e-7f)return finish(j,ARM_MODEL_MISMATCH);
    j->target=*t;memcpy(p->knots[0],q,ARM_N*sizeof(float));j->phase=1;j->result=ARM_IN_PROGRESS;return j->result;
}
ArmResult arm_planner_configuration_begin(const ArmModel*m,const ArmRoadmap*r,const ArmMotorMap*map,const float q[ARM_N],const float goal[ARM_N],uint32_t limit,ArmPlan*p,ArmPlanner*j){
    if(p)p->valid=0;
    if(!m||!goal||!in_limits(m,goal))return ARM_BAD_INPUT;ArmWorkspace w;ArmPose t;arm_fk(m,goal,&t,&w);
    ArmResult c=arm_planner_begin(m,r,map,q,&t,limit,p,j);if(c!=ARM_IN_PROGRESS)return c;
    memcpy(j->search.solutions.q[0],goal,ARM_N*sizeof(float));j->search.solutions.count=1;j->phase=2;j->explicit_goal=1;j->ik_success=1;return c;
}
ArmResult arm_planner_line_begin(const ArmModel*m,const ArmRoadmap*r,const ArmMotorMap*map,const float q[ARM_N],const ArmPose*t,uint32_t limit,ArmPlan*p,ArmPlanner*j){
    ArmResult c=arm_planner_begin(m,r,map,q,t,limit,p,j);if(c!=ARM_IN_PROGRESS)return c;
    ArmWorkspace w;arm_fk(m,q,&j->begin_pose,&w);j->phase=7;j->segment=1;j->cursor=0;p->type=ARM_TCP_LINE;p->count=33;p->target=*t;return c;
}
void arm_planner_cancel(ArmPlanner*j){if(j&&j->result==ARM_IN_PROGRESS)finish(j,ARM_BUSY);}
ArmResult arm_planner_step(const ArmModel*m,ArmPlanner*j,uint16_t budget,ArmWorkspace*w){
    if(!m||!j||!w||!budget)return ARM_BAD_INPUT;if(j->result!=ARM_IN_PROGRESS)return j->result;
    const ArmRoadmap*r=j->roadmap;ArmPlan*p=j->plan;
    while(budget--){
        if(j->used++>=j->limit)return finish(j,ARM_BUDGET_EXHAUSTED);
        if(j->used==1){ArmResult initial=arm_configuration_check(m,p->knots[0],.001f,w);if(initial)return finish(j,initial);continue;}
        if(j->used==2&&j->explicit_goal){ArmResult goal=arm_configuration_check(m,j->search.solutions.q[0],.001f,w);if(goal)return finish(j,goal);continue;}
        if(j->edge_active){
            float q[ARM_N];for(int k=0;k<ARM_N;k++)q[k]=j->edge_from[k]+(j->edge_to[k]-j->edge_from[k])*j->edge_sample/j->edge_count;
            ArmResult c=arm_configuration_check(m,q,.001f,w);
            if(!c&&j->edge_sample++<j->edge_count)continue;
            j->edge_active=0;
            if(c){j->rejected_edges++;j->last_rejection=c;continue;}
            float d=distance(j->edge_from,j->edge_to);
            if(j->edge_kind==1){p->count=2;memcpy(p->knots[1],j->edge_to,sizeof(j->edge_to));j->direct_candidate=1;path_ready(j);continue;}
            if(j->edge_kind==2){j->attach_start_cost[j->cursor-1]=d;j->distance[j->current]=d;j->parent[j->current]=UINT16_MAX;}
            if(j->edge_kind==3){j->attach_goal_cost[j->solution][j->cursor-1]=d;if(d<j->to_goal[j->current]){j->to_goal[j->current]=d;j->goal_owner[j->current]=(uint8_t)j->solution;}}
            if(j->edge_kind==4){float nd=j->distance[j->current]+d;if(nd<j->distance[j->neighbor]){j->distance[j->neighbor]=nd;j->parent[j->neighbor]=j->current;}}
            continue;
        }
        if(j->phase==1){
            ArmResult c=arm_ik_search_step(m,r,&j->search,1,w);if(c==ARM_IN_PROGRESS)continue;
            if(c&&!(c==ARM_BUDGET_EXHAUSTED&&j->search.solutions.count))return finish(j,c);
            j->ik_success=1;j->phase=2;j->solution=0;
        }else if(j->phase==2){
            if(j->solution<j->search.solutions.count){edge_begin(j,p->knots[0],j->search.solutions.q[j->solution++],1);continue;}
            memset(j->attach_start,0xff,sizeof(j->attach_start));memset(j->attach_goal,0xff,sizeof(j->attach_goal));j->cursor=0;j->phase=9;
            for(int k=0;k<ARM_ATTACH_NODES;k++){j->attach_start_cost[k]=FLT_MAX;for(int s=0;s<ARM_IK_SOLUTIONS;s++)j->attach_goal_cost[s][k]=FLT_MAX;}
        }else if(j->phase==9){
            if(j->cursor==r->count){graph_restart(j);continue;}
            attachment_insert(r,p->knots[0],j->attach_start,j->cursor);
            for(int k=0;k<j->search.solutions.count;k++)attachment_insert(r,j->search.solutions.q[k],j->attach_goal[k],j->cursor);
            j->cursor++;
        }else if(j->phase==3){
            if(j->cursor==ARM_ATTACH_NODES){j->cursor=0;j->solution=0;j->phase=4;continue;}
            j->current=j->attach_start[j->cursor++];if(j->current<r->count&&!blocked(j,UINT16_MAX-1,j->current))edge_begin(j,p->knots[0],r->q[j->current],2);
        }else if(j->phase==4){
            if(j->solution==j->search.solutions.count){j->attachments_ready=1;j->phase=5;j->current=UINT16_MAX;j->best_cost=FLT_MAX;j->best_node=UINT16_MAX;continue;}
            if(j->cursor==ARM_ATTACH_NODES){j->cursor=0;j->solution++;continue;}
            j->current=j->attach_goal[j->solution][j->cursor++];if(j->current<r->count&&!blocked(j,j->current,(uint16_t)(ARM_ROADMAP_MAX_NODES+j->solution)))edge_begin(j,r->q[j->current],j->search.solutions.q[j->solution],3);
        }else if(j->phase==5){
            if(j->current==UINT16_MAX){
                float min=FLT_MAX;uint16_t n=UINT16_MAX;for(int k=0;k<r->count;k++)if(!j->closed[k]&&j->distance[k]<min){min=j->distance[k];n=(uint16_t)k;}
                if(n==UINT16_MAX||min>=j->best_cost){
                    if(j->best_node==UINT16_MAX)return finish(j,ARM_ROADMAP_DISCONNECTED);
                    uint16_t reverse[ARM_MAX_KNOTS],count=0,node=j->best_node;
                    while(node!=UINT16_MAX){if(count>=ARM_MAX_KNOTS-2)return finish(j,ARM_CAPACITY);reverse[count++]=node;node=j->parent[node];}
                    p->count=(uint16_t)(count+2);j->route_node[0]=UINT16_MAX-1;
                    for(int k=0;k<count;k++){j->route_node[k+1]=reverse[count-1-k];memcpy(p->knots[k+1],r->q[reverse[count-1-k]],ARM_N*sizeof(float));}
                    j->route_node[p->count-1]=(uint16_t)(ARM_ROADMAP_MAX_NODES+j->best_solution);
                    memcpy(p->knots[p->count-1],j->search.solutions.q[j->best_solution],ARM_N*sizeof(float));j->direct_candidate=0;path_ready(j);continue;
                }
                j->current=n;j->closed[n]=1;j->cursor=0;
                if(j->to_goal[n]<FLT_MAX&&min+j->to_goal[n]<j->best_cost){j->best_cost=min+j->to_goal[n];j->best_node=n;j->best_solution=j->goal_owner[n];}
            }
            if(j->cursor==r->degree){j->current=UINT16_MAX;continue;}
            j->neighbor=r->neighbor[j->current][j->cursor++];
            if(j->neighbor<r->count&&!j->closed[j->neighbor]&&!blocked(j,j->current,j->neighbor)){
                float candidate=j->distance[j->current]+distance(r->q[j->current],r->q[j->neighbor]);
                if(candidate<j->distance[j->neighbor]){j->distance[j->neighbor]=candidate;j->parent[j->neighbor]=j->current;}
            }
        }else if(j->phase==8){
            if(!j->geometry_count){float delta=0;for(int k=0;k<ARM_N;k++)delta=fmaxf(delta,fabsf(p->knots[j->segment+1][k]-p->knots[j->segment][k]));
                j->geometry_count=(uint16_t)ceilf(delta/ARM_PATH_STEP_RAD);if(!j->geometry_count)j->geometry_count=1;}
            float q[ARM_N];for(int k=0;k<ARM_N;k++)q[k]=p->knots[j->segment][k]+(p->knots[j->segment+1][k]-p->knots[j->segment][k])*j->sample/j->geometry_count;
            ArmResult c=arm_configuration_check(m,q,.001f,w);
            if(c){ArmResult retry=reject_candidate(j,c);if(retry!=ARM_IN_PROGRESS)return retry;continue;}
            if(++j->sample<=j->geometry_count)continue;j->sample=0;j->geometry_count=0;
            if(++j->segment==p->count-1)retime_begin(m,j);
        }else if(j->phase==7){
            if(!j->cursor){ArmPose desired;arm_pose_lerp(&j->begin_pose,&j->target,j->segment/32.f,&desired);
                arm_ik_begin(m,&desired,p->knots[j->segment-1],240,&j->search.ik);j->search.ik.bound_margin=m->planning_limit_margin;j->cursor=1;}
            ArmResult c=arm_ik_step(m,&j->search.ik,1,w);if(c==ARM_IN_PROGRESS)continue;if(c)return finish(j,c);
            c=arm_configuration_check(m,j->search.ik.q,.001f,w);if(c)return finish(j,c);
            for(int k=0;k<ARM_N;k++)if(fabsf(j->search.ik.q[k]-p->knots[j->segment-1][k])>.35f)return finish(j,ARM_LIMIT);
            memcpy(p->knots[j->segment],j->search.ik.q,ARM_N*sizeof(float));j->cursor=0;
            if(++j->segment==33){j->ik_success=1;j->path_found=1;j->segment=0;j->sample=0;j->ratio=1;j->phase=6;p->duration=1;for(int k=0;k<32;k++)p->segment_end[k]=(k+1)/32.f;}
        }else if(j->phase==6){
            float a=j->segment?p->segment_end[j->segment-1]:0,b=p->segment_end[j->segment];ArmReference ref;
            float delta=0;for(int k=0;k<ARM_N;k++)delta=fmaxf(delta,fabsf(p->knots[j->segment+1][k]-p->knots[j->segment][k]));
            uint16_t samples=(uint16_t)fmaxf(128,ceilf(1.875f*delta/ARM_PATH_STEP_RAD));
            ArmResult c=arm_plan_sample(p,a+(b-a)*j->sample/samples,&ref);if(c)return finish(j,c);
            c=arm_configuration_check(m,ref.q,.001f,w);if(c){if(p->type==ARM_TCP_LINE)return finish(j,c);ArmResult retry=reject_candidate(j,c);if(retry!=ARM_IN_PROGRESS)return retry;continue;}
            if(p->type==ARM_TCP_LINE){
                float u=(a+(b-a)*j->sample/samples)/p->duration,s=u*u*u*(10+u*(-15+6*u));ArmPose expected,actual;
                arm_pose_lerp(&j->begin_pose,&j->target,s,&expected);arm_fk(m,ref.q,&actual,w);float A[9],D[9],er[3],ep[3];arm_pose_rotation(&expected,D);arm_pose_rotation(&actual,A);arm_rotation_error(D,A,er);
                for(int k=0;k<3;k++)ep[k]=expected.p[k]-actual.p[k];if(sqrtf(dot3(ep,ep))>m->position_tol*.25f||sqrtf(dot3(er,er))>m->orientation_tol*.25f)return finish(j,ARM_LOCAL_IK_FAILED);
            }
            float tau[ARM_N];c=arm_rnea(m,ref.q,ref.qd,ref.qdd,tau,w);if(c)return finish(j,c);
            for(int k=0;k<ARM_N;k++){
                j->ratio=fmaxf(j->ratio,fabsf(ref.qd[k])/m->v_max[k]);j->ratio=fmaxf(j->ratio,sqrtf(fabsf(ref.qdd[k])/m->a_max[k]));
                if(fabsf(tau[k])>.85f*m->tau_max[k])j->ratio=fmaxf(j->ratio,1.4f);
            }
            if(j->mapping){
                c=arm_motor_reference_validate(m,j->mapping,&ref,w);
                if(c==ARM_TORQUE_LIMIT||c==ARM_LIMIT){
                    ArmReference stat=ref;memset(stat.qd,0,sizeof(stat.qd));memset(stat.qdd,0,sizeof(stat.qdd));
                    ArmResult fixed=arm_motor_reference_validate(m,j->mapping,&stat,w);if(fixed)return finish(j,fixed);
                    j->ratio=fmaxf(j->ratio,1.4f);
                }else if(c)return finish(j,c);
            }
            if(++j->sample<=samples)continue;j->sample=0;if(++j->segment<p->count-1)continue;
            if(j->ratio<=1.0001f){p->valid=1;j->trajectory_feasible=1;return finish(j,ARM_OK);}
            if(++j->retime_pass>20)return finish(j,ARM_TORQUE_LIMIT);
            float scale=1.05f*j->ratio;p->duration*=scale;for(int k=0;k<p->count-1;k++)p->segment_end[k]*=scale;
            if(p->duration>120)return finish(j,ARM_TORQUE_LIMIT);j->ratio=1;j->segment=0;
        }else return finish(j,ARM_BAD_INPUT);
    }return j->result;
}
