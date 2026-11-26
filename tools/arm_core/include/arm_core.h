#ifndef ARM_CORE_H
#define ARM_CORE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#ifndef ARM_N
#define ARM_N 7
#endif
#if ARM_N != 7
#error "This release requires seven joints; use the v0.2 archive for the previous model"
#endif
#define ARM_TASK_DIM 6
#define ARM_JAC_SIZE (ARM_TASK_DIM*ARM_N)
#define ARM_MASS_SIZE (ARM_N*ARM_N)
#define ARM_MAX_KNOTS 65
#define ARM_MAX_OBSTACLES 8
#define ARM_MAX_CAPSULES 12
#define ARM_MAX_PAIRS 24
#define ARM_MAX_OBBS 24
#define ARM_MAX_OBB_PAIRS 256

/* Public ABI: metres, radians, seconds, kg, N.m. Quaternion order w,x,y,z.
 * All routines are reentrant; mutable workspace belongs to the caller.
 * No HAL/RTOS, heap allocation or platform runtime in the core.
 */
typedef enum {
    ARM_OK=0, ARM_BAD_INPUT, ARM_LIMIT, ARM_UNREACHABLE, ARM_SINGULAR,
    ARM_COLLISION, ARM_TORQUE_LIMIT, ARM_BUSY, ARM_FEEDBACK_LOST,
    ARM_ESTOP, ARM_DT_ERROR, ARM_NOT_CALIBRATED, ARM_MOTOR_FAULT,
    ARM_IN_PROGRESS, ARM_BUDGET_EXHAUSTED, ARM_LOCAL_IK_FAILED,
    ARM_ROADMAP_DISCONNECTED, ARM_CAPACITY, ARM_MODEL_MISMATCH
} ArmResult;
typedef struct { float p[3], quat[4]; } ArmPose;
typedef struct { float center[3], half[3]; } ArmBox; /* axis-aligned, base frame */
typedef struct { uint8_t link; float a[3], b[3], radius; } ArmCapsule;
typedef struct { uint8_t link; float center[3],half[3],R[9]; } ArmOBB;
typedef struct {
    float offset[ARM_N][3], axis[ARM_N][3], mass[ARM_N], com[ARM_N][3], inertia[ARM_N][9];
    float tcp_p[3], tcp_R[9], gravity[3], base_mass, base_com[3];
    float q_min[ARM_N],q_max[ARM_N],v_max[ARM_N],a_max[ARM_N],tau_max[ARM_N],tau_rate[ARM_N];
    float kp[ARM_N],kd[ARM_N],position_tol,orientation_tol,settle_s,feedback_timeout_s;
    float singular_min,ik_damping,orientation_scale,planning_limit_margin;
    uint16_t ik_iterations;
    uint8_t capsule_count,pair_count,obstacle_count,hardware_calibrated;
    ArmCapsule capsules[ARM_MAX_CAPSULES];
    uint8_t pairs[ARM_MAX_PAIRS][2];
    ArmBox obstacles[ARM_MAX_OBSTACLES];
    uint16_t obb_count,obb_pair_count;
    ArmOBB obbs[ARM_MAX_OBBS];
    uint8_t obb_pairs[ARM_MAX_OBB_PAIRS][2];
} ArmModel;
typedef struct {
    float R[ARM_N][9],p[ARM_N][3],z[ARM_N][3],pc[ARM_N][3];
    float w[ARM_N][3],alpha[ARM_N][3],acc[ARM_N][3],force[ARM_N][3],moment[ARM_N][3];
    float mat[36],rhs[ARM_TASK_DIM];
} ArmWorkspace;
typedef struct { float q[ARM_N],qd[ARM_N],age_s; uint8_t valid,estop,motor_fault; } ArmState;
typedef struct { float q[ARM_N],qd[ARM_N],qdd[ARM_N]; } ArmReference;
typedef struct { uint16_t iterations; float position_error,orientation_error,sigma_min; } ArmIKInfo;
typedef struct {
    ArmPose target;
    float q[ARM_N],lambda,radius,bound_margin;
    ArmIKInfo info;
    uint16_t limit,rejected;
    ArmResult result;
} ArmIKTask;
typedef enum { ARM_JOINT_PATH=0,ARM_TCP_LINE=1,ARM_ROADMAP_PATH=2 } ArmPathType;
typedef struct {
    uint16_t count; uint8_t type,valid;
    float duration,knots[ARM_MAX_KNOTS][ARM_N];
    ArmPose target;
    float segment_end[ARM_MAX_KNOTS-1]; /* cumulative seconds for roadmap paths */
} ArmPlan;
typedef enum { ARM_HOLD=0,ARM_MOVING,ARM_STOPPING,ARM_SETTLED,ARM_FAULT } ArmMode;
typedef struct {
    float position_resolution[ARM_N],velocity_resolution[ARM_N];
    float integral_gain[ARM_N],disturbance_limit[ARM_N];
} ArmControlOptions;
typedef struct {
    ArmReference ref;
    const ArmPlan *plan; /* immutable storage owned by caller, valid until completion */
    ArmPose target;
    float elapsed,settled_s,last_tau[ARM_N],stop_q[ARM_N],stop_v[ARM_N],stop_a[ARM_N],stop_T;
    uint8_t initialized;
    ArmMode mode;
    ArmResult fault;
    ArmControlOptions options;
    float disturbance[ARM_N];
} ArmController;
typedef struct { float tau[ARM_N]; uint8_t enable; ArmMode mode; ArmResult result; } ArmOutput;

/* Default model: seven pose axes from the 11.25 CAD; hardware uncalibrated. */
void arm_model_default(ArmModel *m);
uint32_t arm_joint_count(void);
ArmResult arm_model_validate(const ArmModel *m);
ArmResult arm_fk(const ArmModel *m,const float q[ARM_N],ArmPose *tcp,ArmWorkspace *w);
ArmResult arm_jacobian(const ArmModel *m,const float q[ARM_N],float J[ARM_JAC_SIZE],ArmWorkspace *w);
ArmResult arm_velocity(const ArmModel *m,const float q[ARM_N],const float qd[ARM_N],float twist[ARM_TASK_DIM],ArmWorkspace *w);
ArmResult arm_com(const ArmModel *m,const float q[ARM_N],float com[3],float *mass,ArmWorkspace *w);
ArmResult arm_rnea(const ArmModel *m,const float q[ARM_N],const float qd[ARM_N],const float qdd[ARM_N],float tau[ARM_N],ArmWorkspace *w);
ArmResult arm_gravity(const ArmModel *m,const float q[ARM_N],float tau[ARM_N],ArmWorkspace *w);
ArmResult arm_bias(const ArmModel *m,const float q[ARM_N],const float qd[ARM_N],float tau[ARM_N],ArmWorkspace *w);
ArmResult arm_mass_matrix(const ArmModel *m,const float q[ARM_N],float M[ARM_MASS_SIZE],ArmWorkspace *w);
ArmResult arm_singularity(const ArmModel *m,const float q[ARM_N],float *sigma_min,ArmWorkspace *w);
ArmResult arm_ik(const ArmModel *m,const ArmPose *target,const float seed[ARM_N],float q[ARM_N],ArmIKInfo *info,ArmWorkspace *w);
ArmResult arm_ik_begin(const ArmModel *m,const ArmPose *target,const float seed[ARM_N],uint16_t max_iterations,ArmIKTask *task);
/* One unit = one bounded LM iteration, at most 64*7 coordinate updates. */
ArmResult arm_ik_step(const ArmModel *m,ArmIKTask *task,uint16_t iterations,ArmWorkspace *w);
/* Collision uses configured OBB/capsule proxies, not full CAD surfaces.
 * margin may be zero; sampled planning checks are not continuous proofs. */
ArmResult arm_collision(const ArmModel *m,const float q[ARM_N],float margin,ArmWorkspace *w);
ArmResult arm_plan_joint(const ArmModel *m,const float start[ARM_N],const ArmPose *target,ArmPlan *plan,ArmWorkspace *w);
/* Explicit joint configuration for redundancy/posture selection; same checks. */
ArmResult arm_plan_configuration(const ArmModel *m,const float start[ARM_N],const float goal[ARM_N],ArmPlan *plan,ArmWorkspace *w);
ArmResult arm_plan_line(const ArmModel *m,const float start[ARM_N],const ArmPose *target,ArmPlan *plan,ArmWorkspace *w);
ArmResult arm_plan_sample(const ArmPlan *plan,float time_s,ArmReference *ref);
ArmResult arm_control_init(const ArmModel *m,ArmController *c,const ArmState *s,ArmWorkspace *w);
ArmResult arm_control_configure(ArmController *controller,const ArmControlOptions *options);
ArmResult arm_control_start(const ArmModel *m,ArmController *c,const ArmState *s,const ArmPlan *plan);
ArmResult arm_control_stop(const ArmModel *m,ArmController *c,ArmWorkspace *w);
ArmResult arm_control_stop_sample(const ArmController *c,float time_s,ArmReference *reference);
ArmResult arm_control_reset(const ArmModel *m,ArmController *c,const ArmState *s,ArmWorkspace *w);
ArmResult arm_step(const ArmModel *m,ArmController *c,const ArmState *s,float dt,ArmOutput *out,ArmWorkspace *w);
const char *arm_result_string(ArmResult r);

#ifdef __cplusplus
}
#endif
#endif
