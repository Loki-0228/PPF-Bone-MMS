#pragma once
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct PpfMmsBridge PpfMmsBridge;

enum {
    PPF_MMS_STATUS_OK = 0,
    PPF_MMS_STATUS_INVALID_ARGUMENT = 1,
    PPF_MMS_STATUS_PANIC = 2,
    PPF_MMS_STATUS_STEP_ERROR = 3
};

enum {
    PPF_MMS_INPUT_POSITION = 1u << 0,
    PPF_MMS_INPUT_VELOCITY = 1u << 1,
    PPF_MMS_INPUT_FORCE = 1u << 2
};

typedef struct {
    float position[3];
    float linear_velocity[3];
    float angular_velocity[3];
} PpfMmsBodyDesc;

typedef struct {
    uint32_t index;
    uint32_t flags;
    float position[3];
    float linear_velocity[3];
    float force[3];
} PpfMmsBodyInput;

/* FORCE semantics (PPF_MMS_INPUT_FORCE), exact limitation:
 * this is a one-step linear velocity impulse, not a native force/torque. It is
 * equivalent to velocity := last_accepted_velocity + force/(density*volume)*dt.
 * No torque, no accumulator, no per-vertex force, no external-force reaction.
 * If VELOCITY and FORCE are both set, FORCE overwrites the velocity. Use the
 * native force field or an explicit torque channel for continuous loading. */

typedef struct {
    uint32_t body_count;
    const PpfMmsBodyInput* inputs;
    float dt;
} PpfMmsStepInput;

typedef struct {
    float position[3];
    float quaternion[4];
    float linear_velocity[3];
    float angular_velocity[3];
    uint32_t contacts;
} PpfMmsBodyOutput;

typedef struct {
    uint32_t body_count;
    PpfMmsBodyOutput* outputs;
    uint32_t frame;
    int32_t status;
} PpfMmsStepOutput;

/* -------------------------------------------------------------------------
 * MMS 6DOF spring joint channel (ABI-HOST OWNED).
 *
 * These records are the exact C mirror of crates/ppf-cts-joints/src/abi.rs.
 * ppf-bone owns the ppf_mms_set_joints_v1 step-body wiring; this header and
 * the reference fixture under tests/ are abi-host-owned. Units are SI: length
 * in metres, angle in radians, stiffness N/m or Nm/rad, damping Ns/m or
 * Nms/rad, equilibrium m or rad. Frames are body-local column-major 4x4
 * transforms (the host passes getFrameOffsetA/B unchanged). Angular axes use
 * the Bullet matrixToEulerXYZ XYZ decomposition. lower==upper means locked;
 * limit saturation is the solver's compliant-box penalty, not an exact LCP.
 * ------------------------------------------------------------------------- */
typedef struct PpfMmsAxisSpringV1 {
    uint32_t mode;            /* 0 free, 1 limited, 2 locked */
    float lower;
    float upper;
    uint32_t spring_enabled;  /* 0/1; independent of mode */
    float stiffness;
    float damping;
    float equilibrium;        /* absolute chart coordinate, not relative to limit */
    uint32_t reserved;        /* 0 */
} PpfMmsAxisSpringV1;

typedef struct PpfMmsJointSpring6DofV1 {
    uint32_t header_size;     /* sizeof(PpfMmsJointSpring6DofV1) == 368 */
    uint32_t version;         /* 1 */
    uint32_t body_a;
    uint32_t body_b;
    uint32_t body_a_kind;     /* 0 dynamic PDRD, 1 static/root-prescribed PDRD, 2 world (unsupported first patch) */
    uint32_t body_b_kind;
    uint32_t flags;           /* bit0 enabled, bit1 collide_connected, bit2 use_linear_reference_frame_a */
    uint32_t coordinate_model;/* 1 = parent_local_d6_bullet_euler_xyz_v1 */
    float frame_a[16];        /* body-local, column-major */
    float frame_b[16];
    PpfMmsAxisSpringV1 linear[3];
    PpfMmsAxisSpringV1 angular[3];
    float limit_weight_linear;   /* N/m; 0 = solver default 200000 */
    float limit_weight_angular;  /* Nm/rad; 0 = solver default 2000 */
    uint32_t reserved[2];
} PpfMmsJointSpring6DofV1;

#if defined(__cplusplus)
static_assert(sizeof(PpfMmsAxisSpringV1) == 32, "PpfMmsAxisSpringV1 layout");
static_assert(offsetof(PpfMmsAxisSpringV1, lower) == 4, "axis lower offset");
static_assert(offsetof(PpfMmsAxisSpringV1, stiffness) == 16, "axis stiffness offset");
static_assert(offsetof(PpfMmsAxisSpringV1, equilibrium) == 24, "axis equilibrium offset");
static_assert(sizeof(PpfMmsJointSpring6DofV1) == 368, "PpfMmsJointSpring6DofV1 layout");
static_assert(offsetof(PpfMmsJointSpring6DofV1, frame_a) == 32, "joint frame_a offset");
static_assert(offsetof(PpfMmsJointSpring6DofV1, frame_b) == 96, "joint frame_b offset");
static_assert(offsetof(PpfMmsJointSpring6DofV1, linear) == 160, "joint linear offset");
static_assert(offsetof(PpfMmsJointSpring6DofV1, angular) == 256, "joint angular offset");
static_assert(offsetof(PpfMmsJointSpring6DofV1, limit_weight_linear) == 352, "joint weight offset");
#else
_Static_assert(sizeof(PpfMmsAxisSpringV1) == 32, "PpfMmsAxisSpringV1 layout");
_Static_assert(sizeof(PpfMmsJointSpring6DofV1) == 368, "PpfMmsJointSpring6DofV1 layout");
#endif

/* -------------------------------------------------------------------------
 * In-memory root-prescribed / body-control channel (ABI-HOST OWNED).
 *
 * Kinematic is the accepted bridge mode for the first acceptance scene. Keys
 * use the sealed root sampler: linear center + shortest-arc slerp; the first
 * key is t=0 and times are strictly increasing. `mode`: 0 static, 1 kinematic.
 * `pose_binding`: 0 none, 1 absolute, 2 current_hold, 3 rigid_delta_v1.
 * The body UUID is derived from body_id by the bridge; a root must name an
 * existing body and be installed before the first step.
 * ------------------------------------------------------------------------- */
typedef struct PpfMmsRootKeyV1 {
    double time_s;
    double center_world_m[3];
    double rotation_world_wxyz[4];
} PpfMmsRootKeyV1;

typedef struct PpfMmsRootControlEventV1 {
    double time_s;
    uint32_t mode;          /* 0 static, 1 kinematic, 2 dynamic */
    uint32_t pose_binding;  /* 0 none, 1 absolute, 2 current_hold, 3 rigid_delta_v1 */
    uint32_t reserved;      /* 0 */
} PpfMmsRootControlEventV1;

typedef struct PpfMmsRootBodyV1 {
    uint32_t header_size;
    uint32_t version;       /* 1 */
    uint32_t body_id;
    uint32_t mode;          /* 0 static, 1 kinematic */
    uint32_t key_count;
    const PpfMmsRootKeyV1* keys;
    uint32_t control_count;
    const PpfMmsRootControlEventV1* controls;
} PpfMmsRootBodyV1;

typedef struct PpfMmsRootMotionSetV1 {
    uint32_t header_size;
    uint32_t version;       /* 1 */
    uint32_t body_controls; /* 0/1; 1 currently refused for bridge install */
    uint32_t body_count;
    const PpfMmsRootBodyV1* bodies;
} PpfMmsRootMotionSetV1;

int32_t ppf_mms_set_root_motion_v1(PpfMmsBridge* bridge, const PpfMmsRootMotionSetV1* roots);

typedef struct PpfMmsRootPoseUpdateV1 {
    uint32_t header_size;
    uint32_t version;       /* 1 */
    uint32_t body_id;
    uint32_t reserved;      /* 0 */
    double center_world_m[3];
    double rotation_world_wxyz[4];
} PpfMmsRootPoseUpdateV1;

#if defined(__cplusplus)
static_assert(sizeof(PpfMmsRootPoseUpdateV1) == 72, "PpfMmsRootPoseUpdateV1 size");
static_assert(offsetof(PpfMmsRootPoseUpdateV1, center_world_m) == 16, "PpfMmsRootPoseUpdateV1.center");
static_assert(offsetof(PpfMmsRootPoseUpdateV1, rotation_world_wxyz) == 40, "PpfMmsRootPoseUpdateV1.rotation");
#else
_Static_assert(sizeof(PpfMmsRootPoseUpdateV1) == 72, "PpfMmsRootPoseUpdateV1 size");
#endif

int32_t ppf_mms_update_root_motion_v1(
    PpfMmsBridge* bridge, const PpfMmsRootPoseUpdateV1* updates, uint32_t count);

/* Explicit owner-pair collision exclusions. Call before the first step; the
 * joint record must clear FLAG_COLLIDE_CONNECTED for exactly these pairs. */
typedef struct PpfMmsCollisionPairV1 {
    uint32_t body_a;
    uint32_t body_b;
    uint32_t reserved; /* 0 */
} PpfMmsCollisionPairV1;

/* DEPRECATED: rebuilding a live session drops roots and re-acquires the
 * single-session guard while the old BridgeSession is still alive. Pass the
 * pairs to ppf_mms_create_v2_with_pairs instead. */
int32_t ppf_mms_set_disabled_collision_pairs_v1(
    PpfMmsBridge* bridge, const PpfMmsCollisionPairV1* pairs, uint32_t count);

#if defined(__cplusplus)
static_assert(sizeof(PpfMmsRootKeyV1) == 64, "PpfMmsRootKeyV1 size");
static_assert(offsetof(PpfMmsRootKeyV1, time_s) == 0, "PpfMmsRootKeyV1.time_s");
static_assert(offsetof(PpfMmsRootKeyV1, center_world_m) == 8, "PpfMmsRootKeyV1.center_world_m");
static_assert(offsetof(PpfMmsRootKeyV1, rotation_world_wxyz) == 32, "PpfMmsRootKeyV1.rotation_world_wxyz");
static_assert(sizeof(PpfMmsRootControlEventV1) == 24, "PpfMmsRootControlEventV1 size");
static_assert(offsetof(PpfMmsRootControlEventV1, time_s) == 0, "PpfMmsRootControlEventV1.time_s");
static_assert(offsetof(PpfMmsRootControlEventV1, mode) == 8, "PpfMmsRootControlEventV1.mode");
static_assert(offsetof(PpfMmsRootControlEventV1, pose_binding) == 12, "PpfMmsRootControlEventV1.pose_binding");
static_assert(sizeof(PpfMmsRootBodyV1) == 48, "PpfMmsRootBodyV1 size");
static_assert(offsetof(PpfMmsRootBodyV1, body_id) == 8, "PpfMmsRootBodyV1.body_id");
static_assert(offsetof(PpfMmsRootBodyV1, key_count) == 16, "PpfMmsRootBodyV1.key_count");
static_assert(offsetof(PpfMmsRootBodyV1, keys) == 24, "PpfMmsRootBodyV1.keys");
static_assert(offsetof(PpfMmsRootBodyV1, controls) == 40, "PpfMmsRootBodyV1.controls");
static_assert(sizeof(PpfMmsRootMotionSetV1) == 24, "PpfMmsRootMotionSetV1 size");
static_assert(offsetof(PpfMmsRootMotionSetV1, body_count) == 12, "PpfMmsRootMotionSetV1.body_count");
static_assert(offsetof(PpfMmsRootMotionSetV1, bodies) == 16, "PpfMmsRootMotionSetV1.bodies");
static_assert(sizeof(PpfMmsCollisionPairV1) == 12, "PpfMmsCollisionPairV1 size");
static_assert(offsetof(PpfMmsCollisionPairV1, body_a) == 0, "PpfMmsCollisionPairV1.body_a");
static_assert(offsetof(PpfMmsCollisionPairV1, body_b) == 4, "PpfMmsCollisionPairV1.body_b");
#else
_Static_assert(sizeof(PpfMmsRootKeyV1) == 64, "PpfMmsRootKeyV1 size");
_Static_assert(sizeof(PpfMmsRootControlEventV1) == 24, "PpfMmsRootControlEventV1 size");
_Static_assert(sizeof(PpfMmsRootBodyV1) == 48, "PpfMmsRootBodyV1 size");
_Static_assert(sizeof(PpfMmsRootMotionSetV1) == 24, "PpfMmsRootMotionSetV1 size");
_Static_assert(sizeof(PpfMmsCollisionPairV1) == 12, "PpfMmsCollisionPairV1 size");
#endif

/* -------------------------------------------------------------------------
 * Real-core path (v2): the bridge drives the in-process solver library.
 * Vertices are world-space metres; triangles/tetrahedra index into the body's
 * own vertex block. kind: 0 dynamic PDRD, 1 static (hard pinned), 2 kinematic
 * (currently held like static until root motion lands).
 * ------------------------------------------------------------------------- */
enum {
    PPF_MMS_BODY_KIND_DYNAMIC = 0,
    PPF_MMS_BODY_KIND_STATIC = 1,
    PPF_MMS_BODY_KIND_KINEMATIC = 2
};

typedef struct PpfMmsBodyDescV2 {
    uint32_t header_size;       /* sizeof(PpfMmsBodyDescV2) */
    uint32_t version;           /* 1 */
    uint32_t body_id;
    uint32_t kind;
    uint32_t vertex_count;
    uint32_t triangle_count;
    uint32_t tetrahedron_count;
    const float* vertices;      /* vertex_count * 3, world metres */
    const uint32_t* triangles;  /* triangle_count * 3, local */
    const uint32_t* tetrahedra; /* tetrahedron_count * 4, local */
    float density;              /* kg/m^3 */
    float volume;               /* m^3 */
} PpfMmsBodyDescV2;

typedef struct PpfMmsSceneDescV2 {
    uint32_t header_size;       /* sizeof(PpfMmsSceneDescV2) */
    uint32_t version;           /* 2 */
    uint32_t body_count;
    uint32_t joint_count;
    const PpfMmsBodyDescV2* bodies;
    const PpfMmsJointSpring6DofV1* joints;
    float gravity[3];
    float world_scaling;        /* 1.0 for metres */
    float frame_dt;             /* default step, seconds */
    double fps;
    uint32_t flags;             /* reserved, 0 */
} PpfMmsSceneDescV2;

int32_t ppf_mms_create_v2(const PpfMmsSceneDescV2* scene, PpfMmsBridge** out);

/* Create with explicit disabled connected-collision owner pairs. This is the
 * supported path: the pairs are installed while the scene is built, before the
 * single-session guard's lifetime is visible to the caller. */
int32_t ppf_mms_create_v2_with_pairs(
    const PpfMmsSceneDescV2* scene,
    const PpfMmsCollisionPairV1* pairs,
    uint32_t count,
    PpfMmsBridge** out);

int32_t ppf_mms_set_joints_v1(PpfMmsBridge* bridge, const PpfMmsJointSpring6DofV1* joints, uint32_t count);

int32_t ppf_mms_create(const PpfMmsBodyDesc* descs, uint32_t count, PpfMmsBridge** out);
int32_t ppf_mms_step(PpfMmsBridge* bridge, const PpfMmsStepInput* input, PpfMmsStepOutput* output);
/* Serialize calls on each handle. Destroy every live handle and finish any
 * outstanding ABI calls before unloading. Destroy joins the world's workers. */
void ppf_mms_destroy(PpfMmsBridge* bridge);
/* Borrowed string owned by the bridge. Copy it before another call changes
 * this caller's diagnostic, or before the DLL is unloaded. */
const char* ppf_mms_last_error(void);
uint32_t ppf_mms_error_copy(char* buffer, uint32_t capacity);

#ifdef __cplusplus
}
#endif
