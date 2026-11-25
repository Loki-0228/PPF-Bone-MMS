// ABI-HOST OWNED reference scene for the MMS 6DOF spring channel.
//
// This is the T1/T3/T7 scene from the spring6dof patch plan: two 0.25 m PDRD
// cubes, linear x limited [-0.1, 0.2] with k=50 N/m, c=2 Ns/m, equilibrium
// 0.05 m; linear y/z free; angular x limited [-0.3, 0.3] with k=0.5 Nm/rad,
// c=0.02 Nms/rad, equilibrium 0.25 rad; angular y/z free. Zero gravity for the
// equilibrium/damping assertions; ppf-bone owns the step-body wiring.
#pragma once
#include "ppf_mms_bridge.h"

namespace ppf_mms_joint_scene {

inline PpfMmsAxisSpringV1 Axis(uint32_t mode, float lower, float upper,
                               bool spring, float stiffness, float damping,
                               float equilibrium) {
    PpfMmsAxisSpringV1 axis{};
    axis.mode = mode;
    axis.lower = lower;
    axis.upper = upper;
    axis.spring_enabled = spring ? 1u : 0u;
    axis.stiffness = stiffness;
    axis.damping = damping;
    axis.equilibrium = equilibrium;
    return axis;
}

inline PpfMmsJointSpring6DofV1 ReferenceJoint() {
    PpfMmsJointSpring6DofV1 joint{};
    joint.header_size = sizeof(PpfMmsJointSpring6DofV1);
    joint.version = 1;
    joint.body_a = 0;
    joint.body_b = 1;
    joint.body_a_kind = 0;  // dynamic PDRD
    joint.body_b_kind = 0;
    joint.flags = (1u << 0) | (1u << 1) | (1u << 2);  // enabled, collide, linear frame A
    joint.coordinate_model = 1;
    // Body-local frames, column-major, identity rotation.
    joint.frame_a[0] = joint.frame_a[5] = joint.frame_a[10] = joint.frame_a[15] = 1.0f;
    joint.frame_a[13] = 0.2f;
    joint.frame_b[0] = joint.frame_b[5] = joint.frame_b[10] = joint.frame_b[15] = 1.0f;
    joint.frame_b[13] = -0.2f;
    joint.linear[0] = Axis(1, -0.1f, 0.2f, true, 50.0f, 2.0f, 0.05f);
    joint.linear[1] = Axis(0, 0.0f, 0.0f, false, 0.0f, 0.0f, 0.0f);
    joint.linear[2] = Axis(0, 0.0f, 0.0f, false, 0.0f, 0.0f, 0.0f);
    joint.angular[0] = Axis(1, -0.3f, 0.3f, true, 0.5f, 0.02f, 0.25f);
    joint.angular[1] = Axis(0, 0.0f, 0.0f, false, 0.0f, 0.0f, 0.0f);
    joint.angular[2] = Axis(0, 0.0f, 0.0f, false, 0.0f, 0.0f, 0.0f);
    joint.limit_weight_linear = 200000.0f;
    joint.limit_weight_angular = 2000.0f;
    return joint;
}

}  // namespace ppf_mms_joint_scene
