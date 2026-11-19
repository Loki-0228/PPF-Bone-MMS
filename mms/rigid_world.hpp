#pragma once

#include <mms/physics_backend.h>

namespace ppf::mms {

inline constexpr uint64_t capabilities = MMS_PHYSICS_CAP_SPHERE | MMS_PHYSICS_CAP_BOX |
    MMS_PHYSICS_CAP_CAPSULE_Y | MMS_PHYSICS_CAP_PLANE | MMS_PHYSICS_CAP_KINEMATIC |
    MMS_PHYSICS_CAP_SPRING_6DOF;

MmsResult MMS_CALL CreateWorld(void*, const MmsPhysicsSceneV1*, MmsPhysicsWorld*) noexcept;
MmsResult MMS_CALL StepWorld(void*, MmsPhysicsWorld, const MmsPhysicsStepV1*) noexcept;
void MMS_CALL DestroyWorld(void*, MmsPhysicsWorld) noexcept;

} // namespace ppf::mms
