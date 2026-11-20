#pragma once

#include <mms/physics_backend.h>

namespace ppf::mms {
MmsResult MMS_CALL StepSoftWorld(void*, const MmsPhysicsSoftStepV1*) noexcept;
}
