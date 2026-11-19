#include "ppf_kernels.hpp"

// Keep the neutral PPF headers separate from the collision library's global types.
#include <barrier/cubic.hpp>
#include <energy/model/pdrd_rigid.kernel.cpp>

namespace ppf::mms {

BarrierDerivatives CubicBarrier(float gap, float width) {
    return {cubic::gradient(gap, width, 0.f), cubic::curvature(gap, width, 0.f)};
}

KernelVec3 PointTorque(const KernelVec3& arm, const KernelVec3& force) {
    const auto torque = pdrd_restrict_torque(Vec3f(arm[0], arm[1], arm[2]), Vec3f(force[0], force[1], force[2]));
    return {torque[0], torque[1], torque[2]};
}

KernelMat3 RotationIncrement(const KernelVec3& angle) {
    const auto r = pdrd_exp_so3(Vec3f(angle[0], angle[1], angle[2]));
    return {r(0, 0), r(0, 1), r(0, 2), r(1, 0), r(1, 1), r(1, 2), r(2, 0), r(2, 1), r(2, 2)};
}

} // namespace ppf::mms
