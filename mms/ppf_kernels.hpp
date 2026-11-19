#pragma once

#include <array>

namespace ppf::mms {

using KernelVec3 = std::array<float, 3>;
using KernelMat3 = std::array<float, 9>;

struct BarrierDerivatives {
    float gradient, curvature;
};

BarrierDerivatives CubicBarrier(float gap, float width);
KernelVec3 PointTorque(const KernelVec3& arm, const KernelVec3& force);
KernelMat3 RotationIncrement(const KernelVec3& angle);

} // namespace ppf::mms
