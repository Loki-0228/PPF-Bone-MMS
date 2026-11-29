#pragma once
#include <mms/physics_backend.h>
#include <cstdint>
#include <string>

namespace ppf::mms {

// Rest vertices already include the created orientation. The fitted delta
// acts on each of its three world-space basis vectors. Matrices are column-major.
inline void ComposeBridgeRotation(const float* created, const float* worldDelta, float* world) {
    for (int column = 0; column < 3; ++column) {
        for (int row = 0; row < 3; ++row) {
            float sum = 0.f;
            for (int k = 0; k < 3; ++k)
                sum += worldDelta[4 * k + row] * created[4 * column + k];
            world[4 * column + row] = sum;
        }
    }
}

// Returns true when the optional CUDA bridge DLL and CUDA backend DLL are
// staged alongside MmsPPFBone.dll.
bool CudaBridgeAvailable() noexcept;

// Releases any dynamically loaded CPU/CUDA bridge DLLs when the plugin tears down.
void UnloadBridgeApis() noexcept;

// Adapter onto ppf_mms_bridge.dll (CPU) or ppf_mms_bridge_cuda.dll (CUDA).
// It validates the whole MMS scene before touching the bridge; callers keep
// the local solver when Create returns null. Triangles are generated per body,
// vertices are world metres.
class BridgeWorld {
public:
    // maxSubsteps caps the per-host-step split the service-1.3 timing asks for;
    // the caller passes the live engine setting so a confirmed change applies.
    static BridgeWorld* Create(const MmsPhysicsSceneV1& scene, const MmsPhysicsSceneV1* mesh,
                               unsigned maxSubsteps, std::string& error, bool useCuda = false);
    MmsResult Step(const MmsPhysicsStepV1& step);
    ~BridgeWorld();
    BridgeWorld(const BridgeWorld&) = delete;
    BridgeWorld& operator=(const BridgeWorld&) = delete;
private:
    BridgeWorld() = default;
    struct Impl;
    Impl* impl_ = nullptr;
};

} // namespace ppf::mms
