#pragma once
#include <mms/physics_backend.h>
#include <cstdint>
#include <string>

namespace ppf::mms {

// Box-only adapter onto ppf_mms_bridge.dll. It validates the whole MMS scene
// before touching the bridge; callers keep the local solver when Create returns
// null. Triangles are generated per body, vertices are world metres.
class BridgeWorld {
public:
    // maxSubsteps caps the per-host-step split the service-1.3 timing asks for;
    // the caller passes the live engine setting so a confirmed change applies.
    static BridgeWorld* Create(const MmsPhysicsSceneV1& scene, const MmsPhysicsSceneV1_1* mesh,
                               unsigned maxSubsteps, std::string& error);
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
