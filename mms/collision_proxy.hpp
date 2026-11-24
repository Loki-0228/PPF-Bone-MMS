#pragma once

#include <mms/physics_backend.h>
#include <memory>

class btCollisionShape;

namespace ppf::mms {

// Build the local collision surface of a rigid PDRD body once per scene.
std::unique_ptr<btCollisionShape> BuildCollisionProxy(const MmsPhysicsBodyV1& body);

} // namespace ppf::mms
