#pragma once

#include <mms/physics_backend.h>

#include <cstdint>
#include <memory>

class btCollisionShape;

namespace ppf::mms {

// Build the local collision surface of a rigid PDRD body once per scene.
std::unique_ptr<btCollisionShape> BuildCollisionProxy(const MmsPhysicsBodyV1& body);

// Build a convex hull from body-local points supplied through the service-1.5
// scene extension. Returns null when the cloud is degenerate (coincident,
// collinear or coplanar) or the hull cannot be built, so the caller keeps the
// primitive proxy. Dense clouds are reduced before the shape reaches Bullet's
// contact generation.
std::unique_ptr<btCollisionShape> BuildHullProxy(const float* points, uint32_t pointCount, float margin);

// Vertex count of the most recently built host hull. Diagnostic hook used by
// mms_ppf_smoke to assert the reduction capacity; not part of the physics ABI.
uint32_t LastHullVertexCount() noexcept;

} // namespace ppf::mms