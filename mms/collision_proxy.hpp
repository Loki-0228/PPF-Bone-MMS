#pragma once

#include <mms/physics_backend.h>
#include <memory>

class btCollisionShape;

namespace ppf::mms {

// Build the local collision surface of a rigid PDRD body once per scene.
std::unique_ptr<btCollisionShape> BuildCollisionProxy(const MmsPhysicsBodyV1& body);

// Build a convex hull from body-local points supplied through the service-1.5
// scene extension. Returns null when the cloud is degenerate (coincident,
// collinear or coplanar) or the hull cannot be built, so the caller keeps the
// primitive proxy.
std::unique_ptr<btCollisionShape> BuildHullProxy(const float* points, uint32_t pointCount, float margin);

} // namespace ppf::mms
