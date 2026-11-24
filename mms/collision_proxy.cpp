#include "collision_proxy.hpp"

#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletCollision/CollisionShapes/btStaticPlaneShape.h>

#include <cmath>
#include <initializer_list>
#include <numbers>
#include <stdexcept>

namespace ppf::mms {
namespace {

void AddBox(btConvexHullShape& hull, const float* halfExtent) {
    for (int x : {-1, 1}) {
        for (int y : {-1, 1}) {
            for (int z : {-1, 1}) {
                hull.addPoint({x * halfExtent[0], y * halfExtent[1], z * halfExtent[2]}, false);
            }
        }
    }
}

void AddRoundSurface(btConvexHullShape& hull, float radius, float halfLength) {
    // Latitude rings around local Y follow the round bone proxies in
    // blender_addon/models/proxy_generation.py. Omit the second equator for a sphere.
    constexpr int segments = 12;
    constexpr int layers = 4;
    constexpr float ringStep = std::numbers::pi_v<float> / (2 * layers);
    constexpr float sectorStep = 2 * std::numbers::pi_v<float> / segments;

    hull.addPoint({0, -halfLength - radius, 0}, false);
    hull.addPoint({0, halfLength + radius, 0}, false);
    for (int level = 1 - layers; level < layers; ++level) {
        const float angle = level * ringStep;
        const float y = radius * std::sin(angle) + (level < 0 ? -halfLength : halfLength);
        const float ringRadius = radius * std::cos(angle);
        for (int segment = 0; segment < segments; ++segment) {
            const float azimuth = segment * sectorStep;
            const float x = ringRadius * std::cos(azimuth);
            const float z = ringRadius * std::sin(azimuth);
            hull.addPoint({x, y, z}, false);
            if (level == 0 && halfLength > 0) hull.addPoint({x, -halfLength, z}, false);
        }
    }
}

} // namespace

std::unique_ptr<btCollisionShape> BuildCollisionProxy(const MmsPhysicsBodyV1& body) {
    if (body.shape == MMS_PHYSICS_SHAPE_PLANE) {
        return std::make_unique<btStaticPlaneShape>(
            btVector3{body.plane[0], body.plane[1], body.plane[2]}, body.plane[3]);
    }

    auto hull = std::make_unique<btConvexHullShape>();
    if (body.shape == MMS_PHYSICS_SHAPE_BOX) {
        AddBox(*hull, body.size);
    } else {
        const float halfLength = body.shape == MMS_PHYSICS_SHAPE_CAPSULE_Y ? body.size[1] * .5f : 0.f;
        AddRoundSurface(*hull, body.size[0], halfLength);
    }
    // The MMS dimensions already describe the exterior surface. Use the
    // fitted polyhedral features in the contact manifold without inflating it.
    hull->setMargin(0);
    hull->recalcLocalAabb();
    if (!hull->initializePolyhedralFeatures()) throw std::runtime_error("invalid rigid collision proxy");
    return hull;
}

} // namespace ppf::mms
