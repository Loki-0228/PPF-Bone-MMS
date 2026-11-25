#include "collision_proxy.hpp"

#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletCollision/CollisionShapes/btShapeHull.h>
#include <BulletCollision/CollisionShapes/btStaticPlaneShape.h>

#include <windows.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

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

// Dense host clouds are reduced to this many representative vertices before
// they reach Bullet's contact generation. The threshold keeps small hand-built
// proxies exact; the capacity matches the contact solver's practical budget.
constexpr uint32_t hullReductionThreshold = 32;
constexpr uint32_t hullReductionCapacity = 64;
std::atomic<uint32_t> lastHullVertexCount{0};

std::unique_ptr<btCollisionShape> BuildConvexShape(const btVector3* vertices, uint32_t count, float margin) {
    if (!vertices || count < 4) return nullptr;
    auto hull = std::make_unique<btConvexHullShape>();
    for (uint32_t i = 0; i < count; ++i) hull->addPoint(vertices[i], false);
    hull->setMargin(std::max(0.f, margin));
    hull->recalcLocalAabb();
    if (!hull->initializePolyhedralFeatures()) return nullptr;
    return hull;
}

std::vector<btVector3> SelectHullVertices(const btVector3* vertices, uint32_t count, uint32_t capacity) {
    std::vector<uint32_t> chosen;
    chosen.reserve(capacity);
    // Seed with the six axis extremes so the reduced hull keeps the cloud's
    // extents; ties use the lowest index, so the subset is deterministic.
    for (int axis = 0; axis < 3 && chosen.size() < capacity; ++axis) {
        uint32_t minimumIndex = 0;
        uint32_t maximumIndex = 0;
        for (uint32_t i = 1; i < count; ++i) {
            if (vertices[i][axis] < vertices[minimumIndex][axis]) minimumIndex = i;
            if (vertices[i][axis] > vertices[maximumIndex][axis]) maximumIndex = i;
        }
        for (uint32_t index : {minimumIndex, maximumIndex}) {
            if (std::find(chosen.begin(), chosen.end(), index) == chosen.end()) chosen.push_back(index);
            if (chosen.size() >= capacity) break;
        }
    }
    std::vector<btScalar> minimumDistance2(count, std::numeric_limits<btScalar>::infinity());
    for (uint32_t index : chosen) {
        for (uint32_t i = 0; i < count; ++i) {
            minimumDistance2[i] = std::min(minimumDistance2[i], vertices[i].distance2(vertices[index]));
        }
    }
    while (chosen.size() < capacity) {
        uint32_t best = 0;
        bool found = false;
        for (uint32_t i = 0; i < count; ++i) {
            if (std::find(chosen.begin(), chosen.end(), i) != chosen.end()) continue;
            if (!found || minimumDistance2[i] > minimumDistance2[best]) {
                best = i;
                found = true;
            }
        }
        if (!found) break;
        chosen.push_back(best);
        for (uint32_t i = 0; i < count; ++i) {
            minimumDistance2[i] = std::min(minimumDistance2[i], vertices[i].distance2(vertices[best]));
        }
    }
    std::sort(chosen.begin(), chosen.end());
    std::vector<btVector3> result;
    result.reserve(chosen.size());
    for (uint32_t index : chosen) result.push_back(vertices[index]);
    return result;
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

std::unique_ptr<btCollisionShape> BuildHullProxy(const float* points, uint32_t pointCount, float margin) {
    if (!points || pointCount < 4) return nullptr;
    // A hull needs a three-dimensional point cloud. Judge the rank from the
    // covariance: coincident, collinear and coplanar clouds have a zero
    // determinant relative to their own scale and fall back to the primitive.
    constexpr btScalar coincidenceTolerance = 1e-5f;
    constexpr btScalar rankTolerance = 1e-6f;
    constexpr btScalar infinityValue = std::numeric_limits<btScalar>::infinity();
    btVector3 minimum(infinityValue, infinityValue, infinityValue);
    btVector3 maximum(-infinityValue, -infinityValue, -infinityValue);
    btVector3 mean(0, 0, 0);
    for (uint32_t i = 0; i < pointCount; ++i) {
        const btVector3 point{points[i * 3], points[i * 3 + 1], points[i * 3 + 2]};
        if (!std::isfinite(point.x()) || !std::isfinite(point.y()) || !std::isfinite(point.z())) return nullptr;
        minimum.setMin(point);
        maximum.setMax(point);
        mean += point;
    }
    mean /= static_cast<btScalar>(pointCount);
    if ((maximum - minimum).length() <= coincidenceTolerance) return nullptr;

    btMatrix3x3 covariance(0, 0, 0, 0, 0, 0, 0, 0, 0);
    for (uint32_t i = 0; i < pointCount; ++i) {
        const btVector3 offset{points[i * 3], points[i * 3 + 1], points[i * 3 + 2]};
        const btVector3 delta = offset - mean;
        covariance[0][0] += delta.x() * delta.x();
        covariance[1][1] += delta.y() * delta.y();
        covariance[2][2] += delta.z() * delta.z();
        covariance[0][1] += delta.x() * delta.y();
        covariance[0][2] += delta.x() * delta.z();
        covariance[1][2] += delta.y() * delta.z();
    }
    const btScalar inverseCount = 1.f / static_cast<btScalar>(pointCount);
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) covariance[row][column] *= inverseCount;
    }
    covariance[1][0] = covariance[0][1];
    covariance[2][0] = covariance[0][2];
    covariance[2][1] = covariance[1][2];
    const btScalar trace = covariance[0][0] + covariance[1][1] + covariance[2][2];
    const btScalar determinant = covariance.determinant();
    if (!(trace > 0) || !std::isfinite(trace) || !std::isfinite(determinant)) return nullptr;
    const btScalar isotropic = trace * trace * trace / 27.f;
    if (!(isotropic > 0) || !std::isfinite(isotropic) || determinant <= isotropic * rankTolerance) return nullptr;

    // Diagnostics A/B switch: MMS_PPF_HULL_SIMPLIFY=0 keeps the full point
    // cloud. Read at world creation (this call runs once per body then).
    wchar_t simplifyValue[8]{};
    const DWORD simplifyLength = GetEnvironmentVariableW(L"MMS_PPF_HULL_SIMPLIFY", simplifyValue, 8);
    const bool simplifyHull = !(simplifyLength > 0 && simplifyValue[0] == L'0');

    // Dense clouds dominate contact generation. Above the threshold, compute
    // the exact hull with btShapeHull and keep at most 64 representative
    // vertices (farthest-point sampling over the hull); the caller still
    // derives feature/radius from the full original cloud. Any reduction
    // failure falls back to the complete point cloud.
    if (simplifyHull && pointCount > hullReductionThreshold) {
        btConvexHullShape source;
        for (uint32_t i = 0; i < pointCount; ++i) {
            source.addPoint({points[i * 3], points[i * 3 + 1], points[i * 3 + 2]}, false);
        }
        source.setMargin(0);
        source.recalcLocalAabb();
        btShapeHull shapeHull(&source);
        if (shapeHull.buildHull(0.f) && shapeHull.numVertices() >= 4) {
            const btVector3* hullVertices = shapeHull.getVertexPointer();
            const uint32_t hullVertexCount = static_cast<uint32_t>(shapeHull.numVertices());
            const std::vector<btVector3> selected = hullVertexCount <= hullReductionCapacity
                ? std::vector<btVector3>(hullVertices, hullVertices + hullVertexCount)
                : SelectHullVertices(hullVertices, hullVertexCount, hullReductionCapacity);
            if (auto reduced = BuildConvexShape(selected.data(), static_cast<uint32_t>(selected.size()), margin)) {
                lastHullVertexCount.store(static_cast<uint32_t>(selected.size()), std::memory_order_relaxed);
                return reduced;
            }
        }
    }
    std::vector<btVector3> vertices;
    vertices.reserve(pointCount);
    for (uint32_t i = 0; i < pointCount; ++i) {
        vertices.emplace_back(points[i * 3], points[i * 3 + 1], points[i * 3 + 2]);
    }
    auto full = BuildConvexShape(vertices.data(), pointCount, margin);
    if (full) lastHullVertexCount.store(pointCount, std::memory_order_relaxed);
    return full;
}

uint32_t LastHullVertexCount() noexcept {
    return lastHullVertexCount.load(std::memory_order_relaxed);
}

} // namespace ppf::mms
