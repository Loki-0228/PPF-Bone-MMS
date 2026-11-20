#include "soft_world.hpp"

#include <barrier/cubic.hpp>
#include <energy/model/baraffwitkin.hpp>
#include <energy/model/hook.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <new>
#include <vector>

namespace ppf::mms {
namespace {
constexpr float minLength = 1e-6f;
constexpr float referenceHz = 60.f;

Vec3f Vector(const float* v) { return {v[0], v[1], v[2]}; }
bool Finite(const Vec3f& v) { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }

struct Node {
    Vec3f x, predicted, previous, gradient;
    float mass, diagonal;
    void Add(const Vec3f& force, float curvature) {
        gradient += force;
        diagonal += curvature;
    }
};

// Material coefficients are PMX values at 60 Hz. Scale by dt² because the
// energy uses mass-weighted inertia in displacement units.
float SpringScale(float stiffness, float seconds) {
    const float time = seconds * referenceHz;
    return std::clamp(stiffness, 0.f, 1.f) * time * time;
}

struct Face {
    std::array<uint32_t, 3> node;
    std::array<float, 3> u, v;
    float stiffness;
};

void AddLink(const MmsPhysicsSoftLinkV1& link, std::vector<Node>& nodes, float dt) {
    auto& a = nodes[link.node[0]];
    auto& b = nodes[link.node[1]];
    if ((b.x - a.x).squaredNorm() < minLength * minLength) return;
    const float curvature = (a.mass + b.mass) * 12.f * SpringScale(link.stiffness, dt);
    Mat3x2f gradient;
    Mat6x6f hessian;
    hook::make_diff_table(a.x, b.x, link.restLength, curvature * link.restLength, gradient, hessian);
    a.Add(gradient.col(0), a.mass && b.mass ? 2.f * curvature : curvature);
    b.Add(gradient.col(1), a.mass && b.mass ? 2.f * curvature : curvature);
}

void LimitStretch(const MmsPhysicsSoftLinkV1& link, std::vector<Node>& nodes) {
    const float stiffness = std::min(link.stiffness, 1.f);
    if (stiffness <= 0.f) return;
    auto& a = nodes[link.node[0]];
    auto& b = nodes[link.node[1]];
    const float inverseA = a.mass > 0 ? 1.f / a.mass : 0.f;
    const float inverseB = b.mass > 0 ? 1.f / b.mass : 0.f;
    if (inverseA + inverseB == 0.f) return;
    const Vec3f delta = b.x - a.x;
    const float length = delta.norm();
    // Stiff PMX cloth should remain nearly inextensible. Soft materials keep
    // more give, and zero-stiffness links exert no tensile constraint.
    const float limit = link.restLength * (1.03f + (1.f - stiffness) / stiffness);
    if (length <= limit) return;
    const Vec3f correction = delta * ((length - limit) / (length * (inverseA + inverseB)));
    a.x += correction * inverseA;
    b.x -= correction * inverseB;
}

void AddFace(const Face& face, std::vector<Node>& nodes) {
    auto& a = nodes[face.node[0]];
    auto& b = nodes[face.node[1]];
    auto& c = nodes[face.node[2]];
    const Vec3f ab = b.x - a.x, ac = c.x - a.x;
    Mat3x2f deformation;
    deformation.col(0) = ab * face.u[1] + ac * face.u[2];
    deformation.col(1) = ab * face.v[1] + ac * face.v[2];
    const auto gradient = BaraffWitkin::shear_gradient(deformation, face.stiffness);
    const Vec3f gradientU = gradient.col(0), gradientV = gradient.col(1);
    const float curvature = face.stiffness * (deformation.squaredNorm() +
        std::abs(deformation.col(0).dot(deformation.col(1))));
    for (std::size_t i = 0; i < face.node.size(); ++i) {
        const float u = face.u[i], v = face.v[i];
        nodes[face.node[i]].Add(gradientU * u + gradientV * v,
            3.f * curvature * (u*u + v*v));
    }
}

struct ContactTerm { Vec3f gradient = Vec3f::Zero(); float curvature = 0; };

ContactTerm Contact(const MmsPhysicsSoftContactV1& contact, const std::vector<Node>& nodes) {
    const Vec3f normal = Vector(contact.normal);
    Vec3f relative = Vec3f::Zero();
    Vec3f motion = -Vector(contact.surfaceMotion);
    float inverseMass = 0;
    for (uint32_t i = 0; i < contact.count; ++i) {
        const auto& node = nodes[contact.node[i]];
        const float weight = contact.weight[i];
        relative += node.x * weight;
        motion += (node.x - node.previous) * weight;
        if (node.mass > 0) inverseMass += weight * weight / node.mass;
    }
    if (inverseMass <= 0) return {};
    const float gap = relative.dot(normal) + contact.offset;
    const float gradient = cubic::gradient(gap, contact.width, 0);
    if (gradient == 0) return {};
    const float strength = 24.f / inverseMass;
    const Vec3f tangent = motion - normal * motion.dot(normal);
    const float friction = std::clamp(contact.friction, 0.f, 1.f) * -gradient /
        std::max(contact.width, tangent.norm());
    return {(normal * gradient + tangent * friction) * strength,
        strength * (cubic::curvature(gap, contact.width, 0) + friction)};
}

void AddContact(const MmsPhysicsSoftContactV1& contact, std::vector<Node>& nodes) {
    const auto term = Contact(contact, nodes);
    for (uint32_t i = 0; i < contact.count; ++i) {
        const float weight = contact.weight[i];
        const float rowScale = contact.count == 1 ? 1.f : 2.f * std::abs(weight);
        nodes[contact.node[i]].Add(term.gradient * weight, term.curvature * rowScale);
    }
}

float AnchorStrength(const MmsPhysicsSoftAnchorV1& anchor, const Node& node, float dt) {
    return node.mass * 1024.f * SpringScale(anchor.stiffness, dt);
}

void Store(float* target, const Vec3f& value) {
    for (int axis = 0; axis < 3; ++axis) target[axis] = value[axis];
}

MmsResult Solve(const MmsPhysicsSoftStepV1& step) {
    const float dt = step.seconds;
    std::vector<Node> nodes;
    nodes.reserve(step.nodeCount);
    for (uint32_t i = 0; i < step.nodeCount; ++i) {
        const auto& n = step.nodes[i];
        const Vec3f predicted = Vector(n.predicted), previous = Vector(n.previous);
        if (!Finite(predicted) || !Finite(previous) || !std::isfinite(n.inverseMass) || n.inverseMass < 0)
            return MMS_E_ARGUMENT;
        nodes.push_back({predicted, predicted, previous, Vec3f::Zero(), n.inverseMass > 0 ? 1.f / n.inverseMass : 0.f, 0});
    }
    const auto valid = [&](uint32_t node) { return node < nodes.size(); };
    for (uint32_t i = 0; i < step.linkCount; ++i) {
        const auto& link = step.links[i];
        if (!valid(link.node[0]) || !valid(link.node[1]) || !std::isfinite(link.restLength) ||
            link.restLength <= 0 || !std::isfinite(link.stiffness)) return MMS_E_ARGUMENT;
    }
    std::vector<Face> faces;
    faces.reserve(step.faceCount);
    for (uint32_t i = 0; i < step.faceCount; ++i) {
        const auto& face = step.faces[i];
        const auto [a,b,c] = face.node;
        const auto [ab,ac,bc] = face.restLength;
        if (!valid(a) || !valid(b) || !valid(c) || !std::isfinite(ab) || !std::isfinite(ac) ||
            !std::isfinite(bc) || !std::isfinite(face.shearStiffness)) return MMS_E_ARGUMENT;
        if (ab < minLength || ac < minLength || bc < minLength) continue;
        const float x = (ab*ab + ac*ac - bc*bc) / (2.f * ab);
        const float height2 = ac*ac - x*x;
        if (height2 < minLength * minLength) continue;
        const float inverseHeight = 1.f / std::sqrt(height2);
        const float inverseBase = 1.f / ab;
        const float v1 = -x * inverseBase * inverseHeight;
        const float stiffness = (nodes[a].mass + nodes[b].mass + nodes[c].mass) *
            (ab*ab + ac*ac + bc*bc) * SpringScale(face.shearStiffness, dt);
        faces.push_back({{a,b,c}, {-inverseBase, inverseBase, 0}, {-v1-inverseHeight, v1, inverseHeight}, stiffness});
    }
    for (uint32_t i = 0; i < step.anchorCount; ++i) {
        const auto& a = step.anchors[i];
        if (!valid(a.node) || !Finite(Vector(a.target)) || !std::isfinite(a.stiffness)) return MMS_E_ARGUMENT;
    }
    for (uint32_t i = 0; i < step.contactCount; ++i) {
        const auto& c = step.contacts[i];
        if (!(c.count == 1 || c.count == 4) || !Finite(Vector(c.normal)) || !std::isfinite(c.offset) ||
            !std::isfinite(c.width) || c.width <= 0 || !std::isfinite(c.friction) ||
            !Finite(Vector(c.surfaceMotion))) return MMS_E_ARGUMENT;
        for (uint32_t j = 0; j < c.count; ++j)
            if (!valid(c.node[j]) || !std::isfinite(c.weight[j])) return MMS_E_ARGUMENT;
    }
    // Majorized Newton updates for the PPF energy followed by mass-weighted
    // stretch limits. Alternating traversal propagates tension in both
    // directions through dense meshes with a small iteration budget.
    for (uint32_t iteration = 0; iteration < std::clamp(step.iterations, 1u, 64u); ++iteration) {
        for (auto& node : nodes) {
            node.gradient = (node.x - node.predicted) * node.mass;
            node.diagonal = node.mass;
        }
        for (uint32_t i = 0; i < step.linkCount; ++i) AddLink(step.links[i], nodes, dt);
        for (const auto& face : faces) AddFace(face, nodes);
        for (uint32_t i = 0; i < step.anchorCount; ++i) {
            const auto& anchor = step.anchors[i];
            auto& node = nodes[anchor.node];
            const float strength = AnchorStrength(anchor, node, dt);
            node.Add((node.x - Vector(anchor.target)) * strength, strength);
        }
        for (uint32_t i = 0; i < step.contactCount; ++i) AddContact(step.contacts[i], nodes);
        for (auto& node : nodes)
            if (node.mass > 0) node.x -= node.gradient * (.8f / node.diagonal);
        for (uint32_t i = 0; i < step.linkCount; ++i) {
            const auto index = iteration % 2 ? step.linkCount - i - 1 : i;
            LimitStretch(step.links[index], nodes);
        }
    }
    for (const auto& node : nodes) if (!Finite(node.x)) return MMS_E_FAILED;
    for (uint32_t i = 0; i < step.nodeCount; ++i) Store(step.positions[i].position, nodes[i].x);
    if (step.anchorReactions) for (uint32_t i = 0; i < step.anchorCount; ++i) {
        const auto& a = step.anchors[i];
        const auto& node = nodes[a.node];
        Store(step.anchorReactions[i].impulse, (node.x - Vector(a.target)) * (AnchorStrength(a, node, dt) / dt));
    }
    if (step.contactReactions) for (uint32_t i = 0; i < step.contactCount; ++i) {
        const auto& c = step.contacts[i];
        Store(step.contactReactions[i].impulse, c.count == 1 ? Contact(c, nodes).gradient / dt : Vec3f::Zero());
    }
    return MMS_OK;
}
}

MmsResult MMS_CALL StepSoftWorld(void*, const MmsPhysicsSoftStepV1* step) noexcept {
    if (!step || step->h.size < sizeof(*step)) return MMS_E_ARGUMENT;
    if (step->h.major != 1 || step->h.minor != 0) return MMS_E_VERSION;
    if (!std::isfinite(step->seconds) || step->seconds <= 0 || (step->nodeCount && (!step->nodes || !step->positions)) ||
        (step->linkCount && !step->links) || (step->faceCount && !step->faces) ||
        (step->anchorCount && !step->anchors) || (step->contactCount && !step->contacts)) return MMS_E_ARGUMENT;
    try { return Solve(*step); }
    catch (const std::bad_alloc&) { return MMS_E_MEMORY; }
    catch (...) { return MMS_E_FAILED; }
}
}
