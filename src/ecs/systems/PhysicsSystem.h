/*
 * PhysicsSystem.h
 */

#pragma once

#include "ecs/Ecs.h"
#include "ecs/Components.h"
#include "ecs/systems/PhysicsEvents.h"

#include "dynamics/PhysicsWorld.h"
#include "dynamics/contact/ContactListener.h"

#include <memory>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace BulletEngine {
namespace ecs {
namespace systems {

class PhysicsSystem : public BulletPhysics::dynamics::IContactListener {
public:
    PhysicsSystem();

    // simulation
    void update(World& world, float dt);    // own clock, several steps
    void step(World& world, float dt);      // one step
    void sync(World& world, bool adoptPoses = true);

    // contents
    void watch(World& world);     // body removed with entity or component

    // contacts
    const std::vector<BulletPhysics::collision::Manifold>& getContacts() const { return m_physicsWorld.getContacts(); }
    std::vector<ContactEvent> takeEvents() { return std::exchange(m_events, {}); }

    bool raycast(const BulletPhysics::collision::Ray& ray, BulletPhysics::collision::RayHit& outHit) const { return m_physicsWorld.raycast(ray, outHit); }
    RayResult raycast(const glm::vec3& origin, const glm::vec3& direction, float distance, BulletPhysics::collision::collider::LayerMask mask = BulletPhysics::collision::collider::LAYER_ALL) const;

private:
    struct Pose {
        glm::vec3 position;
        glm::quat rotation;

        bool operator==(const Pose&) const = default;
    };

    struct Part {
        std::shared_ptr<BulletPhysics::collision::collider::Collider> collider;     // outlives component until next sync
        std::optional<Pose> published;                                              // in parent space
    };

    static Pose poseOf(const TransformComponent& component);

    // mid step, only queue events
    void onContactBegin(const BulletPhysics::collision::Manifold& manifold) override;
    void onContactEnd(BulletPhysics::collision::collider::Collider* a, BulletPhysics::collision::collider::Collider* b) override;

    void report(ContactPhase phase, BulletPhysics::collision::collider::Collider* a, BulletPhysics::collision::collider::Collider* b, const glm::vec3& point, const glm::vec3& normal, float depth);

    Entity entityOf(const BulletPhysics::collision::collider::Collider* collider) const;

    void detach(World& world, Entity entity);     // until next sync
    void removeBody(World& world, Entity entity);
    void replaceCollider(Entity entity, Part& part, const ColliderComponent* component, RigidBodyComponent* body);
    void removeCollider(BulletPhysics::collision::collider::Collider* collider);

    void publishTransforms(World& world);

    BulletPhysics::dynamics::PhysicsWorld m_physicsWorld;
    std::unordered_map<Entity, Part> m_parts;
    std::unordered_map<const BulletPhysics::collision::collider::Collider*, Entity> m_owners;

    std::vector<ContactEvent> m_events;
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
