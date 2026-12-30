/*
 * PhysicsSystem.cpp
 */

#include "PhysicsSystem.h"

#include <unordered_set>

namespace BulletEngine {
namespace ecs {
namespace systems {

PhysicsSystem::PhysicsSystem()
{
    m_physicsWorld.setContactListener(this);
}

Entity PhysicsSystem::entityOf(const BulletPhysics::collision::collider::Collider* collider) const
{
    const auto it = m_owners.find(collider);
    return it != m_owners.end() ? it->second : INVALID_ENTITY;
}

void PhysicsSystem::report(ContactPhase phase, BulletPhysics::collision::collider::Collider* a, BulletPhysics::collision::collider::Collider* b, const glm::vec3& point, const glm::vec3& normal, float depth)
{
    const Entity first = entityOf(a);
    const Entity second = entityOf(b);

    if (first == INVALID_ENTITY || second == INVALID_ENTITY)
    {
        return;
    }

    const bool trigger = (a && a->isTrigger()) || (b && b->isTrigger());

    // normal away from receiver
    m_events.push_back({phase, first, second, point, normal, depth, trigger});
    m_events.push_back({phase, second, first, point, -normal, depth, trigger});
}

void PhysicsSystem::onContactBegin(const BulletPhysics::collision::Manifold& manifold)
{
    const auto& info = manifold.info;

    const glm::vec3 normal{static_cast<float>(info.normal.x), static_cast<float>(info.normal.y), static_cast<float>(info.normal.z)};

    glm::vec3 point{};

    if (info.pointCount > 0)
    {
        const auto& position = info.points[0].position;
        point = {static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z)};
    }

    report(ContactPhase::Begin, manifold.colliderA, manifold.colliderB, point, normal, static_cast<float>(info.penetration));
}

void PhysicsSystem::onContactEnd(BulletPhysics::collision::collider::Collider* a, BulletPhysics::collision::collider::Collider* b)
{
    report(ContactPhase::End, a, b, {}, {}, 0.0f);
}

RayResult PhysicsSystem::raycast(const glm::vec3& origin, const glm::vec3& direction, float distance, BulletPhysics::collision::collider::LayerMask mask) const
{
    const float length = glm::length(direction);

    // ray without direction hits nothing
    if (length == 0.0f)
    {
        return {};
    }

    const glm::vec3 unit = direction / length;

    BulletPhysics::collision::Ray ray;
    ray.origin = {origin.x, origin.y, origin.z};
    ray.direction = {unit.x, unit.y, unit.z};
    ray.maxDistance = distance;

    BulletPhysics::collision::RayHit hit;

    if (!m_physicsWorld.raycast(ray, hit, mask))
    {
        return {};
    }

    const glm::vec3 point{static_cast<float>(hit.point.x), static_cast<float>(hit.point.y), static_cast<float>(hit.point.z)};
    const glm::vec3 normal{static_cast<float>(hit.normal.x), static_cast<float>(hit.normal.y), static_cast<float>(hit.normal.z)};

    return {true, entityOf(hit.collider), point, normal, static_cast<float>(hit.distance)};
}

void PhysicsSystem::watch(World& world)
{
    world.addListener([this, &world](Entity entity) { detach(world, entity); });

    world.addDetachListener([this, &world](Entity entity, const Component& component) {
        if (dynamic_cast<const RigidBodyComponent*>(&component))
        {
            removeBody(world, entity);
        }
        else if (dynamic_cast<const ColliderComponent*>(&component))
        {
            detach(world, entity);
        }
    });
}

// raw pointers in world, remove before free
void PhysicsSystem::removeBody(World& world, Entity entity)
{
    if (auto* component = world.get<RigidBodyComponent>(entity))
    {
        m_physicsWorld.removeBody(&component->body);
    }

    // next body takes pose from transform
    if (const auto it = m_parts.find(entity); it != m_parts.end())
    {
        it->second.published.reset();
    }
}

void PhysicsSystem::detach(World& world, Entity entity)
{
    removeBody(world, entity);

    const auto it = m_parts.find(entity);

    if (it == m_parts.end())
    {
        return;
    }

    removeCollider(it->second.collider.get());
    m_parts.erase(it);
}

// world drops contacts without end event
void PhysicsSystem::removeCollider(BulletPhysics::collision::collider::Collider* collider)
{
    if (!collider)
    {
        return;
    }

    for (const BulletPhysics::collision::Manifold& contact : m_physicsWorld.getContacts())
    {
        if (contact.colliderA == collider || contact.colliderB == collider)
        {
            onContactEnd(contact.colliderA, contact.colliderB);
        }
    }

    m_physicsWorld.removeCollider(collider);
    m_owners.erase(collider);
}

void PhysicsSystem::replaceCollider(Entity entity, Part& part, const ColliderComponent* component, RigidBodyComponent* body)
{
    const auto collider = component ? component->collider : nullptr;

    if (part.collider == collider)
    {
        return;
    }

    removeCollider(part.collider.get());

    // collider joins only together with body
    if (body)
    {
        m_physicsWorld.removeBody(&body->body);
    }

    part.collider = collider;

    if (collider)
    {
        m_owners.emplace(collider.get(), entity);
    }
}

PhysicsSystem::Pose PhysicsSystem::poseOf(const TransformComponent& component)
{
    return {component.transform.getLocalPosition(), component.transform.getLocalRotation()};
}

void PhysicsSystem::update(World& world, float dt)
{
    sync(world, false);

    m_physicsWorld.update(dt);

    publishTransforms(world);
}

void PhysicsSystem::step(World& world, float dt)
{
    sync(world, false);

    m_physicsWorld.step(dt);

    publishTransforms(world);
}

void PhysicsSystem::sync(World& world, bool adoptPoses)
{
    std::unordered_set<const BulletPhysics::dynamics::RigidBody*> alive;

    for (auto entity : world.getEntities())
    {
        auto* colliderComponent = world.get<ColliderComponent>(entity);
        auto* collider = colliderComponent ? colliderComponent->collider.get() : nullptr;
        auto* rigidBodyComponent = world.get<RigidBodyComponent>(entity);

        if (!collider && !rigidBodyComponent)
        {
            continue;
        }

        Part& part = m_parts[entity];
        replaceCollider(entity, part, colliderComponent, rigidBodyComponent);

        const auto* transformComponent = world.get<TransformComponent>(entity);

        // no body, pose from transform
        if (!rigidBodyComponent)
        {
            part.published.reset();

            if (transformComponent)
            {
                const glm::vec3 position = transformComponent->transform.getPosition();
                const glm::quat rotation = transformComponent->transform.getRotation();

                collider->place({position.x, position.y, position.z}, {rotation.w, rotation.x, rotation.y, rotation.z});
            }

            m_physicsWorld.addCollider(collider);
            continue;
        }

        alive.insert(&rigidBodyComponent->body);

        // new body or moved from outside
        const bool moved = transformComponent && part.published != poseOf(*transformComponent);

        // transform owns pose until play
        if (transformComponent && (adoptPoses || moved))
        {
            const glm::vec3 position = transformComponent->transform.getPosition();
            const glm::quat rotation = transformComponent->transform.getRotation();

            rigidBodyComponent->body.setPosition({position.x, position.y, position.z});
            rigidBodyComponent->body.setOrientation({rotation.w, rotation.x, rotation.y, rotation.z});
        }

        // inertia from shape and mass
        if (collider)
        {
            rigidBodyComponent->body.setInverseInertiaLocal(collider->inverseInertia(rigidBodyComponent->body.getMass()));
        }

        // no duplicates in world
        m_physicsWorld.addBody(&rigidBodyComponent->body, collider);
    }

    const auto& bodies = m_physicsWorld.getBodies();

    for (size_t i = bodies.size(); i > 0; i--)
    {
        auto* body = bodies[i - 1];

        if (alive.count(body) == 0)
        {
            m_physicsWorld.removeBody(body);
        }
    }
}

void PhysicsSystem::publishTransforms(World& world)
{
    for (auto entity : world.getEntities())
    {
        auto* rigidBodyComponent = world.get<RigidBodyComponent>(entity);
        auto* transformComponent = world.get<TransformComponent>(entity);

        if (!rigidBodyComponent || !transformComponent)
        {
            continue;
        }

        const auto& position = rigidBodyComponent->body.getPosition();
        const auto& orientation = rigidBodyComponent->body.getOrientation();

        transformComponent->transform.setPosition({
            static_cast<float>(position.x),
            static_cast<float>(position.y),
            static_cast<float>(position.z)
        });

        transformComponent->transform.setRotation({
            static_cast<float>(orientation.w),
            static_cast<float>(orientation.x),
            static_cast<float>(orientation.y),
            static_cast<float>(orientation.z)
        });

        m_parts[entity].published = poseOf(*transformComponent);
    }
}

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
