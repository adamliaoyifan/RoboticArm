#pragma once
// Numerical geometry policy. Never changes scene geometry, unknown semantics,
// explicit ACM/support permissions, or force-control/execution authority.
#include <cmath>
#include <memory>
#include <set>
#include <stdexcept>
#include <utility>
#include <moveit/planning_scene/planning_scene.h>
#include <luggage_planning/collision_policy_value.hpp>

namespace luggage_planning {
// Only these body combinations can establish numerical clearance in a
// robot collision query. In particular, touching robot links fail at depth 0.
inline bool numericalContactPair(collision_detection::BodyType a, collision_detection::BodyType b) {
  using namespace collision_detection::BodyTypes;
  if (a == WORLD_OBJECT) return b == ROBOT_LINK || b == ROBOT_ATTACHED;
  if (a == ROBOT_LINK) return b == WORLD_OBJECT || b == ROBOT_ATTACHED;
  return a == ROBOT_ATTACHED && (b == WORLD_OBJECT || b == ROBOT_LINK || b == ROBOT_ATTACHED);
}

inline bool numericalContactAllowed(const collision_detection::Contact& contact) {
  return numericalContactPair(contact.body_type_1, contact.body_type_2) &&
         std::isfinite(contact.depth) && contact.depth >= 0. &&
         contact.depth <= kCollisionPenetrationToleranceM;
}

// For the separate support evidence query only. The main collision pass
// always uses the scene policy. Per-name defaults avoid allocating all
// O(n^2) pairs between unrelated OCC obstacles. An explicit pair wins.
inline collision_detection::AllowedCollisionMatrix supportEvidenceMatrix(
    const std::vector<std::string>& names, const std::string& payload, const std::string& support) {
  collision_detection::AllowedCollisionMatrix evidence;
  for (const auto& name : names) evidence.setDefaultEntry(name, true);
  evidence.setEntry(payload, support, false);
  return evidence;
}

// A pre-existing conditional can suppress contacts before the backend
// returns them. Override it on checked link pairs, preserving ALWAYS entries.
template<class Override>
void forEachConditionalSelfPair(const collision_detection::AllowedCollisionMatrix& acm,
    const std::vector<std::string>& links, Override override_pair) {
  for (size_t i = 0; i < links.size(); ++i) {
    for (size_t j = 0; j < i; ++j) {
      collision_detection::AllowedCollision::Type type;
      if (acm.getAllowedCollision(links[i], links[j], type) &&
          type == collision_detection::AllowedCollision::CONDITIONAL)
        override_pair(links[i], links[j]);
    }
  }
}

inline void installNumericalPredicate(collision_detection::AllowedCollisionMatrix& acm,
    const std::string& a, const std::string& b) {
  collision_detection::AllowedCollision::Type type;
  collision_detection::DecideContactFn previous;
  if (acm.getAllowedCollision(a, b, type)) {
    if (type == collision_detection::AllowedCollision::ALWAYS) return;
    if (type == collision_detection::AllowedCollision::CONDITIONAL)
      acm.getAllowedCollision(a, b, previous);
  }
  collision_detection::DecideContactFn allow = [previous](collision_detection::Contact& c) {
    return numericalContactAllowed(c) ||
           (previous && numericalContactPair(c.body_type_1, c.body_type_2) &&
            std::isfinite(c.depth) && c.depth >= 0. && previous(c));
  };
  acm.setEntry(a, b, allow);
}

// A truncated contact list cannot prove clearance. Discover shallow pairs, then
// rerun with a CONDITIONAL predicate so the backend checks the other contacts
// and pairs as well. A repeated forbidden pair or missing contact fails closed.
// No global ACM changes; existing permissions remain in force.
template<class Check>
void checkWithContactTolerance(Check check, collision_detection::CollisionRequest request,
    collision_detection::CollisionResult& result,
    const collision_detection::AllowedCollisionMatrix& base_acm,
    const std::vector<std::string>& self_links = {}) {
  std::unique_ptr<collision_detection::AllowedCollisionMatrix> modified;
  auto writable = [&]() -> collision_detection::AllowedCollisionMatrix& {
    if (!modified) modified = std::make_unique<collision_detection::AllowedCollisionMatrix>(base_acm);
    return *modified;
  };
  // The world-only rigid tool query has no self pairs.
  forEachConditionalSelfPair(base_acm, self_links, [&](const auto& a, const auto& b) {
    writable().setEntry(a, b, false);
  });
  request.contacts = true;
  if (request.max_contacts < 1) request.max_contacts = 1;
  if (request.max_contacts_per_pair < 1) request.max_contacts_per_pair = 1;
  std::set<std::pair<std::string, std::string>> filtered;
  while (true) {
    result.clear();
    check(request, result, modified ? *modified : base_acm);
    if (!result.collision || result.contacts.empty()) return;
    for (const auto& [pair, contacts] : result.contacts) {
      if (pair.first.empty() || pair.second.empty() || pair.first == pair.second ||
          contacts.empty() || !filtered.insert(pair).second) return;
      for (const auto& contact : contacts) {
        if (!numericalContactAllowed(contact) ||
            !((contact.body_name_1 == pair.first && contact.body_name_2 == pair.second) ||
              (contact.body_name_1 == pair.second && contact.body_name_2 == pair.first))) return;
      }
      installNumericalPredicate(writable(), pair.first, pair.second);
    }
  }
}
// MoveIt's legacy pipeline performs its own checks. Install the same predicates
// on that private scene once, rather than copying its ACM on each sample.
inline void installContactTolerance(planning_scene::PlanningScene& scene) {
  auto& acm = scene.getAllowedCollisionMatrixNonConst();
  const auto& model = scene.getRobotModel();
  const auto& links = model->getLinkModelNamesWithCollisionGeometry();
  forEachConditionalSelfPair(acm, links, [&](const auto& a, const auto& b) {
    acm.setEntry(a, b, false);
  });
  std::vector<const moveit::core::AttachedBody*> bodies;
  scene.getCurrentState().getAttachedBodies(bodies);
  auto robot = links;
  for (const auto* body : bodies) {
    const auto& id = body->getName();
    if (model->hasLinkModel(id)) throw std::invalid_argument("attached body aliases robot link");
    for (const auto& other : robot) installNumericalPredicate(acm, id, other);
    robot.push_back(id);
  }
  for (const auto& id : scene.getWorld()->getObjectIds()) {
    if (model->hasLinkModel(id)) throw std::invalid_argument("world object aliases robot link");
    for (const auto& other : robot) installNumericalPredicate(acm, id, other);
  }
}
inline void checkCollisionWithTolerance(const planning_scene::PlanningScene& scene,
    const collision_detection::CollisionRequest& request,
    collision_detection::CollisionResult& result, const moveit::core::RobotState& state,
    const collision_detection::AllowedCollisionMatrix& acm) {
  checkWithContactTolerance([&](const collision_detection::CollisionRequest& q,
      collision_detection::CollisionResult& r, const collision_detection::AllowedCollisionMatrix& a) {
    scene.checkCollision(q, r, state, a);
  }, request, result, acm, scene.getRobotModel()->getLinkModelNamesWithCollisionGeometry());
}
inline void checkCollisionWithTolerance(const planning_scene::PlanningScene& scene,
    const collision_detection::CollisionRequest& request,
    collision_detection::CollisionResult& result, const moveit::core::RobotState& state) {
  checkCollisionWithTolerance(scene, request, result, state, scene.getAllowedCollisionMatrix());
}
}  // namespace luggage_planning
