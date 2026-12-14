#pragma once
// Numerical geometry policy. Never changes scene geometry, unknown semantics,
// explicit ACM/support permissions, or force-control/execution authority.
#include <cmath>
#include <set>
#include <memory>
#include <utility>
#include <moveit/planning_scene/planning_scene.h>
#include <luggage_planning/collision_policy_value.hpp>

namespace luggage_planning {
inline bool numericalContactAllowed(const collision_detection::Contact& contact) {
  return std::isfinite(contact.depth) && contact.depth >= 0. &&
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

// A truncated contact list cannot prove clearance. Discover shallow pairs, then
// rerun with a CONDITIONAL predicate so the backend checks the other contacts
// and pairs as well. A repeated forbidden pair or missing contact fails closed.
// No global ACM changes; existing permissions remain in force.
template<class Check>
void checkWithContactTolerance(Check check, collision_detection::CollisionRequest request,
    collision_detection::CollisionResult& result,
    const collision_detection::AllowedCollisionMatrix& base_acm) {
  std::unique_ptr<collision_detection::AllowedCollisionMatrix> modified;
  request.contacts = true;
  if (request.max_contacts < 1) request.max_contacts = 1;
  if (request.max_contacts_per_pair < 1) request.max_contacts_per_pair = 1;
  std::set<std::pair<std::string, std::string>> filtered;
  while (true) {
    result.clear();
    check(request, result, modified ? *modified : base_acm);
    if (!result.collision || result.contacts.empty()) return;
    for (const auto& pair : result.contacts)
      for (const auto& contact : pair.second)
        if (!numericalContactAllowed(contact)) return;
    if (!modified) modified.reset(new collision_detection::AllowedCollisionMatrix(base_acm));
    auto& acm = *modified;
    bool progress = false;
    for (const auto& pair : result.contacts) {
      if (pair.second.empty() || !filtered.insert(pair.first).second) return;
      collision_detection::DecideContactFn previous;
      acm.getAllowedCollision(pair.first.first, pair.first.second, previous);
      collision_detection::DecideContactFn allow = [previous](collision_detection::Contact& c) {
        return (previous && previous(c)) || numericalContactAllowed(c);
      };
      acm.setEntry(pair.first.first, pair.first.second, allow);
      progress = true;
    }
    if (!progress) return;
  }
}
// MoveIt's legacy pipeline performs its own checks. Install the same predicates
// on that private scene once, rather than copying its ACM on each sample.
inline void installContactTolerance(planning_scene::PlanningScene& scene) {
  auto& acm = scene.getAllowedCollisionMatrixNonConst();
  auto robot = scene.getRobotModel()->getLinkModelNamesWithCollisionGeometry();
  std::vector<const moveit::core::AttachedBody*> bodies;
  scene.getCurrentState().getAttachedBodies(bodies);
  for (const auto* body : bodies) robot.push_back(body->getName());
  auto all = robot;
  const auto world = scene.getWorld()->getObjectIds();
  all.insert(all.end(), world.begin(), world.end());
  for (const auto& a : robot) for (const auto& b : all) {
    if (a == b) continue;
    collision_detection::AllowedCollision::Type type;
    if (acm.getAllowedCollision(a, b, type) && type == collision_detection::AllowedCollision::ALWAYS)
      continue;
    collision_detection::DecideContactFn old;
    acm.getAllowedCollision(a, b, old);
    collision_detection::DecideContactFn allowed = [old](collision_detection::Contact& c) {
      return (old && old(c)) || numericalContactAllowed(c);
    };
    acm.setEntry(a, b, allowed);
  }
}
inline void checkCollisionWithTolerance(const planning_scene::PlanningScene& scene,
    const collision_detection::CollisionRequest& request,
    collision_detection::CollisionResult& result, const moveit::core::RobotState& state,
    const collision_detection::AllowedCollisionMatrix& acm) {
  checkWithContactTolerance([&](const collision_detection::CollisionRequest& q,
      collision_detection::CollisionResult& r, const collision_detection::AllowedCollisionMatrix& a) {
    scene.checkCollision(q, r, state, a);
  }, request, result, acm);
}
inline void checkCollisionWithTolerance(const planning_scene::PlanningScene& scene,
    const collision_detection::CollisionRequest& request,
    collision_detection::CollisionResult& result, const moveit::core::RobotState& state) {
  checkCollisionWithTolerance(scene, request, result, state, scene.getAllowedCollisionMatrix());
}
}  // namespace luggage_planning
