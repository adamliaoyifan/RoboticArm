#include "luggage_decision_core/json_adapter.hpp"
#include "luggage_decision_core/placement.hpp"
#include "luggage_planning/collision_policy_value.hpp"
#include <cmath>
#include <iostream>

namespace core = luggage_decision_core;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void controls() {
  const core::Bounds unit{{0.,0.,0.},{1.,1.,1.}};
  for (int axis = 0; axis < 3; ++axis) {
    core::Bounds adjacent = unit;
    adjacent.upper[axis] = 2.;
    adjacent.lower[axis] = 1.;
    check(!unit.overlaps(adjacent) && !adjacent.overlaps(unit), "touching faces");
    adjacent.lower[axis] = std::nextafter(1., 2.);
    check(!unit.overlaps(adjacent) && !adjacent.overlaps(unit), "one-ULP gap");
    adjacent.lower[axis] = std::nextafter(1., 0.);
    check(unit.overlaps(adjacent) && adjacent.overlaps(unit), "one-ULP overlap");
  }

  constexpr double tolerance = luggage_planning::kCollisionPenetrationToleranceM;
  core::CollisionBox body{core::Pose::Identity(), {.2,.2,.2}};
  core::Bounds cell{{.1-tolerance,0.,0.},{.12-tolerance,.02,.02}};
  check(!body.overlaps(cell,tolerance), "inclusive contact");
  check(body.overlaps(cell), "unknown remains strict");
  cell.lower.x() -= 1e-8;
  check(body.overlaps(cell,tolerance), "deeper penetration veto");
  body.pose.linear() = Eigen::AngleAxisd(core::pi/4.,core::Vector3::UnitZ()).toRotationMatrix();
  const core::Bounds corner{{.11,.11,0.},{.13,.13,.02}};
  check(core::oriented_bounds(body.pose,body.dimensions).overlaps(corner) &&
        !body.overlaps(corner,tolerance), "rotated AABB corner");

  core::SceneGeometry scene;
  scene.hull = {{-.5,-.5,0.},{.5,.5,1.}};
  scene.surface_origin_xy = {-.5,-.5};
  scene.surface_pitch_m = .02;
  const core::Bounds run{{.1,0.,.12},{.12,.02,.14}};
  scene.blocked.emplace_back(run, core::BlockedVolume::Kind::occupied,
                             scene.hull.lower, scene.surface_pitch_m);
  core::Box box;
  box.id = "case";
  box.dimensions_wdh = {.1,.1,.1};
  core::Placement placement;
  placement.container_from_box.translation().z() = .05;
  core::Contact contact;
  contact.box_from_tool.translation().z() = .05;
  contact.offset_box_m.z() = .05;
  contact.tool_from_collision_box.translation().z() = -.05;
  contact.collision_dimensions_wdh = {.24,.1,.1};
  contact.observation_id = "blocked";
  box.contacts.push_back(contact);
  contact.observation_id = "clear";
  contact.tool_from_collision_box.linear() =
      Eigen::AngleAxisd(core::pi/2., core::Vector3::UnitZ()).toRotationMatrix();
  box.contacts.push_back(contact);
  const auto result = core::bind_grasps(scene,box,placement,1,.05);
  check(result.size()==1 && result.front().contact.observation_id=="clear", "veto before quota");
  check(core::bind_grasps(scene,box,placement,2,.01).size()==2, "gap-specific veto");
}

// Test-only connector to the production JSON adapter and both pre-quota gates.
Json::Value replay(const Json::Value& input) {
  const auto scene = core::read_geometry(input["scene"]);
  const auto box = core::read_box(input["box"]);
  core::Placement placement;
  placement.box_id = box.id;
  placement.container_from_box = core::read_pose(input["target"]);
  placement.envelope = core::oriented_bounds(placement.container_from_box,box.dimensions_wdh);
  const double gap = input["gap"].asDouble();
  placement.admissible_gaps_m = {gap};
  Json::Value output;
  const bool admitted = core::PlacementRegions().admit(scene,box,placement);
  output["nominal_lifted"] = admitted;
  output["accepted"] = admitted && !core::bind_grasps(scene,box,placement,1,gap).empty();
  if (input.isMember("generate")) {
    std::vector<double> gaps;
    for (const auto& value : input["generate"]) gaps.push_back(value.asDouble());
    const auto batch = core::PlacementRegions().generate(scene,box,64,[]{return true;},gaps);
    output["alternatives"] = Json::arrayValue;
    for (const auto& p : batch.placements)
      output["alternatives"].append(core::write_placement(p));
  }
  return output;
}

int main(int argc, char**) {
  if (argc==1) {
    controls();
    return 0;
  }
  Json::Value inputs, outputs(Json::arrayValue);
  std::cin >> inputs;
  for (const auto& row : inputs) outputs.append(replay(row));
  std::cout << outputs << '\n';
}
