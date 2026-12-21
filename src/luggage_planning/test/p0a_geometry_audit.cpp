// Offline independent FCL audit: fixed assembly pairs or exact certified states.
#include <luggage_planning/tool_arm_acm_policy.hpp>
#include <luggage_planning/collision_policy.hpp>
#include <luggage_msgs/srv/validate_route_v2.hpp>
#include <rclcpp/serialization.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <limits>

using Pair = std::pair<std::string, std::string>;
std::string read(const std::string& name) {
  std::ifstream stream(name, std::ios::binary);
  if (!stream) throw std::runtime_error("READ_FAILED:" + name);
  return {std::istreambuf_iterator<char>(stream), {}};
}
Pair pairKey(std::string a, std::string b) { if (b<a) std::swap(a,b); return {a,b}; }
struct Measurement { double minimum=std::numeric_limits<double>::infinity(); double maximum_depth=0.; size_t raw=0, rejected=0; };
void measure(const planning_scene::PlanningScene& scene, const moveit::core::RobotState& state,
             const std::vector<Pair>& pairs, std::map<Pair, Measurement>& measurements) {
  collision_detection::AllowedCollisionMatrix acm(scene.getRobotModel()->getLinkModelNamesWithCollisionGeometry(), true);
  // This independent audit measures robot links only, including on loaded legs.
  std::vector<const moveit::core::AttachedBody*> bodies;
  state.getAttachedBodies(bodies);
  for (const auto* body : bodies) acm.setDefaultEntry(body->getName(), true);
  for (const auto& pair : pairs) acm.setEntry(pair.first,pair.second,false);
  collision_detection::CollisionRequest query;
  query.contacts=true; query.max_contacts=100000; query.max_contacts_per_pair=10000;
  collision_detection::CollisionResult result;
  scene.checkSelfCollision(query,result,state,acm);
  if (result.contact_count>=query.max_contacts || (result.collision && result.contacts.empty()))
    throw std::runtime_error("INCOMPLETE_CONTACT_EVIDENCE");
  for (const auto& [pair, contacts] : result.contacts) {
    if (contacts.empty() || contacts.size()>=query.max_contacts_per_pair) throw std::runtime_error("INCOMPLETE_PAIR_CONTACTS");
    auto& value=measurements.at(pairKey(pair.first,pair.second));
    bool rejected=false;
    for (const auto& contact : contacts) {
      value.maximum_depth=std::max(value.maximum_depth,contact.depth);
      rejected=rejected || !luggage_planning::numericalContactAllowed(contact);
    }
    ++value.raw; value.rejected+=rejected;
  }
  collision_detection::DistanceRequest request;
  request.type=collision_detection::DistanceRequestTypes::ALL;
  request.acm=&acm; request.enable_signed_distance=true;
  request.distance_threshold=std::numeric_limits<double>::max();
  collision_detection::DistanceResult distances;
  scene.getCollisionEnvUnpadded()->distanceSelf(request,distances,state);
  for (const auto& [pair, values] : distances.distances)
    for (const auto& value : values)
      measurements.at(pairKey(pair.first,pair.second)).minimum=std::min(
          measurements.at(pairKey(pair.first,pair.second)).minimum,value.distance);
}
int main(int argc, char** argv) {
 try {
  if(argc!=6) throw std::runtime_error("usage: assembly|route model.urdf model.srdf request.cdr output.json");
  auto urdf=urdf::parseURDF(read(argv[2])); auto srdf=std::make_shared<srdf::Model>();
  if(!urdf || !srdf->initString(*urdf,read(argv[3]))) throw std::runtime_error("MODEL_INVALID");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  std::vector<Pair> pairs;
  if(std::string(argv[1])=="assembly") {
    for(const auto* tool:luggage_planning::kToolCollisionLinks)
      for(const auto* arm:{"elfin_link6","elfin_end_link"}) pairs.push_back(pairKey(tool,arm));
    for(size_t a=0;a<4;++a) for(size_t b=a+1;b<4;++b)
      pairs.push_back(pairKey(luggage_planning::kToolCollisionLinks[a],luggage_planning::kToolCollisionLinks[b]));
  } else if(std::string(argv[1])=="route") {
    // Use the approved SRDF, independent of any per-leg scene overrides.
    const collision_detection::AllowedCollisionMatrix approved(*srdf);
    const auto& links = model->getLinkModelNamesWithCollisionGeometry();
    for (size_t i = 0; i < links.size(); ++i) {
      for (size_t j = 0; j < i; ++j) {
        collision_detection::AllowedCollision::Type type;
        if (approved.getAllowedCollision(links[i], links[j], type) &&
            type == collision_detection::AllowedCollision::ALWAYS) continue;
        pairs.push_back(pairKey(links[i], links[j]));
      }
    }
    if (pairs.size() != 34) throw std::runtime_error("S20_CHECKED_PAIR_COUNT");
  } else throw std::runtime_error("MODE_INVALID");
  std::map<Pair,Measurement> measurements;
  for(const auto& pair:pairs) {
    if(!model->hasLinkModel(pair.first)||!model->hasLinkModel(pair.second)) throw std::runtime_error("MISSING_LINK");
    measurements.emplace(pair,Measurement{});
  }
  size_t samples=0;
  if(std::string(argv[1])=="assembly") {
    planning_scene::PlanningScene scene(model);
    auto& state=scene.getCurrentStateNonConst(); state.setToDefaultValues(); state.update();
    measure(scene,state,pairs,measurements); ++samples;
  } else {
    auto bytes=read(argv[4]); rclcpp::SerializedMessage wire(bytes.size());
    auto& raw=wire.get_rcl_serialized_message(); std::copy(bytes.begin(),bytes.end(),raw.buffer); raw.buffer_length=bytes.size();
    luggage_msgs::srv::ValidateRouteV2::Request request;
    rclcpp::Serialization<luggage_msgs::srv::ValidateRouteV2::Request>().deserialize_message(&wire,&request);
    for(const auto& leg:request.legs) {
      planning_scene::PlanningScene scene(model);
      if(!scene.setPlanningSceneMsg(request.load_state_scenes.at(leg.load_state_index))) throw std::runtime_error("SCENE_LOAD_FAILED");
      luggage_planning::requireToolArmSelfCollisionChecked(scene);
      auto& state=scene.getCurrentStateNonConst();
      if(leg.sample_positions_flat.size()!=leg.n_samples*leg.joint_names.size()) throw std::runtime_error("SAMPLE_DIMENSIONS");
      for(size_t i=0;i<leg.n_samples;++i) {
        for(size_t j=0;j<leg.joint_names.size();++j) state.setVariablePosition(leg.joint_names[j],leg.sample_positions_flat[i*leg.joint_names.size()+j]);
        state.update(); measure(scene,state,pairs,measurements); ++samples;
      }
    }
  }
  std::ofstream output(argv[5]); output<<std::setprecision(17)<<"{\"samples\":"<<samples<<",\"pairs\":[";
  bool first=true; size_t rejected=0;
  for(const auto& [pair,value]:measurements) {
    if(!first) output<<','; first=false; rejected+=value.rejected;
    output<<"{\"first\":"<<std::quoted(pair.first)<<",\"second\":"<<std::quoted(pair.second)<<",\"minimum_signed_distance_m\":";
    if(std::isfinite(value.minimum)) output<<value.minimum; else output<<"null";
    output<<",\"maximum_raw_depth_m\":"<<value.maximum_depth<<",\"raw_collision_samples\":"<<value.raw<<",\"rejected_contact_samples\":"<<value.rejected<<'}';
  }
  output<<"],\"policy_collision_pair_samples\":"<<rejected<<"}\n";
 } catch(const std::exception& e) {std::cerr<<e.what()<<'\n'; return 1;}
}
