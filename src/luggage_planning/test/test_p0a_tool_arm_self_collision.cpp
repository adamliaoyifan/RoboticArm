#include <luggage_planning/tool_arm_acm_policy.hpp>
#include <luggage_planning/collision_policy.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <iostream>
#include <sstream>

using luggage_planning::requireToolArmSelfCollisionChecked;
void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
void refused(planning_scene::PlanningScene& scene) {
  try { requireToolArmSelfCollisionChecked(scene); }
  catch(const std::invalid_argument& e) {
    require(std::string(e.what()).find("TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:")==0,"specific refusal");
    return;
  }
  throw std::runtime_error("unsafe ACM accepted");
}
int main() {
 try {
  std::ostringstream xml;
  xml << "<robot name='control'><link name='world'/>";
  auto add_link = [&](const char* name) {
    xml << "<link name='" << name << "'><collision><geometry><sphere radius='0.01'/>"
        << "</geometry></collision></link><joint name='j_" << name
        << "' type='fixed'><parent link='world'/><child link='" << name << "'/></joint>";
  };
  for (const auto* name : luggage_planning::kMovingArmCollisionLinks) add_link(name);
  for (const auto* name : luggage_planning::kToolCollisionLinks) add_link(name);
  xml << "</robot>";
  auto urdf=urdf::parseURDF(xml.str()); auto srdf=std::make_shared<srdf::Model>();
  require(srdf->initString(*urdf,"<robot name='control'/>"),"model");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  planning_scene::PlanningScene scene(model);
  auto& acm=scene.getAllowedCollisionMatrixNonConst();
  requireToolArmSelfCollisionChecked(scene);
  collision_detection::DecideContactFn legacy = [](collision_detection::Contact& c) {
    return c.depth <= .001;
  };
  for(const auto* tool:luggage_planning::kToolCollisionLinks)
    for(const auto* arm:luggage_planning::kMovingArmCollisionLinks) {
      acm.setEntry(tool,arm,true); refused(scene);
      acm.setEntry(tool,arm,false); requireToolArmSelfCollisionChecked(scene);
      acm.setEntry(tool,arm,legacy);
      refused(scene);
      luggage_planning::installContactTolerance(scene);
      collision_detection::AllowedCollision::Type type;
      require(acm.getAllowedCollision(tool,arm,type) && type == collision_detection::AllowedCollision::NEVER,
              "legacy self-contact predicate survived");
      requireToolArmSelfCollisionChecked(scene);
      acm.removeEntry(tool,arm);
    }
  acm.clear();
  acm.setDefaultEntry("mid360_mount_frame",legacy);
  refused(scene);
  luggage_planning::installContactTolerance(scene);
  requireToolArmSelfCollisionChecked(scene);
  acm.clear(); acm.setDefaultEntry("suction_panel",true); refused(scene);
  for(const auto* arm:luggage_planning::kMovingArmCollisionLinks) acm.setEntry("suction_panel",arm,false);
  requireToolArmSelfCollisionChecked(scene);
  acm.setEntry("suction_panel","cargo",true); requireToolArmSelfCollisionChecked(scene);
  std::cout << "24 explicit pairs, default refusal, explicit overrides and strict self-contact PASS\n";
 } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
