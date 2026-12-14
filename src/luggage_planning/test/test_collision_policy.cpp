#include <luggage_planning/collision_policy.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <limits>
#include <iostream>
#include <stdexcept>
void require(bool b, const char* why) { if (!b) throw std::runtime_error(why); }
int main() {
 try {
  collision_detection::Contact c;
  for (double depth : {0., 1e-8, .000999, .001}) {
    c.depth=depth; require(luggage_planning::numericalContactAllowed(c), "allowed numerical depth");
  }
  for (double depth : {-.001, .001001, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    c.depth=depth; require(!luggage_planning::numericalContactAllowed(c), "invalid/deep depth refused");
  }
  const std::string xml=R"(<robot name="control"><link name="world"/><link name="body"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link><joint name="slide" type="prismatic"><parent link="world"/><child link="body"/><axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint></robot>)";
  auto urdf=urdf::parseURDF(xml); auto srdf=std::make_shared<srdf::Model>();
  require(srdf->initString(*urdf,"<robot name='control'/>"),"SRDF");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  planning_scene::PlanningScene scene(model);
  scene.getCurrentStateNonConst().setToDefaultValues();scene.getCurrentStateNonConst().update();
  auto add=[&](const std::string& id,double depth) {
    Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.translation().x()=.2-depth;
    scene.getWorldNonConst()->addToObject(id,std::make_shared<shapes::Box>(.2,.2,.2),pose);
  };
  auto collision=[&]() {
    collision_detection::CollisionRequest q;q.contacts=true;q.max_contacts=1;q.max_contacts_per_pair=1;
    collision_detection::CollisionResult r;
    luggage_planning::checkCollisionWithTolerance(scene,q,r,scene.getCurrentState());return r.collision;
  };
  for(double d:{1e-8,.0005,.000999}) {
    add("soft",d);require(!collision(),"shallow native geometry accepted");scene.getWorldNonConst()->removeObject("soft");
  }
  add("soft",.0005);add("deep",.002);require(collision(),"deep pair cannot hide behind shallow pair");
  {
    std::vector<std::string> names{"body","soft","deep"};
    for (int i=0; i<5000; ++i) names.push_back("occ-"+std::to_string(i));
    const auto evidence=luggage_planning::supportEvidenceMatrix(names,"body","soft");
    require(!evidence.hasEntry("occ-10","occ-4999"),"quadratic obstacle entries");
    collision_detection::CollisionRequest query;
    query.contacts=true; query.max_contacts=32; query.max_contacts_per_pair=8;
    collision_detection::CollisionResult result;
    scene.checkCollision(query,result,scene.getCurrentState(),evidence);
    require(result.contacts.size()==1 && result.contacts.count({"body","soft"})==1,
            "support query must collect exactly the designated pair");
    require(collision(),"evidence query must not suppress independent deep collision");
  }
  scene.getAllowedCollisionMatrixNonConst().setEntry("body","deep",true);
  require(!collision(),"explicit ACM permission retained");
  scene.getAllowedCollisionMatrixNonConst().setEntry("body","deep",false);
  require(collision(),"explicit forbidden pair checked with tolerance");
  // Two shapes on the same pair exercise conditional contact traversal.
  scene.getWorldNonConst()->removeObject("deep");add("soft",.002);
  require(collision(),"deep shape cannot hide on same pair");
  scene.getWorldNonConst()->removeObject("soft");add("shallow_only",.0005);
  luggage_planning::installContactTolerance(scene);
  collision_detection::CollisionRequest raw_request;
  collision_detection::CollisionResult raw_result;
  scene.checkCollision(raw_request,raw_result,scene.getCurrentState());
  require(!raw_result.collision,"legacy raw checker uses the same policy");
  // Unknown evidence must never become a clearance result.
  collision_detection::AllowedCollisionMatrix empty;
  collision_detection::CollisionResult missing;
  luggage_planning::checkWithContactTolerance([](const collision_detection::CollisionRequest&,
      collision_detection::CollisionResult& r,const collision_detection::AllowedCollisionMatrix&) {
    r.collision=true;
  },raw_request,missing,empty);
  require(missing.collision,"missing contacts fail closed");
  std::cout<<"collision policy controls passed\n";
 } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
