#include <luggage_planning/collision_policy.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <limits>
#include <iostream>
#include <stdexcept>
void require(bool b, const char* why) { if (!b) throw std::runtime_error(why); }
int main() {
 try {
  using namespace collision_detection::BodyTypes;
  collision_detection::Contact c{};
  c.body_name_1 = "a";
  c.body_name_2 = "b";
  for (auto first : {ROBOT_LINK, ROBOT_ATTACHED, WORLD_OBJECT}) {
    for (auto second : {ROBOT_LINK, ROBOT_ATTACHED, WORLD_OBJECT}) {
      c.body_type_1 = first;
      c.body_type_2 = second;
      const bool eligible = first != second || first == ROBOT_ATTACHED;
      for (double depth : {0., 1e-8, .0005, .00064, .000999, .001}) {
        c.depth = depth;
        require(luggage_planning::numericalContactAllowed(c) == eligible, "incorrect body pair policy");
      }
      for (double depth : {-.001, .001001, std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        c.depth = depth;
        require(!luggage_planning::numericalContactAllowed(c), "invalid/deep depth refused");
      }
    }
  }
  c.body_type_1 = ROBOT_ATTACHED;
  c.body_type_2 = static_cast<collision_detection::BodyType>(3);
  c.depth = 0.;
  require(!luggage_planning::numericalContactAllowed(c), "unknown body type refused");
  const std::string xml=R"(<robot name="control"><link name="world"/>
    <link name="body"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link>
    <joint name="slide" type="prismatic"><parent link="world"/><child link="body"/>
    <axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint>
    <link name="guard"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link>
    <joint name="mount" type="fixed"><parent link="world"/><child link="guard"/>
    <origin xyz="-0.5 0 0"/></joint></robot>)";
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
  auto& state = scene.getCurrentStateNonConst();
  auto& acm = scene.getAllowedCollisionMatrixNonConst();
  state.setVariablePosition("slide", -.30064);
  state.update();
  require(collision(), "0.64 mm link contact must fail");
  collision_detection::DecideContactFn legacy = [](collision_detection::Contact& contact) {
    return contact.depth <= .001;
  };
  acm.setEntry("body", "guard", legacy);
  require(collision(), "legacy predicate must not hide link contact");
  collision_detection::AllowedCollision::Type type;
  require(acm.getEntry("guard", "body", type) && type == collision_detection::AllowedCollision::CONDITIONAL,
          "sample checks must not mutate scene ACM");
  luggage_planning::installContactTolerance(scene);
  require(acm.getAllowedCollision("guard", "body", type) && type == collision_detection::AllowedCollision::NEVER,
          "legacy scene must clear link predicate");
  raw_result.clear();
  scene.checkCollision(raw_request, raw_result, state);
  require(raw_result.collision, "raw pipeline cannot waive self-contact");
  acm.setEntry("guard", "body", true);
  luggage_planning::installContactTolerance(scene);
  require(!collision(), "approved assembly pair must stay exempt");

  for (const auto& id : {"payload", "other"}) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation().y() = id == std::string("payload") ? 1. : 2.;
    state.attachBody(id, pose, {std::make_shared<shapes::Box>(.1,.1,.1)},
                     {Eigen::Isometry3d::Identity()}, std::set<std::string>{}, "body");
  }
  state.update();
  luggage_planning::installContactTolerance(scene);
  auto check_predicate = [&](const char* a, const char* b, collision_detection::BodyType first,
                             collision_detection::BodyType second) {
    collision_detection::DecideContactFn predicate;
    require(acm.getAllowedCollision(a, b, predicate) && predicate, "missing numerical predicate");
    c.body_name_1 = a; c.body_name_2 = b;
    c.body_type_1 = first; c.body_type_2 = second; c.depth = .001;
    require(predicate(c), "legacy shallow contact");
    c.depth = .001001;
    require(!predicate(c), "legacy deep contact");
    c.body_type_1 = c.body_type_2 = ROBOT_LINK; c.depth = 0.;
    require(!predicate(c), "conditional predicate must never allow link contact");
  };
  check_predicate("body", "shallow_only", ROBOT_LINK, WORLD_OBJECT);
  check_predicate("payload", "shallow_only", ROBOT_ATTACHED, WORLD_OBJECT);
  check_predicate("payload", "guard", ROBOT_ATTACHED, ROBOT_LINK);
  check_predicate("other", "payload", ROBOT_ATTACHED, ROBOT_ATTACHED);
  // Unknown evidence must never become a clearance result.
  collision_detection::AllowedCollisionMatrix empty;
  collision_detection::CollisionResult missing;
  luggage_planning::checkWithContactTolerance([](const collision_detection::CollisionRequest&,
      collision_detection::CollisionResult& r,const collision_detection::AllowedCollisionMatrix&) {
    r.collision=true;
  },raw_request,missing,empty);
  require(missing.collision,"missing contacts fail closed");
  // A bounded first query sees only a shallow world contact. The retry
  // must still report a zero-depth self-contact even with a one-contact cap.
  int calls = 0;
  luggage_planning::checkWithContactTolerance([&](const auto&, auto& result, const auto& matrix) {
    result.collision = true;
    result.contact_count = 1;
    c.body_type_1 = ROBOT_LINK;
    c.body_name_1 = "body";
    if (++calls == 1) {
      c.body_name_2 = "world_box";
      c.body_type_2 = WORLD_OBJECT;
      c.depth = .001;
    } else {
      collision_detection::DecideContactFn allowed;
      require(matrix.getAllowedCollision("body", "world_box", allowed) && allowed(c),
              "retry did not filter eligible shallow pair");
      c.body_name_2 = "guard";
      c.body_type_2 = ROBOT_LINK;
      c.depth = 0.;
    }
    result.contacts[{c.body_name_1, c.body_name_2}].push_back(c);
  }, raw_request, missing, empty);
  require(calls == 2 && missing.collision && missing.contacts.count({"body", "guard"}),
          "shallow world retry hid zero-depth self-contact");
  std::cout<<"collision policy controls passed\n";
 } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
