// Analytical fixtures for the production native support policy; no robot/ROS.
#include "luggage_planning/pickup_departure.hpp"
#include <iostream>

using Policy=luggage_planning::PickupDeparture;
geometry_msgs::msg::Pose pose(double z=0.,bool tool=false) {
  geometry_msgs::msg::Pose p;p.position.z=z;
  p.orientation.w=tool ? 0. : 1.;
  if (tool) p.orientation.x=1.;
  return p;
}
geometry_msgs::msg::Pose message(const Eigen::Isometry3d& value) {
  geometry_msgs::msg::Pose out;
  out.position.x=value.translation().x();out.position.y=value.translation().y();out.position.z=value.translation().z();
  Eigen::Quaterniond q(value.linear());
  out.orientation.x=q.x();out.orientation.y=q.y();out.orientation.z=q.z();out.orientation.w=q.w();
  return out;
}
int main(int argc,char** argv) {
  if(argc!=2) return 2;
  const std::string name=argv[1];
  Policy::Descriptor d;d.support_object_id="table";
  d.nominal_dimensions_wdh={.4,.4,.2};d.tool_from_nominal_box=pose(.1);
  d.world_from_start_tool=pose(.2,true);d.world_from_finish_tool=pose(.5,true);
  moveit_msgs::msg::PlanningScene scene;
  moveit_msgs::msg::CollisionObject table;table.id="table";table.header.frame_id="world";
  shape_msgs::msg::SolidPrimitive box;box.type=box.BOX;box.dimensions={2.,2.,1.};
  table.primitives={box};table.primitive_poses={pose(-.5)};
  scene.world.collision_objects={table};
  std::array<double,3> envelope{.5,.5,.28};auto tool_envelope=Policy::transform(pose(.12));
  bool expect_throw=false;
  if(name=="missing") {scene.world.collision_objects.clear();expect_throw=true;}
  if(name=="duplicate") {scene.world.collision_objects.push_back(table);expect_throw=true;}
  if(name=="frame") {scene.world.collision_objects[0].header.frame_id="base";expect_throw=true;}
  if(name=="shape") {scene.world.collision_objects[0].primitives[0].type=box.SPHERE;expect_throw=true;}
  if(name=="dimensions") {scene.world.collision_objects[0].primitives[0].dimensions[0]=-1.;expect_throw=true;}
  if(name=="nominal_penetration") {d.world_from_start_tool.position.z=.19;expect_throw=true;}
  if(name=="footprint") {d.world_from_start_tool.position.x=.9;d.world_from_finish_tool.position.x=.9;expect_throw=true;}
  if(name=="downward") {d.world_from_finish_tool.position.z=.1;expect_throw=true;}
  if(name=="lateral_reference") {d.world_from_finish_tool.position.x=.1;expect_throw=true;}
  if(name=="finish_overlap") {d.world_from_finish_tool.position.z=.22;expect_throw=true;}
  if(name=="rotation") {d.world_from_finish_tool.orientation=pose().orientation;expect_throw=true;}
  if(name=="attachment") {tool_envelope=Policy::transform(pose(-.2));expect_throw=true;}
  if(name=="nominal_dimensions") {d.nominal_dimensions_wdh[2]=0.;expect_throw=true;}
  if(name=="normalized") {
    scene.world.collision_objects[0].pose=table.primitive_poses[0];
    scene.world.collision_objects[0].primitive_poses[0]=pose();
  }
  if(name=="tilted_world") {
    Eigen::Isometry3d world=Eigen::Isometry3d::Identity();
    world.translation()=Eigen::Vector3d(.4,-.2,.1);
    world.linear()=(Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ())*
        Eigen::AngleAxisd(-.3,Eigen::Vector3d::UnitY())*
        Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX())).toRotationMatrix();
    scene.world.collision_objects[0].pose=message(world);
    d.world_from_start_tool=message(world*Policy::transform(d.world_from_start_tool));
    d.world_from_finish_tool=message(world*Policy::transform(d.world_from_finish_tool));
  }
  try {
    Policy policy(d,scene,envelope,tool_envelope);
    if(expect_throw) {std::cerr<<"expected constructor refusal";return 1;}
    auto start=Policy::transform(d.world_from_start_tool);
    auto finish=Policy::transform(d.world_from_finish_tool);
    bool ok=false;
    if(name=="positive" || name=="normalized" || name=="tilted_world") {
      auto mid=start;mid.translation().z()+=.03;
      ok=policy.overlap(start) && policy.observe(start) && policy.observe(mid) &&
         policy.observe(finish) && !policy.overlap(finish) && policy.finished();
    } else if(name=="downward_sample") {
      auto bad=start;bad.translation().z()-=.001;ok=!policy.permits(bad);
    } else if(name=="footprint_sample") {
      auto bad=start;bad.translation().x()=1.;ok=!policy.permits(bad);
    } else if(name=="reentry") {
      ok=policy.observe(start) && policy.observe(finish) && !policy.observe(start);
    } else if(name=="unordered_trials") {
      ok=policy.permits(finish) && policy.permits(start) && !policy.finished();
    } else if(name=="not_finished") {
      ok=policy.observe(start) && !policy.finished();
    } else if(name=="nonfinite_sample") {
      start.translation().z()=std::numeric_limits<double>::quiet_NaN();ok=!policy.permits(start);
    } else if(name=="free_footprint") {
      finish.translation().x()=2.;ok=policy.observe(start) && policy.observe(finish);
    } else {std::cerr<<"unknown fixture";return 2;}
    if(!ok) {std::cerr<<"predicate mismatch";return 1;}
  } catch(const std::invalid_argument& error) {
    if(!expect_throw) {std::cerr<<error.what();return 1;}
    std::cout<<error.what()<<"\n";
  }
  return 0;
}
