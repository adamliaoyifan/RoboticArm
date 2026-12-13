#include <luggage_planning/collision_policy.hpp>
#include <luggage_planning/tool_arm_acm_policy.hpp>
// Standalone computation only. Full input scenes, no ROS nodes or world writes.
// Output is an uncertified candidate; the caller must check the controller curve.
#include "luggage_planning/trajectory_derivative_bounds.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/kinematic_constraints/kinematic_constraint.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <rclcpp/serialization.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/PathSimplifier.h>
#include <ompl/util/RandomNumbers.h>
#include <chrono>
#include <fstream>
#include <iostream>
#include <cmath>

namespace ob=ompl::base;
namespace og=ompl::geometric;
using Clock=std::chrono::steady_clock;
using Row=std::vector<double>;
const std::vector<std::string> joints={"elfin_joint1","elfin_joint2","elfin_joint3",
    "elfin_joint4","elfin_joint5","elfin_joint6"};
std::string read(const std::string& path) {
  std::ifstream file(path,std::ios::binary);
  if(!file) throw std::runtime_error("INPUT_MISSING:"+path);
  return std::string(std::istreambuf_iterator<char>(file),{});
}
template<class T> T load(const std::string& path) {
  auto bytes=read(path);
  if(bytes.empty() || bytes.size()>128*1024*1024) throw std::runtime_error("INPUT_SIZE");
  rclcpp::SerializedMessage serialized(bytes.size());
  auto& wire=serialized.get_rcl_serialized_message();
  std::copy(bytes.begin(),bytes.end(),wire.buffer);wire.buffer_length=bytes.size();
  T result;rclcpp::Serialization<T>().deserialize_message(&serialized,&result);return result;
}
int main(int argc,char** argv) {
  try {
    // Directory contains model.urdf, model.srdf, scene.cdr, constraints.cdr,
    // seed.cdr, span_N.cdr, config.txt. config: budget seed step vmax amax anchor_count indices.
    if(argc!=3)throw std::runtime_error("usage: input-directory output.cdr");
    std::string dir=argv[1];
    double budget,step,vmax,amax;unsigned seed;size_t count;
    std::ifstream config(dir+"/config.txt");
    if(!(config>>budget>>seed>>step>>vmax>>amax>>count) || !std::isfinite(budget) || budget<=0 || budget>600 ||
       !std::isfinite(step)||step<=0||step>.01 || !std::isfinite(vmax)||vmax<=0 ||
       !std::isfinite(amax)||amax<=0||count>4096)throw std::runtime_error("INVALID_CONFIG");
    // Set the seed before SpaceInformation/setup creates any OMPL RNG.
    // OMPL rejects zero: map the declared experiment seed deterministically.
    ompl::RNG::setSeed(seed+1);
    const auto began=Clock::now();
    auto expired=[&](){return std::chrono::duration<double>(Clock::now()-began).count()>=budget;};
    auto check_deadline=[&](){if(expired())throw std::runtime_error("DEADLINE");};
    auto urdf=urdf::parseURDF(read(dir+"/model.urdf"));
    auto srdf=std::make_shared<srdf::Model>();
    if(!urdf||!srdf->initString(*urdf,read(dir+"/model.srdf")))throw std::runtime_error("MODEL_INVALID");
    auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
    auto group=model->getJointModelGroup("elfin_arm");
    if(!group||group->getVariableNames()!=joints||model->getModelFrame()!="world")
      throw std::runtime_error("CANONICAL_MODEL_REQUIRED");
    auto message=load<moveit_msgs::msg::PlanningScene>(dir+"/scene.cdr");
    if(message.is_diff)throw std::runtime_error("FULL_SCENE_REQUIRED");
    planning_scene::PlanningScene scene(model);
    if(!scene.setPlanningSceneMsg(message))throw std::runtime_error("SCENE_LOAD_FAILED");
    luggage_planning::requireToolArmSelfCollisionChecked(scene);
    kinematic_constraints::KinematicConstraintSet constraints(model);
    auto input=load<trajectory_msgs::msg::JointTrajectory>(dir+"/seed.cdr");
    if(input.joint_names!=joints||input.points.size()<2||input.points.size()>50000)
      throw std::runtime_error("SEED_INVALID");
    for(auto& p:input.points) {
      if(p.positions.size()!=6)throw std::runtime_error("SEED_DIMENSIONS");
      for(double v:p.positions)if(!std::isfinite(v))throw std::runtime_error("SEED_NONFINITE");
    }
    std::vector<size_t> anchors{0};
    for(size_t i=0;i<count;++i){size_t index;if(!(config>>index)||index<=anchors.back()||index>=input.points.size()-1)
      throw std::runtime_error("ANCHOR_ORDER");anchors.push_back(index);}
    anchors.push_back(input.points.size()-1);
    // 0: OMPL shortcut + TOTG (legacy wire default); 1: TOTG only;
    // 2: retain a timed B-spline candidate and check/dilate its interpolant.
    int mode=0;
    if(config>>mode){if(mode<0||mode>2)throw std::runtime_error("INVALID_POSTPROCESS_MODE");}
    if(mode!=2 && input.points.size()>4096)throw std::runtime_error("GEOMETRIC_INPUT_CAP");
    ob::RealVectorBounds bounds(6);
    for(unsigned j=0;j<6;++j){const auto& b=model->getVariableBounds(joints[j]);
      if(!b.position_bounded_)throw std::runtime_error("BOUNDED_RAW_JOINTS_REQUIRED");
      bounds.setLow(j,b.min_position_);bounds.setHigh(j,b.max_position_);}
    auto space=std::make_shared<ob::RealVectorStateSpace>(6);space->setBounds(bounds);
    auto si=std::make_shared<ob::SpaceInformation>(space);
    moveit::core::RobotState state=scene.getCurrentState();size_t checked=0;
    std::string last_refusal="NONE";
    auto valid=[&](const Row& q){check_deadline();++checked;state.setJointGroupPositions(group,q);state.update();
      if(!state.satisfiesBounds(group)){last_refusal="JOINT_LIMIT";return false;}
      if(!constraints.decide(state).satisfied){last_refusal="PATH_CONSTRAINT";return false;}
      collision_detection::CollisionRequest req;collision_detection::CollisionResult res;
      req.group_name="elfin_arm";luggage_planning::checkCollisionWithTolerance(scene,req,res,state);
      if(res.collision){last_refusal="COLLISION";return false;}
      return true;};
    si->setStateValidityChecker([&](const ob::State* s){auto q=s->as<ob::RealVectorStateSpace::StateType>()->values;
      return valid(Row(q,q+6));});
    si->setStateValidityCheckingResolution(step/space->getMaximumExtent());si->setup();
    trajectory_msgs::msg::JointTrajectory output;output.joint_names=joints;double offset=0.;
    if(mode==2){
      output=input;
      int64_t previous=-1;
      for(const auto& point:input.points){
        if(point.velocities.size()!=6||point.accelerations.size()!=6)
          throw std::runtime_error("TIMED_INPUT_DERIVATIVES_REQUIRED");
        for(double value:point.velocities)if(!std::isfinite(value))throw std::runtime_error("NONFINITE_VELOCITY");
        for(double value:point.accelerations)if(!std::isfinite(value))throw std::runtime_error("NONFINITE_ACCELERATION");
        int64_t stamp=int64_t(point.time_from_start.sec)*1000000000+point.time_from_start.nanosec;
        if(point.time_from_start.nanosec>=1000000000 || stamp<=previous || (previous==-1 && stamp!=0))throw std::runtime_error("TIMED_INPUT_ORDER");
        previous=stamp;
      }
      for(size_t endpoint: {size_t(0),input.points.size()-1}){
        for(double value:input.points[endpoint].velocities)if(value!=0.)throw std::runtime_error("ENDPOINT_VELOCITY_NONZERO");
        for(double value:input.points[endpoint].accelerations)if(value!=0.)throw std::runtime_error("ENDPOINT_ACCELERATION_NONZERO");
      }
      offset=double(previous)/1e9;
      for(size_t a=1;a<anchors.size();++a){
        constraints.clear();
        if(!constraints.add(load<moveit_msgs::msg::Constraints>(dir+"/span_"+std::to_string(a-1)+".cdr"),scene.getTransforms()))
          throw std::runtime_error("CONSTRAINTS_INVALID");
        for(size_t i=anchors[a-1];i<=anchors[a];++i)
          if(!valid(input.points[i].positions))throw std::runtime_error("TIMED_STATE_INVALID:span="+std::to_string(a-1)+":"+last_refusal);
      }
    }else{
    for(size_t a=1;a<anchors.size();++a){
      constraints.clear();
      if(!constraints.add(load<moveit_msgs::msg::Constraints>(dir+"/span_"+std::to_string(a-1)+".cdr"),scene.getTransforms()))
        throw std::runtime_error("CONSTRAINTS_INVALID");
      og::PathGeometric path(si);
      for(size_t i=anchors[a-1];i<=anchors[a];++i){ob::ScopedState<> q(space);
        for(unsigned j=0;j<6;++j)q[j]=input.points[i].positions[j];path.append(q.get());}
      if(!path.check())throw std::runtime_error("SEED_EDGE_INVALID:span="+std::to_string(a-1)+":"+last_refusal);
      if(mode==0){og::PathSimplifier simplify(si);simplify.reduceVertices(path,64,16,1.);}
      check_deadline();
      std::list<Eigen::VectorXd> rows;
      for(auto* s:path.getStates()){Eigen::VectorXd row(6);auto q=s->as<ob::RealVectorStateSpace::StateType>()->values;
        for(unsigned j=0;j<6;++j)row[j]=q[j];rows.push_back(row);}
      trajectory_processing::Path geometric(rows,.01);
      trajectory_processing::Trajectory timing(geometric,Eigen::VectorXd::Constant(6,vmax),
          Eigen::VectorXd::Constant(6,amax),.001);
      check_deadline();if(!timing.isValid()||!std::isfinite(timing.getDuration()))throw std::runtime_error("TOTG_FAILED");
      double duration=timing.getDuration();if(duration<=0)throw std::runtime_error("DEGENERATE_SEGMENT");
      size_t samples=std::max<size_t>(1,std::ceil(duration/.01));
      if(output.points.size()+samples+1>50000)throw std::runtime_error("SAMPLE_CAP");
      for(size_t k=(a==1?0:1);k<=samples;++k){check_deadline();double t=duration*double(k)/samples;
        auto q=timing.getPosition(t),v=timing.getVelocity(t),acc=timing.getAcceleration(t);
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions=Row(q.data(),q.data()+6);point.velocities=Row(v.data(),v.data()+6);
        point.accelerations=Row(acc.data(),acc.data()+6);
        if(k==0||k==samples){point.positions=input.points[k==0?anchors[a-1]:anchors[a]].positions;
          point.velocities=Row(6,0.);point.accelerations=Row(6,0.);}
        if(!valid(point.positions))throw std::runtime_error("TIMED_STATE_COLLISION");
        auto ns=std::llround((offset+t)*1e9);point.time_from_start.sec=ns/1000000000;
        point.time_from_start.nanosec=ns%1000000000;output.points.push_back(point);
      }
      offset+=duration;
    }
    }
    // Bound the ACTUAL quintic interpolant, not only the TOTG samples.
    // Uniform time dilation preserves its geometry. Recheck nanosecond rounding.
    double total_scale=1.;
    for(int attempt=0;attempt<3;++attempt){
      double scale=1.;
      for(size_t i=1;i<output.points.size();++i){check_deadline();
        const auto& p=output.points[i-1];const auto& q=output.points[i];
        double dt=(q.time_from_start.sec-p.time_from_start.sec)+
            (double(q.time_from_start.nanosec)-double(p.time_from_start.nanosec))/1e9;
        for(unsigned j=0;j<6;++j){
          auto bound=luggage_planning::trajectory_bounds::interval(dt,p.positions[j],q.positions[j],
              p.velocities[j],q.velocities[j],p.accelerations[j],q.accelerations[j],5);
          scale=std::max({scale,bound.first/vmax,std::sqrt(bound.second/amax)});
        }
      }
      if(scale<=1.)break;
      if(attempt==2)throw std::runtime_error("INTERPOLANT_LIMITS_UNRESOLVED");
      scale*=1.+1e-6;total_scale*=scale;
      for(auto& p:output.points){
        auto ns=std::llround((p.time_from_start.sec+double(p.time_from_start.nanosec)/1e9)*scale*1e9);
        p.time_from_start.sec=ns/1000000000;p.time_from_start.nanosec=ns%1000000000;
        for(double& v:p.velocities)v/=scale;
        for(double& a:p.accelerations)a/=scale*scale;
      }
    }
    offset*=total_scale;
    check_deadline();rclcpp::SerializedMessage result;
    rclcpp::Serialization<trajectory_msgs::msg::JointTrajectory>().serialize_message(&output,&result);
    std::ofstream file(argv[2],std::ios::binary);auto& wire=result.get_rcl_serialized_message();
    file.write(reinterpret_cast<const char*>(wire.buffer),wire.buffer_length);file.flush();
    if(!file)throw std::runtime_error("OUTPUT_FAILED");
    std::cout<<"{\"certified\":false,\"checked_states\":"<<checked<<",\"duration_s\":"<<offset<<"}\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
