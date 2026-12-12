#include "luggage_decision_core/motion.hpp"
#include "luggage_decision_core/deadline.hpp"
#include "luggage_decision_core/carry_guide.hpp"
#include <iostream>
#include <atomic>
#include <thread>

namespace core=luggage_decision_core;
void require(bool value, const char* reason) { if (!value) throw std::runtime_error(reason); }
void check_pedestal_guide() {
  core::Bounds base{{-.2,-.2,0.},{.2,.2,1.}};
  core::Contact contact;
  contact.collision_dimensions_wdh={.4,.2,.2};
  contact.tool_from_collision_box.translation().z()=-.1;
  auto lift=core::Pose::Identity(),outside=core::Pose::Identity();
  lift.translation()=core::Vector3(-.7,.37,1.5);
  outside.translation()=core::Vector3(.7,.37,.8);
  auto guide=[&]{return core::pedestal_overflight(base,contact,lift,outside);};
  require(!guide(),"clear footprint should keep straight guide");
  contact.tool_from_collision_box.translation().y()=-.1;
  require(guide().has_value(),"off-centre attachment hits pedestal despite clear TCP");
  contact.tool_from_collision_box.translation().y()=0.;
  outside.linear()=Eigen::AngleAxisd(core::pi,core::Vector3::UnitZ()).toRotationMatrix();
  require(guide().has_value(),"turning payload sweeps pedestal between clear endpoints");
  outside.translation().z()=1.4;
  require(!guide(),"high direct passage");
  outside.translation()=core::Vector3(.15,0.,.8);
  require(!guide(),"no vertical descent onto the pedestal");
}
int main() {
  try {
    check_pedestal_guide();
    core::Joints zero{};
    for (double degrees : {9.9,10.,10.1}) {
      auto fk=[=](const core::Joints&) {
        core::Pose pose=core::Pose::Identity();
        pose.linear()=Eigen::AngleAxisd(degrees*core::pi/180.,core::Vector3::UnitX()).toRotationMatrix();
        return pose;
      };
      const auto result=core::prove_tilt_interval(zero,zero,core::Pose::Identity(),fk,[]{return true;});
      require(result.certified==(degrees<=10.),"M4 threshold");
    }
    // Endpoints both upright; a physically Lipschitz-compatible interior excursion.
    core::Joints end{};end[0]=core::pi;
    auto curved=[](const core::Joints& q) {
      core::Pose pose=core::Pose::Identity();
      pose.linear()=Eigen::AngleAxisd(.3*std::sin(q[0]),core::Vector3::UnitX()).toRotationMatrix();return pose;
    };
    require(!core::prove_tilt_interval(zero,end,core::Pose::Identity(),curved,[]{return true;}).certified,"M4 interior violation");
    core::Pose binding=core::Pose::Identity();binding.linear()=Eigen::AngleAxisd(.7,core::Vector3::UnitX()).toRotationMatrix();
    binding.translation()=core::Vector3(.1,.02,.3);
    require(core::prove_tilt_interval(zero,zero,binding,[&](const core::Joints&){return binding;},[]{return true;}).certified,"M4 box rather than TCP");
    require(!core::prove_tilt_interval(zero,zero,binding,[](const core::Joints&){return core::Pose::Identity();},[]{return true;}).certified,"M4 inverse binding");
    require(!core::prove_tilt_interval(zero,end,core::Pose::Identity(),curved,[]{return false;}).certified,"M4 timeout fails closed");
    double clock=100.;core::DeadlineOwner deadline(4.119728615507483,.05,[&]{return clock;});
    require(deadline.search_allowed(),"M7 search starts");deadline.charge(123);
    std::atomic<bool> exited{false};
    deadline.add_worker([&](const std::atomic<bool>& stop) {while(!stop.load()) std::this_thread::yield();exited=true;});
    clock+=6.;require(!deadline.search_allowed(),"M7 reserve consumed");
    require(deadline.begin_certification()>3.9 && deadline.worker_count()==0 && exited,"M7 workers joined before cert");
    require(!deadline.may_accept_certificate(false),"M7 no certificate");
    require(deadline.may_accept_certificate(true),"M7 valid before deadline");
    clock=110.01;require(!deadline.may_accept_certificate(true) && !deadline.may_return_ready(true),"M7 late certificate");
    deadline.release(123);require(deadline.memory_bytes()==0,"M7 memory released");
    bool cap=false;try{deadline.charge(2147483649ULL);}catch(const std::runtime_error&){cap=true;}
    require(cap && deadline.memory_bytes()==0,"M7 memory cap atomic");
    std::cout<<"{\"pass\":true,\"controls\":[\"M4_interval_bound\",\"M7_controlled_clock_workers_memory\"]}"<<std::endl;
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
