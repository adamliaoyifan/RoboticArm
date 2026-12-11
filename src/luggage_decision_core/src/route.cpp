#include "luggage_decision_core/route.hpp"
#include <rclcpp/serialization.hpp>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <system_error>
#include <cstring>

namespace luggage_decision_core {
namespace {
constexpr const char* leg_names[]={"align","pick_contact","pick_lift","carry","place_release","place_retreat"};
constexpr std::size_t phases[]={0,0,1,1,1,2};
luggage_msgs::msg::RouteLegV2 timed_leg(const MotionPath& path,std::size_t index) {
  luggage_msgs::msg::RouteLegV2 leg;leg.edge_id=leg_names[index];leg.edge_class=leg_names[index];
  leg.load_state_index=phases[index];leg.carrying=phases[index]==1;
  for (int i=1;i<=6;++i) leg.joint_names.push_back("elfin_joint"+std::to_string(i));
  leg.knots.joint_names=leg.joint_names;
  if (path.knots.empty()) throw std::invalid_argument("EMPTY_ROUTE_LEG");
  std::vector<Joints> knots=path.knots;
  if (knots.size()==1) knots.push_back(knots.front());
  std::int64_t absolute_ns=0;
  for (std::size_t i=0;i<knots.size();++i) {
    if (i) {
      double delta=0.;for (std::size_t j=0;j<6;++j) delta=std::max(delta,std::abs(knots[i][j]-knots[i-1][j]));
      // Stop-to-stop quintic. Max s'=1.875, max |s''|<5.774; bounded throughout,
      // not just at its zero-velocity/zero-acceleration endpoint knots.
      const double seconds=std::max({.01,1.875*delta/.3,std::sqrt(5.774*delta/.5)});
      const auto duration=static_cast<std::int64_t>(std::ceil(seconds*1e9));
      const auto count=(duration+9999999)/10000000;
      for (std::int64_t k=1;k<=count;++k) {
        const auto offset=k*duration/count;
        const double t=double(offset)/duration;
        const double blend=t*t*t*(10.+t*(-15.+6.*t));
        leg.sample_times_ns.push_back(double(absolute_ns+offset));
        for (std::size_t j=0;j<6;++j) leg.sample_positions_flat.push_back(
            k==count?knots[i][j]:knots[i-1][j]+blend*(knots[i][j]-knots[i-1][j]));
      }
      absolute_ns+=duration;
    } else {
      leg.sample_times_ns.push_back(0.);
      leg.sample_positions_flat.insert(leg.sample_positions_flat.end(),knots[0].begin(),knots[0].end());
    }
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(knots[i].begin(),knots[i].end());point.velocities.assign(6,0.);point.accelerations.assign(6,0.);
    point.time_from_start.sec=absolute_ns/1000000000;
    point.time_from_start.nanosec=absolute_ns%1000000000;
    leg.knots.points.push_back(point);
  }
  leg.n_samples=leg.sample_times_ns.size();return leg;
}
}
RouteDraft generate_route(const std::array<const SceneOwner*,3>& scenes,
                          const std::array<std::vector<Pose>,6>& targets,
                          const Joints& start,const Pose& binding,
                          const std::string& id,DeadlineOwner& deadline) {
  if (id.empty()) throw std::invalid_argument("REQUEST_ID_REQUIRED");
  // Reserve bounded wire, sample and knot storage before any route allocation.
  // This is search-owned storage accounting; process RSS is measured separately.
  std::size_t retained=0;for(const auto* scene : scenes)retained+=scene->retained_wire_bytes();
  MemoryReservation storage(deadline,retained*2+6ULL*100000ULL*(7+3*6)*sizeof(double));
  RouteDraft result;Joints current=start;
  auto more=[&]{return deadline.search_allowed();};
  auto& request=result.request;
  request.request_id=id;request.scene_revision=scenes[0]->identity();
  request.max_sample_dt_ns=1e7;request.max_sample_step_m=.01;
  request.joint_velocity_limits.assign(6,.3);request.joint_acceleration_limits.assign(6,.5);
  request.distance_stride=1U<<30;
  std::string identity;
  for (const auto* scene : scenes) {
    request.load_state_scenes.push_back(scene->message());identity+=scene->identity();
  }
  request.scene_digest=sha256(identity);
  for (std::size_t i=0;i<6;++i) {
    if (!more()) {result.reason="ROUTE_DEADLINE";return result;}
    const auto& scene=*scenes[phases[i]];
    auto& path=result.paths[i];
    const double began=DeadlineOwner::steady_seconds();
    path=constrained_tool_path(scene,current,targets[i],binding,phases[i]==1,more);
    if (i==0 && !path.complete && targets[i].size()==1 && more())
      path=empty_alignment(scene,current,targets[i].front(),more);
    result.synthesis_s[i]=DeadlineOwner::steady_seconds()-began;
    if (!path.complete) {result.reason=std::string(leg_names[i])+":"+path.reason;return result;}
    current=path.knots.back();
    if (phases[i]==1) {
      auto& total=result.tilt[i];total.certified=true;
      for (std::size_t j=1;j<path.knots.size();++j) {
        auto proof=prove_tilt_interval(path.knots[j-1],path.knots[j],binding,
            [&](const Joints& q){return scene.tool_pose(q);},more);
        total.certified=total.certified && proof.certified;
        total.intervals+=proof.intervals;
        total.maximum_observed_rad=std::max(total.maximum_observed_rad,proof.maximum_observed_rad);
        total.maximum_upper_rad=std::max(total.maximum_upper_rad,proof.maximum_upper_rad);
        if (!proof.certified) {result.reason="ROUTE_TILT_UNPROVEN";return result;}
      }
    }
    auto leg=timed_leg(path,i);
    if (leg.n_samples>100000) {result.reason="ROUTE_SAMPLE_CAP";return result;}
    const double sampling=DeadlineOwner::steady_seconds();
    for (std::size_t sample=0;sample<leg.n_samples;++sample) {
      result.sample_validation_s[i]=DeadlineOwner::steady_seconds()-sampling;
      if (!more()) {result.reason="ROUTE_DEADLINE";return result;}
      Joints q;std::copy_n(leg.sample_positions_flat.begin()+6*sample,6,q.begin());
      // Exact global separation is an offline metric. Online we prove the same
      // 24 raw signed pairs are >=2 mm with FCL's bounded-distance traversal,
      // then retain the complete world collision predicate and native 10 ms gate.
      const auto check=scene.check(q,.002,false);
      ++result.sampled_states[i];
      result.raw_minimum_m=std::min(result.raw_minimum_m,check.tool_arm_raw_minimum_m);
      if (!check.valid) {result.reason="TIMED_SAMPLE:"+check.reason;return result;}
    }
    result.sample_validation_s[i]=DeadlineOwner::steady_seconds()-sampling;
    request.legs.push_back(std::move(leg));
  }
  request.route_digest=sha256(serialize_route(request));
  request.budget_s=deadline.begin_certification();
  if (request.budget_s<=0.) {result.reason="CERTIFICATION_DEADLINE";return result;}
  result.complete=true;result.reason="DRAFT_REQUIRES_PINNED_NATIVE_CERTIFICATE";return result;
}
std::string serialize_route(const luggage_msgs::srv::ValidateRouteV2::Request& request) {
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<luggage_msgs::srv::ValidateRouteV2::Request>().serialize_message(&request,&serialized);
  const auto& raw=serialized.get_rcl_serialized_message();
  return std::string(reinterpret_cast<const char*>(raw.buffer),raw.buffer_length);
}
luggage_msgs::srv::ValidateRouteV2::Request deserialize_route(const std::string& raw) {
  rclcpp::SerializedMessage serialized(raw.size());
  auto& wire=serialized.get_rcl_serialized_message();
  std::memcpy(wire.buffer,raw.data(),raw.size());wire.buffer_length=raw.size();
  luggage_msgs::srv::ValidateRouteV2::Request request;
  rclcpp::Serialization<luggage_msgs::srv::ValidateRouteV2::Request>().deserialize_message(&serialized,&request);
  return request;
}
void write_new_file(const std::string& path,const std::string& raw) {
  int fd=open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL,0600);
  if (fd<0) throw std::system_error(errno,std::generic_category(),"NEW_EVIDENCE_FILE_REQUIRED");
  try {
    std::size_t offset=0;
    while (offset<raw.size()) {
      const auto count=write(fd,raw.data()+offset,raw.size()-offset);
      if (count<0) {if(errno==EINTR)continue;throw std::system_error(errno,std::generic_category());}
      offset+=count;
    }
    if (fsync(fd)!=0) throw std::system_error(errno,std::generic_category());
    close(fd);
  } catch(...) {close(fd);throw;}
}
}  // namespace luggage_decision_core
