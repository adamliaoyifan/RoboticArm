#include "luggage_decision_core/branch_graph.hpp"
#include "luggage_decision_core/joint_planner.hpp"
#include "route_prefix.hpp"
#include <fastcdr/Cdr.h>
#include <fastcdr/FastBuffer.h>
#include <luggage_msgs/srv/detail/validate_route_v2__rosidl_typesupport_fastrtps_cpp.hpp>
#include <rclcpp/serialization.hpp>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <system_error>
#include <cstring>

namespace luggage_decision_core {
namespace {
MotionPath branch_fallback(const SceneOwner& scene,const Joints& start,const std::vector<Pose>& goals,
                           const BranchLayer& accepted,const Pose& binding,const std::function<bool()>& more,
                           double margin) {
  std::vector<BranchLayer> layers;
  MotionPath proposal;
  for(std::size_t i=0;i<goals.size() && more();++i) {
    BranchLayer layer{accepted[i]};
    if(i+1<goals.size()) {
      BranchLayer seeds{start,accepted.back()};
      for(std::size_t j:{0u,3u,5u}) for(double delta:{-2.*pi,2.*pi}) {
        auto q=accepted[i];
        q[j]+=delta;
        if(scene.in_bounds(q)) seeds.push_back(q);
      }
      auto alternatives=deterministic_ik(scene,goals[i],seeds,more,margin);
      proposal.ik_iterations+=alternatives.iterations;
      for(const auto& q:alternatives.solutions)
        if(raw_travel(accepted[i],q)>1e-3) layer.push_back(q);
    }
    layers.push_back(std::move(layer));
  }
  if(layers.size()!=goals.size()) return proposal;
  const Vector3 up=binding.linear().transpose()*Vector3::UnitZ();
  const auto connects=[&](const Joints& a,const Joints& b) {
    const auto count=std::max(1,int(std::ceil(raw_travel(a,b)/.05)));
    for(int t=1;t<count;++t) {
      if(!more()) return false;
      Joints q;
      for(std::size_t j=0;j<6;++j) q[j]=a[j]+(b[j]-a[j])*double(t)/count;
      if((scene.tool_pose(q).linear()*up).z()<std::cos(10.*pi/180.) ||
         !scene.check(q,margin,false).valid) return false;
    }
    return true;
  };
  proposal.knots=continuous_branches(start,layers,connects,more);
  proposal.complete=proposal.knots.size()==goals.size()+1 && more();
  proposal.reason="RAW_BRANCH_GRAPH_REQUIRES_TIMED_VALIDATION";
  return proposal;
}

constexpr const char* leg_names[]={"align","pick_contact","pick_lift","carry","place_release","place_retreat"};
constexpr std::size_t phases[]={0,0,1,1,1,2};
using Quintic = std::array<Joints,6>;

constexpr double chord_tolerance_rad=.001;
constexpr std::int64_t sample_period_ns=10000000;
constexpr std::size_t sample_cap=100000;

std::int64_t time_ns(const trajectory_msgs::msg::JointTrajectoryPoint& point) {
  return std::int64_t(point.time_from_start.sec)*1000000000+point.time_from_start.nanosec;
}
Quintic polynomial(const trajectory_msgs::msg::JointTrajectoryPoint& left,
                   const trajectory_msgs::msg::JointTrajectoryPoint& right) {
  const double h=double(time_ns(right)-time_ns(left))*1e-9;
  if (h<=0.) throw std::invalid_argument("KNOT_TIME_ORDER");
  for (const auto* point : {&left,&right})
    for (const auto* values : {&point->positions,&point->velocities,&point->accelerations})
      if (values->size()!=6 || !std::all_of(values->begin(),values->end(),
          [](double value){return std::isfinite(value);}))
        throw std::invalid_argument("INVALID_QUINTIC_KNOT");
  Quintic result{};
  for (std::size_t j=0;j<6;++j) {
    result[0][j]=left.positions[j];
    result[1][j]=left.positions[j]+h*left.velocities[j]/5.;
    result[2][j]=left.positions[j]+2.*h*left.velocities[j]/5.+h*h*left.accelerations[j]/20.;
    result[3][j]=right.positions[j]-2.*h*right.velocities[j]/5.+h*h*right.accelerations[j]/20.;
    result[4][j]=right.positions[j]-h*right.velocities[j]/5.;
    result[5][j]=right.positions[j];
  }
  return result;
}
Joints evaluate(Quintic values,double u) {
  for (std::size_t degree=5;degree>0;--degree)
    for (std::size_t i=0;i<degree;++i)
      for (std::size_t j=0;j<6;++j) values[i][j]=(1.-u)*values[i][j]+u*values[i+1][j];
  return values[0];
}
std::pair<Quintic,Quintic> bisect(Quintic values) {
  Quintic left{},right{};left[0]=values[0];right[5]=values[5];
  for (std::size_t level=1;level<=5;++level) {
    for (std::size_t i=0;i<=5-level;++i)
      for (std::size_t j=0;j<6;++j) values[i][j]=(values[i][j]+values[i+1][j])*.5;
    left[level]=values[0];right[5-level]=values[5-level];
  }
  return {left,right};
}
// The derivative of a Bernstein polynomial lies in its derivative-control hull.
// Two subdivisions tighten this conservative bound without root-finding tolerances.
double duration_scale(const Quintic& curve,double h,TimingLimits limits,std::size_t depth=0) {
  if (depth<2) {
    const auto halves=bisect(curve);
    return std::max(duration_scale(halves.first,h*.5,limits,depth+1),
                    duration_scale(halves.second,h*.5,limits,depth+1));
  }
  double velocity=0.,acceleration=0.;
  for (std::size_t j=0;j<6;++j) {
    for (std::size_t k=0;k<5;++k)
      velocity=std::max(velocity,std::abs(5.*(curve[k+1][j]-curve[k][j])/h));
    for (std::size_t k=0;k<4;++k)
      acceleration=std::max(acceleration,std::abs(20.*(
          (curve[k+2][j]-curve[k+1][j])-(curve[k+1][j]-curve[k][j]))/(h*h)));
  }
  return std::max(velocity/limits.velocity,std::sqrt(acceleration/limits.acceleration));
}
std::vector<Joints> simplify(const std::vector<Joints>& input,const std::function<bool()>& more,
                             double tolerance=chord_tolerance_rad, std::size_t witness=0) {
  if (input.empty() || input.size()>sample_cap) throw std::invalid_argument("INVALID_ROUTE_KNOT_COUNT");
  for (const auto& q : input) for (double value : q)
    if (!std::isfinite(value)) throw std::invalid_argument("NONFINITE_ROUTE_KNOT");
  // Chords are proposals, and receive the same final tilt/collision checks.
  std::vector<bool> keep(input.size(),false);keep.front()=keep.back()=true;
  std::vector<std::pair<std::size_t,std::size_t>> pending{{0,input.size()-1}};
  if (witness>0 && witness+1<input.size()) {
    keep[witness]=true;
    pending={{0,witness},{witness,input.size()-1}};
  }
  while (!pending.empty()) {
    if (more && !more()) throw std::runtime_error("ROUTE_DEADLINE");
    const auto [a,b]=pending.back();pending.pop_back();
    double length_squared=0.;
    for (std::size_t j=0;j<6;++j) length_squared+=std::pow(input[b][j]-input[a][j],2);
    double largest=tolerance;std::size_t split=a;
    for (std::size_t i=a+1;i<b;++i) {
      if (i%256==0 && more && !more()) throw std::runtime_error("ROUTE_DEADLINE");
      double projection=0.;
      for (std::size_t j=0;j<6;++j) projection+=(input[i][j]-input[a][j])*(input[b][j]-input[a][j]);
      const double u=length_squared>0.?std::clamp(projection/length_squared,0.,1.):0.;
      double error=0.;
      for (std::size_t j=0;j<6;++j)
        error=std::max(error,std::abs(input[i][j]-input[a][j]-u*(input[b][j]-input[a][j])));
      if (error>largest) {largest=error;split=i;}
    }
    if (split!=a) {keep[split]=true;pending.push_back({a,split});pending.push_back({split,b});}
  }
  std::vector<Joints> result;
  for (std::size_t i=0;i<input.size();++i)
    if (keep[i] && (result.empty() || result.back()!=input[i])) result.push_back(input[i]);
  if (result.size()==1) result.push_back(result.front());
  return result;
}
std::vector<trajectory_msgs::msg::JointTrajectoryPoint> make_points(
    const std::vector<Joints>& knots,const std::vector<std::int64_t>& durations) {
  std::vector<trajectory_msgs::msg::JointTrajectoryPoint> points(knots.size());
  std::int64_t absolute_ns=0;
  for (std::size_t i=0;i<knots.size();++i) {
    if (i) absolute_ns+=durations[i-1];
    auto& point=points[i];point.positions.assign(knots[i].begin(),knots[i].end());
    point.velocities.assign(6,0.);point.accelerations.assign(6,0.);
    point.time_from_start.sec=absolute_ns/1000000000;
    point.time_from_start.nanosec=absolute_ns%1000000000;
    if (i>0 && i+1<knots.size()) {
      for (std::size_t j=0;j<6;++j) {
        const double before=(knots[i][j]-knots[i-1][j])/(double(durations[i-1])*1e-9);
        const double after=(knots[i+1][j]-knots[i][j])/(double(durations[i])*1e-9);
        if (before*after>0.) point.velocities[j]=std::copysign(std::min(std::abs(before),std::abs(after)),before);
      }
      // Sign-limited secants put B2/B3 projections inside the finite chord,
      // at most 0.4 of its length from their endpoint. Uniform velocity scaling
      // preserves that invariant; bounding perpendicular controls therefore
      // bounds the entire Bernstein curve in the chord's convex tolerance tube.
      double velocity_scale=1.;
      for (std::size_t segment : {i-1,i}) {
        Joints chord{};double length_squared=0.,projection=0.;
        for (std::size_t j=0;j<6;++j) {
          chord[j]=knots[segment+1][j]-knots[segment][j];
          length_squared+=chord[j]*chord[j];projection+=point.velocities[j]*chord[j];
        }
        if (length_squared==0.) {velocity_scale=0.;continue;}
        double perpendicular_velocity=0.;
        for (std::size_t j=0;j<6;++j)
          perpendicular_velocity=std::max(perpendicular_velocity,
              std::abs(point.velocities[j]-projection/length_squared*chord[j]));
        const double control_departure=.4*double(durations[segment])*1e-9*perpendicular_velocity;
        if (control_departure>chord_tolerance_rad)
          velocity_scale=std::min(velocity_scale,chord_tolerance_rad*(1.-1e-6)/control_departure);
      }
      for (double& velocity : point.velocities) velocity*=velocity_scale;
    }
  }
  return points;
}
}

luggage_msgs::msg::RouteLegV2 time_parameterize(const MotionPath& path,std::size_t index,
                                             const std::function<bool()>& more,TimingLimits limits) {
  if (!(limits.velocity>0. && limits.velocity<=TimingLimits{}.velocity &&
        limits.acceleration>0. && limits.acceleration<=TimingLimits{}.acceleration))
    throw std::invalid_argument("INVALID_TIMING_LIMIT");
  if (index>=6) throw std::invalid_argument("INVALID_ROUTE_LEG");
  const auto knots=simplify(path.knots,more,chord_tolerance_rad,path.opening_knot);
  std::vector<std::int64_t> durations;
  for (std::size_t i=1;i<knots.size();++i) {
    double delta=0.;for (std::size_t j=0;j<6;++j) delta=std::max(delta,std::abs(knots[i][j]-knots[i-1][j]));
    const double seconds=std::max(.01,delta/limits.velocity);
    if (!std::isfinite(seconds) || seconds>1000.) throw std::invalid_argument("ROUTE_SAMPLE_CAP");
    durations.push_back(std::int64_t(std::ceil(seconds*1e9)));
  }
  luggage_msgs::msg::RouteLegV2 leg;
  // Local relaxation avoids slowing every short segment for an endpoint ramp.
  // A final uniform dilation proves the limits for the rounded, final knot times.
  bool bounded=false;
  for (std::size_t pass=0;pass<12;++pass) {
    if (more && !more()) throw std::runtime_error("ROUTE_DEADLINE");
    auto points=make_points(knots,durations);
    std::vector<double> scales(durations.size());double maximum=1.;
    for (std::size_t i=0;i<durations.size();++i) {
      if (i%256==0 && more && !more()) throw std::runtime_error("ROUTE_DEADLINE");
      scales[i]=duration_scale(polynomial(points[i],points[i+1]),double(durations[i])*1e-9,limits);
      maximum=std::max(maximum,scales[i]);
    }
    if (maximum<=1.) {leg.knots.points=std::move(points);bounded=true;break;}
    for (std::size_t i=0;i<durations.size();++i) {
      const double factor=std::max(1.,pass<8?scales[i]:maximum)*1.000001;
      const double ns=std::ceil(double(durations[i])*factor);
      if (!std::isfinite(ns) || ns>1e12) throw std::invalid_argument("ROUTE_SAMPLE_CAP");
      durations[i]=std::int64_t(ns);
    }
  }
  if (!bounded) throw std::runtime_error("TIMING_BOUND_UNPROVEN");
  leg.edge_id=leg_names[index];leg.edge_class=leg_names[index];
  leg.load_state_index=phases[index];leg.carrying=phases[index]==1;
  for (int i=1;i<=6;++i) leg.joint_names.push_back("elfin_joint"+std::to_string(i));
  leg.knots.joint_names=leg.joint_names;
  leg.sample_times_ns.push_back(0.);
  leg.sample_positions_flat.insert(leg.sample_positions_flat.end(),knots.front().begin(),knots.front().end());
  for (std::size_t i=0;i<durations.size();++i) {
    if (more && !more()) throw std::runtime_error("ROUTE_DEADLINE");
    const auto count=(durations[i]+sample_period_ns-1)/sample_period_ns;
    if (leg.sample_times_ns.size()+count>sample_cap) throw std::invalid_argument("ROUTE_SAMPLE_CAP");
    const auto curve=polynomial(leg.knots.points[i],leg.knots.points[i+1]);
    for (std::int64_t k=1;k<=count;++k) {
      const auto offset=k*durations[i]/count;
      const auto q=k==count?knots[i+1]:evaluate(curve,double(offset)/durations[i]);
      leg.sample_times_ns.push_back(double(time_ns(leg.knots.points[i])+offset));
      leg.sample_positions_flat.insert(leg.sample_positions_flat.end(),q.begin(),q.end());
    }
  }
  leg.n_samples=leg.sample_times_ns.size();return leg;
}

std::optional<MotionPath> shorter_carry(const MotionPath& original,const std::function<bool()>& more,TimingLimits limits) {
  if(!original.complete || original.knots.size()<4 || !more()) return std::nullopt;
  MotionPath candidate;
  candidate.knots=simplify(original.knots,more,.01);
  if(candidate.knots.size()>=original.knots.size()) return std::nullopt;
  const auto before=time_parameterize(original,3,more,limits);
  const auto after=time_parameterize(candidate,3,more,limits);
  const auto length=[](const auto& leg) {
    const auto& samples=leg.sample_positions_flat;
    double total=0.;
    for(std::size_t i=6;i<samples.size();i+=6) {
      double squared=0.;
      for(std::size_t j=i;j<i+6;++j) {
        const double d=samples[j]-samples[j-6];
        squared+=d*d;
      }
      total+=std::sqrt(squared);
    }
    return total;
  };
  if(after.sample_times_ns.back()>=before.sample_times_ns.back() || length(after)>=length(before))
    return std::nullopt;
  candidate.complete=true;
  candidate.ik_iterations=original.ik_iterations;
  candidate.reason="SHORTER_CARRY_REQUIRES_TIMED_VALIDATION";
  return candidate;
}

TiltProof prove_timed_leg_tilt(const luggage_msgs::msg::RouteLegV2& leg,const Pose& binding,
                              const std::function<Pose(const Joints&)>& fk,
                              const std::function<bool()>& more,double limit) {
  require_pose(binding);TiltProof result;
  if (leg.knots.points.size()<2) {result.reason="TILT_KNOTS_MISSING";return result;}
  auto tilt=[&](const Joints& q) {
    const Vector3 normal=(fk(q)*binding.inverse()).linear().col(2);
    return std::atan2(std::hypot(normal.x(),normal.y()),normal.z());
  };
  struct Interval {Quintic curve;std::size_t depth;};
  std::vector<Interval> pending;
  for (std::size_t i=1;i<leg.knots.points.size();++i)
    pending.push_back({polynomial(leg.knots.points[i-1],leg.knots.points[i]),0});
  while (!pending.empty()) {
    if (!more()) {result.reason="TILT_DEADLINE";return result;}
    const auto interval=pending.back();pending.pop_back();++result.intervals;
    const auto halves=bisect(interval.curve);
    const double a=tilt(interval.curve.front()),b=tilt(interval.curve.back()),m=tilt(halves.first.back());
    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(m)) {result.reason="TILT_NONFINITE";return result;}
    result.maximum_observed_rad=std::max({result.maximum_observed_rad,a,b,m});
    if (result.maximum_observed_rad>limit) {result.reason="TILT_LIMIT_EXCEEDED";return result;}
    double derivative_l1=0.;
    for (std::size_t j=0;j<6;++j) {
      double bound=0.;
      for (std::size_t k=0;k<5;++k)
        bound=std::max(bound,std::abs(5.*(interval.curve[k+1][j]-interval.curve[k][j])));
      derivative_l1+=bound;
    }
    // The nearest sampled time is <=1/4 away in this local interval. Serial
    // revolute-chain orientation distance is <= the integral of sum |dq/du|.
    const double upper=std::max({a,b,m})+derivative_l1/4.;
    if (upper<=limit) {result.maximum_upper_rad=std::max(result.maximum_upper_rad,upper);continue;}
    if (interval.depth>=20) {result.reason="TILT_BOUND_UNPROVEN";return result;}
    pending.push_back({halves.first,interval.depth+1});
    pending.push_back({halves.second,interval.depth+1});
  }
  result.certified=true;result.reason="INTERVAL_BOUND_PROVED";return result;
}
namespace {
std::size_t prefix_bytes(const RouteDraft& draft) {
  std::size_t bytes=sizeof(RoutePrefix);
  for(std::size_t i=0;i<3;++i) {
    const auto& leg=draft.request.legs[i];
    // Copied samples, geometric knots, quintic points (three six-vectors),
    // plus both joint-name lists, labels and support identifiers.
    bytes+=leg.n_samples*7*sizeof(double)+draft.paths[i].knots.size()*sizeof(Joints)
        +leg.knots.points.size()*(sizeof(trajectory_msgs::msg::JointTrajectoryPoint)+18*sizeof(double))
        +2048+leg.support_payload_id.size();
  }
  return bytes;
}
}

RoutePrefix::RoutePrefix(DeadlineOwner& owner,const RouteDraft& draft,
                         const std::array<std::vector<Pose>,6>& goals,const Joints& initial,
                         const Pose& box_from_tool,const std::optional<Pose>& exit,
                         const MotionAttempt& motion,TimingLimits timing,double planning_margin)
    : storage(owner,prefix_bytes(draft)), lift_tilt(draft.tilt[2]), raw_minimum_m(draft.raw_minimum_m),
      start(initial), approach(motion.accepted[0].back()), binding(box_from_tool), empty_exit(exit),
      limits(timing), margin(planning_margin), lower_margin_m(motion.contact.lower_margin_m),
      guarded(motion.box->guarded_pickup_departure) {
  for(std::size_t i=0;i<3;++i) {
    targets[i]=goals[i].front();
    paths[i]=draft.paths[i];
    legs[i]=draft.request.legs[i];
    sampled_states[i]=draft.sampled_states[i];
  }
}

bool RoutePrefix::matches(const std::array<std::vector<Pose>,6>& goals,const Joints& initial,
                          const Pose& box_from_tool,const std::optional<Pose>& exit,
                          const MotionAttempt& motion,TimingLimits timing,double planning_margin) const {
  for(std::size_t i=0;i<3;++i)
    if(goals[i].size()!=1 || targets[i].matrix()!=goals[i].front().matrix()) return false;
  return initial==start && motion.accepted[0].size()==1 && approach==motion.accepted[0].front() &&
      box_from_tool.matrix()==binding.matrix() && exit.has_value()==empty_exit.has_value() &&
      (!exit || exit->matrix()==empty_exit->matrix()) && margin==planning_margin &&
      limits.velocity==timing.velocity && limits.acceleration==timing.acceleration &&
      motion.contact.lower_margin_m==lower_margin_m && motion.box->guarded_pickup_departure==guarded;
}

void RoutePrefix::restore(RouteDraft& draft) const {
  std::copy(paths.begin(),paths.end(),draft.paths.begin());
  draft.request.legs.assign(legs.begin(),legs.end());
  std::copy(sampled_states.begin(),sampled_states.end(),draft.sampled_states.begin());
  draft.tilt[2]=lift_tilt;
  draft.raw_minimum_m=raw_minimum_m;
}

RouteDraft generate_route(const std::array<const SceneOwner*,3>& scenes,
                          const std::array<std::vector<Pose>,6>& targets,
                          const Joints& start,const Pose& binding,
                          const std::string& id,DeadlineOwner& deadline,
                          const std::optional<Pose>& empty_exit,const MotionAttempt* motion,TimingLimits limits,
                          double margin) {
  double check_s=0.;
  return generate_route(scenes,targets,start,binding,id,deadline,empty_exit,motion,limits,margin,check_s);
}
RouteDraft generate_route(const std::array<const SceneOwner*,3>& scenes,
                          const std::array<std::vector<Pose>,6>& targets,
                          const Joints& start,const Pose& binding,
                          const std::string& id,DeadlineOwner& deadline,
                          const std::optional<Pose>& empty_exit,const MotionAttempt* motion,TimingLimits limits,
                          double margin,double& check_s,RoutePrefixCache* cache) {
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
  request.joint_velocity_limits.assign(6,limits.velocity);request.joint_acceleration_limits.assign(6,limits.acceleration);
  request.distance_stride=1U<<30;
  if(cache && (!motion || motion->external || !motion->box))
    throw std::logic_error("INVALID_ROUTE_PREFIX_OWNER");
  if(cache && *cache) {
    if(!more()) {result.reason="ROUTE_DEADLINE";return result;}
    if(!(*cache)->matches(targets,start,binding,empty_exit,*motion,limits,margin))
      throw std::logic_error("ROUTE_PREFIX_INPUT_CHANGED");
    (*cache)->restore(result);
    current=result.paths[2].knots.back();
  }
  for (std::size_t i=request.legs.size();i<6;++i) {
    if (!more()) {result.reason="ROUTE_DEADLINE";return result;}
    std::unique_ptr<SceneOwner> lift;
    luggage_msgs::msg::PickupDepartureV2 departure;
    std::string payload;
    const bool guarded=motion && motion->box && motion->box->guarded_pickup_departure;
    if (i==2 && motion && (motion->contact.lower_margin_m>0. || guarded)) {
      if (!motion->box || targets[1].size()!=1 || targets[2].size()!=1) {
        result.reason="PICKUP_SUPPORT_BINDING_REQUIRED";return result;
      }
      const auto& box=*motion->box;
      payload=box.pickup_object_id.empty()?box.id:box.pickup_object_id;
      departure.support_object_id="pickup_platform";
      std::copy_n(box.dimensions_wdh.data(),3,departure.nominal_dimensions_wdh.begin());
      departure.tool_from_nominal_box=pose_message(binding.inverse());
      departure.world_from_start_tool=pose_message(targets[1].front());
      departure.world_from_finish_tool=pose_message(targets[2].front());
      try {lift=scenes[1]->lift_phase(payload,departure);}
      catch (const std::invalid_argument& error) {result.reason=error.what();return result;}
    }
    const auto& scene=lift ? *lift : motion && i==0 ? motion->alignment_scene : *scenes[phases[i]];
    const double checks_before=scene.check_counters().check_wall_s;
    auto& path=result.paths[i];
    const double began=DeadlineOwner::steady_seconds();
    const bool paired=motion && (i==0 || i==3);
    const bool external=paired && motion->external;
    if(paired && (motion->accepted[i].empty() || motion->accepted[i].size()!=targets[i].size()))
      throw std::logic_error("MOTION_ENDPOINTS_REQUIRED");
    const bool try_exit=!external && i==0 && empty_exit && targets[i].size()==1;
    if(external) {
      const auto& solutions=motion->accepted[i];
      path=motion->external->propose({i==0 ? FreeLeg::align : FreeLeg::carry,id,scene,
          current,solutions.back(),{solutions.begin(),solutions.end()-1},motion->opening,deadline.search_cutoff()});
    } else if(try_exit) {
      path=constrained_tool_path(scene,current,{*empty_exit,targets[i].front()},binding,false,more,margin);
      if(path.complete)path.reason="EMPTY_ALIGNMENT_VIA_OPENING";
    } else {
      path=constrained_tool_path(scene,current,targets[i],binding,phases[i]==1,more,margin,guarded && i==1);
    }
    result.synthesis_s[i]=DeadlineOwner::steady_seconds()-began;
    auto validate=[&](MotionPath& proposal,double clearance=0.) {
      if(paired && !external && !bind_raw_endpoints(proposal,current,motion->accepted[i].back())) {
        result.reason="MOTION_RAW_ENDPOINT_MISMATCH";
        return false;
      }
      // The live router independently checks FK at a controller knot.
      // Never let a shorter chord silently discard the opening witness.
      if (i==3 && motion && motion->require_opening_knot) {
        const Pose opening_from_world=motion->opening.world_from_opening.inverse();
        auto witness=std::find_if(proposal.knots.begin(),proposal.knots.end(),[&](const Joints& q) {
          return std::abs((opening_from_world*scene.tool_pose(q).translation()).x())<=1e-5;
        });
        if (witness==proposal.knots.end()) {
          result.reason="CARRY_OPENING_KNOT_MISSING";
          return false;
        }
        proposal.opening_knot=std::distance(proposal.knots.begin(),witness);
      }
      const double timing=DeadlineOwner::steady_seconds();
      luggage_msgs::msg::RouteLegV2 leg;
      try {leg=time_parameterize(proposal,i,more,limits);}
      catch (const std::exception& error) {
        result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-timing;
        result.reason=error.what();return false;
      }
      if (phases[i]==1) {
        result.tilt[i]=prove_timed_leg_tilt(leg,binding,
            [&](const Joints& q){return scene.tool_pose(q);},more);
        if (!result.tilt[i].certified) {
          result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-timing;
          result.reason="ROUTE_TILT_UNPROVEN:"+result.tilt[i].reason;
          result.failed_leg_index=i;result.failed_timed_leg=std::move(leg);return false;
        }
      }
      if(motion && i==3) {
        result.crossing=check_opening_crossing(motion->opening,motion->contact,leg.sample_positions_flat,
            [&](const Joints& q){return scene.tool_pose(q);},more);
        if(result.crossing->minimum_clearance_m<clearance && result.crossing->failure.empty())
          result.crossing->failure="SHORTCUT_OPENING_MARGIN";
        if(!result.crossing->failure.empty()) {
          result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-timing;
          result.reason=result.crossing->failure;result.failed_sample_index=result.crossing->failed_sample;
          result.failed_leg_index=i;result.failed_timed_leg=std::move(leg);return false;
        }
      }
      result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-timing;
      const double sampling=DeadlineOwner::steady_seconds();
      const double previous_validation_s=result.sample_validation_s[i];
      if (lift) {
        leg.pickup_departure=departure;
        leg.support_payload_id=payload;
        leg.support_object_id=departure.support_object_id;
      }
      double leg_minimum=INFINITY;
      const CheckBreakdown::Scope stage(&CheckBreakdown::timed);
      for (std::size_t sample=0;sample<leg.n_samples;++sample) {
        result.sample_validation_s[i]=previous_validation_s+DeadlineOwner::steady_seconds()-sampling;
        if (!more()) {
          result.reason="ROUTE_DEADLINE";result.failed_leg_index=i;
          result.failed_sample_index=sample;result.failed_timed_leg=std::move(leg);return false;
        }
        Joints q;std::copy_n(leg.sample_positions_flat.begin()+6*sample,6,q.begin());
        if (lift && !lift->observe_lift(q,sample+1==leg.n_samples)) {
          result.reason="PICKUP_SUPPORT_GEOMETRY";result.failed_leg_index=i;
          result.failed_sample_index=sample;result.failed_timed_leg=std::move(leg);return false;
        }
        const auto check=scene.check(q,margin,false);
        result.sample_validation_s[i]=previous_validation_s+DeadlineOwner::steady_seconds()-sampling;
        ++result.sampled_states[i];
        leg_minimum=std::min(leg_minimum,check.tool_arm_raw_minimum_m);
        if (!check.valid) {
          result.reason="TIMED_SAMPLE:"+std::string(leg_names[i])+":"+std::to_string(sample)+":"+check.reason;
          result.failed_leg_index=i;result.failed_sample_index=sample;
          result.failed_timed_leg=std::move(leg);return false;
        }
      }
      result.sample_validation_s[i]=previous_validation_s+DeadlineOwner::steady_seconds()-sampling;
      result.raw_minimum_m=std::min(result.raw_minimum_m,leg_minimum);
      result.failed_timed_leg.reset();
      request.legs.push_back(std::move(leg));return true;
    };
    bool valid=false;
    if(i==3 && paired && !external && path.complete &&
       bind_raw_endpoints(path,current,motion->accepted[i].back())) {
      const double shortcut_start=DeadlineOwner::steady_seconds();
      std::optional<MotionPath> shorter;
      try {
        shorter=shorter_carry(path,more,limits);
      } catch(const std::runtime_error&) {
        shorter.reset();
      } catch(const std::invalid_argument&) {
        shorter.reset();
      }
      result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-shortcut_start;
      if(shorter && more() && validate(*shorter,opening_curve_margin_m)) {
        path=std::move(*shorter);
        valid=true;
      }
    }
    if(!valid) valid=path.complete && validate(path);
    if(!valid && paired && !external && i==3 && more()) {
      const double fallback=DeadlineOwner::steady_seconds();
      auto alternative=branch_fallback(scene,current,targets[i],motion->accepted[i],binding,more,margin);
      result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-fallback;
      if(alternative.complete) {
        path=std::move(alternative);
        valid=validate(path);
      }
    }
    if(!valid && try_exit && more()) {
      const double fallback=DeadlineOwner::steady_seconds();
      path=constrained_tool_path(scene,current,targets[i],binding,false,more,margin);
      result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-fallback;
      valid=path.complete && validate(path);
    }
    // Previously a rejected linear interval triggered the empty-space alternatives.
    // Preserve that search after final polynomial checking takes over the interval.
    if (!valid && !external && i==0 && targets[i].size()==1 && more()) {
      const double fallback=DeadlineOwner::steady_seconds();
      path=empty_alignment(scene,current,targets[i].front(),more,margin);
      result.synthesis_s[i]+=DeadlineOwner::steady_seconds()-fallback;
      valid=path.complete && validate(path);
    }
    check_s+=scene.check_counters().check_wall_s-checks_before;
    if (!valid) {
      if (!path.complete) result.reason=std::string(leg_names[i])+":"+path.reason;
      return result;
    }
    current=path.knots.back();
    // Publish only after the last ordered lift sample, before any carry check.
    if(i==2 && cache && more())
      *cache=std::make_unique<const RoutePrefix>(deadline,result,targets,start,binding,empty_exit,*motion,limits,margin);
  }
  // Search phase scenes stay in memory. Serialize only the complete six-leg route.
  std::string identity;
  for (const auto* scene : scenes) {
    if (!more()) {result.reason="ROUTE_DEADLINE";return result;}
    request.load_state_scenes.push_back(scene->message());identity+=scene->identity();
  }
  request.scene_digest=sha256(identity);
  request.route_digest=sha256(serialize_route(request));
  request.budget_s=deadline.begin_certification();
  if (request.budget_s<=0.) {result.reason="CERTIFICATION_DEADLINE";return result;}
  result.complete=true;result.reason="DRAFT_REQUIRES_PINNED_NATIVE_CERTIFICATE";return result;
}
std::string serialize_route(const luggage_msgs::srv::ValidateRouteV2::Request& request) {
  namespace support=luggage_msgs::srv::typesupport_fastrtps_cpp;
  using eprosima::fastcdr::Cdr;
  // Local drafts are hashed. Fast CDR skips alignment bytes and the generated
  // size estimate can exceed the actual payload. Transport capture stays raw.
  constexpr std::size_t encapsulation=4;
  std::string raw(encapsulation+support::get_serialized_size(request,0),'\0');
  eprosima::fastcdr::FastBuffer buffer(raw.data(),raw.size());
  Cdr cdr(buffer,Cdr::LITTLE_ENDIANNESS,Cdr::DDS_CDR);
  cdr.serialize_encapsulation();
  if (!support::cdr_serialize(request,cdr))
    throw std::runtime_error("ROUTE_CDR_SERIALIZATION_FAILED");
  raw.resize(cdr.getSerializedDataLength());
  return raw;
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
