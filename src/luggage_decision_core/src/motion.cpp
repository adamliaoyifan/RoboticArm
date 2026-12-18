#include "luggage_decision_core/motion.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <numeric>

namespace luggage_decision_core {
IkResult deterministic_ik(const SceneOwner& scene, const Pose& target,
                          const std::vector<Joints>& seeds, const std::function<bool()>& more,
                          double margin, bool precise_contact) {
  require_pose(target);
  IkResult result;
  for (auto q : seeds) {
    if (!scene.in_bounds(q)) continue;
    for (std::size_t iteration=0;iteration<100;++iteration) {
      if (!more()) {result.interrupted=true;return result;}
      ++result.iterations;
      const Pose current=scene.tool_pose(q);
      Eigen::Matrix<double,6,1> error;
      error.head<3>()=target.translation()-current.translation();
      const Eigen::AngleAxisd rotation(target.linear()*current.linear().transpose());
      error.tail<3>()=rotation.axis()*rotation.angle();
      result.last_joints=q;result.position_error_m=error.head<3>().norm();
      result.orientation_error_rad=error.tail<3>().norm();result.last_reason="ITERATION_LIMIT";
      if (error.head<3>().norm()<(precise_contact ? 1e-9 : 1e-5) &&
          error.tail<3>().norm()<(precise_contact ? 1e-9 : 1e-4)) {
        const auto check=scene.check(q,margin,false);result.last_reason=check.reason;
        if (check.valid) {
          bool duplicate=false;
          for (const auto& old : result.solutions) {
            double maximum=0.;for (std::size_t j=0;j<6;++j) maximum=std::max(maximum,std::abs(old[j]-q[j]));
            if (maximum<1e-4) duplicate=true;
          }
          if (!duplicate) result.solutions.push_back(q);
        }
        break;
      }
      const auto jacobian=scene.jacobian(q);
      const Eigen::Matrix<double,6,6> normal=jacobian*jacobian.transpose()+
          .0001*Eigen::Matrix<double,6,6>::Identity();
      Eigen::VectorXd delta=jacobian.transpose()*normal.ldlt().solve(error);
      if (!delta.allFinite()) break;
      const double scale=std::max(1.,delta.cwiseAbs().maxCoeff()/.15);
      bool accepted=false;
      for (double backtrack : {1.,.5,.25,.125}) {
        Joints candidate=q;
        for (std::size_t j=0;j<6;++j) candidate[j]+=backtrack*delta[j]/scale;
        if (!scene.in_bounds(candidate)) continue;
        q=candidate;accepted=true;break;
      }
      if (!accepted) break;
    }
  }
  // No normalization, no hidden stochastic restart, no persistent infeasibility cache.
  return result;
}
TiltProof prove_tilt_interval(const Joints& begin, const Joints& end, const Pose& binding,
                             const std::function<Pose(const Joints&)>& fk,
                             const std::function<bool()>& more, double limit) {
  require_pose(binding);
  TiltProof result;
  auto tilt=[&](const Joints& q) {
    const Vector3 normal=(fk(q)*binding.inverse()).linear().col(2);
    // atan2 is well behaved at zero, and measures box normal rather than TCP Z.
    return std::atan2(std::hypot(normal.x(),normal.y()),normal.z());
  };
  struct Interval { Joints a,b;std::size_t depth; };
  std::vector<Interval> pending{{begin,end,0}};
  while (!pending.empty()) {
    if (!more()) {result.reason="TILT_DEADLINE";return result;}
    const auto interval=pending.back();pending.pop_back();++result.intervals;
    Joints middle;double variation=0.;
    for (std::size_t j=0;j<6;++j) {
      middle[j]=(interval.a[j]+interval.b[j])/2.;
      variation+=std::abs(interval.a[j]-interval.b[j]);
    }
    const double a=tilt(interval.a),b=tilt(interval.b),m=tilt(middle);
    result.maximum_observed_rad=std::max({result.maximum_observed_rad,a,b,m});
    if (result.maximum_observed_rad>limit) {result.reason="TILT_LIMIT_EXCEEDED";return result;}
    // Serial revolute chain orientation distance is <= sum |dq|. Nearest of the
    // endpoint/midpoint samples is at most one quarter of this interval away.
    const double upper=std::max({a,b,m})+variation/4.;
    if (upper<=limit) {result.maximum_upper_rad=std::max(result.maximum_upper_rad,upper);continue;}
    if (interval.depth>=20) {result.reason="TILT_BOUND_UNPROVEN";return result;}
    pending.push_back({middle,interval.b,interval.depth+1});
    pending.push_back({interval.a,middle,interval.depth+1});
  }
  result.certified=true;result.reason="INTERVAL_BOUND_PROVED";return result;
}
MotionPath constrained_tool_path(const SceneOwner& scene, const Joints& start,
                                 const std::vector<Pose>& waypoints, const Pose& binding,
                                 bool loaded, const std::function<bool()>& more, double margin, bool precise_contact) {
  MotionPath result;result.knots.push_back(start);
  require_pose(binding);
  (void)loaded;  // Tilt is proved on the final timed curve, not this geometric proposal.
  if (!scene.check(start,margin,false).valid) {result.reason="START_INVALID";return result;}
  for (std::size_t waypoint=0;waypoint<waypoints.size();++waypoint) {
    const Pose& goal=waypoints[waypoint];
    require_pose(goal);
    const Pose from=scene.tool_pose(result.knots.back());
    const double translation=(goal.translation()-from.translation()).norm();
    const double angle=Eigen::AngleAxisd(goal.linear()*from.linear().transpose()).angle();
    const auto count=std::max<std::size_t>(1,std::ceil(std::max(translation/.015,angle/.025)));
    for (std::size_t i=1;i<=count;++i) {
      if (!more()) {result.reason="MOTION_DEADLINE";return result;}
      const double alpha=double(i)/count;
      Pose target=Pose::Identity();target.translation()=(1.-alpha)*from.translation()+alpha*goal.translation();
      target.linear()=Eigen::Quaterniond(from.linear()).slerp(alpha,Eigen::Quaterniond(goal.linear())).toRotationMatrix();
      // A departing payload must not start below the certified support pose.
      const bool last=i==count && waypoint+1==waypoints.size();
      auto ik=deterministic_ik(scene,target,{result.knots.back()},more,margin,precise_contact && last);
      result.ik_iterations+=ik.iterations;
      if (ik.solutions.empty()) {
        result.reason=ik.interrupted?"IK_DEADLINE":"IK_LOCAL_ATTEMPT_FAILED:"+ik.last_reason;
        result.failure_recorded=true;result.failure_target=target;
        result.failure_seed=result.knots.back();result.failure_state=ik.last_joints;
        result.failure_waypoint_index=waypoint;result.failure_segment_index=i;result.failure_segment_count=count;
        return result;
      }
      // Final polynomial samples own collision checks. Linear interpolation here
      // would duplicate work and would not certify the subsequently timed curve.
      result.knots.push_back(ik.solutions.front());
    }
  }
  result.complete=true;result.reason="GENERATED_REQUIRES_NATIVE_CERTIFICATION";return result;
}
MotionPath empty_alignment(const SceneOwner& scene,const Joints& start,const Pose& target,
                           const std::function<bool()>& more,double margin) {
  std::vector<Joints> seeds{start};
  for (std::size_t joint : {std::size_t(0),std::size_t(2),std::size_t(4)})
    for (double delta : {-.7,.7}) {auto seed=start;seed[joint]+=delta;if(scene.in_bounds(seed))seeds.push_back(seed);}
  const auto ik=deterministic_ik(scene,target,seeds,more,margin);
  MotionPath result;result.ik_iterations=ik.iterations;
  auto connect=[&](const Joints& a,const Joints& b,std::vector<Joints>& path) {
    double maximum=0.;for(std::size_t j=0;j<6;++j)maximum=std::max(maximum,std::abs(b[j]-a[j]));
    const auto count=std::max<std::size_t>(1,std::ceil(maximum/.02));
    for(std::size_t i=1;i<=count;++i) {
      if(!more())return false;
      Joints q;for(std::size_t j=0;j<6;++j)q[j]=a[j]+double(i)/count*(b[j]-a[j]);
      if(!scene.check(q,margin,false).valid)return false;
    }
    path.push_back(b);return true;
  };
  for(const auto& goal : ik.solutions) {
    result.knots={start};
    if(connect(start,goal,result.knots)) {result.complete=true;result.reason="DIRECT_EMPTY_ALIGNMENT";return result;}
    for(std::size_t joint=0;joint<6 && more();++joint) for(double delta : {-.4,.4}) {
      Joints middle;for(std::size_t j=0;j<6;++j)middle[j]=(start[j]+goal[j])*.5;
      middle[joint]+=delta;if(!scene.in_bounds(middle))continue;
      result.knots={start};
      if(connect(start,middle,result.knots) && connect(middle,goal,result.knots)) {
        result.complete=true;result.reason="BOUNDED_EMPTY_ALIGNMENT_ALTERNATIVE";return result;
      }
    }
  }
  result.reason=more()?"EMPTY_ALIGNMENT_ATTEMPTS_FAILED":"MOTION_DEADLINE";return result;
}
}  // namespace luggage_decision_core
