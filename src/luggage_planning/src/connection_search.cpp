#include "luggage_planning/connection_search.hpp"
#include "luggage_planning/connection_experience.hpp"
#include <ompl/base/PlannerData.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/prm/LazyPRM.h>
#include <ompl/geometric/planners/informedtrees/EITstar.h>
#include <ompl/geometric/planners/informedtrees/EIRMstar.h>
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <set>
#include <chrono>

namespace luggage_planning {
namespace ob = ompl::base;
namespace og = ompl::geometric;

namespace {
class ApertureMixtureSampler : public ob::StateSampler {
public:
  ApertureMixtureSampler(const ob::StateSpace* space, ConnectionSampling sampling)
      : ob::StateSampler(space), uniform_(space->allocDefaultStateSampler()),
        sampling_(std::move(sampling)),
        bounds_(space->as<ob::RealVectorStateSpace>()->getBounds()) {}
  void sampleUniform(ob::State* state) override {
    // Positive global probability keeps every configuration reachable. Hints
    // impose no plane order, crossing count, constraint or collision exemption.
    if (rng_.uniform01() < .5) {
      if (sampling_.counts) ++sampling_.counts->global;
      uniform_->sampleUniform(state);
      return;
    }
    if (sampling_.counts) ++sampling_.counts->guided;
    const auto& guide = sampling_.guide_positions[rng_.uniformInt(0, sampling_.guide_positions.size()-1)];
    auto* q = state->as<ob::RealVectorStateSpace::StateType>()->values;
    for (unsigned j=0; j<6; ++j)
      q[j] = std::clamp(rng_.gaussian(guide[j], sampling_.guide_stddev_rad), bounds_.low[j], bounds_.high[j]);
  }
  void sampleUniformNear(ob::State* state, const ob::State* near, double distance) override {
    uniform_->sampleUniformNear(state, near, distance);
  }
  void sampleGaussian(ob::State* state, const ob::State* mean, double stddev) override {
    uniform_->sampleGaussian(state, mean, stddev);
  }
private:
  ob::StateSamplerPtr uniform_;
  ConnectionSampling sampling_;
  ob::RealVectorBounds bounds_;
};

ob::PlannerPtr imported_lazy_prm(const ob::SpaceInformationPtr& si,
                                 const ConnectionExperience& experience,
                                 const std::function<bool()>& expired,
                                 ConnectionSearchCounts* counts) {
  struct ImportTimer {
    ConnectionSearchCounts* counts;
    std::chrono::steady_clock::time_point began=std::chrono::steady_clock::now();
    ~ImportTimer() {
      if (counts) counts->import_s+=std::chrono::duration<double>(
          std::chrono::steady_clock::now()-began).count();
    }
  } timer{counts};
  ob::PlannerData data(si);
  std::vector<ob::State*> allocated;
  try {
    for (const auto& saved : experience.paths) {
      const auto& path=saved.rows;
      unsigned previous=0;
      bool first=true;
      for (const auto& q : path) {
        if (expired()) throw std::runtime_error("DEADLINE");
        auto* state=si->allocState();
        allocated.push_back(state);
        std::copy(q.begin(), q.end(), state->as<ob::RealVectorStateSpace::StateType>()->values);
        const auto index=data.addVertex(ob::PlannerDataVertex(state));
        if (!first) {
          data.addEdge(previous, index, ob::PlannerDataEdge(),
              ob::Cost(si->distance(allocated[allocated.size()-2], state)));
          if (counts) ++counts->imported_edges;
        }
        previous=index;
        first=false;
      }
      if (counts) ++counts->imported_paths;
    }
    // OMPL 1.7's PlannerData constructor clones states and marks every imported
    // vertex/edge VALIDITY_UNKNOWN. It never inherits our previous verdicts.
    auto planner=std::make_shared<og::LazyPRM>(data);
    if (expired()) throw std::runtime_error("DEADLINE");
    for (auto* state : allocated) si->freeState(state);
    return planner;
  } catch (...) {
    for (auto* state : allocated) si->freeState(state);
    throw;
  }
}
}

bool connection_backend_supported(const std::string& name) {
  return name == "rrt_connect" || name == "lazy_prm" ||
         name == "eit_star" || name == "eirm_star";
}

JointRows search_connection(const std::string& backend,
    const std::vector<double>& lower, const std::vector<double>& upper,
    const std::vector<double>& start, const std::vector<double>& goal,
    double check_step,
    const std::function<bool(const std::vector<double>&)>& valid,
    const std::function<bool()>& expired,
    const ConnectionExperience* experience,
    const ConnectionSampling& sampling) {
  if (!connection_backend_supported(backend) || start.size() != 6 ||
      goal.size() != 6 || lower.size() != 6 || upper.size() != 6)
    throw std::invalid_argument("invalid connection backend or joint dimensions");
  if (experience && backend != "lazy_prm")
    throw std::invalid_argument("compact graph import requires lazy_prm");
  if (!std::isfinite(sampling.guide_stddev_rad) || sampling.guide_stddev_rad <= 0 ||
      sampling.guide_stddev_rad > 2. || sampling.guide_positions.size() > 64)
    throw std::invalid_argument("invalid aperture mixture configuration");
  for (const auto& guide : sampling.guide_positions)
    for (unsigned j=0; j<6; ++j)
      if (guide.size() != 6 || !std::isfinite(guide[j]) || guide[j] < lower[j] || guide[j] > upper[j])
        throw std::invalid_argument("invalid aperture guide joint row");
  // RealVector deliberately preserves raw winding. SO2 would identify states
  // separated by 2*pi, violating the operation's exact branch identity.
  auto space = std::make_shared<ob::RealVectorStateSpace>(6);
  ob::RealVectorBounds bounds(6);
  bounds.low = lower;
  bounds.high = upper;
  space->setBounds(bounds);
  space->setLongestValidSegmentFraction(check_step / space->getMaximumExtent());
  if (!sampling.guide_positions.empty())
    space->setStateSamplerAllocator([sampling](const ob::StateSpace* state_space) {
      return std::make_shared<ApertureMixtureSampler>(state_space, sampling);
    });
  auto si = std::make_shared<ob::SpaceInformation>(space);
  si->setStateValidityChecker([&](const ob::State* state) {
    const auto* values = state->as<ob::RealVectorStateSpace::StateType>()->values;
    return valid(std::vector<double>(values, values + 6));
  });
  si->setup();
  ob::ScopedState<> from(space), to(space);
  for (unsigned j = 0; j < 6; ++j) {
    from[j] = start[j];
    to[j] = goal[j];
  }
  auto problem = std::make_shared<ob::ProblemDefinition>(si);
  problem->setStartAndGoalStates(from, to, 1e-9);
  ob::PlannerPtr planner;
  if (backend == "rrt_connect") planner = std::make_shared<og::RRTConnect>(si);
  else if (backend == "lazy_prm") planner = experience ? imported_lazy_prm(si, *experience, expired, sampling.counts) : std::make_shared<og::LazyPRM>(si);
  else if (backend == "eit_star") planner = std::make_shared<og::EITstar>(si);
  else planner = std::make_shared<og::EIRMstar>(si);
  planner->setProblemDefinition(problem);
  planner->setup();
  // Optimizing planners must not consume the entire allowance improving a
  // path when the experiment measures first solution plus final validation.
  planner->solve(ob::PlannerTerminationCondition([&] {
    return expired() || problem->hasExactSolution();
  }));
  if (expired() || !problem->hasExactSolution()) return {};
  auto path = std::dynamic_pointer_cast<og::PathGeometric>(problem->getSolutionPath());
  if (!path) throw std::runtime_error("NON_GEOMETRIC_SOLUTION");
  JointRows rows;
  for (const auto* state : path->getStates()) {
    const auto* q = state->as<ob::RealVectorStateSpace::StateType>()->values;
    rows.emplace_back(q, q + 6);
  }
  if (experience && sampling.counts) {
    // Distinguish importing proposals from actually selecting an old edge.
    // Complete raw endpoints must match; no joint-distance tolerance is used.
    using Edge = std::pair<std::vector<double>, std::vector<double>>;
    const auto edge = [](const auto& a, const auto& b) -> Edge {
      return a < b ? Edge{a,b} : Edge{b,a};
    };
    std::set<Edge> imported;
    for (const auto& old : experience->paths)
      for (std::size_t i=1; i<old.rows.size(); ++i) {
        if (expired()) throw std::runtime_error("DEADLINE");
        imported.insert(edge(old.rows[i-1], old.rows[i]));
      }
    for (std::size_t i=1; i<rows.size(); ++i) {
      if (expired()) throw std::runtime_error("DEADLINE");
      if (imported.count(edge(rows[i-1], rows[i]))) ++sampling.counts->solution_reused_edges;
    }
  }
  return rows;
}
}  // namespace luggage_planning
