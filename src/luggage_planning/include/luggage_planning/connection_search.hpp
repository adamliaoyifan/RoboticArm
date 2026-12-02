#pragma once

#include <functional>
#include <string>
#include <vector>
#include <cstdint>

namespace luggage_planning {
using JointRows = std::vector<std::vector<double>>;
struct ConnectionExperience;
struct ConnectionSearchCounts {
  std::uint64_t global = 0, guided = 0;
  std::uint64_t imported_paths = 0, imported_edges = 0, solution_reused_edges = 0;
  double import_s = 0.;
};
struct ConnectionSampling {
  JointRows guide_positions;
  double guide_stddev_rad = .35;
  // Optional query-local telemetry. No sampler survives search_connection.
  ConnectionSearchCounts* counts = nullptr;
};

// Experimental single-query geometric search. The caller owns the frozen
// validity checker, total deadline/state cap and final dense certification.
// Optional compact experience is imported as unchecked LazyPRM PlannerData.
// No persistent OMPL tree, endpoint repair, angle wrapping or fallback.
bool connection_backend_supported(const std::string& backend);
JointRows search_connection(const std::string& backend,
    const std::vector<double>& lower, const std::vector<double>& upper,
    const std::vector<double>& start, const std::vector<double>& goal,
    double check_step,
    const std::function<bool(const std::vector<double>&)>& valid,
    const std::function<bool()>& expired,
    const ConnectionExperience* experience = nullptr,
    const ConnectionSampling& sampling = {});
}  // namespace luggage_planning
