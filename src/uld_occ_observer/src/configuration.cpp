#include "uld_occ_observer/configuration.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <fstream>
#include <sstream>
#include <set>
#include <filesystem>
#include <regex>

namespace uld_occ_observer {
namespace {
std::string read_file(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw Error("CONFIG_FILE_UNAVAILABLE");
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
}
ObserverConfiguration load_configuration(const std::string& geometry_file,
                                         const std::string& config_file) {
  try {
    const auto geometry_bytes = read_file(geometry_file);
    const auto config_bytes = read_file(config_file);
    const auto envelope = YAML::Load(geometry_bytes);
    if (envelope["schema"].as<std::string>() != "uld_geometry_export_v1")
      throw Error("GEOMETRY_SCHEMA_MISMATCH");
    const auto canonical = envelope["descriptor_json"].as<std::string>();
    const auto digest = envelope["descriptor_sha256"].as<std::string>();
    if (sha256(canonical) != digest) throw Error("GEOMETRY_ARTIFACT_CORRUPT");
    const auto descriptor = YAML::Load(canonical);
    if (descriptor["frame_id"].as<std::string>() != "container_link" ||
        descriptor["schema_version"].as<int>() != 1) throw Error("GEOMETRY_SCHEMA_MISMATCH");
    ObserverConfiguration result;
    auto& geometry = result.geometry;
    geometry.geometry_hash = descriptor["geometry_hash"].as<std::string>();
    geometry.artifact_digest = digest;
    geometry.length = descriptor["length"].as<double>();
    geometry.width = descriptor["width"].as<double>();
    geometry.floor_z = descriptor["floor_z"].as<double>();
    geometry.ceiling_z = descriptor["ceiling_z"].as<double>();
    if (descriptor["chamfer"]) {
      const auto c = descriptor["chamfer"];
      if (c["side"].as<std::string>() != "positive_y") throw Error("UNSUPPORTED_CHAMFER");
      geometry.chamfer = Chamfer{c["floor_y"].as<double>(), c["wall_y"].as<double>(), c["wall_z"].as<double>()};
    }
    const auto config = YAML::Load(config_bytes);
    const std::set<std::string> allowed{"resolution_m", "depth_z_min_m", "depth_z_max_m",
                                       "clock_domain", "discretize_endpoints", "free_ray_pullback_m",
                                       "lidar_free_ray_pullback_m",
                                       "prob_hit", "prob_miss", "occupancy_threshold", "occupancy_free_threshold",
                                       "clamping_min", "clamping_max",
                                       "structure_file", "structure_sha256",
                                       "scene_revision", "calibration_sha256", "verification_history_file",
                                       "cargo_support_z_max_m", "lidar_floor_range_error_m",
                                       "lidar_local_surface", "lidar_ray_policy", "elevation_stats"};
    std::set<std::string> seen;
    for (const auto& item : config) {
      const auto key = item.first.as<std::string>();
      if (!allowed.count(key)) throw Error("UNKNOWN_CONFIG_FIELD");
      if (!seen.insert(key).second) throw Error("DUPLICATE_CONFIG_FIELD");
    }
    result.resolution = config["resolution_m"].as<double>();
    result.depth = {config["depth_z_min_m"].as<double>(), config["depth_z_max_m"].as<double>()};
    if (config["discretize_endpoints"])
      result.discretize_endpoints = config["discretize_endpoints"].as<bool>();
    if (config["free_ray_pullback_m"]) {
      result.free_ray_pullback_m = config["free_ray_pullback_m"].as<double>();
      if (!std::isfinite(result.free_ray_pullback_m) || result.free_ray_pullback_m < 0.0)
        throw Error("INVALID_FREE_RAY_PULLBACK");
    }
    if (config["lidar_free_ray_pullback_m"]) {
      result.lidar_free_ray_pullback_m = config["lidar_free_ray_pullback_m"].as<double>();
      if (!std::isfinite(*result.lidar_free_ray_pullback_m) || *result.lidar_free_ray_pullback_m < 0.0)
        throw Error("INVALID_FREE_RAY_PULLBACK");
    }
    if (config["prob_hit"]) result.model.prob_hit = config["prob_hit"].as<double>();
    if (config["prob_miss"]) result.model.prob_miss = config["prob_miss"].as<double>();
    if (config["occupancy_threshold"]) result.model.occupancy_threshold = config["occupancy_threshold"].as<double>();
    if (config["occupancy_free_threshold"])
      result.model.occupancy_free_threshold = config["occupancy_free_threshold"].as<double>();
    if (config["clamping_min"]) result.model.clamping_min = config["clamping_min"].as<double>();
    if (config["clamping_max"]) result.model.clamping_max = config["clamping_max"].as<double>();
    result.model.validate();
    result.depth.validate();
    if (config["cargo_support_z_max_m"]) {
      result.cargo_support_z_max_m = config["cargo_support_z_max_m"].as<double>();
      if (!std::isfinite(*result.cargo_support_z_max_m))
        throw Error("INVALID_CARGO_SUPPORT_Z_MAX");
    }
    if (config["lidar_local_surface"])
      result.lidar_local_surface = config["lidar_local_surface"].as<bool>();
    if (config["lidar_ray_policy"]) {
      const auto policy = config["lidar_ray_policy"].as<std::string>();
      if (policy == "bounded_surface") result.lidar_ray_policy = RayPolicy::BoundedSurface;
      else if (policy != "recorded") throw Error("INVALID_LIDAR_RAY_POLICY");
      validate_lidar_ray_policy(result.lidar_ray_policy, result.discretize_endpoints,
                                result.lidar_local_surface);
    }
    if (config["lidar_floor_range_error_m"]) {
      const double error = config["lidar_floor_range_error_m"].as<double>();
      if (!(error > 0. && error < result.resolution) || result.lidar_ray_policy != RayPolicy::BoundedSurface)
        throw Error("INVALID_LIDAR_FLOOR_RANGE_ERROR");
      result.lidar_floor_range_error_m = error;
    }
    if (const auto fields = config["elevation_stats"]) {
      if (!fields.IsMap()) throw Error("INVALID_ELEVATION_STATS");
      auto& stats = result.elevation_stats;
      std::set<std::string> keys;
      for (const auto& field : fields) {
        const auto key = field.first.as<std::string>();
        if (!keys.insert(key).second) throw Error("DUPLICATE_CONFIG_FIELD");
        const auto value = field.second;
        if (key == "enabled") stats.enabled = value.as<bool>();
        else if (key == "history_scans") stats.history_scans = value.as<std::uint32_t>();
        else if (key == "step_reset_m") stats.step_reset_m = value.as<double>();
        else if (key == "max_age_ms") stats.max_age_ms = value.as<std::uint32_t>();
        else if (key == "consistency_band_m") stats.consistency_band_m = value.as<double>();
        else throw Error("UNKNOWN_CONFIG_FIELD");
      }
      stats.validate();
    }
    result.clock_domain = config["clock_domain"].as<std::string>();
    if (result.clock_domain.empty()) throw Error("INVALID_CLOCK_DOMAIN");
    auto identity_bytes = config_bytes;
    if (config["occupancy_free_threshold"] && !result.model.hysteresis_enabled()) {
      // Optional disabled key is an identity-neutral extension. Preserve every
      // other byte of historical configs (including comments and key order).
      // Require a dedicated scalar line instead of guessing at YAML flow edits.
      const std::regex line("(^|\n)[ \\t]*occupancy_free_threshold[ \\t]*:[^\n]*(\n|$)");
      if (std::distance(std::sregex_iterator(identity_bytes.begin(), identity_bytes.end(), line),
                        std::sregex_iterator()) != 1)
        throw Error("FREE_THRESHOLD_REQUIRES_DEDICATED_CONFIG_LINE");
      identity_bytes = std::regex_replace(identity_bytes, line, "$1");
    }
    result.digest = sha256(geometry_bytes + "\n" + identity_bytes + "\nprobability-profile-v1");
    UldDomain validate(geometry, result.resolution);
    if (static_cast<bool>(config["structure_file"]) != static_cast<bool>(config["structure_sha256"]))
      throw Error("STRUCTURE_FILE_AND_HASH_REQUIRED");
    if (config["structure_file"]) {
      auto path = std::filesystem::path(config["structure_file"].as<std::string>());
      if (path.empty()) throw Error("STRUCTURE_FILE_UNAVAILABLE");
      if (path.is_relative()) path = std::filesystem::path(config_file).parent_path()/path;
      const auto bytes = read_file(path.string());
      if (sha256(bytes) != config["structure_sha256"].as<std::string>())
        throw Error("STRUCTURE_ARTIFACT_CORRUPT");
      result.structure = load_structure_projection(bytes, geometry, result.resolution);
      result.digest = sha256(result.digest+"\nstructure-grid-v1\n"+bytes);
    }
    if (static_cast<bool>(config["scene_revision"]) != static_cast<bool>(config["calibration_sha256"]))
      throw Error("VERIFICATION_DEPLOYMENT_CONTEXT_REQUIRED");
    if (config["scene_revision"]) {
      result.structure.scene_revision = config["scene_revision"].as<std::string>();
      result.structure.calibration_sha256 = config["calibration_sha256"].as<std::string>();
      const auto& calibration = result.structure.calibration_sha256;
      if (result.structure.model_sha256.empty() || result.structure.scene_revision.empty() ||
          calibration.size() != 64 || calibration.find_first_not_of("0123456789abcdef") != std::string::npos)
        throw Error("VERIFICATION_DEPLOYMENT_CONTEXT_REQUIRED");
    }
    if (config["verification_history_file"]) {
      auto path = std::filesystem::path(config["verification_history_file"].as<std::string>());
      if (path.empty()) throw Error("VERIFICATION_HISTORY_FILE_REQUIRED");
      if (path.is_relative()) path = std::filesystem::path(config_file).parent_path()/path;
      result.verification_history_file = path.string();
    }
    return result;
  } catch (const YAML::Exception&) { throw Error("INVALID_CONFIGURATION_FORMAT"); }
}
}  // namespace uld_occ_observer
