#include "uld_occ_observer/configuration.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <set>

namespace uld_occ_observer {
namespace {
bool digest(const std::string& value) {
  return value.size() == 64 && value.find_first_not_of("0123456789abcdef") == std::string::npos;
}
}
StructuralOccupancy load_structure_projection(const std::string& bytes,
    const GeometryDescriptor& geometry, double resolution) {
  try {
    const auto record = YAML::Load(bytes);
    const auto model_json = record["model_json"].as<std::string>();
    const auto model = YAML::Load(model_json);
    StructuralOccupancy result;
    result.model_sha256 = record["model_sha256"].as<std::string>();
    result.container_instance_id = record["container_instance_id"].as<std::string>();
    if (record["schema"].as<std::string>() != "uld_structure_grid_v1" ||
        record["frame_id"].as<std::string>() != "container_link" ||
        record["geometry_hash"].as<std::string>() != geometry.geometry_hash ||
        record["resolution_m"].as<double>() != resolution ||
        sha256(model_json) != result.model_sha256 || result.container_instance_id.empty() ||
        model["schema"].as<std::string>() != "uld_structure_v1" ||
        model["frame_id"].as<std::string>() != "container_link" ||
        model["length_unit"].as<std::string>() != "m" ||
        model["geometry_hash"].as<std::string>() != geometry.geometry_hash ||
        model["container_instance_id"].as<std::string>() != result.container_instance_id ||
        !digest(model["source_sha256"].as<std::string>()))
      throw Error("STRUCTURE_IDENTITY_MISMATCH");
    const auto kind = model["source_kind"].as<std::string>();
    if (kind != "cad" && kind != "metrology") throw Error("UNSUPPORTED_STRUCTURE_SOURCE");
    const auto boxes = model["boxes"];
    if (!boxes.IsSequence() || boxes.size() == 0 || boxes.size() > 256)
      throw Error("INVALID_STRUCTURE_BOXES");
    std::set<std::string> names;
    for (const auto& box : boxes) {
      const auto name = box["name"].as<std::string>();
      const auto center = box["center_container"].as<std::vector<double>>();
      const auto dimensions = box["dimensions"].as<std::vector<double>>();
      const auto quaternion = box["quaternion_xyzw"].as<std::vector<double>>();
      const auto uncertainty = box["uncertainty_m"].as<double>();
      if (name.empty() || !names.insert(name).second || center.size() != 3 ||
          dimensions.size() != 3 || quaternion.size() != 4 ||
          !std::isfinite(uncertainty) || uncertainty < 0)
        throw Error("INVALID_STRUCTURE_BOX");
      double norm = 0.;
      for (auto v : center) if (!std::isfinite(v)) throw Error("INVALID_STRUCTURE_BOX");
      for (auto v : dimensions) if (!std::isfinite(v) || v <= 0) throw Error("INVALID_STRUCTURE_BOX");
      for (auto v : quaternion) {
        if (!std::isfinite(v)) throw Error("INVALID_STRUCTURE_BOX");
        norm += v*v;
      }
      if (std::abs(norm-1.) > 1e-8) throw Error("INVALID_STRUCTURE_BOX");
    }
    UldDomain domain(geometry, resolution);
    const auto shape = domain.shape();
    const auto origin = domain.origin();
    const auto dimensions = record["dimensions_xyz"].as<std::vector<int>>();
    const auto declared_origin = record["origin_container"].as<std::vector<double>>();
    if (dimensions != std::vector<int>{shape.x, shape.y, shape.z} ||
        declared_origin.size() != 3 || !std::isfinite(declared_origin[0]) ||
        !std::isfinite(declared_origin[1]) || !std::isfinite(declared_origin[2]) ||
        declared_origin[0] != origin.x || declared_origin[1] != origin.y ||
        declared_origin[2] != origin.z || !record["cells"].IsSequence())
      throw Error("STRUCTURE_GRID_MISMATCH");
    const auto count = static_cast<std::uint64_t>(shape.x)*shape.y*shape.z;
    if (record["cells"].size() > count) throw Error("STRUCTURE_GRID_LIMIT");
    std::set<CellIndex> unique;
    for (const auto& item : record["cells"]) {
      const auto values = item.as<std::vector<int>>();
      if (values.size() != 3) throw Error("INVALID_STRUCTURE_CELL");
      CellIndex cell{values[0], values[1], values[2]};
      if (!domain.active(cell) || !unique.insert(cell).second) throw Error("INVALID_STRUCTURE_CELL");
      result.cells.push_back(cell);
    }
    return result;
  } catch (const YAML::Exception&) { throw Error("INVALID_STRUCTURE_FORMAT"); }
}
}  // namespace uld_occ_observer
