// Offline only. Both modes run the workspace FK, joint gap checks and self mask.
#include "lidar_admission_and_filter.hpp"
#include <moveit/robot_state/robot_state.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

namespace py = pybind11;
using namespace luggage_lidar;

namespace {
moveit::core::RobotModelPtr load(const std::string& xml, const std::string& semantic) {
  auto robot = urdf::parseURDF(xml);
  auto srdf = std::make_shared<srdf::Model>();
  if (!robot || !srdf->initString(*robot, semantic))
    throw std::runtime_error("INVALID_ROBOT_MODEL");
  return std::make_shared<moveit::core::RobotModel>(robot, srdf);
}

DeskewConfig config(bool diagnostic) {
  DeskewConfig cfg;
  cfg.padding_m = .02;
  if (diagnostic) {
    // Isolate the geometric correction even on scans rejected by the slice budget.
    cfg.max_slice_duration_ms = 30.;
  }
  return cfg;
}

struct Replay {
  moveit::core::RobotModelPtr model;
  moveit::core::RobotState state;
  FkDeskew standard, diagnostic;
  Replay(const std::string& xml, const std::string& semantic)
      : model(load(xml, semantic)), state(model),
        standard(model, "livox_frame", config(false)),
        diagnostic(model, "livox_frame", config(true)) {
    state.setToDefaultValues();
  }

  Eigen::Isometry3d pose(const Joints& q) {
    for (int j = 0; j < 6; ++j)
      state.setVariablePosition("elfin_joint" + std::to_string(j+1), q[j]);
    state.updateLinkTransforms();
    return state.getGlobalLinkTransform("elfin_base_link").inverse() *
           state.getGlobalLinkTransform("livox_frame");
  }

  py::tuple scan(const std::vector<std::pair<double, Joints>>& trajectory,
                 double header, const std::string& bytes, double offset, bool relaxed) {
    JointHistory history;
    for (const auto& sample : trajectory) history.push({sample.first, sample.second});
    // Canonical, packed PointXYZRTLT from decode_lidar_scan.
    if (bytes.empty() || bytes.size() % 26) throw std::runtime_error("BAD_SCAN");
    CloudView view{"livox_frame", header, false, bytes.size()/26, 1, 26, bytes.size(),
                   bytes.size(), reinterpret_cast<const uint8_t*>(bytes.data()),
                   {{"x",0,7,1},{"y",4,7,1},{"z",8,7,1},{"timestamp",18,8,1},{"tag",16,2,1}}};
    auto data = Admission().decode(view);
    for (auto& p : data.points) p.stamp += offset;
    for (auto& t : data.timing.acquisition_stamps) t += offset;
    data.timing.begin += offset;
    data.timing.end += offset;
    const auto result = (relaxed ? diagnostic : standard).process(
        data.points, header + offset, true, history, [](double){ return Payload{}; }, &data.timing);
    const auto raw = pose(history.at(header + offset));
    std::vector<double> rows;
    rows.reserve(7 * data.points.size());
    std::vector<const Point*> original(view.width);
    for (const auto& p : data.points) original[p.source_index] = &p;
    for (const auto& slice : result.slices) {
      const auto reference = pose(history.at(slice.stamp));
      for (const auto& p : slice.points) {
        // Look up original returns by source index, including masked/filtered holes.
        const Eigen::Vector3d a = raw * original.at(p.source_index)->xyz;
        const Eigen::Vector3d b = reference * p.xyz;
        rows.insert(rows.end(), {double(p.source_index),a.x(),a.y(),a.z(),b.x(),b.y(),b.z()});
      }
    }
    return py::make_tuple(result.slices.size(), result.slices.front().deskewed,
                          py::bytes(reinterpret_cast<const char*>(rows.data()), rows.size()*sizeof(double)));
  }
};
}

PYBIND11_MODULE(_deskew, m) {
  py::class_<Replay>(m, "Replay")
      .def(py::init<const std::string&, const std::string&>())
      .def("scan", &Replay::scan);
}
