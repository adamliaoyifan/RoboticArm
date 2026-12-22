#include "luggage_description/box_overlap.hpp"
#include "luggage_description/release_drop.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using Triple = std::array<double, 3>;
using Vector = Eigen::Map<const Eigen::Vector3d>;

// Use the Python buffer protocol so the binary does not depend on NumPy's ABI.
PYBIND11_MODULE(_luggage_box_overlap, module) {
  module.def("combined_release_drop_allowed", &luggage_description::combined_release_drop_allowed);
  module.def("boxes_overlap", [](py::buffer centers, Triple half, Triple center,
                                Triple dimensions, std::array<double, 9> axes, double tolerance) {
    const auto data = centers.request();
    if (data.ndim != 2 || data.shape[1] != 3 || data.format != "d" ||
        data.strides[0] != 3*sizeof(double) || data.strides[1] != sizeof(double))
      throw py::value_error("CONTIGUOUS_DOUBLE_CENTERS_REQUIRED");
    const auto* xyz = static_cast<const double*>(data.ptr);
    const luggage_description::BoxOverlap query(Vector(center.data()), Vector(dimensions.data()),
        Eigen::Map<const Eigen::Matrix3d>(axes.data()).transpose());
    std::string result(data.shape[0], 0);
    for (py::ssize_t i=0; i<data.shape[0]; ++i)
      result[i] = query.overlaps(Vector(xyz+3*i), Vector(half.data()), tolerance);
    return py::bytes(result);
  });
}
