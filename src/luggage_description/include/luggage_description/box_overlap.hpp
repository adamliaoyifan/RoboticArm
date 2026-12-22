#pragma once

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <limits>

namespace luggage_description {
// An oriented query in the frame of the voxels. The same axes apply to
// every voxel in a batch. Distances on every axis are in metres.
class BoxOverlap {
 public:
  using Vector = Eigen::Vector3d;
  BoxOverlap(const Vector& center, const Vector& dimensions, const Eigen::Matrix3d& basis)
      : center_(center) {
    auto add = [&](Vector axis) {
      const double norm = axis.norm();
      if (norm < 1e-12) return;
      axis /= norm;
      axes_[count_++] = {axis, (basis.transpose()*axis).cwiseAbs().dot(dimensions)/2.};
    };
    for (int i=0; i<3; ++i) add(Vector::Unit(i));
    for (int i=0; i<3; ++i) add(basis.col(i));
    for (int i=0; i<3; ++i)
      for (int j=0; j<3; ++j) add(Vector::Unit(i).cross(basis.col(j)));
  }

  bool overlaps(const Vector& center, const Vector& half, double tolerance_m) const {
    const Vector delta = center - center_;
    for (int i=0; i<count_; ++i) {
      const auto& test = axes_[i];
      const double reach = test.radius + test.axis.cwiseAbs().dot(half);
      // Inclusive contact, including a round trip through rigid transforms
      // at exactly the configured penetration boundary.
      const double roundoff_m = tolerance_m > 1e-12 ? 8 * std::numeric_limits<double>::epsilon() : 0.;
      if (std::abs(test.axis.dot(delta)) >= reach - tolerance_m - roundoff_m) return false;
    }
    return true;
  }

 private:
  struct Axis { Vector axis; double radius; };
  Vector center_;
  std::array<Axis, 15> axes_;
  int count_ = 0;
};
}  // namespace luggage_description
