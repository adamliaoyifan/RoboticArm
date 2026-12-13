#include "luggage_decision_core/types.hpp"
#include <openssl/sha.h>
#include <iomanip>
#include <sstream>

namespace luggage_decision_core {
bool Bounds::contains(const Bounds& b) const {
  // Round-trip rigid-matrix arithmetic only; stricter than the frozen hull
  // kernel's 1e-9 m epsilon. This is unrelated to the strict raw FCL >=0 gate.
  constexpr double arithmetic_epsilon=1e-12;
  return (b.lower.array() >= lower.array()-arithmetic_epsilon).all() &&
         (b.upper.array() <= upper.array()+arithmetic_epsilon).all();
}
bool Bounds::overlaps(const Bounds& b) const {
  return (lower.array() < b.upper.array()).all() &&
         (upper.array() > b.lower.array()).all();
}
bool CollisionBox::overlaps(const Bounds& query) const {
  if (!oriented_bounds(pose,dimensions).overlaps(query)) return false;
  const Vector3 delta=(query.lower+query.upper)/2.-pose.translation();
  const Vector3 half=(query.upper-query.lower)/2.;
  const auto axes=pose.linear();
  auto separated=[&](const Vector3& axis) {
    const double norm=axis.norm();
    if (norm<1e-12) return false;
    const double reach=axis.cwiseAbs().dot(half)+(axes.transpose()*axis).cwiseAbs().dot(dimensions)/2.;
    return std::abs(axis.dot(delta))>=reach-1e-12*norm;
  };
  for (int i=0;i<3;++i) {
    if (separated(Vector3::Unit(i)) || separated(axes.col(i))) return false;
    for (int j=0;j<3;++j)
      if (separated(Vector3::Unit(i).cross(axes.col(j)))) return false;
  }
  return true;
}
void require_pose(const Pose& pose) {
  if (!pose.matrix().allFinite() ||
      !(pose.linear().transpose()*pose.linear()).isApprox(Eigen::Matrix3d::Identity(), 1e-10) ||
      std::abs(pose.linear().determinant()-1.) > 1e-10 ||
      !pose.matrix().row(3).isApprox(Eigen::RowVector4d(0.,0.,0.,1.), 1e-12))
    throw std::invalid_argument("INVALID_RIGID_TRANSFORM");
}
void require_box(const Box& box) {
  if (box.id.empty() || !box.dimensions_wdh.allFinite() ||
      (box.dimensions_wdh.array() <= 0.).any())
    throw std::invalid_argument("INVALID_BOX_ID_OR_DIMENSIONS");
  require_pose(box.world_from_pick_box);
  if (box.world_from_pick_box.linear().col(2).z() <= 0.)
    throw std::invalid_argument("INCOMING_FACE_NOT_UP");
  for (const auto& contact : box.contacts) {
    require_pose(contact.box_from_tool);
    if (contact.observation_id.empty() || !contact.offset_box_m.allFinite() ||
        std::abs(contact.offset_box_m.x()) > box.dimensions_wdh.x()/2. ||
        std::abs(contact.offset_box_m.y()) > box.dimensions_wdh.y()/2. ||
        contact.offset_box_m.z() <= 0. || !contact.contact_point_tool_m.allFinite() ||
        !(contact.box_from_tool*contact.contact_point_tool_m).isApprox(contact.offset_box_m,1e-10))
      throw std::invalid_argument("CONTACT_OUTSIDE_OBSERVED_TOP");
  }
}
Bounds oriented_bounds(const Pose& pose, const Vector3& dimensions) {
  const Vector3 half = pose.linear().cwiseAbs()*dimensions/2.;
  return {pose.translation()-half, pose.translation()+half};
}
std::string sha256(const std::string& raw) {
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(raw.data()), raw.size(), digest);
  std::ostringstream output;
  for (auto value : digest) output << std::hex << std::setfill('0') << std::setw(2) << int(value);
  return output.str();
}
}  // namespace luggage_decision_core
