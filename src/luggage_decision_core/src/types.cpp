#include "luggage_decision_core/types.hpp"
#include "luggage_description/box_overlap.hpp"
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
bool CollisionBox::overlaps(const Bounds& query, double tolerance_m) const {
  const luggage_description::BoxOverlap box(pose.translation(), dimensions, pose.linear());
  return box.overlaps((query.lower+query.upper)/2., (query.upper-query.lower)/2., tolerance_m);
}
BlockedVolume::BlockedVolume(const Bounds& run, Kind state, const Vector3& origin, double pitch)
    : Bounds(run), kind(state) {
  auto index = [&](const Vector3& point) -> Eigen::Vector3i {
    const Vector3 raw = (point-origin)/pitch;
    if (!raw.allFinite() || raw.minCoeff() < -1e-9 || raw.maxCoeff() > 32768 ||
        (raw.array()-raw.array().round()).abs().maxCoeff() > 1e-9)
      throw std::invalid_argument("MISALIGNED_BLOCKED_RUN");
    return raw.array().round().cast<int>();
  };
  begin = index(lower);
  end = index(upper);
  if ((begin.array() >= end.array()).any()) throw std::invalid_argument("EMPTY_BLOCKED_RUN");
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
