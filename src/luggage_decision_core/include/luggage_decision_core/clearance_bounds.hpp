#pragma once

#include "luggage_decision_core/types.hpp"
#include <geometric_shapes/shapes.h>
#include <moveit/robot_model/link_model.h>
#include <moveit/robot_model/joint_model.h>
#include <optional>
#include <moveit/robot_state/robot_state.h>

namespace luggage_decision_core::clearance {

struct LocalBox {
  Vector3 centre;
  Vector3 half;
};
struct Cover {
  std::vector<LocalBox> boxes;
  std::size_t triangles = 0;
};
struct Influence {
  Joints radius{};
  std::array<const moveit::core::JointModel*,6> axis{};
};
struct Identity {
  std::string scene, model, phase, attachment, acm;
  std::array<std::string,6> variables;
  double margin;
  bool valid() const;
  bool operator==(const Identity&) const;
};
struct Knot {
  Identity identity;
  Joints q;
  double minimum;
};
enum class Source { unknown, geometry, motion };
struct Proof {
  Source source = Source::unknown;
  double lower = -INFINITY;
  bool sufficient(double margin) const;
};

Cover enclose(const shapes::Shape& shape, unsigned split_depth=0);
std::optional<Influence> influence(const moveit::core::LinkModel& link,
                                  const Pose& link_from_shape, const Cover& cover,
                                  const std::array<std::string,6>& variables);
Joints motion_rates(const Influence&, const Influence&);
double separation(const Cover&, const Pose&, const Cover&, const Pose&);
Proof lower_bound(double geometric, const Identity&, const Joints& current,
                  const Joints& rates, const Knot* previous);

struct PairProof {
  std::string first,second;
  Proof proof;
  double geometric=-INFINITY;
  bool supported=false;
};

class StateBounds {
 public:
  StateBounds(const moveit::core::RobotState&,Identity,unsigned adapter_depth=0);
  double evaluate(const moveit::core::RobotState&,const Identity&,const Joints&,
                  std::vector<PairProof>* diagnostics=nullptr);
  void remember_exact(const Joints&,double minimum);
  std::size_t pair_count() const { return pairs_.size(); }
  std::size_t covered_triangles() const { return covered_triangles_; }

 private:
  struct Part {
    const moveit::core::LinkModel* link;
    Pose local;
    Cover cover;
    std::optional<Influence> axes;
    std::string name;
    Pose world;
  };
  struct Pair {
    std::size_t a,b;
    Joints rates;
    bool supported;
  };
  const moveit::core::RobotState* state_;
  Identity identity_;
  std::optional<Knot> knot_;
  std::vector<Part> parts_;
  std::vector<Pair> pairs_;
  std::size_t covered_triangles_=0;
};
}  // namespace luggage_decision_core::clearance
