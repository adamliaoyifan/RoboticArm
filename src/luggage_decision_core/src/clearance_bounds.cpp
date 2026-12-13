#include "luggage_decision_core/clearance_bounds.hpp"
#include <moveit/robot_model/joint_model.h>
#include <luggage_planning/tool_arm_acm_policy_links.hpp>
#include <map>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>

namespace luggage_decision_core::clearance {
namespace {
constexpr double rounding=1.e-9;

void rigid(const Pose& pose) {
  const auto r=pose.linear();
  if (!pose.matrix().allFinite() || (r.transpose()*r-Pose::LinearMatrixType::Identity()).norm()>1.e-11 ||
      std::abs(r.determinant()-1.)>1.e-11)
    throw std::invalid_argument("INVALID_RIGID_TRANSFORM");
}
void extent(const LocalBox& box) {
  if (!box.centre.allFinite() || !box.half.allFinite() || (box.half.array()<0.).any())
    throw std::invalid_argument("INVALID_COVER");
}
void enclose_vertices(const shapes::Mesh& mesh, std::vector<unsigned>& ids,
                          unsigned depth, Cover& result, const Vector3* centre=nullptr) {
  Eigen::AlignedBox3d total;
  auto vertex=[&](unsigned t,unsigned i) {
    const unsigned v=mesh.triangles[3*t+i];
    if (v>=mesh.vertex_count) throw std::invalid_argument("BAD_MESH_INDEX");
    Vector3 point=Eigen::Map<const Vector3>(mesh.vertices+3*v);
    if (!point.allFinite()) throw std::invalid_argument("BAD_MESH_VERTEX");
    return point;
  };
  for (auto t:ids)
    for (unsigned i=0;i<3;++i) total.extend(vertex(t,i));
  // Coning each whole triangle to one common point covers the interior
  // of a closed mesh too, including the space between surface patches.
  const Vector3 anchor=centre ? *centre : total.center();
  total.extend(anchor);
  LocalBox box{total.center(),total.sizes()*.5};
  extent(box);
  if (depth==0 || ids.size()==1) {
    result.triangles+=ids.size();
    result.boxes.push_back(box);
    return;
  }
  Eigen::Index axis;
  total.sizes().maxCoeff(&axis);
  const auto mid=ids.begin()+ids.size()/2;
  auto centroid=[&](unsigned t) {return vertex(t,0)[axis]+vertex(t,1)[axis]+vertex(t,2)[axis];};
  std::nth_element(ids.begin(),mid,ids.end(),[&](unsigned a,unsigned b){return centroid(a)<centroid(b);});
  // The split assigns whole triangles. A triangle crossing the median belongs
  // to one child whose box includes all three of its vertices.
  std::vector<unsigned> right(mid,ids.end());
  ids.erase(mid,ids.end());
  enclose_vertices(mesh,ids,depth-1,result,&anchor);
  enclose_vertices(mesh,right,depth-1,result,&anchor);
}
double projection_gap(const Vector3& delta,const Eigen::Matrix3d& r,
                      const Vector3& first,const Vector3& second) {
  return (delta.cwiseAbs()-first-r.cwiseAbs()*second).maxCoeff();
}
}

bool Identity::valid() const {
  return !scene.empty() && !model.empty() && !phase.empty() && !attachment.empty() && !acm.empty() &&
      std::isfinite(margin) && margin>=.002 &&
      std::none_of(variables.begin(),variables.end(),[](const auto& s){return s.empty();}) &&
      std::set<std::string>(variables.begin(),variables.end()).size()==variables.size();
}
bool Identity::operator==(const Identity& other) const {
  return scene==other.scene && model==other.model && phase==other.phase &&
      attachment==other.attachment && acm==other.acm && variables==other.variables && margin==other.margin;
}
bool Proof::sufficient(double margin) const {
  return source!=Source::unknown && std::isfinite(lower) && std::isfinite(margin) &&
         margin>=.002 && lower>=margin;
}
Cover enclose(const shapes::Shape& shape,unsigned depth) {
  Cover out;
  if (depth>8) throw std::invalid_argument("EXCESSIVE_SPLIT_DEPTH");
  LocalBox box{Vector3::Zero(),Vector3::Zero()};
  switch (shape.type) {
    case shapes::BOX:
      box.half=.5*Eigen::Map<const Vector3>(dynamic_cast<const shapes::Box&>(shape).size);
      break;
    case shapes::SPHERE:
      box.half.setConstant(dynamic_cast<const shapes::Sphere&>(shape).radius);
      break;
    case shapes::CYLINDER: {
      const auto& c=dynamic_cast<const shapes::Cylinder&>(shape);
      box.half=Vector3(c.radius,c.radius,.5*c.length);
      break;
    }
    case shapes::MESH: {
      const auto& mesh=dynamic_cast<const shapes::Mesh&>(shape);
      if (!mesh.vertices || !mesh.triangles || !mesh.vertex_count || !mesh.triangle_count)
        throw std::invalid_argument("EMPTY_MESH");
      std::vector<unsigned> triangles(mesh.triangle_count);
      std::iota(triangles.begin(),triangles.end(),0u);
      enclose_vertices(mesh,triangles,depth,out);
      if (out.triangles!=mesh.triangle_count) throw std::logic_error("COVERAGE_LOSS");
      return out;
    }
    default: return out;
  }
  extent(box);
  if (box.half.minCoeff()<=0.) throw std::invalid_argument("DEGENERATE_SHAPE");
  out.boxes.push_back(box);
  return out;
}

std::optional<Influence> influence(const moveit::core::LinkModel& link,const Pose& origin,
                                   const Cover& cover,const std::array<std::string,6>& variables) {
  if (cover.boxes.empty()) return std::nullopt;
  rigid(origin);
  double radius=0.;
  for (const auto& box:cover.boxes) {
    extent(box);
    radius=std::max(radius,(origin*box.centre).norm()+box.half.norm());
  }
  Influence result;
  for (auto* body=&link;body;) {
    const auto* joint=body->getParentJointModel();
    if (!joint) break;
    if (joint->getType()!=moveit::core::JointModel::FIXED) {
      if (joint->getType()!=moveit::core::JointModel::REVOLUTE ||
          joint->getVariableCount()!=1 || joint->getMimic()) return std::nullopt;
      auto found=std::find(variables.begin(),variables.end(),joint->getVariableNames().front());
      if (found==variables.end()) return std::nullopt;
      auto j=std::distance(variables.begin(),found);
      result.radius[j]=radius+rounding*(1.+radius);
      result.axis[j]=joint;
    }
    radius+=body->getJointOriginTransform().translation().norm();
    body=joint->getParentLinkModel();
  }
  return result;
}

Joints motion_rates(const Influence& a,const Influence& b) {
  Joints rates{};
  for (std::size_t i=0;i<rates.size();++i)
    rates[i]=a.axis[i] && a.axis[i]==b.axis[i] ? 0. : a.radius[i]+b.radius[i];
  return rates;
}

double separation(const Cover& a,const Pose& lhs,const Cover& b,const Pose& rhs) {
  rigid(lhs);
  rigid(rhs);
  if (a.boxes.empty() || b.boxes.empty()) return -INFINITY;
  const auto relative=lhs.inverse()*rhs;
  double minimum=INFINITY;
  for (const auto& x:a.boxes) for (const auto& y:b.boxes) {
    extent(x);
    extent(y);
    const Vector3 delta=relative*y.centre-x.centre;
    const auto rot=relative.linear();
    double gap=std::max(projection_gap(delta,rot,x.half,y.half),
                        projection_gap(rot.transpose()*delta,rot.transpose(),y.half,x.half));
    double error=rounding*(1.+lhs.translation().norm()+rhs.translation().norm()+
                           x.centre.norm()+x.half.norm()+y.centre.norm()+y.half.norm());
    if (!std::isfinite(gap) || !(gap>error)) return -INFINITY;
    minimum=std::min(minimum,std::nextafter(gap-error,-INFINITY));
  }
  return minimum;
}

static Proof combine(double geometry,const Identity& key,const Joints& current,const Joints& rates,
                  const Knot* previous) {
  if (std::any_of(current.begin(),current.end(),[](double x){return !std::isfinite(x);}))
    throw std::invalid_argument("INVALID_PROOF_QUERY");
  Proof proof;
  if (std::isfinite(geometry) && geometry>0.) proof={Source::geometry,geometry};
  if (!previous || !(previous->identity==key) || !(previous->minimum>0.) ||
      !std::isfinite(previous->minimum)) return proof;
  double loss=0.;
  for (std::size_t i=0;i<rates.size();++i) {
    if (!std::isfinite(rates[i]) || rates[i]<0. || !std::isfinite(previous->q[i])) return proof;
    loss+=rates[i]*std::abs(current[i]-previous->q[i]);
  }
  double motion=std::nextafter(previous->minimum-loss-rounding*(1.+loss+previous->minimum),-INFINITY);
  if (std::isfinite(motion) && motion>0. && motion>proof.lower) return {Source::motion,motion};
  return proof;
}

Proof lower_bound(double geometry,const Identity& key,const Joints& current,const Joints& rates,
                  const Knot* previous) {
  if (!key.valid()) throw std::invalid_argument("INVALID_PROOF_IDENTITY");
  return combine(geometry,key,current,rates,previous);
}

StateBounds::StateBounds(const moveit::core::RobotState& state,Identity identity,unsigned split)
    :state_(&state),identity_(std::move(identity)) {
  if (!identity_.valid()) throw std::invalid_argument("INVALID_PROOF_IDENTITY");
  const auto& model=state.getRobotModel();
  const auto* group=model->getJointModelGroup("elfin_arm");
  if (!group || group->getVariableCount()!=6 ||
      !std::equal(identity_.variables.begin(),identity_.variables.end(),group->getVariableNames().begin()))
    throw std::invalid_argument("PROOF_VARIABLE_ORDER");
  std::map<std::string,std::vector<std::size_t>> objects;
  auto add=[&](const std::string& name,const moveit::core::LinkModel* link,
               const auto& shapes,const auto& poses,unsigned depth) {
    if (!link || shapes.empty() || shapes.size()!=poses.size() || objects.count(name))
      throw std::invalid_argument("PROOF_SHAPE_INVENTORY");
    auto& indices=objects[name];
    for (std::size_t n=0;n<shapes.size();++n) {
      if (!shapes[n]) throw std::invalid_argument("PROOF_SHAPE_MISSING");
      indices.push_back(parts_.size());
      auto cover=enclose(*shapes[n],depth);
      covered_triangles_+=cover.triangles;
      auto axes=influence(*link,poses[n],cover,identity_.variables);
      parts_.push_back({link,poses[n],std::move(cover),axes,name+"#"+std::to_string(n),Pose::Identity()});
    }
  };
  auto append=[&](const std::string& lhs,const std::string& rhs) {
    for (auto i:objects.at(lhs)) for (auto j:objects.at(rhs)) {
      const auto& a=parts_[i].axes;
      const auto& b=parts_[j].axes;
      bool supported=a && b;
      pairs_.push_back({i,j,supported?motion_rates(*a,*b):Joints{},supported});
    }
  };
  for (const auto* link:model->getLinkModelsWithCollisionGeometry()) {
    const auto& id=link->getName();
    add(id,link,link->getShapes(),link->getCollisionOriginTransforms(),
        id=="eef_mount_adapter" || id=="elfin_link3" ? split : 0);
  }
  for (auto* tool:luggage_planning::kToolCollisionLinks)
    for (auto* arm:luggage_planning::kMovingArmCollisionLinks) append(tool,arm);
  std::vector<const moveit::core::AttachedBody*> bodies;
  state.getAttachedBodies(bodies);
  for (const auto* body:bodies) {
    const auto& name=body->getName();
    add(name,body->getAttachedLink(),body->getShapes(),body->getShapePosesInLinkFrame(),0);
    for (const auto& [other,indices]:objects) {
      if (other==name || body->getTouchLinks().count(other)) continue;
      append(name,other);
    }
  }
}

double StateBounds::evaluate(const moveit::core::RobotState& state,const Identity& identity,
                             const Joints& q,std::vector<PairProof>* diagnostics) {
  if (diagnostics) diagnostics->clear();
  if (&state!=state_ || !(identity_==identity) || pairs_.empty()) {
    knot_.reset();
    return -INFINITY;
  }
  for (std::size_t j=0;j<q.size();++j) {
    if (!std::isfinite(q[j]) || q[j]!=state.getVariablePosition(identity_.variables[j]))
      throw std::invalid_argument("PROOF_POSE_MISMATCH");
  }
  for (auto& part:parts_) part.world=state.getGlobalLinkTransform(part.link)*part.local;
  double lower=INFINITY;
  for (const auto& pair:pairs_) {
    const auto& a=parts_[pair.a];
    const auto& b=parts_[pair.b];
    double geometry=separation(a.cover,a.world,b.cover,b.world);
    Proof proof=combine(geometry,identity_,q,pair.rates,pair.supported && knot_ ? &*knot_:nullptr);
    lower=std::min(lower,proof.lower);
    if (diagnostics) diagnostics->push_back({std::min(a.name,b.name),std::max(a.name,b.name),
                                            proof,geometry,pair.supported});
  }
  return lower;
}
void StateBounds::remember_exact(const Joints& q,double minimum) {
  knot_.reset();
  if (std::isfinite(minimum) && minimum>0. && minimum<std::numeric_limits<double>::max())
    knot_=Knot{identity_,q,minimum};
}
}  // namespace luggage_decision_core::clearance
