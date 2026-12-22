#include "luggage_decision_core/placement.hpp"
#include <algorithm>
#include <map>
#include <set>
#include <tuple>
#include "luggage_decision_core/selection_key.hpp"
#include "luggage_description/box_overlap.hpp"
#include "luggage_description/release_drop.hpp"
#include "luggage_planning/collision_policy_value.hpp"

namespace luggage_decision_core {
namespace {
enum class Coverage { box, footprint, depth, pose, continuation };

bool low_support_margin(const SceneGeometry& scene,const Placement& p) {
  return scene.min_support_ratio<1. && p.envelope.lower.z()>scene.hull.lower.z()+1e-10 &&
         p.support_ratio<std::min(1.,scene.min_support_ratio+.08);
}

struct LaneRank {
  bool clear, strong, multiple_offsets;
  int64_t support;
  bool first_contact;
  auto key() const { return std::tie(clear,strong,multiple_offsets,support,first_contact); }
};

LaneRank lane_rank(const SceneGeometry& scene,const Box& box,const Placement& p,bool weak_edge) {
  // Rotating the tool around a single suction point does not provide a
  // second approach. Count distinct bindable offsets across the legal gaps.
  std::optional<Vector3> offset;
  bool clear=p.admissible_gaps_m.empty(), multiple=false, first=false;
  for (double gap : p.admissible_gaps_m) {
    for (const auto& binding : bind_grasps(scene,box,p,SearchConfig{}.contacts_per_box,gap)) {
      if (release_boundary_cells(scene,binding)) continue;
      clear=true;
      const auto& contact=binding.contact;
      if (!offset) {
        offset=contact.offset_box_m;
        first=contact.observation_id==box.contacts.front().observation_id;
      } else if (!offset->isApprox(contact.offset_box_m)) {
        multiple=true;
        break;
      }
    }
    if (multiple) break;
  }
  // Upgrade a marginal edge even with a single grasp. Otherwise retain
  // the deepest adequate edge until there is more than one way to bind.
  return {clear,!low_support_margin(scene,p),multiple,
          weak_edge || multiple ? score_bin(p.support_ratio,1e-6) : 0,multiple && first};
}

template<typename Iterator>
Coverage first_step_coverage(Iterator begin, Iterator current,bool deep_first) {
  const auto& first=current->selection.first.placement;
  auto level=Coverage::box;
  for (auto it=begin;it!=current;++it) {
    const auto& prior=it->selection.first.placement;
    if (first.box_id!=prior.box_id) continue;
    if (first.container_from_box.matrix()==prior.container_from_box.matrix())
      return Coverage::continuation;
    if (first.directed_yaw_deg%180==prior.directed_yaw_deg%180) {
      const double span=first.envelope.upper.x()-first.envelope.lower.x();
      level=std::max(level,!deep_first || std::abs(first.envelope.lower.x()-prior.envelope.lower.x())<span/4.
                           ? Coverage::pose : Coverage::depth);
    }
    else if (level==Coverage::box)
      level=Coverage::footprint;
  }
  return level;
}

template<typename Beam>
void trim_beam(Beam& ranked, std::size_t width,bool deep_first) {
  if (ranked.size()<=width) return;
  auto drop=ranked.begin();
  // Reserve each box and footprint. Among further samples keep clear,
  // well-supported poses before spending a slot on another marginal depth.
  std::tuple<bool,bool,Coverage> weakest{};
  for (auto it=ranked.begin();it!=ranked.end();++it) {
    const auto coverage=first_step_coverage(ranked.begin(),it,deep_first);
    const auto priority=std::make_tuple(coverage>Coverage::footprint,it->fallback,coverage);
    if (priority>=weakest) {
      drop=it;
      weakest=priority;
    }
  }
  ranked.erase(drop);
}

bool keep_bindable_gaps(const SceneGeometry& scene,const Box& box,Placement& placement) {
  auto& gaps=placement.admissible_gaps_m;
  if (gaps.empty()) return !bind_grasps(scene,box,placement,1).empty();
  gaps.erase(std::remove_if(gaps.begin(),gaps.end(),[&](double gap) {
    return bind_grasps(scene,box,placement,1,gap).empty();
  }),gaps.end());
  return !gaps.empty();
}

using Offsets = std::set<std::pair<double,double>>;

// A pose occupies just one beam slot even when several contacts and gaps
// can reach it. Stop at the first clear binding in policy order.
Binding representative(const SceneGeometry& scene,const Box& box,const Placement& placement,
                       std::size_t limit,Offsets* offsets=nullptr) {
  std::optional<Binding> best;
  int64_t lowest=0;
  for (double gap : placement.admissible_gaps_m) {
    for (const auto& binding : bind_grasps(scene,box,placement,limit,gap)) {
      const auto risk=release_boundary_cells(scene,binding);
      if (!risk) return binding;
      if (!best || risk<lowest) {
        best=binding;
        lowest=risk;
      }
      if (!offsets) continue;
      const auto shifts=release_clearing_shifts(scene,binding);
      for (double dx : shifts[0]) {
        offsets->emplace(dx,0.);
        for (double dy : shifts[1]) offsets->emplace(dx,dy);
      }
      for (double dy : shifts[1]) offsets->emplace(0.,dy);
    }
  }
  return best.value();  // keep_bindable_gaps has admitted this placement.
}

constexpr double contact_epsilon_m = 1e-9;

// Both retained cargo and the native raster use the same metric SAT. Bounds
// only cull disjoint runs. A rotated edge can graze both sides of a voxel
// seam within tolerance even when the merged rectangle would fail.
bool conflicts(const SceneGeometry& scene, const CollisionBox& box) {
  constexpr double tolerance = luggage_planning::kCollisionPenetrationToleranceM;
  const Bounds bounds = oriented_bounds(box.pose, box.dimensions);
  for (const auto& old : scene.placed) {
    if (!old.collision) {
      if (box.overlaps(old.bounds, tolerance)) return true;
      continue;
    }
    const auto& solid = *old.collision;
    const CollisionBox local{solid.pose.inverse()*box.pose, box.dimensions};
    if (local.overlaps({-solid.dimensions/2., solid.dimensions/2.}, tolerance)) return true;
  }

  const double pitch = scene.surface_pitch_m;
  const Vector3 origin(scene.surface_origin_xy.x(), scene.surface_origin_xy.y(), scene.hull.lower.z());
  const luggage_description::BoxOverlap query(box.pose.translation(), box.dimensions, box.pose.linear());
  for (const auto& run : scene.blocked) {
    if (!bounds.overlaps(run)) continue;
    if (run.kind == BlockedVolume::Kind::legacy) {
      if (box.overlaps(run)) return true;
      continue;
    }
    const double limit = run.kind == BlockedVolume::Kind::occupied ? tolerance : 1e-12;
    const Vector3 low = bounds.lower.cwiseMax(run.lower);
    const Vector3 high = bounds.upper.cwiseMin(run.upper);
    const Eigen::Vector3i first = ((low-origin)/pitch).array().floor().cast<int>();
    const Eigen::Vector3i stop = ((high-origin)/pitch).array().ceil().cast<int>();
    const Eigen::Vector3i begin = run.begin.cwiseMax(first);
    const Eigen::Vector3i end = run.end.cwiseMin(stop);
    const Vector3 half = Vector3::Constant(pitch/2.);
    for (int z=begin.z(); z<end.z(); ++z)
      for (int y=begin.y(); y<end.y(); ++y)
        for (int x=begin.x(); x<end.x(); ++x)
          if (query.overlaps(Vector3(x,y,z)*pitch+origin+half, half, limit)) return true;
  }
  return false;
}

double wrap_angle(double value) {
  value=std::fmod(value+pi,2.*pi);
  if (value<0.) value+=2.*pi;
  return value-pi;
}

double union_area(const std::vector<Bounds>& patches) {
  std::set<double> xs;
  for (const auto& patch : patches) {
    xs.insert(patch.lower.x());
    xs.insert(patch.upper.x());
  }
  double area = 0.;
  for (auto i=xs.begin(); i!=xs.end(); ++i) {
    auto j=std::next(i); if (j==xs.end()) break;
    std::vector<std::pair<double,double>> ys;
    for (const auto& p : patches)
      if (p.lower.x() <= *i && p.upper.x() >= *j) ys.emplace_back(p.lower.y(), p.upper.y());
    std::sort(ys.begin(), ys.end());
    double length=0., end=-INFINITY;
    for (const auto& y : ys) {
      length += std::max(0., y.second-std::max(end,y.first));
      end=std::max(end,y.second);
    }
    area += (*j-*i)*length;
  }
  return area;
}

Bounds top_cells(const SceneGeometry& scene, const Bounds& box, bool inside) {
  Bounds area=box;
  area.lower.z()=area.upper.z();
  const double pitch=scene.surface_pitch_m;
  if (pitch>0.) for (int i=0;i<2;++i) {
    const double origin=scene.surface_origin_xy[i];
    const double lo=box.lower[i]-origin, hi=box.upper[i]-origin;
    area.lower[i]=origin+pitch*(inside ? std::ceil((lo-1e-10)/pitch) : std::floor((lo+1e-10)/pitch));
    area.upper[i]=origin+pitch*(inside ? std::floor((hi+1e-10)/pitch) : std::ceil((hi-1e-10)/pitch));
  }
  return area;
}
void subtract_footprint(SupportPatch patch,const Bounds& mask,std::vector<SupportPatch>& out) {
  auto& b=patch.bounds;
  if ((b.upper.head<2>().array()<=mask.lower.head<2>().array()).any() ||
      (b.lower.head<2>().array()>=mask.upper.head<2>().array()).any()) {
    out.push_back(std::move(patch));
    return;
  }
  for (int i=0;i<2;++i) {
    if (b.lower[i]<mask.lower[i]) {
      out.push_back(patch);
      out.back().bounds.upper[i]=mask.lower[i];
      b.lower[i]=mask.lower[i];
    }
    if (b.upper[i]>mask.upper[i]) {
      out.push_back(patch);
      out.back().bounds.lower[i]=mask.upper[i];
      b.upper[i]=mask.upper[i];
    }
  }
}
}
Bounds complete_top_cells(const SceneGeometry& scene,const Bounds& nominal) {
  return top_cells(scene,nominal,true);
}
double remaining_footprints(const SceneGeometry& scene, const Placement& selected,
                            const PlacementBatch& batch) {
  const auto& b=selected.envelope;
  const auto shadow=top_cells(scene,b,false);
  const bool physical=scene.support_policy==continuous_support && selected.layer_id>0;
  std::vector<Bounds> alternatives;
  for (const auto& other : batch.placements) {
    const auto& a=other.envelope;
    if (other.layer_id!=selected.layer_id ||
        (!physical && std::abs(a.lower.z()-b.lower.z())>contact_epsilon_m)) continue;
    if ((a.lower.head<2>().array()<shadow.upper.head<2>().array()).all() &&
        (a.upper.head<2>().array()>shadow.lower.head<2>().array()).all()) continue;
    alternatives.push_back(a);
  }
  // Coincident yaws and densely sampled edges must not inflate the score.
  return union_area(alternatives)/(b.upper-b.lower).head<2>().prod();
}

void forecast_placement(SceneGeometry& scene,const Binding& binding,
                        const std::optional<DirectionEvidence>& carried_direction) {
  const auto& p=binding.placement;
  const auto& c=binding.contact;
  PlacedBox retained{p.box_id,p.envelope,std::nullopt};
  if ((c.collision_dimensions_wdh.array()>0.).all())
    retained.collision=CollisionBox{p.container_from_box*c.box_from_tool*c.tool_from_collision_box,
                                    c.collision_dimensions_wdh};
  scene.placed.push_back(std::move(retained));
  const auto shadow=top_cells(scene,p.envelope,false);
  const auto top=complete_top_cells(scene,p.envelope);
  std::vector<SupportPatch> next;
  next.reserve(scene.supports.size()+4);
  std::vector<SupportPatch> visible;
  if ((top.upper.head<2>().array()>top.lower.head<2>().array()).all()) {
    SupportPatch forecast;
    forecast.bounds=top;
    forecast.z_container=top.upper.z();
    forecast.authority="hypothetical:"+p.box_id;
    forecast.predicted=true;
    visible.push_back(std::move(forecast));
    if (carried_direction && scene.support_policy==native_support) {
      // The patch records the surface's end direction in the container
      // frame: the carried body direction turned by the placement yaw.
      const double yaw=std::atan2(p.container_from_box.linear()(1,0),
                                  p.container_from_box.linear()(0,0));
      visible.back().measured_direction=DirectionEvidence{
          wrap_angle(yaw+carried_direction->yaw_rad),carried_direction->kind,
          carried_direction->uncertainty_rad,0.};
    }
  }
  for (auto& patch : scene.supports) {
    if (patch.z_container>top.upper.z()) {
      std::vector<SupportPatch> remaining;
      for (auto& cell : visible) subtract_footprint(std::move(cell),patch.bounds,remaining);
      visible=std::move(remaining);
      next.push_back(std::move(patch));
    } else {
      subtract_footprint(std::move(patch),shadow,next);
    }
  }
  next.insert(next.end(),visible.begin(),visible.end());
  scene.supports=std::move(next);
}
namespace {
bool alternates(const DirectionEvidence& carried, double yaw, const SupportPatch& patch) {
  if (!patch.measured_direction) return false;
  const auto& prior=*patch.measured_direction;
  const double tolerance=carried.uncertainty_rad+prior.uncertainty_rad;
  const double separation=std::abs(wrap_angle(wrap_angle(yaw+carried.yaw_rad)-prior.yaw_rad));
  return tolerance<pi/2. && pi-separation<=tolerance+1e-12;
}

int layer_of(const SceneGeometry& scene,const SupportPatch& patch) {
  if (patch.predicted || !patch.observed || patch.authority!=scene.identity || patch.non_bearing)
    return -1;
  if (patch.z_container==scene.hull.lower.z()) return 0;
  return patch.physical ? patch.physical->layer_id : -1;
}

struct LayerSpan {
  double min_face=INFINITY;
  double max_bottom=-INFINITY;
};

double footprint_area(const Bounds& a,const Bounds& b) {
  const double dx=std::min(a.upper.x(),b.upper.x())-std::max(a.lower.x(),b.lower.x());
  if (dx<=1e-12) return 0.;
  const double dy=std::min(a.upper.y(),b.upper.y())-std::max(a.lower.y(),b.lower.y());
  return dy>1e-12 ? dx*dy : 0.;
}

// Layers own quotas. Only a footprint owns a collision bottom. A higher
// obstacle outside the settlement band remains an independent veto in admit.
bool local_altitude(const SceneGeometry& scene,const LayerSpan& span,
                    double height,Placement& placement) {
  auto& b=placement.envelope;
  const double ceiling=span.max_bottom+1e-12;
  double z=-INFINITY;
  for (const auto& patch : scene.supports) {
    if (patch.z_container<=z || !footprint_area(b,patch.bounds)) continue;
    z=patch.z_container;
    if (z>ceiling) return false;
  }
  if (z<span.min_face) return false;  // Below every face of this layer.
  auto raise=[&](const Bounds& obstacle,double top) {
    if (z<top && top<=ceiling && footprint_area(b,obstacle)) z=top;
  };
  for (const auto& column : scene.clearance_columns) raise(column,column.lower.z());
  for (const auto& placed : scene.placed) {
    raise(placed.bounds,placed.bounds.upper.z());
    if (placed.collision) {
      const auto& solid=*placed.collision;
      const auto bounds=oriented_bounds(solid.pose,solid.dimensions);
      // Extrude the footprint through the solid's full height. A corner of
      // the enclosing AABB alone need not intersect the rotated box.
      const double top=bounds.upper.z();
      if (z<top && top<=ceiling && footprint_area(b,bounds)) {
        Bounds prism=b;
        prism.lower.z()=bounds.lower.z();
        prism.upper.z()=top;
        if (solid.overlaps(prism,1e-12)) z=top;
      }
    }
  }
  b.lower.z()=z;
  b.upper.z()=z+height;
  placement.container_from_box.translation().z()=z+height/2.;
  return true;
}

bool continuous_contact(const SceneGeometry& scene,const Box& box,Placement& placement) {
  const auto& b=placement.envelope;
  const double bottom=b.lower.z();
  const bool raised=bottom>scene.hull.lower.z()+contact_epsilon_m;
  const double footprint=(b.upper-b.lower).head<2>().prod();
  const auto& limits=scene.support_thresholds;
  if (scene.elevation_evidence_digest.empty() || scene.min_support_ratio<.6 ||
      (raised && !box.bearing_direction)) return false;
  const double yaw=std::atan2(placement.container_from_box.linear()(1,0),
                              placement.container_from_box.linear()(0,0));
  struct Layer {
    double area=0., min_drop=INFINITY, max_drop=0.;
    bool directed=true;
  };
  std::map<int,Layer> contact;
  double known=0.;
  for (const auto& patch : scene.supports) {
    const double area=footprint_area(b,patch.bounds);
    if (!area) continue;
    if (patch.z_container>bottom+contact_epsilon_m) return false;
    if (!patch.observed || patch.predicted || patch.authority!=scene.identity ||
        (raised && patch.floor_only)) continue;
    known+=area;
    const int id=layer_of(scene,patch);
    if (id<0 || raised!=(id>0)) continue;
    double drop=0.;
    if (raised) {
      const auto& p=*patch.physical;
      drop=bottom-p.physical_z_container;
      if (drop>limits.max_predicted_settlement_m+1e-12 || drop< -limits.contact_upper_epsilon_m-1e-12 ||
          p.plane_rms_m>limits.max_plane_rms_m || p.tilt_rad>limits.max_plane_tilt_rad) continue;
    }
    auto& layer=contact[id];
    layer.area+=area;
    layer.min_drop=std::min(layer.min_drop,std::max(0.,drop));
    layer.max_drop=std::max(layer.max_drop,drop);
    if (raised && layer.directed) layer.directed=alternates(*box.bearing_direction,yaw,patch);
  }
  if (raised) {
    for (const auto& column : scene.clearance_columns) {
      const double area=footprint_area(b,column);
      if (area && column.lower.z()>bottom+1e-12) return false;
      known+=area;
    }
    if (known<footprint*(1.-1e-12)) return false;
  }
  // The wire adapter verifies pairwise disjointness. A single layer must
  // independently supply a strict majority, proving convex centre support.
  for (const auto& [id,layer] : contact) {
    const double ratio=layer.area/footprint;
    if (!layer.directed || ratio<scene.min_support_ratio-1e-9) continue;
    placement.layer_id=id;
    placement.predicted_settlement_interval_m={layer.min_drop,layer.max_drop};
    placement.support_ratio=ratio>=1.-1e-12 ? 1. : ratio;
    placement.support_authority=scene.identity+";";
    placement.elevation_evidence_digest=scene.elevation_evidence_digest;
    placement.stack_alternated=raised;
    return true;
  }
  return false;
}
}
bool PlacementRegions::admit(const SceneGeometry& scene, const Box& box, Placement& placement) const {
  const auto& b=placement.envelope;
  if (!scene.hull.contains(b)) return false;
  Bounds inset=scene.hull;
  // The evaluation inset widens only the horizontal (x,y) wall setback; the
  // z rules keep their frozen margin and clearance exactly.
  inset.lower.head<2>().array()+=scene.hull_margin_m+scene.eval_placement_inset_m;
  inset.upper.head<2>().array()-=scene.hull_margin_m+scene.eval_placement_inset_m;
  inset.upper.z()-=scene.hull_margin_m;
  inset.upper.z()=std::min(inset.upper.z(),scene.hull.upper.z()-scene.top_clearance_m);
  if(!inset.contains(b))return false;
  for (const auto& plane : scene.hull_planes) {
    const auto center=(b.lower+b.upper)/2.;
    const auto half=(b.upper-b.lower)/2.;
    if (plane.first.dot(center)+plane.first.cwiseAbs().dot(half) >
        plane.second-scene.hull_margin_m*plane.first.norm()+1e-12) return false;
  }
  const CollisionBox nominal{placement.container_from_box, box.dimensions_wdh};
  if (conflicts(scene, nominal)) return false;
  auto blocked_at_gap = [&](double gap) {
    auto lifted = nominal;
    lifted.pose.translation().z() += gap;
    return conflicts(scene, lifted);
  };
  const bool adaptive_gaps = !placement.admissible_gaps_m.empty();
  auto& gaps = placement.admissible_gaps_m;
  if (!adaptive_gaps) {
    if (blocked_at_gap(.05)) return false;
  } else {
    gaps.erase(std::remove_if(gaps.begin(), gaps.end(), blocked_at_gap), gaps.end());
    if (gaps.empty()) return false;
  }
  placement.support_authority.clear();
  placement.predicted_settlement_interval_m={};
  if (scene.support_policy==continuous_support) {
    if (!continuous_contact(scene,box,placement)) return false;
    if (max_combined_release_drop_m_ && placement.max_predicted_settlement_m()>0.) {
      gaps.erase(std::remove_if(gaps.begin(),gaps.end(),[&](double gap) {
        return !luggage_description::combined_release_drop_allowed(
            placement.max_predicted_settlement_m(),gap,*max_combined_release_drop_m_);
      }),gaps.end());
    }
    if (adaptive_gaps && placement.admissible_gaps_m.empty()) return false;
    return true;
  }
  if (scene.support_policy!=native_support) return false;
  std::vector<Bounds> contact, known;
  std::vector<const SupportPatch*> contact_sources;
  for (const auto& patch : scene.supports) {
    if (!patch.usable() || patch.authority.empty()) continue;
    Bounds clipped{patch.bounds.lower.cwiseMax(b.lower),patch.bounds.upper.cwiseMin(b.upper)};
    if (clipped.lower.x()>=clipped.upper.x() || clipped.lower.y()>=clipped.upper.y()) continue;
    const double dz=patch.z_container-b.lower.z();
    if (patch.floor_only && std::abs(dz)>contact_epsilon_m) continue;
    if (scene.min_support_ratio<1.) {
      if (dz>contact_epsilon_m) return false;
      known.push_back(clipped);
    }
    if (patch.non_bearing || std::abs(dz)>contact_epsilon_m) continue;
    contact.push_back(clipped);
    contact_sources.push_back(&patch);
    placement.support_authority+=patch.authority+";";
  }
  placement.stack_alternated=false;
  if (b.lower.z()>scene.hull.lower.z()+contact_epsilon_m) {
    if (!box.bearing_direction || contact_sources.empty()) return false;
    const auto& carried=*box.bearing_direction;
    const double yaw=std::atan2(placement.container_from_box.linear()(1,0),
                                placement.container_from_box.linear()(0,0));
    for (const auto* patch : contact_sources)
      if (!alternates(carried,yaw,*patch)) return false;
    placement.stack_alternated=std::all_of(contact_sources.begin(),contact_sources.end(),
        [](const auto* patch){return patch->observed && !patch->predicted;});
    // A model column supplies no contact. Its first independently free
    // lower face must be at or below the bottom even with full support.
    for (const auto& patch : scene.clearance_columns) {
      Bounds clipped{patch.lower.cwiseMax(b.lower),patch.upper.cwiseMin(b.upper)};
      if (clipped.lower.x()>=clipped.upper.x() || clipped.lower.y()>=clipped.upper.y()) continue;
      if (patch.lower.z()>b.lower.z()+1e-12) return false;
      known.push_back(clipped);
    }
  }
  const double footprint=(b.upper.x()-b.lower.x())*(b.upper.y()-b.lower.y());
  placement.support_ratio=union_area(contact)/footprint;
  if (placement.support_ratio>=1.-1e-12) {
    placement.support_ratio=1.;
    return true;
  }
  if (placement.support_ratio<scene.min_support_ratio-1e-9) return false;
  // A strict majority proves centre support. Lower faces cannot cover unknown gaps.
  return scene.min_support_ratio<1. &&
         union_area(known)>=footprint*(1.-1e-12);
}
PlacementBatch PlacementRegions::generate(const SceneGeometry& scene, const Box& box,
                                          std::size_t limit, const std::function<bool()>& more,
                                          const std::vector<double>& release_gap_candidates_m,
                                          bool deep_first) const {
  require_box(box);
  if (scene.identity.empty() || limit == 0) throw std::invalid_argument("INVALID_SCENE_OR_CAPACITY");
  PlacementBatch result;
  const bool continuous=scene.support_policy==continuous_support;
  std::set<std::pair<double,int>> layers;
  std::map<int,LayerSpan> spans;
  if (continuous) {
    for (const auto& patch : scene.supports) {
      int id=layer_of(scene,patch);
      if (id<0) continue;
      auto& span=spans[id];
      span.min_face=std::min(span.min_face,patch.z_container);
      const double ceiling=id==0 ? patch.z_container :
          patch.physical->physical_z_container+scene.support_thresholds.max_predicted_settlement_m;
      span.max_bottom=std::max(span.max_bottom,ceiling);
    }
    for (const auto& [id,span] : spans) layers.emplace(span.min_face,id);
  } else {
    for (const auto& patch : scene.supports) if (patch.usable()) layers.emplace(patch.z_container,-1);
  }
  const auto original_layers=layers.size();
  // Only divide the quota among heights that could cover a footprint.
  // Sum is an upper bound. Admission still checks the actual union.
  const double half_height=box.dimensions_wdh.z()/2.;
  for (auto it=layers.begin();it!=layers.end();) {
    const double bottom=(it->first+half_height)-half_height;
    double area=0.;
    for (const auto& patch : scene.supports) {
      if (continuous) {
        if (layer_of(scene,patch)!=it->second) continue;
      } else if (!patch.usable() || patch.authority.empty() ||
                 std::abs(patch.z_container-bottom)>contact_epsilon_m) continue;
      const Vector3 size=patch.bounds.upper-patch.bounds.lower;
      area+=std::max(0.,size.x())*std::max(0.,size.y());
    }
    if (area<box.dimensions_wdh.x()*box.dimensions_wdh.y()*(scene.min_support_ratio-1e-9))
      it=layers.erase(it);
    else ++it;
  }
  if (layers.empty()) return result;
  const auto quota_layers=deep_first ? layers.size() : original_layers;
  const std::size_t region_cap=std::max<std::size_t>(1,limit/(quota_layers*4));
  std::vector<Placement> alternatives;
  // Enumerate independently by actual support height. An upper source can never hide floor candidates.
  SceneGeometry layer=scene;
  for (auto [z,id] : layers) {
    if (result.placements.size()==limit) {result.truncated=true;break;}
    if (!continuous && scene.min_support_ratio==1.) layer.supports.clear();
    layer.blocked.clear();
    const double bottom=(z+half_height)-half_height;
    double gap_top=.05;
    if (!release_gap_candidates_m.empty())
      gap_top=*std::max_element(release_gap_candidates_m.begin(),release_gap_candidates_m.end());
    const double lowest=id>0 ? z : bottom;
    const double highest=id>0 ? std::min(spans.at(id).max_bottom+1e-12,scene.hull.upper.z()) : z;
    const double top=(highest+half_height)+half_height+gap_top;
    if (!continuous && scene.min_support_ratio==1.)
      for (const auto& patch : scene.supports)
        if (patch.usable() && !patch.authority.empty() && std::abs(patch.z_container-bottom)<=contact_epsilon_m)
          layer.supports.push_back(patch);
    for (const auto& obstacle : scene.blocked)
      if (obstacle.upper.z()>lowest && obstacle.lower.z()<top) layer.blocked.push_back(obstacle);
    for (int yaw : {0,90,180,270}) {
      if (result.placements.size()==limit) {result.truncated=true;break;}
      Vector3 size=box.dimensions_wdh;
      if (yaw==90 || yaw==270) std::swap(size.x(),size.y());
      std::set<double> xs{scene.hull.lower.x()+size.x()/2., scene.hull.upper.x()-size.x()/2.};
      std::set<double> ys{scene.hull.lower.y()+size.y()/2., scene.hull.upper.y()-size.y()/2.};
      // Include interior representatives for the frozen conservative envelope.
      // Nominal hull equality is not evidence that the padded payload clears a wall.
      double padding_x=.002,padding_y=.002;
      for(const auto& contact : box.contacts) if((contact.collision_dimensions_wdh.array()>0.).all()) {
        auto envelope=oriented_bounds(contact.box_from_tool*contact.tool_from_collision_box,contact.collision_dimensions_wdh);
        const double px=std::max(-envelope.lower.x(),envelope.upper.x())-box.dimensions_wdh.x()/2.+.002;
        const double py=std::max(-envelope.lower.y(),envelope.upper.y())-box.dimensions_wdh.y()/2.+.002;
        padding_x=std::max(padding_x,(yaw==90 || yaw==270)?py:px);
        padding_y=std::max(padding_y,(yaw==90 || yaw==270)?px:py);
      }
      const double wall_x=std::max(padding_x,scene.hull_margin_m+scene.eval_placement_inset_m);
      const double wall_y=std::max(padding_y,scene.hull_margin_m+scene.eval_placement_inset_m);
      xs.insert(scene.hull.lower.x()+size.x()/2.+wall_x);xs.insert(scene.hull.upper.x()-size.x()/2.-wall_x);
      ys.insert(scene.hull.lower.y()+size.y()/2.+wall_y);ys.insert(scene.hull.upper.y()-size.y()/2.-wall_y);
      auto add_edges=[&](const Bounds& b) {
        for (double x : {b.lower.x(),b.upper.x()}) {xs.insert(x-size.x()/2.);xs.insert(x+size.x()/2.);}
        for (double y : {b.lower.y(),b.upper.y()}) {ys.insert(y-size.y()/2.);ys.insert(y+size.y()/2.);}
      };
      for (const auto& old : scene.placed) add_edges(old.bounds);
      for (const auto& support : scene.supports)
        if (continuous ? layer_of(scene,support)==id : support.usable() && support.z_container==z)
          add_edges(support.bounds);
      // Wrist reach is only an outer bound. Reserve distinct lanes and
      // fallback depths so a row of near-identical IK failures cannot fill the beam.
      const bool spare_lanes=deep_first && scene.min_support_ratio<1. && scene.release_reach;
      const bool stack=spare_lanes && bottom>scene.hull.lower.z()+contact_epsilon_m;
      struct Lane {
        double anchor;
        std::size_t slot;
        bool spare, weak_edge;
        LaneRank rank;
      };
      std::map<double,Lane> lanes;
      const auto begin=result.placements.size();
      std::size_t region_emitted=0;
      auto scan=[&](const auto& x_centers,const auto& y_centers) {
        for (double x : x_centers) for (double y : y_centers) {
          if (!spare_lanes && region_emitted>=region_cap &&
              result.placements.back().support_ratio>=1.-1e-12) {
            result.truncated=true;
            return true;
          }
          if (!more()) {result.truncated=true;return false;}
          Placement p; p.box_id=box.id;p.directed_yaw_deg=yaw;
          p.admissible_gaps_m=release_gap_candidates_m;
          // Cardinal matrices are exact, avoiding trigonometric corner drift at hull equality.
          const int k=yaw/90; const double c[4]={1.,0.,-1.,0.}, s[4]={0.,1.,0.,-1.};
          p.container_from_box.linear() << c[k],-s[k],0.,s[k],c[k],0.,0.,0.,1.;
          p.container_from_box.translation()=Vector3(x,y,z+size.z()/2.);
          p.envelope={Vector3(x-size.x()/2.,y-size.y()/2.,z),
                      Vector3(x+size.x()/2.,y+size.y()/2.,z+size.z())};
          ++result.considered;
          if ((id>0 && !local_altitude(scene,spans.at(id),size.z(),p)) ||
              !admit(layer,box,p) || p.layer_id!=id) {++result.rejected;continue;}
          // Capacity belongs to usable (placement, contact) combinations. Nominal
          // wall-flush boxes whose conservative payload envelopes all collide must
          // not consume the region quota and hide the interior representatives.
          if (!keep_bindable_gaps(scene,box,p)) {++result.rejected;continue;}
          if (spare_lanes) {
            const double lane=std::floor((y-scene.hull.lower.y())/size.y());
            const auto it=lanes.find(lane);
            if (it!=lanes.end() && it->second.anchor-x<size.x()/4.) {
              result.truncated=true;
              if (!stack) continue;
              auto& band=it->second;
              auto& prior=(band.spare ? alternatives : result.placements)[band.slot];
              const auto candidate=lane_rank(scene,box,p,band.weak_edge);
              if (candidate.key()<=band.rank.key()) continue;
              std::swap(prior,p);
              // A deep edge with one reachable grasp can still route. Save it
              // only as a spare when the interior adds a different approach.
              if (!band.weak_edge && !band.rank.multiple_offsets && candidate.multiple_offsets &&
                  alternatives.size()<limit) alternatives.push_back(std::move(p));
              band.rank=candidate;
              continue;
            }
            // The first bindable depth anchors the interval even if its pose
            // is replaced. Keep slot indices stable until this scan finishes.
            const bool spare=region_emitted>=region_cap;
            auto& slots=spare ? alternatives : result.placements;
            if (slots.size()==limit) {
              result.truncated=true;
              if (!spare) return true;
              continue;
            }
            const bool weak=low_support_margin(scene,p);
            lanes[lane]={x,slots.size(),spare,weak,stack ? lane_rank(scene,box,p,weak) : LaneRank{}};
            if (spare || stack) {
              slots.push_back(std::move(p));
              if (!spare) ++region_emitted;
              continue;
            }
          }
          // Keep the strongest contacts in this height/yaw region. A partial
          // ledge at the first edge must not hide a fully supported interior.
          // At equal support, a frozen release envelope that shares no retained
          // cargo boundary cell replaces one that does.
          if (region_emitted>=region_cap) {
            result.truncated=true;
            const auto& prior=result.placements.back();
            bool better=p.support_ratio>prior.support_ratio+1e-12;
            if (!better && p.support_ratio>=prior.support_ratio-1e-12 &&
                !release_gap_candidates_m.empty() && scene.surface_pitch_m>0. && !scene.placed.empty()) {
              auto risk=[&](const Placement& candidate) {
                return release_boundary_cells(scene,representative(scene,box,candidate,SearchConfig{}.contacts_per_box));
              };
              better=risk(p)<risk(prior);
            }
            if (!better) continue;
            result.placements.back()=std::move(p);
          } else {
            if (result.placements.size()==limit) {result.truncated=true;return true;}
            result.placements.push_back(std::move(p));
            ++region_emitted;
          }
          auto& placements=result.placements;
          for (auto k=placements.size()-1; k>begin &&
               placements[k].support_ratio>placements[k-1].support_ratio+1e-12; --k)
            std::swap(placements[k],placements[k-1]);
        }
        return true;
      };
      std::vector<double> depths(xs.begin(),xs.end());
      if (deep_first) std::reverse(depths.begin(),depths.end());
      if (!scan(depths,ys)) return result;
      if (region_emitted || scene.placed.empty()) continue;

      // A nominal edge can put the release envelope inside neighbouring cargo.
      // Try the padded edges only for empty regions, preserving existing representatives.
      std::set<double> extra_x,extra_y;
      for (const auto& old : scene.placed) {
        const auto b=old.collision ? oriented_bounds(old.collision->pose,old.collision->dimensions) : old.bounds;
        if (b.upper.z()<=bottom || b.lower.z()>=top) continue;
        for (double x : {b.lower.x()-size.x()/2.-padding_x,b.upper.x()+size.x()/2.+padding_x})
          if (!xs.count(x)) extra_x.insert(x);
        for (double y : {b.lower.y()-size.y()/2.-padding_y,b.upper.y()+size.y()/2.+padding_y})
          if (!ys.count(y)) extra_y.insert(y);
      }
      if (!scan(depths,extra_y)) return result;
      ys.insert(extra_y.begin(),extra_y.end());
      depths.assign(extra_x.begin(),extra_x.end());
      if (deep_first) std::reverse(depths.begin(),depths.end());
      if (!scan(depths,ys)) return result;
    }
  }
  for (auto& p : alternatives) {
    if (result.placements.size()>=limit) {result.truncated=true;break;}
    result.placements.push_back(std::move(p));
  }
  if (release_gap_candidates_m.empty() || scene.placed.empty() || !(scene.surface_pitch_m>0.))
    return result;

  // Correct the retained representatives in their own slots, including
  // spare lanes and padded edges. Never evict an unrelated depth or yaw.
  const auto count=result.placements.size();
  const auto limit_contacts=SearchConfig{}.contacts_per_box;
  for (std::size_t i=0;i<count;++i) {
    if (!more()) {result.truncated=true;break;}
    Offsets offsets;
    const auto parent=representative(scene,box,result.placements[i],limit_contacts,&offsets);
    if (!release_boundary_cells(scene,parent)) continue;
    std::optional<Placement> clear;
    double distance=INFINITY;
    for (const auto& [dx,dy] : offsets) {
      const double squared=dx*dx+dy*dy;
      if (squared>=distance) continue;
      if (!more()) {result.truncated=true;return result;}
      Placement shifted=parent.placement;
      const Vector3 delta(dx,dy,0.);
      shifted.container_from_box.translation()+=delta;
      shifted.envelope.lower+=delta;
      shifted.envelope.upper+=delta;
      shifted.admissible_gaps_m=release_gap_candidates_m;
      ++result.considered;
      const int id=parent.placement.layer_id;
      if ((id>0 && !local_altitude(scene,spans.at(id),box.dimensions_wdh.z(),shifted)) ||
          !admit(scene,box,shifted) || shifted.layer_id!=id || !keep_bindable_gaps(scene,box,shifted)) {
        ++result.rejected;
        continue;
      }
      if (release_boundary_cells(scene,representative(scene,box,shifted,limit_contacts))) continue;
      clear=std::move(shifted);
      distance=squared;
    }
    if (!clear) continue;
    if (result.placements.size()<limit) result.placements.push_back(parent.placement);
    else result.truncated=true;
    result.placements[i]=std::move(*clear);
  }
  return result;
}

std::vector<Binding> bind_grasps(const SceneGeometry& scene, const Box& box,
                               const Placement& placement, std::size_t limit,
                               double release_gap_m) {
  require_box(box);
  std::vector<Binding> result;
  for (const auto& contact : box.contacts) {
    if (result.size() == limit) break;
    Pose release=placement.container_from_box;
    release.translation().z()+=release_gap_m;
    if (scene.release_reach &&
        !scene.release_reach->permits(scene.world_from_container*release*contact.box_from_tool)) continue;
    if((contact.collision_dimensions_wdh.array()>0.).all()) {
      // Same composition as PlacementGeometry.at_release. The gap is a
      // container-Z translation, independent of tool and enclosure tilt.
      const CollisionBox body{release*(contact.box_from_tool*contact.tool_from_collision_box),
                              contact.collision_dimensions_wdh};
      if (!scene.hull.contains(oriented_bounds(body.pose,body.dimensions))) continue;
      bool outside = false;
      for (const auto& [normal, offset] : scene.hull_planes) {
        const double reach = (body.pose.linear().transpose()*normal).cwiseAbs().dot(body.dimensions)/2.;
        if (normal.dot(body.pose.translation())+reach > offset+1e-12) outside = true;
      }
      if (outside || conflicts(scene,body)) continue;
    }
    result.push_back({placement,contact,box.world_from_pick_box*contact.box_from_tool,
                     scene.world_from_container*placement.container_from_box*contact.box_from_tool,
                     release_gap_m});
  }
  return result;
}
std::vector<Selection> select_lookahead(const SceneGeometry& scene, const std::vector<Box>& boxes,
                                      const SearchConfig& config, const std::function<bool()>& more,
                                      PackingOrder order) {
  const bool deep_first=order.deep_first && boxes.size()==1;
  const bool observed=config.vertical.adaptive && boxes.size()==1;
  const bool reserve=observed && deep_first && scene.surface_pitch_m>0. && !scene.placed.empty();
  const auto& opening_y=order.opening_y;
  if (boxes.empty() || boxes.size()>5) throw std::invalid_argument("VISIBLE_BUFFER_REQUIRED");
  std::set<std::string> ids;
  for (const auto& b : boxes) {require_box(b);if (!ids.insert(b.id).second) throw std::invalid_argument("DUPLICATE_BOX");}
  // Do not forecast further stacks on a partially supported placement
  // when a fully supported sequence already fits the visible buffer.
  if (boxes.size()>1 && scene.min_support_ratio<1.) {
    auto full=scene;
    full.min_support_ratio=1.;
    auto preferred=select_lookahead(full,boxes,config,more,order);
    if (!preferred.empty()) return preferred;
  }
  struct State {
    SceneGeometry scene;
    std::vector<std::size_t> used;
    Selection selection;
    SelectionKey key{};
    bool shared=false, fallback=false;
  };
  std::vector<State> beam{{scene,{}, {}}};
  auto less=[](const State& a,const State& b) {
    if (a.shared!=b.shared) return !a.shared;
    return a.key < b.key;
  };
  const std::vector<double> gaps=config.vertical.adaptive ? config.vertical.release_gap_candidates_m
                                                          : std::vector<double>{};
  const PlacementRegions regions(config.vertical.max_combined_release_drop_m);
  std::size_t expanded=0;
  for (std::size_t depth=0; depth<config.lookahead_depth && more(); ++depth) {
    std::vector<State> next;
    for (const auto& parent : beam) for (std::size_t index=0;index<boxes.size() && more();++index) {
      if (std::find(parent.used.begin(),parent.used.end(),index)!=parent.used.end()) continue;
      const auto& box=boxes[index];
      auto batch=regions.generate(parent.scene,box,config.placements_per_box,more,gaps,deep_first);
      for (const auto& placement : batch.placements) {
        if (!more()) break;
        if (!config.contacts_per_box) break;
        const auto gap=placement.admissible_gaps_m.empty() ? .05 : placement.admissible_gaps_m.front();
        const auto binding=reserve && !placement.admissible_gaps_m.empty()
            ? representative(parent.scene,box,placement,config.contacts_per_box)
            : bind_grasps(parent.scene,box,placement,1,gap).front();
        State child=parent; child.used.push_back(index);
        if (depth==0) {
          child.selection.first=binding;
          child.selection.first_motion_proxy_m=(binding.world_from_pick_tool.translation()-
                                                 binding.world_from_release_tool.translation()).norm();
        }
        child.selection.predicted_volume_m3+=box.dimensions_wdh.prod();
        child.selection.predicted_count=child.used.size();
        forecast_placement(child.scene,binding,box.bearing_direction);
        child.selection.exposed_support_proxy_m2=0.;child.selection.peak_z_container=child.scene.hull.lower.z();
        child.selection.entrance_volume_m3=0.;
        const double entrance_x=child.scene.hull.lower.x()+.25*(child.scene.hull.upper.x()-child.scene.hull.lower.x());
        for(const auto& occupied : child.scene.placed) {
          const auto& bounds=occupied.bounds;
          child.selection.peak_z_container=std::max(child.selection.peak_z_container,bounds.upper.z());
          child.selection.entrance_volume_m3+=std::max(0.,std::min(entrance_x,bounds.upper.x())-bounds.lower.x())*
              (bounds.upper.y()-bounds.lower.y())*(bounds.upper.z()-bounds.lower.z());
          bool covered=false;
          for(const auto& other : child.scene.placed)
            if(other.id!=occupied.id && other.bounds.lower.z()>=bounds.upper.z()-1e-12 &&
               other.bounds.lower.x()<bounds.upper.x() && other.bounds.upper.x()>bounds.lower.x() &&
               other.bounds.lower.y()<bounds.upper.y() && other.bounds.upper.y()>bounds.lower.y())covered=true;
          if(!covered)child.selection.exposed_support_proxy_m2+=(bounds.upper.x()-bounds.lower.x())*(bounds.upper.y()-bounds.lower.y());
        }
        const auto& first=child.selection.first.placement;
        const bool low=observed && low_support_margin(scene,first);
        const bool raised_entrance=scene.opening_center_z &&
            first.envelope.lower.x()<entrance_x && first.envelope.upper.z()>*scene.opening_center_z;
        const auto risk=observed ? release_boundary_cells(scene,child.selection.first) : 0;
        child.shared=reserve && risk>0;
        child.fallback=deep_first && (low || (child.shared &&
            first.envelope.lower.z()>scene.hull.lower.z()+1e-10));
        const double remaining=observed ? remaining_footprints(parent.scene,placement,batch) : 0.;
        const bool pocket=opening_y && (first.envelope.lower.y()<opening_y->x()-1e-9 ||
                                        first.envelope.upper.y()>opening_y->y()+1e-9);
        child.key=selection_key(child.selection,boxes.size()>1 ? scene.hull.lower.z() : scene.hull.upper.z(),
                                potential_base(scene,first,boxes),raised_entrance,
                                observed,remaining,
                                risk,pocket,deep_first,low);
        ++expanded;next.push_back(std::move(child));
        // Bounded beam storage at each admission, not after an unbounded Cartesian expansion.
        std::stable_sort(next.begin(),next.end(),less);
        trim_beam(next,config.beam_width,deep_first);
      }
    }
    if (next.empty()) break;
    beam=std::move(next);
  }
  std::vector<Selection> result;
  for (auto& state : beam) if (!state.used.empty()) {
    state.selection.expanded=expanded;result.push_back(std::move(state.selection));
  }
  return result;
}
}  // namespace luggage_decision_core
