#include "luggage_decision_core/placement.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace luggage_decision_core;

namespace {
void require(bool ok,const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}

Box payload() {
  Box box;
  box.id="payload";
  box.dimensions_wdh={.4,.3,.2};
  box.bearing_direction=DirectionEvidence{pi,"body_slope",.01,.9};
  Contact contact;
  contact.observation_id="top";
  contact.offset_box_m=contact.contact_point_tool_m={0.,0.,.1};
  box.contacts.push_back(contact);
  return box;
}

SupportPatch face(double x0,double x1,double physical=.095) {
  SupportPatch patch{{{x0,0.,.1},{x1,.3,.1}},.1,true,"lease"};
  patch.physical=PhysicalSupport{physical,0.,0.,0.,.1-physical,.03,1,"owner"};
  patch.measured_direction=DirectionEvidence{0.,"body_slope",.01,.9};
  return patch;
}

SceneGeometry scene() {
  SceneGeometry s;
  s.identity="lease";
  s.hull={{0.,0.,0.},{.8,.3,1.}};
  s.min_support_ratio=.6;
  s.support_policy=continuous_support;
  s.support_thresholds={.03,.001,.01,.003,.01};
  s.elevation_evidence_digest="sensor";
  return s;
}

PlacementBatch scan(const SceneGeometry& s,std::size_t limit=64) {
  return PlacementRegions(.07).generate(s,payload(),limit,[]{return true;},{.05,.015,.01});
}

void mixed_altitudes(double offset) {
  auto s=scene();
  s.hull.upper.x()+=offset;
  s.supports={face(0.,.4),face(.4+offset,.68+offset)};
  s.clearance_columns.push_back({{.68+offset,0.,.12},{.8+offset,.3,.12}});
  auto batch=scan(s);
  const auto& rows=batch.placements;
  auto at=[&](double x) {
    return std::find_if(rows.begin(),rows.end(),[&](const auto& p){
      return std::abs(p.envelope.lower.x()-x)<1e-10;
    });
  };
  const auto left=at(0.),right=at(.4+offset);
  require(left!=rows.end() && right!=rows.end(),"both regions retained");
  require(left->layer_id==1 && right->layer_id==1 && left->envelope.lower.z()==.1 &&
          right->envelope.lower.z()==.12,"local bottom on one physical layer");
  require(left->admissible_gaps_m.size()==3 && right->admissible_gaps_m==std::vector<double>{.015,.01},
          "only elevated footprint loses 50 mm");
  require(std::abs(remaining_footprints(s,*left,batch)-1.)<1e-10,"mixed-altitude union");
  require(scan(s,4).placements.size()==1,"one quota for one layer and one admissible yaw");
  s.placed.push_back({"tall",{{.72+offset,0.,0.},{.8+offset,.3,.9}},std::nullopt});
  auto distant=scan(s);
  require(!distant.placements.empty() && distant.placements.front().envelope.lower.z()==.1,
          "distant obstacle cannot lift another footprint");
}

void raised_band() {
  auto s=scene();
  s.hull.upper.x()=.4;
  s.supports={face(0.,.3)};
  s.placed.push_back({"retained",{{0.,0.,0.},{.4,.3,.11}},std::nullopt});
  s.clearance_columns.push_back({{.3,0.,.1},{.4,.3,.1}});
  auto result=scan(s);
  require(!result.placements.empty() && result.placements.front().envelope.lower.z()==.11,
          "retained nominal top raises bottom");
  CollisionBox solid{Pose::Identity(),{.4,.3,.12}};
  solid.pose.translation()=Vector3(.2,.15,.06);
  s.placed[0].collision=solid;
  result=scan(s);
  require(!result.placements.empty() && result.placements.front().envelope.lower.z()==.12,
          "retained collision top raises bottom");
  s.surface_pitch_m=.01;
  s.blocked.emplace_back(Bounds{{.15,.1,.33},{.16,.11,.34}},BlockedVolume::Kind::unknown,
                         Vector3::Zero(),s.surface_pitch_m);
  auto narrow=PlacementRegions(.07).generate(s,payload(),64,[]{return true;},{.015});
  require(narrow.placements.empty(),"blocked voxel only in elevated release band");
}

void disjoint_rotated_corner() {
  auto s=scene();
  s.hull.upper.y()=.7;
  s.supports={face(0.,.4)};
  CollisionBox solid{Pose::Identity(),{.2,.2,.12}};
  solid.pose.linear()=Eigen::AngleAxisd(pi/4.,Vector3::UnitZ()).toRotationMatrix();
  solid.pose.translation()=Vector3(.50,.40,.06);
  s.placed.push_back({"corner",{{.4,.3,0.},{.6,.5,.1}},solid});
  auto result=scan(s);
  require(!result.placements.empty() && result.placements.front().envelope.lower.z()==.1,
          "empty corner of a rotated bound does not raise the footprint");
}

void shifted_bottom() {
  auto s=scene();
  s.hull.upper={1.,1.,1.};
  s.surface_pitch_m=.02;
  auto bearing=face(.25,.55);
  bearing.bounds.lower.y()=.15;
  bearing.bounds.upper.y()=.55;
  s.supports={bearing};
  s.clearance_columns.push_back({{.15,.15,.12},{.25,.55,.12}});
  s.placed.push_back({"east",{{.55,.18,0.},{.8,.53,.3}},std::nullopt});
  s.placed.push_back({"south",{{.17,0.,0.},{.53,.15,.3}},std::nullopt});
  auto box=payload();
  box.dimensions_wdh.x()=.3;
  box.contacts[0].collision_dimensions_wdh=box.dimensions_wdh;
  auto result=PlacementRegions(.07).generate(s,box,1,[]{return true;},{.05,.01});
  require(result.placements.size()==1,"corrected slot");
  const auto& p=result.placements.front();
  require(p.container_from_box.translation().isApprox(Vector3(.39,.31,.22),1e-10) &&
          p.layer_id==1 && p.admissible_gaps_m==std::vector<double>{.01},
          "boundary shift must recompute altitude, support and eligible gaps");
}

void drop_boundary() {
  auto s=scene();
  s.supports={face(0.,.2,.085),face(.2,.4,.08)};
  Placement p;
  p.container_from_box.translation()=Vector3(.2,.15,.2);
  p.envelope={{0.,0.,.1},{.4,.3,.3}};
  p.admissible_gaps_m={.05};
  PlacementRegions regions(.07);
  require(regions.admit(s,payload(),p) && p.admissible_gaps_m.size()==1,"70 mm is inclusive");
  require(std::abs(p.predicted_settlement_interval_m[0]-.015)<1e-12 &&
          std::abs(p.max_predicted_settlement_m()-.020)<1e-12,"contributing interval");
  s.supports.back()=face(.2,.4,.08-2e-9);
  require(!regions.admit(s,payload(),p) && p.admissible_gaps_m.empty(),"no implicit fallback");
  p.admissible_gaps_m={.05,.015,.01};
  require(regions.admit(s,payload(),p) && p.admissible_gaps_m==std::vector<double>{.015,.01},
          "stable filtered order");
}
}

int main() {
  mixed_altitudes(0.);
  mixed_altitudes(.2);
  raised_band();
  disjoint_rotated_corner();
  shifted_bottom();
  drop_boundary();
}
