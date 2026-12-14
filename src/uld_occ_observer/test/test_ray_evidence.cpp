#include "uld_occ_observer/geometry.hpp"
#include "uld_occ_observer/occupancy_grid.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace uld_occ_observer;

namespace {
void require(bool pass, const char* why) {
  if (!pass) throw std::runtime_error(why);
}

struct Fixture {
  UldDomain domain{{"geometry","test",1.,1.,0.,1.,{}}, .02};
  OccupancyGrid grid{.02};
  OccupancyDiagnostic diagnostic{ProfileMode::Off};
  OccupancyScan scan;
  RayPolicy policy;
  const CellIndex centre{25,25,25};
  const Vec3 target{.01,.01,.51};
  const Vec3 origin{-.3,.01,.55};

  explicit Fixture(RayPolicy mode) : policy(mode) {}
  void update(Vec3 from, std::vector<Vec3> endpoints) {
    grid.collect(scan, from, endpoints, domain, {false,nullptr,0.,true,policy}, diagnostic);
    grid.apply(scan, diagnostic);
  }
  float odds() const {
    float result = NAN;
    grid.forEachLeaf([&](CellIndex i,float value) {
      if (i.x==centre.x && i.y==centre.y && i.z==centre.z) result=value;
    });
    return result;
  }
};

void grazing_and_clear() {
  Fixture f(RayPolicy::Surface);
  f.update(f.origin,{f.target});
  const float seed=f.odds();
  for (int i=0; i<100; ++i) f.update(f.origin,{{.03,.01,.51}});
  require(f.odds()==seed, "same-plane return changed occupied voxel");
  const Vec3 above{.01,.01,.85}, through{.01,.01,.2};
  for (int i=0; i<4; ++i) f.update(above,{through});
  require(!f.grid.occupied(f.centre), "vertical through evidence did not clear");
  f.update(above,{through,f.target});
  require(f.grid.occupied(f.centre), "same-frame hit did not win");
}

void uncertain_floor_and_order() {
  Fixture f(RayPolicy::Surface);
  f.update(f.origin,{f.target});
  for (int i=0;i<100;++i) f.update(f.origin,{{.09,.01,.51}});
  require(std::abs(f.odds()-.15f)<1e-6f, "ambiguous ray broke the floor");
  const Vec3 from{-.05,.01,.52}, grazing{.03,.01,.51}, through{.35,.01,.46};
  for (auto endpoints : {std::vector<Vec3>{grazing,through}, std::vector<Vec3>{through,grazing}}) {
    Fixture mixed(RayPolicy::Surface);
    mixed.update(from,{mixed.target});
    const float before=mixed.odds();
    mixed.update(from,endpoints);
    require(std::abs(mixed.odds()-before-octomap::logodds(.4))<1e-6f,
            "through ray must win independent of endpoint order");
  }
}

void confirmed_surface(RayPolicy policy) {
  Fixture f(policy);
  const Vec3 neighbor_x{.03,.01,.51}, neighbor_y{.01,.03,.51};
  for (int i=0; i<8; ++i) f.update(f.origin,{f.target,neighbor_x,neighbor_y});
  const auto saturated=f.odds();
  for (int i=0; i<40; ++i) f.update(f.origin,{neighbor_x});
  require(f.odds()==saturated,"confirmed top disappeared under repeated grazing");
  const Vec3 above{.01,.01,.85}, through{.01,.01,.2};
  for (int i=0; i<9; ++i) f.update(above,{through});
  require(!f.grid.occupied(f.centre),"confirmed top remained after repeated penetration");

  Fixture isolated(policy);
  isolated.update(f.origin,{f.target});
  for (int i=0; i<4; ++i) isolated.update(f.origin,{neighbor_x});
  require(!isolated.grid.occupied(f.centre),"isolated endpoint incorrectly protected");
}

void contested_clearance() {
  Fixture f(RayPolicy::BoundedSurface);
  const Vec3 above{.01,.01,.85}, through{.01,.01,.2};
  const std::vector<Vec3> contested{through,{.05,.01,.51},{-.03,.01,.51},
                                    {.01,.05,.51},{.01,-.03,.51}};
  f.update(above,{f.target});
  for (int i=0; i<4; ++i) f.update(above,contested);
  require(f.grid.occupied(f.centre),"early clearance despite surrounding current hits");
  for (int i=4; i<28; ++i) f.update(above,contested);
  require(!f.grid.occupied(f.centre),"persistent penetration failed to clear a contested voxel");

  for (const auto& border : std::vector<std::vector<Vec3>>{
          {through,{.05,.01,.51},{-.03,.01,.51},{.01,.05,.51}},
          {through,{.05,.01,.51},{-.03,.01,.51},{.01,.05,.519},{.01,-.03,.501}}}) {
    Fixture gap(RayPolicy::BoundedSurface);
    gap.update(above,{f.target});
    for (int i=0; i<3; ++i) gap.update(above,border);
    require(!gap.grid.occupied(gap.centre),"partial or uneven neighbors delayed clearance");
  }

  Fixture horizontal(RayPolicy::BoundedSurface);
  const Vec3 side{-.35,.01,.51}, beyond{.35,.01,.51};
  for (int i=0; i<8; ++i)
    horizontal.update(above,{f.target,{.03,.01,.51},{.01,.03,.51}});
  for (int i=0; i<9; ++i) horizontal.update(side,{beyond});
  require(!horizontal.grid.occupied(f.centre),"confirmed patch blocked a distant pass-through");
}

void edge_clearance() {
  using ray_evidence::Miss;
  const Vec3 eye{-.3,.01,.587}, delta{.7,0.,-.15}, end{.4,.01,.437}, centre{.01,.01,.51};
  require(ray_evidence::classify(eye,delta,end,centre,.01,.51,true,true)==Miss::Grazing,
          "far endpoint erased a plane below the in-cell segment");
  require(ray_evidence::classify(eye,delta,end,centre,.01,.51,true,false)==Miss::Through,
          "unconfirmed plane suppressed clearance");
  Fixture f(RayPolicy::BoundedSurface);
  const Vec3 across{.05,.01,.51}, beside{.01,.03,.51};
  f.update(f.origin,{f.target,across,beside});
  for (int i=0; i<60; ++i) f.update(f.origin,{across,beside});
  require(f.grid.occupied(f.centre),"weak but corroborated edge erased by grazing rays");
  const Vec3 above{.01,.01,.85}, through{.01,.01,.2};
  for (int i=0; i<9; ++i) f.update(above,{through,across,beside});
  require(!f.grid.occupied(f.centre),"live neighbours masked a direct penetration");

  f.grid.reset();
  f.update(f.origin,{f.target});
  for (int i=0; i<4; ++i) f.update(f.origin,{across});
  require(!f.grid.occupied(f.centre),"reset retained a neighbouring patch");
  Fixture removed(RayPolicy::BoundedSurface);
  removed.update(f.origin,{f.target,across,beside});
  for (int i=0; i<8; ++i) removed.update(f.origin,{{.09,.01,.51}});
  require(!removed.grid.occupied(f.centre),"old patch alone suppressed fresh misses");

  Fixture sparse(RayPolicy::BoundedSurface);
  sparse.update(f.origin,{f.target,{.03,-.01,.51},{.05,.05,.51}});
  for (int i=0; i<8; ++i) sparse.update({-.3,-.3,.55},{{.05,.05,.51}});
  require(sparse.grid.occupied(f.centre),"non-collinear diagonal returns lost an edge");
  Fixture line(RayPolicy::BoundedSurface);
  line.update(f.origin,{f.target,{.03,.03,.51},{.05,.05,.51}});
  for (int i=0; i<8; ++i) line.update({-.3,-.3,.55},{{.05,.05,.51}});
  require(!line.grid.occupied(f.centre),"one diagonal line established a plane");
}

void policy_boundaries() {
  Fixture f(RayPolicy::Surface);
  f.update(f.origin,{f.target});
  f.policy=RayPolicy::Repeat;
  bool rejected=false;
  try { f.update(f.origin,{f.target}); }
  catch(const Error& e) { rejected=std::string(e.what())=="RAY_POLICY_CHANGED_WITHOUT_RESET"; }
  require(rejected,"policy change reused evidence");
  rejected=false;
  try { f.grid.serialize(); }
  catch(const Error& e) { rejected=std::string(e.what())=="OFFLINE_RAY_POLICY_NOT_SERIALIZABLE"; }
  require(rejected,"lossy checkpoint exported");
}

void bucket_changes() {
  using ray_evidence::signature;
  const Vec3 eye{}, ray{1.,0.,0.};
  const auto base=signature(eye,ray);
  require(base==signature({.00001,0.,0.},{1.,.0001,0.}), "same bucket split");
  require(base!=signature({.005,0.,0.},ray), "origin change missed");
  require(base!=signature(eye,{1.,.004,0.}), "angle change missed");
  require(base!=signature(eye,{1.03,0.,0.}), "range change missed");
  for (auto policy : {RayPolicy::Repeat, RayPolicy::SurfaceRepeat}) {
    Fixture f(policy);
    const Vec3 above{.01,.01,.85}, through{.01,.01,.2};
    f.update(above,{f.target});
    f.update(above,{through});
    const auto first=f.odds();
    for (int i=0;i<30;++i) f.update(above,{through});
    require(f.odds()==first,"duplicate signature counted twice");
    f.update(above,{{.01,.01,.12}});
    require(f.odds()<first,"changed range ignored");
    f.update(above,{f.target});
    const auto restored=f.odds();
    f.update(above,{{.01,.01,.12}});
    require(f.odds()<restored,"hit did not invalidate signature");
    f.grid.reset();
    f.update(above,{{.01,.01,.12}});
    require(f.odds()<0,"reset retained signature");
  }
}
}  // namespace

int main() {
  grazing_and_clear();
  uncertain_floor_and_order();
  bucket_changes();
  confirmed_surface(RayPolicy::ConfirmedSurface);
  confirmed_surface(RayPolicy::BoundedSurface);
  contested_clearance();
  edge_clearance();
  policy_boundaries();
  std::cout << "ray evidence checks passed\n";
}
