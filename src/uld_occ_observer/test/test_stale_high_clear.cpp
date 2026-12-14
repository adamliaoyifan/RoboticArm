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

// Mirrors the closed5 s4 geometry: a stale surface recorded in the bottom
// sliver of a voxel band while the genuine top sits in the cell below.
// Cell z band [0.50, 0.52], recorded plane 0.5015, genuine top 0.4944.
struct Fixture {
  UldDomain domain{{"geometry","test",1.,1.,0.,1.,{}}, .02};
  OccupancyGrid grid{.02};
  OccupancyDiagnostic diagnostic{ProfileMode::Off};
  OccupancyScan scan;
  const CellIndex centre{25,25,25};
  const Vec3 above{.005,.015,.85};
  const Vec3 stale_hit{.01,.01,.5015};
  const Vec3 across{.03,.01,.5015}, beside{.01,.03,.5015};
  const Vec3 below_hit{.01,.01,.4944};

  void update(Vec3 from, std::vector<Vec3> endpoints) {
    grid.collect(scan, from, endpoints, domain,
                 {false,nullptr,0.,true,RayPolicy::BoundedSurface}, diagnostic);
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

void establish(Fixture& f) {
  f.update(f.above,{f.stale_hit,f.across,f.beside});
  require(f.grid.occupied(f.centre), "stale band failed to establish");
}

// A recorded plane in the voxel's bottom sliver with the genuine surface now
// below the cell: every traversing return lands just below the record and
// must prove traversal instead of protecting the stale cell forever.
void stale_high_clears() {
  Fixture f;
  establish(f);
  const float seeded = f.odds();
  require(seeded > 0.f, "stale band not occupied after establishment");
  for (int i=0; i<12; ++i) f.update(f.above,{f.below_hit});
  require(!f.grid.occupied(f.centre), "stale high cell survived lower same-column returns");
  const float after = f.odds();
  require(!(after > 0.f), "stale high cell kept positive odds after traversal proof");
}

// Negative control: while current same-plane returns still support the
// recorded height, a lower return in one column must not erode the patch.
void supported_surface_holds() {
  Fixture f;
  establish(f);
  for (int i=0; i<12; ++i) f.update(f.above,{f.across,f.beside,f.below_hit});
  require(f.grid.occupied(f.centre), "supported plane eroded by same-frame lower return");
}

// Negative control: a return in the ADJACENT column just below this cell's
// floor is not same-column traversal. The ray exits sideways, so grazing
// protection must hold for the visited cell: its odds stay exactly at the
// establishment value. (Later frames cascade through the pre-existing
// uncorroborated-cell path shared with the old code, so the window checked
// is before that cascade.)
void adjacent_touching_return_holds() {
  Fixture f;
  establish(f);
  const float seeded = f.odds();
  const Vec3 side_origin{-.05,.01,.55}, adjacent_below{.03,.01,.499};
  for (int i=0; i<3; ++i) {
    f.update(side_origin,{adjacent_below});
    require(f.odds()==seeded,
            "adjacent-column return just below the floor eroded the cell");
  }
}

// The genuine lower surface itself must establish and stay occupied.
void lower_surface_establishes() {
  Fixture f;
  establish(f);
  for (int i=0; i<3; ++i) f.update(f.above,{f.below_hit});
  require(f.grid.occupied(CellIndex{25,25,24}),
          "genuine lower surface failed to establish under traversal evidence");
}
}  // namespace

int main() {
  stale_high_clears();
  supported_surface_holds();
  adjacent_touching_return_holds();
  lower_surface_establishes();
  std::cout << "stale high clearance checks passed\n";
}
