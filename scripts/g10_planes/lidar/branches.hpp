#include <iomanip>
#include <map>
struct Beam {
  int index, cell, layer;
};
std::vector<Beam> rays[708];
std::ofstream report;
void load_rays() {
  std::ifstream f("targets.txt");
  int i;
  Beam a;
  while (f >> i >> a.index >> a.cell >> a.layer) {
    if (i < 0 || i >= 708)
      throw std::runtime_error("bad ray frame");
    rays[i].push_back(a);
  }
  report.open("rays.csv");
  report << "frame,index,cell,z,old,prior_mm,broad,flat,initial,bounded,under,"
            "override,kind,selected,near_hit,contested,distance_mm\n";
  report << std::setprecision(12);
}
void diagnose(int i, const UldDomain &d, const OccupancyGrid &g,
              const OccupancyScan &s, const std::vector<Vec3> &pts, Vec3 o) {
  using namespace ray_evidence;
  const auto &heights = g.measured_z();
  std::map<int, std::pair<int, int>> check;
  for (auto a : rays[i]) {
    CellIndex c{a.cell % 65, a.cell / 65, a.layer};
    auto k = key_from_cell_index(c);
    auto h = heights.find(k);
    auto p = pts.at(a.index), ctr = d.center(c);
    Vec3 delta{p.x - o.x, p.y - o.y, p.z - o.z};
    bool old = g.occupied(c), has = h != heights.end();
    double z = has ? h->second : NAN;
    bool broad = has && corroborated(heights, k, z, 2, .005);
    int flat = -1, before = -1, mid = -1, changed = 0, kind = -1;
    auto land = d.index_of(p);
    bool under = land && land->x == c.x && land->y == c.y && p.z < ctr.z - .005;
    if (broad) {
      flat = corroborated(heights, k, z, 1, .001);
      auto r = classify(o, delta, p, ctr, .005, z, p.z < 2., flat);
      before = int(r);
      r = bounded(r, o, delta, ctr, .01, z);
      mid = int(r);
      if (under && r == Miss::Grazing) {
        changed = 1;
        r = Miss::Uncertain;
      }
      kind = int(r);
    }
    auto found = s.misses_.find(k);
    int selected = found == s.misses_.end() ? -1 : int(found->second.kind);
    if (!check.count(a.cell))
      check[a.cell] = {-1, selected};
    auto &best = check.at(a.cell).first;
    best = std::max(best, kind);
    bool nearby = false;
    if (has)
      for (int dx = -2; dx <= 2; ++dx)
        for (int dy = -2; dy <= 2; ++dy) {
          octomap::OcTreeKey nb(k[0] + dx, k[1] + dy, k[2]);
          auto hit = s.hit_z_.find(nb);
          if (hit != s.hit_z_.end() && std::abs(hit->second - z) <= .005)
            nearby = true;
        }
    report << i << ',' << a.index << ',' << a.cell << ',' << a.layer << ','
           << old << ',' << (z - .53) * 1000 << ',' << broad << ',' << flat
           << ',' << before << ',' << mid << ',' << under << ',' << changed
           << ',' << kind << ',' << selected << ',' << nearby << ','
           << contested(s.hit_z_, k) << ','
           << 1000 * std::hypot(p.x - ctr.x, p.y - ctr.y, p.z - ctr.z) << '\n';
  }
  for (auto entry : check)
    if (entry.second.first != entry.second.second)
      throw std::runtime_error("ray vs native mismatch");
  if (!report.good())
    throw std::runtime_error("trace write failed");
}
