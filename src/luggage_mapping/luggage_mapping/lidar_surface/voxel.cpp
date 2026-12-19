// G10 offline only. The bin index groups returns but never replaces measured XYZ.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <cstdint>
#include <vector>

namespace py = pybind11;
namespace {
constexpr int width = 149, height = 197;
constexpr double cell = .01;
constexpr int radius = 2;  // Peak spans five vertical bins at most.
constexpr int min_hits = 3;
struct Moment {
    int count = 0;
    int first = std::numeric_limits<int>::max(), last = -1;
    double x = 0, y = 0, z = 0, zz = 0;
    void add(const Moment& m) {
        count += m.count;
        first = std::min(first, m.first);
        last = std::max(last, m.last);
        x += m.x; y += m.y; z += m.z; zz += m.zz;
    }
    double variance() const {
        return std::max(0., zz/count - (z/count)*(z/count));
    }
};
struct Bin {
    int layer;
    Moment stats;
};
struct Column {
    std::vector<Bin> bins;
    int peak_level = -1;
    bool dirty = true;
    void insert(int level, const Moment& point) {
        auto it = std::lower_bound(bins.begin(), bins.end(), level,
                                   [](const Bin& a, int b){return a.layer < b;});
        if (it == bins.end() || it->layer != level)
            it = bins.insert(it, {level, {}});
        it->stats.add(point);
        dirty = true;
    }
    void refresh(std::array<double, 8>& estimate) {
        if (!dirty) return;
        dirty = false;
        peak_level = -1;
        estimate.fill(std::numeric_limits<double>::quiet_NaN());
        estimate[4] = estimate[5] = estimate[6] = estimate[7] = 0;
        if (bins.empty()) return;
        Moment peak;
        int center = -1;
        for (auto& b : bins) {
            estimate[5] += b.stats.count;
            Moment m;
            for (auto& other : bins)
                if (std::abs(b.layer-other.layer) <= radius) m.add(other.stats);
            if (m.count > peak.count ||
                (m.count == peak.count && m.variance() < peak.variance())) {
                peak = m;
                center = b.layer;
            }
        }
        // Require repeated scans. One dense scan does not establish a surface.
        if (peak.count < min_hits || peak.first == peak.last) return;
        peak_level = center;
        int rival = 0;
        for (auto& b : bins) {
            if (std::abs(b.layer-center) <= 2*radius) continue;
            int count = 0;
            for (auto& other : bins)
                if (std::abs(b.layer-other.layer) <= radius) count += other.stats.count;
            rival = std::max(rival, count);
        }
        estimate = {peak.x/peak.count, peak.y/peak.count, peak.z/peak.count,
                    std::sqrt(peak.variance())*1000., double(peak.count), estimate[5],
                    double(rival)/peak.count, double(peak.last)};
    }
};

class VoxelMap {
    std::vector<Column> columns{height*width};
    // Keep the cold snapshot cache out of the per-return update path.
    std::vector<std::array<double, 8>> estimates{height*width};
    // Append in frame order. Materialize distinct peak-frame counts only
    // after the winning bin is known, including when a later peak takes over.
    struct Hit { uint16_t column; uint8_t level; };
    std::vector<Hit> hits;
    std::vector<std::pair<int64_t, size_t>> ends;
    int frame = 0;
    double zmax;
public:
    explicit VoxelMap(double limit) : zmax(limit) {
        if (!(limit > 0 && limit <= 1.587)) throw std::invalid_argument("cargo ceiling");
    }
    int update(py::array_t<float, py::array::c_style | py::array::forcecast> xyz, int64_t stamp) {
        if (xyz.ndim()!=2 || xyz.shape(1)!=3) throw std::invalid_argument("expected N x 3");
        auto points = xyz.unchecked<2>();
        int used = 0;
        ++frame;
        for (py::ssize_t i = 0; i < xyz.shape(0); ++i) {
            const double x = points(i,0), y = points(i,1), z = points(i,2);
            if (!(x >= -.745 && x < .745 && y >= -.985 && y < .985 && z >= 0 && z < zmax)) continue;
            const int col = int((x+.745)/cell), row = int((y+.985)/cell);
            if (col >= width || row >= height) continue;
            auto index = static_cast<uint16_t>(row*width+col);
            auto level = static_cast<uint8_t>(z/cell);
            hits.push_back({index, level});
            columns[index].insert(level, {1, frame, frame, x,y,z,z*z});
            ++used;
        }
        ends.emplace_back(stamp, hits.size());
        return used;
    }
    py::array_t<int64_t> provenance() {
        py::array_t<int64_t> grid({3,height,width});
        auto count = grid.mutable_data();
        auto first = count + height*width;
        auto last = first + height*width;
        std::fill(count, last + height*width, 0);
        for (int i = 0; i < width*height; ++i) columns[i].refresh(estimates[i]);
        size_t cursor = 0;
        std::vector<int64_t> seen(height*width);
        for (auto [stamp, end] : ends) {
            while (cursor < end) {
                auto [i, level] = hits[cursor++];
                int center = columns[i].peak_level;
                if (center < 0 || std::abs(level-center) > radius || seen[i] == stamp) continue;
                seen[i] = stamp;
                if (!count[i] || stamp < first[i]) first[i] = stamp;
                last[i] = std::max(last[i], stamp);
                ++count[i];
            }
        }
        return grid;
    }
    py::array_t<double> snapshot() {
        py::array_t<double> grid({8,height,width});
        auto raster = grid.mutable_unchecked<3>();
        for (int i = 0; i < width*height; ++i) {
            Column& c = columns[i];
            c.refresh(estimates[i]);
            for (int j = 0; j < 8; ++j) raster(j,i/width,i%width) = estimates[i][j];
        }
        return grid;
    }
};
}  // namespace

PYBIND11_MODULE(_g10_voxel, module) {
    py::class_<VoxelMap>(module, "VoxelMap")
        .def(py::init<double>())
        .def("update", &VoxelMap::update)
        .def("provenance", &VoxelMap::provenance)
        .def("snapshot", &VoxelMap::snapshot);
}
