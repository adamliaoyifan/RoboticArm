#include <algorithm>
#include <array>
#include <limits>
#include <numeric>
#include <vector>

#include <fcl/narrowphase/detail/primitive_shape_algorithm/triangle_distance.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using Vec = Eigen::Vector3d;
using Point = std::array<double, 3>;

struct Node {
  Vec centre, half;
  int begin, end, left = -1, right = -1;
};

class Tree {
  py::buffer_info buffer_;
  const double * points_;
  std::vector<int> indices_;
  std::vector<Node> nodes_;

  int build(int first, int end) {
    Vec lo = vertex(first, 0), hi = lo;
    for (int i = first; i < end; ++i) {
      for (int j = 0; j < 3; ++j) {
        const Vec v = vertex(i, j);
        lo = lo.cwiseMin(v);
        hi = hi.cwiseMax(v);
      }
    }
    const int id = nodes_.size();
    nodes_.push_back({(lo + hi) / 2, (hi - lo) / 2, first, end});
    if (end - first > 4) {
      Eigen::Index axis;
      (hi - lo).maxCoeff(&axis);
      const int middle = (first + end) / 2;
      const auto centre = [&](int face) {
        const double * p = points_ + face * 9 + axis;
        return p[0] + p[3] + p[6];
      };
      std::nth_element(indices_.begin()+first, indices_.begin()+middle, indices_.begin()+end,
                       [&](int a, int b) { return centre(a) < centre(b); });
      const int left = build(first, middle);
      const int right = build(middle, end);
      nodes_[id].left = left;
      nodes_[id].right = right;
    }
    return id;
  }

public:
  explicit Tree(py::buffer points) : buffer_(points.request()), points_(static_cast<double*>(buffer_.ptr)) {
    if (buffer_.ndim != 2 || buffer_.shape[1] != 3 || !buffer_.shape[0] || buffer_.shape[0]%3 ||
        buffer_.format != py::format_descriptor<double>::format() ||
        buffer_.strides[0] != 3*sizeof(double) || buffer_.strides[1] != sizeof(double))
      throw std::invalid_argument("Expected contiguous double triangle vertices");
    if (!std::all_of(points_, points_ + 3 * buffer_.shape[0],
                     [](double x) { return std::isfinite(x); }))
      throw std::invalid_argument("Nonfinite mesh vertex");
    indices_.resize(buffer_.shape[0]/3);
    std::iota(indices_.begin(), indices_.end(), 0);
    nodes_.reserve(indices_.size());
    build(0, indices_.size());
  }
  Vec vertex(int i, int j) const {
    return Eigen::Map<const Vec>(points_ + indices_[i]*9 + 3*j);
  }
  const Node & node(int id) const { return nodes_[id]; }
};

struct Query {
  const Tree & a;
  const Tree & b;
  Eigen::Matrix3d rotation;
  Vec translation;
  Eigen::Matrix3d absolute;
  double best;
  Vec p = Vec::Zero(), q = Vec::Zero();
  std::array<Point,3> first_face{}, second_face{};

  double lower(int i, int j) const {
    const auto & x = a.node(i);
    const auto & y = b.node(j);
    const Vec delta = rotation * y.centre + translation - x.centre;
    const Vec u = delta.cwiseAbs() - x.half - absolute * y.half;
    const Vec v = (rotation.transpose()*delta).cwiseAbs() - y.half - absolute.transpose()*x.half;
    return std::max(u.cwiseMax(0.).squaredNorm(), v.cwiseMax(0.).squaredNorm());
  }

  void visit(int i, int j) {
    const auto & x = a.node(i);
    const auto & y = b.node(j);
    if (x.left < 0 && y.left < 0) {
      for (int s = y.begin; s < y.end; ++s) {
        Vec second[3];
        for (int k = 0; k < 3; ++k) second[k] = rotation * b.vertex(s,k) + translation;
        const Vec lo = second[0].cwiseMin(second[1]).cwiseMin(second[2]);
        const Vec hi = second[0].cwiseMax(second[1]).cwiseMax(second[2]);
        for (int t = x.begin; t < x.end; ++t) {
          Vec first[3], u, v;
          for (int k = 0; k < 3; ++k) first[k] = a.vertex(t,k);
          const Vec first_lo = first[0].cwiseMin(first[1]).cwiseMin(first[2]);
          const Vec first_hi = first[0].cwiseMax(first[1]).cwiseMax(first[2]);
          const Vec gap = (first_lo - hi).cwiseMax(lo - first_hi).cwiseMax(0.);
          if (gap.squaredNorm() > best * best + 1e-15) continue;
          double d = fcl::detail::TriangleDistance<double>::triDistance(first, second, u, v);
          if (!std::isfinite(d)) throw std::runtime_error("Nonfinite triangle distance");
          if (d < best) {
            best = d;
            if (best == 0) {
              for (int k = 0; k < 3; ++k) {
                std::copy_n(first[k].data(), 3, first_face[k].data());
                std::copy_n(second[k].data(), 3, second_face[k].data());
              }
              return;
            }
            p = u;
            q = v;
          }
        }
      }
      return;
    }
    bool split_a = y.left < 0 || (x.left >= 0 && x.half.squaredNorm() >= y.half.squaredNorm());
    int left = split_a ? x.left : y.left;
    int right = split_a ? x.right : y.right;
    auto bound = [&](int child) { return split_a ? lower(child,j) : lower(i,child); };
    double l = bound(left), r = bound(right);
    if (l > r) {
      std::swap(l, r);
      std::swap(left, right);
    }
    auto descend = [&](int child, double d) {
      if (best > 0 && d <= best * best + 1e-15)
        visit(split_a ? child : i, split_a ? j : child);
    };
    descend(left,l);
    descend(right,r);
  }
};

PYBIND11_MODULE(newton_distance, m) {
  py::class_<Tree>(m, "Tree").def(py::init<py::buffer>());
  m.def("distance", [](const Tree & a, const Tree & b, const std::array<Point,3> & rows,
                       const Point & offset, double bound) {
    Eigen::Matrix3d rotation;
    for (int i = 0; i < 3; ++i) rotation.row(i) = Eigen::Map<const Vec>(rows[i].data()).transpose();
    Query query{a, b, rotation, Eigen::Map<const Vec>(offset.data()), rotation.cwiseAbs(), bound};
    query.visit(0,0);
    auto point = [](const Vec & v) { return Point{v.x(), v.y(), v.z()}; };
    if (query.best == 0) return py::make_tuple(0., query.first_face, query.second_face);
    return py::make_tuple(query.best, point(query.p), point(query.q));
  });
}
