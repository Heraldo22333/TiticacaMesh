#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
#include <numeric>

// KD-Tree 2D para busqueda por rango radial R_max en coordenadas metricas (X, Y)
namespace tm_core {

struct KDPoint {
    int id = 0;
    double X = 0.0;
    double Y = 0.0;
};

class KDTree2D {
    struct Node {
        int pointIdx = -1;
        int axis = 0; // 0 = X, 1 = Y
        int left = -1;
        int right = -1;
    };

    std::vector<KDPoint> pts_;
    std::vector<Node> nodes_;
    int root_ = -1;

    int buildRec(std::vector<int>& idx, int lo, int hi, int depth) {
        if (lo >= hi) return -1;
        int ax = depth & 1;
        int mid = lo + (hi - lo) / 2;
        std::nth_element(idx.begin() + lo, idx.begin() + mid, idx.begin() + hi,
            [&](int a, int b) {
                return ax == 0 ? (pts_[a].X < pts_[b].X) : (pts_[a].Y < pts_[b].Y);
            });
        int myIdx = static_cast<int>(nodes_.size());
        nodes_.push_back(Node{idx[mid], ax, -1, -1});
        int l = buildRec(idx, lo, mid, depth + 1);
        int r = buildRec(idx, mid + 1, hi, depth + 1);
        nodes_[myIdx].left = l;
        nodes_[myIdx].right = r;
        return myIdx;
    }

    void rangeRec(int ni, double qx, double qy, double r, double r2,
                  std::vector<int>& out, long long& vis) const {
        if (ni < 0) return;
        vis++;
        const Node& n = nodes_[ni];
        const KDPoint& p = pts_[n.pointIdx];
        double dx = p.X - qx;
        double dy = p.Y - qy;
        if (dx * dx + dy * dy <= r2) out.push_back(n.pointIdx);

        double diff = (n.axis == 0) ? (qx - p.X) : (qy - p.Y);
        int first = (diff < 0.0) ? n.left : n.right;
        int second = (diff < 0.0) ? n.right : n.left;
        rangeRec(first, qx, qy, r, r2, out, vis);
        if (std::abs(diff) <= r) rangeRec(second, qx, qy, r, r2, out, vis);
    }

public:
    mutable long long visited = 0;

    void build(const std::vector<KDPoint>& points) {
        pts_ = points;
        nodes_.clear();
        nodes_.reserve(points.size());
        visited = 0;
        std::vector<int> idx(points.size());
        std::iota(idx.begin(), idx.end(), 0);
        root_ = buildRec(idx, 0, static_cast<int>(idx.size()), 0);
    }

    std::vector<int> range(double X, double Y, double radius) const {
        std::vector<int> out;
        rangeRec(root_, X, Y, radius, radius * radius, out, visited);
        return out;
    }
};

} // namespace tm_core
