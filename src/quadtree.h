#pragma once
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include "dem.h"

// Piramide QuadTree de elevaciones maximas (construccion bottom-up en O(W*H))
// Infinity marca bloques con NoData para no descartarlos erroneamente.
namespace tm_core {

struct PyrLevel {
    int w = 0;
    int h = 0;
    std::vector<float> m;
};

struct MaxPyramid {
    std::vector<PyrLevel> levels;

    void build(const DEM& dem) {
        levels.clear();
        PyrLevel base;
        base.w = dem.w;
        base.h = dem.h;
        base.m = dem.data;
        levels.push_back(std::move(base));

        while (levels.back().w > 2 || levels.back().h > 2) {
            const PyrLevel& p = levels.back();
            PyrLevel cur;
            cur.w = (p.w + 1) / 2;
            cur.h = (p.h + 1) / 2;
            cur.m.resize(static_cast<size_t>(cur.w) * cur.h);

            for (int y = 0; y < cur.h; y++) {
                for (int x = 0; x < cur.w; x++) {
                    float v = -std::numeric_limits<float>::infinity();
                    bool unknown = false;
                    for (int dy = 0; dy < 2; dy++) {
                        int yy = 2 * y + dy;
                        if (yy >= p.h) continue;
                        for (int dx = 0; dx < 2; dx++) {
                            int xx = 2 * x + dx;
                            if (xx >= p.w) continue;
                            float q = p.m[static_cast<size_t>(yy) * p.w + xx];
                            if (!std::isfinite(q)) {
                                unknown = true;
                            } else if (q > v) {
                                v = q;
                            }
                        }
                    }
                    cur.m[static_cast<size_t>(y) * cur.w + x] =
                        unknown ? std::numeric_limits<float>::infinity() : v;
                }
            }
            levels.push_back(std::move(cur));
        }
    }

    // Maximo en el bbox inclusivo [x0..x1] x [y0..y1] en el nivel L; Infinity = NoData
    double queryMax(int L, int x0, int y0, int x1, int y1) const {
        if (levels.empty()) return std::numeric_limits<double>::infinity();
        L = std::max(0, std::min(L, static_cast<int>(levels.size()) - 1));
        const PyrLevel& lv = levels[L];
        int ix0 = std::max(0, x0 >> L);
        int iy0 = std::max(0, y0 >> L);
        int ix1 = std::min(lv.w - 1, x1 >> L);
        int iy1 = std::min(lv.h - 1, y1 >> L);
        double v = -1e9;
        for (int y = iy0; y <= iy1; y++) {
            size_t row = static_cast<size_t>(y) * lv.w;
            for (int x = ix0; x <= ix1; x++) {
                float q = lv.m[row + x];
                if (!std::isfinite(q)) return std::numeric_limits<double>::infinity();
                if (q > v) v = q;
            }
        }
        return v;
    }

    int maxLevel() const {
        return levels.empty() ? 0 : static_cast<int>(levels.size()) - 1;
    }
};

} // namespace tm_core
