#pragma once
#include <cmath>
#include <vector>
#include <limits>
#include <algorithm>
#include <utility>
#include <string>
#include "dem.h"
#include "quadtree.h"

// Modelo fisico de propagacion RF: curvatura terrestre k, 1a Zona de Fresnel,
// comprobacion jerarquica acelerada por la piramide QuadTree, perfil completo y link budget.
namespace tm_core {

struct RFOptions {
    double fMHz    = 5800.0;
    double k       = 4.0 / 3.0;
    double fresnel = 0.60;
    double hTerm   = 15.0;
    double hRep    = 30.0;
    double rMax    = 12000.0;
    double peakWin = 450.0;
    double minProm = 25.0;
    double minSep  = 700.0;
    int    maxCand = 140;
    double ptx     = 27.0;
    double gant    = 23.0;
    double loss    = 3.0;
    double sens    = -80.0;
};

struct NetNode {
    int id = 0;
    std::string name;
    char type = 'T'; // 'T' = localidad terminal, 'C' = pico candidato (Steiner)
    double fx = 0.0;
    double fy = 0.0;
    double g  = 0.0; // elevacion del terreno (m)
    double h  = 15.0;// altura de torre (m)
    double prom = 0.0;
    double X  = 0.0; // metros locales para KD-Tree
    double Y  = 0.0;
};

struct SolveStats {
    long long quad = 0;
    long long exact = 0;
    long long uniform = 0;
    long long kdVisited = 0;
    long long pairsAll = 0;
    long long pairsKD = 0;
    long long vis = 0;
    long long scanned = 0;
    long long rawPeaks = 0;
    double timeCandMs = 0.0;
    double timeKdMs = 0.0;
    double timeLosMs = 0.0;
    double timeSteinerMs = 0.0;
    double totalMs = 0.0;
};

struct LinkGeom {
    double D = 0.0;
    double lam = 0.0;
    double kR = 0.0;
    double Za = 0.0;
    double Zb = 0.0;
    double dc = 0.0;
};

struct LinkBudget {
    double fspl = 0.0;
    double prx = 0.0;
    double margin = 0.0;
};

struct LinkProfile {
    double D = 0.0;
    double lam = 0.0;
    double minRatio = std::numeric_limits<double>::infinity();
    int minAt = 0;
    std::vector<double> d;
    std::vector<double> terr;
    std::vector<double> eff;
    std::vector<double> ray;
    std::vector<double> f1;
    std::vector<double> ratio;
};

inline LinkGeom linkGeom(const DEM& dem, const NetNode& a, const NetNode& b, const RFOptions& opt) {
    LinkGeom G;
    G.D   = dem.distCells(a.fx, a.fy, b.fx, b.fy);
    G.lam = C_LIGHT / (opt.fMHz * 1e6);
    G.kR  = opt.k * R_EARTH;
    G.Za  = a.g + a.h;
    G.Zb  = b.g + b.h;
    G.dc  = std::hypot(b.fx - a.fx, b.fy - a.fy);
    return G;
}

inline LinkBudget computeBudget(double D, const RFOptions& opt) {
    LinkBudget b;
    b.fspl   = 20.0 * std::log10(std::max(D, 1.0) / 1000.0) + 20.0 * std::log10(opt.fMHz) + 32.45;
    b.prx    = opt.ptx + 2.0 * opt.gant - opt.loss - b.fspl;
    b.margin = b.prx - opt.sens;
    return b;
}

// Comprobacion jerarquica de Linea de Vista + Fresnel usando la Piramide QuadTree de maximos
inline bool losCheck(const DEM& dem, const MaxPyramid& pyr,
                     const NetNode& a, const NetNode& b,
                     const RFOptions& opt, SolveStats* st) {
    LinkGeom G = linkGeom(dem, a, b, opt);
    double f = opt.fresnel;
    double D = G.D;
    if (D < 1.0) return true;
    if (!std::isfinite(G.Za) || !std::isfinite(G.Zb)) return false;

    int maxL = pyr.maxLevel();
    long long visited = 0, exact = 0;
    std::vector<std::pair<double, double>> stk;
    stk.reserve(64);
    stk.emplace_back(0.0, 1.0);

    while (!stk.empty()) {
        auto seg = stk.back();
        stk.pop_back();
        double t0 = seg.first, t1 = seg.second;
        visited++;

        double lenC = (t1 - t0) * G.dc;
        double xa = a.fx + (b.fx - a.fx) * t0;
        double ya = a.fy + (b.fy - a.fy) * t0;
        double xb = a.fx + (b.fx - a.fx) * t1;
        double yb = a.fy + (b.fy - a.fy) * t1;

        double tm = std::min(std::max(0.5, t0), t1);
        double d1 = tm * D, d2 = D - d1;
        double bulgeMax = (d1 * d2) / (2.0 * G.kR);
        double f1Max = std::sqrt(G.lam * d1 * d2 / D);
        double LB = std::min(G.Za + (G.Zb - G.Za) * t0, G.Za + (G.Zb - G.Za) * t1) - bulgeMax - f * f1Max;

        int L = std::min(maxL, std::max(0, static_cast<int>(std::floor(std::log2(std::max(1.0, lenC))))));
        double mx = pyr.queryMax(
            L,
            static_cast<int>(std::floor(std::min(xa, xb))) - 1,
            static_cast<int>(std::floor(std::min(ya, yb))) - 1,
            static_cast<int>(std::ceil(std::max(xa, xb))) + 1,
            static_cast<int>(std::ceil(std::max(ya, yb))) + 1
        );

        // Si el maximo del cuadrante esta debajo de la cota inferior del Fresnel: PODA TOTAL
        if (mx < LB) continue;

        if (lenC <= 3.0) {
            int n = std::max(1, static_cast<int>(std::ceil(lenC * 2.0)));
            for (int k = 0; k <= n; k++) {
                double t = t0 + (t1 - t0) * k / n;
                exact++;
                double e1 = t * D, e2 = D - e1;
                if (e1 < 15.0 || e2 < 15.0) continue;
                double ground = dem.at(a.fx + (b.fx - a.fx) * t, a.fy + (b.fy - a.fy) * t);
                if (!std::isfinite(ground)) {
                    if (st) { st->quad += visited; st->exact += exact; st->uniform += static_cast<long long>(std::ceil(G.dc * 2.0)); }
                    return false;
                }
                double terr = ground + (e1 * e2) / (2.0 * G.kR);
                double ray = G.Za + (G.Zb - G.Za) * t;
                double F1 = std::sqrt(G.lam * e1 * e2 / D);
                if (ray - terr < f * F1) {
                    if (st) { st->quad += visited; st->exact += exact; st->uniform += static_cast<long long>(std::ceil(G.dc * 2.0)); }
                    return false;
                }
            }
        } else {
            double tmid = (t0 + t1) * 0.5;
            stk.emplace_back(tmid, t1);
            stk.emplace_back(t0, tmid);
        }
    }

    if (st) {
        st->quad += visited;
        st->exact += exact;
        st->uniform += static_cast<long long>(std::ceil(G.dc * 2.0));
    }
    return true;
}

// Perfil topografico completo para graficar en el cajon inferior y validar
inline LinkProfile computeProfile(const DEM& dem, const NetNode& a, const NetNode& b,
                                  const RFOptions& opt, int nMax = 700) {
    LinkGeom G = linkGeom(dem, a, b, opt);
    int n = std::max(60, std::min(nMax, static_cast<int>(std::ceil(G.dc * 2.0))));
    LinkProfile s;
    s.D = G.D;
    s.lam = G.lam;
    s.d.reserve(n + 1);
    s.terr.reserve(n + 1);
    s.eff.reserve(n + 1);
    s.ray.reserve(n + 1);
    s.f1.reserve(n + 1);
    s.ratio.reserve(n + 1);

    for (int k = 0; k <= n; k++) {
        double t = static_cast<double>(k) / n;
        double e1 = t * G.D, e2 = G.D - e1;
        double tr = dem.at(a.fx + (b.fx - a.fx) * t, a.fy + (b.fy - a.fy) * t);
        if (!std::isfinite(tr)) tr = dem.base;
        double bu = (e1 * e2) / (2.0 * G.kR);
        double ray = G.Za + (G.Zb - G.Za) * t;
        double F1 = (G.D > 1e-6 && e1 > 0.0 && e2 > 0.0) ? std::sqrt(G.lam * e1 * e2 / G.D) : 0.0;
        double r = (F1 > 0.01) ? (ray - tr - bu) / F1 : std::numeric_limits<double>::infinity();

        s.d.push_back(e1);
        s.terr.push_back(tr);
        s.eff.push_back(tr + bu);
        s.ray.push_back(ray);
        s.f1.push_back(F1);
        s.ratio.push_back(r);

        if (e1 >= 15.0 && e2 >= 15.0 && r < s.minRatio) {
            s.minRatio = r;
            s.minAt = k;
        }
    }
    if (!std::isfinite(s.minRatio)) s.minRatio = 10.0;
    return s;
}

} // namespace tm_core
