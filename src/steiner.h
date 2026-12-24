#pragma once
#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <functional>
#include <limits>
#include "dem.h"
#include "quadtree.h"
#include "kdtree.h"
#include "fresnel.h"

// Deteccion de picos candidatos (slidingExt separable O(W*H)) + Arbol de Steiner
// (KMB: Dijkstra + Cierre Metrico + Prim + Kruskal + poda de hojas + busqueda local 2->1 y 3->2)
namespace tm_core {

struct EdgeVis {
    int u = 0;
    int v = 0;
    double D = 0.0;
};

struct ActiveLink {
    int u = 0;
    int v = 0;
    double D = 0.0;
    double minRatio = 0.0;
    double fspl = 0.0;
    double prx = 0.0;
    double margin = 0.0;
};

struct SteinerResult {
    std::vector<EdgeVis> edges;
    std::vector<int> steiner;
    std::vector<int> isolated;
    std::vector<ActiveLink> links;
    double len = 0.0;
    int kmbRep = 0;
};

struct RunOutput {
    std::vector<NetNode> nodes;
    std::vector<std::pair<int, int>> pairs;
    std::vector<EdgeVis> vis;
    std::vector<EdgeVis> fail;
    SteinerResult res;
    SolveStats st;
    RFOptions opt;
    bool complete = false;
};

// Filtro de maximo/minimo deslizante separable en O(W*H) con cola monotonica
inline std::vector<float> slidingExt(const std::vector<float>& src, int w, int h, int r, bool isMax) {
    std::vector<float> tmp(static_cast<size_t>(w) * h);
    std::vector<float> out(static_cast<size_t>(w) * h);
    std::vector<int> dq(std::max(w, h) + 2);

    auto better = [&](float a, float b) { return isMax ? (a >= b) : (a <= b); };

    // Pasada horizontal
    for (int y = 0; y < h; y++) {
        int hd = 0, tl = 0;
        size_t row = static_cast<size_t>(y) * w;
        for (int i = 0; i < w + r; i++) {
            if (i < w) {
                float v = src[row + i];
                while (tl > hd && better(v, src[row + dq[tl - 1]])) tl--;
                dq[tl++] = i;
            }
            int c = i - r;
            if (c < 0) continue;
            while (dq[hd] < c - r) hd++;
            tmp[row + c] = src[row + dq[hd]];
        }
    }
    // Pasada vertical
    for (int x = 0; x < w; x++) {
        int hd = 0, tl = 0;
        for (int i = 0; i < h + r; i++) {
            if (i < h) {
                float v = tmp[static_cast<size_t>(i) * w + x];
                while (tl > hd && better(v, tmp[static_cast<size_t>(dq[tl - 1]) * w + x])) tl--;
                dq[tl++] = i;
            }
            int c = i - r;
            if (c < 0) continue;
            while (dq[hd] < c - r) hd++;
            out[static_cast<size_t>(c) * w + x] = tmp[static_cast<size_t>(dq[hd]) * w + x];
        }
    }
    return out;
}

inline std::vector<NetNode> findCandidates(const DEM& dem, double bx0, double by0, double bx1, double by1,
                                           const RFOptions& opt, long long& scanned, long long& rawPeaks) {
    int x0 = std::max(0, static_cast<int>(std::floor(bx0)));
    int y0 = std::max(0, static_cast<int>(std::floor(by0)));
    int x1 = std::min(dem.w - 1, static_cast<int>(std::ceil(bx1)));
    int y1 = std::min(dem.h - 1, static_cast<int>(std::ceil(by1)));
    if (x1 <= x0 + 2 || y1 <= y0 + 2) { scanned = 0; rawPeaks = 0; return {}; }

    int w = x1 - x0 + 1;
    int h = y1 - y0 + 1;
    std::vector<float> sub(static_cast<size_t>(w) * h);
    std::vector<float> low(static_cast<size_t>(w) * h);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            float v = dem.data[static_cast<size_t>(y + y0) * dem.w + (x + x0)];
            size_t idx = static_cast<size_t>(y) * w + x;
            sub[idx] = std::isfinite(v) ? v : -1e9f;
            low[idx] = std::isfinite(v) ? v :  1e9f;
        }
    }

    int r = std::max(2, static_cast<int>(std::round(opt.peakWin / dem.mx)));
    auto mxF = slidingExt(sub, w, h, r, true);
    auto mnF = slidingExt(low, w, h, r * 2, false);

    std::vector<NetNode> cands;
    for (int y = 1; y < h - 1; y++) {
        for (int x = 1; x < w - 1; x++) {
            size_t idx = static_cast<size_t>(y) * w + x;
            float v = dem.data[static_cast<size_t>(y + y0) * dem.w + (x + x0)];
            if (!std::isfinite(v) || v < mxF[idx]) continue;
            if (dem.hasLake && v <= dem.lake + 3.0) continue;
            double prom = v - mnF[idx];
            if (prom < opt.minProm) continue;
            NetNode n;
            n.type = 'C';
            n.fx = x + x0;
            n.fy = y + y0;
            n.g = v;
            n.prom = prom;
            n.h = opt.hRep;
            cands.push_back(n);
        }
    }
    scanned = static_cast<long long>(w) * h;
    rawPeaks = static_cast<long long>(cands.size());

    std::sort(cands.begin(), cands.end(), [](const NetNode& a, const NetNode& b) { return a.g > b.g; });

    std::vector<NetNode> keep;
    for (const auto& p : cands) {
        if (static_cast<int>(keep.size()) >= opt.maxCand) break;
        bool tooClose = false;
        for (const auto& q : keep) {
            if (dem.distCells(q.fx, q.fy, p.fx, p.fy) < opt.minSep) { tooClose = true; break; }
        }
        if (!tooClose) keep.push_back(p);
    }
    return keep;
}

namespace detail {

struct AdjItem { int to; double D; };

struct DijkstraOut {
    std::vector<double> dist;
    std::vector<int> prev;
};

inline DijkstraOut dijkstra(int N, const std::vector<std::vector<AdjItem>>& adj,
                            const std::vector<bool>& isT, int src) {
    DijkstraOut out;
    out.dist.assign(N, std::numeric_limits<double>::infinity());
    out.prev.assign(N, -1);
    std::vector<uint8_t> done(N, 0);
    using P = std::pair<double, int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
    out.dist[src] = 0.0;
    pq.emplace(0.0, src);

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (done[u]) continue;
        done[u] = 1;
        for (const auto& e : adj[u]) {
            double w = ((isT[u] ? 0.0 : 1.0) + (isT[e.to] ? 0.0 : 1.0)) * 0.5 + 1e-4 * (e.D / 1000.0);
            double nd = d + w;
            if (nd < out.dist[e.to]) {
                out.dist[e.to] = nd;
                out.prev[e.to] = u;
                pq.emplace(nd, e.to);
            }
        }
    }
    return out;
}

struct KmbRes {
    std::vector<EdgeVis> edges;
    std::vector<int> steiner;
    double len = 0.0;
    bool ok = false;
};

inline uint64_t ekey(int a, int b) {
    uint32_t u = static_cast<uint32_t>(std::min(a, b));
    uint32_t v = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(u) << 32) | v;
}

inline KmbRes runKMB(int N, const std::vector<std::vector<AdjItem>>& adj,
                     const std::vector<int>& terms, const std::vector<bool>& isT) {
    KmbRes out;
    int k = static_cast<int>(terms.size());
    if (k < 2) return out;

    std::vector<DijkstraOut> sp(k);
    for (int i = 0; i < k; i++) sp[i] = dijkstra(N, adj, isT, terms[i]);

    // MST (Prim) sobre el cierre metrico entre terminales
    std::vector<uint8_t> inT(k, 0);
    std::vector<double> best(k, std::numeric_limits<double>::infinity());
    std::vector<int> from(k, -1);
    best[0] = 0.0;
    std::vector<std::pair<int, int>> closure;

    for (int it = 0; it < k; it++) {
        int u = -1;
        for (int i = 0; i < k; i++) if (!inT[i] && (u < 0 || best[i] < best[u])) u = i;
        if (u < 0 || !std::isfinite(best[u])) return out;
        inT[u] = 1;
        if (from[u] >= 0) closure.emplace_back(from[u], u);
        for (int v = 0; v < k; v++) {
            if (!inT[v] && sp[u].dist[terms[v]] < best[v]) {
                best[v] = sp[u].dist[terms[v]];
                from[v] = u;
            }
        }
    }

    // Expandir caminos -> subgrafo
    struct SubEdge { int u, v; double D, cost; };
    std::unordered_map<uint64_t, SubEdge> E;
    for (auto [ia, ib] : closure) {
        int a = terms[ia], b = terms[ib];
        for (int cur = b; cur != a; cur = sp[ia].prev[cur]) {
            int p = sp[ia].prev[cur];
            if (p < 0) return out;
            double D = 0.0;
            for (const auto& nb : adj[cur]) if (nb.to == p) { D = nb.D; break; }
            double c = ((isT[p] ? 0.0 : 1.0) + (isT[cur] ? 0.0 : 1.0)) * 0.5 + 1e-4 * (D / 1000.0);
            E[ekey(p, cur)] = SubEdge{p, cur, D, c};
        }
    }

    // MST (Kruskal) del subgrafo
    std::vector<SubEdge> edges;
    edges.reserve(E.size());
    for (auto& kv : E) edges.push_back(kv.second);
    std::sort(edges.begin(), edges.end(), [](const SubEdge& a, const SubEdge& b) { return a.cost < b.cost; });

    std::vector<int> par(N);
    for (int i = 0; i < N; i++) par[i] = i;
    auto find = [&](int x) {
        while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; }
        return x;
    };

    std::vector<EdgeVis> T;
    for (const auto& e : edges) {
        int a = find(e.u), b = find(e.v);
        if (a != b) { par[a] = b; T.push_back(EdgeVis{e.u, e.v, e.D}); }
    }

    // Poda iterativa de hojas no terminales
    while (true) {
        std::unordered_map<int, int> deg;
        for (const auto& e : T) { deg[e.u]++; deg[e.v]++; }
        std::vector<EdgeVis> T2;
        for (const auto& e : T) {
            if ((!isT[e.u] && deg[e.u] == 1) || (!isT[e.v] && deg[e.v] == 1)) continue;
            T2.push_back(e);
        }
        if (T2.size() == T.size()) break;
        T.swap(T2);
    }

    std::unordered_set<int> stSet;
    double len = 0.0;
    for (const auto& e : T) {
        if (!isT[e.u]) stSet.insert(e.u);
        if (!isT[e.v]) stSet.insert(e.v);
        len += e.D;
    }
    out.edges = std::move(T);
    out.steiner.assign(stSet.begin(), stSet.end());
    std::sort(out.steiner.begin(), out.steiner.end());
    out.len = len;
    out.ok = true;
    return out;
}

inline bool connectedWith(int N, const std::vector<std::vector<AdjItem>>& adj,
                          const std::vector<int>& terms, const std::vector<int>& S) {
    if (terms.empty()) return true;
    std::vector<uint8_t> allow(N, 0), seen(N, 0);
    for (int t : terms) allow[t] = 1;
    for (int s : S) allow[s] = 1;
    std::vector<int> q = {terms[0]};
    seen[terms[0]] = 1;
    while (!q.empty()) {
        int u = q.back();
        q.pop_back();
        for (const auto& e : adj[u]) {
            if (allow[e.to] && !seen[e.to]) { seen[e.to] = 1; q.push_back(e.to); }
        }
    }
    for (int t : terms) if (!seen[t]) return false;
    return true;
}

inline std::vector<int> localSearch(int N, const std::vector<std::vector<AdjItem>>& adj,
                                    const std::vector<int>& terms, const std::vector<int>& S0,
                                    const std::vector<int>& pool) {
    std::vector<int> S = S0;
    bool imp = true;
    int guard = 0;
    while (imp && guard++ < 60) {
        imp = false;
        // 1) Eliminar repetidoras redundantes (1 -> 0)
        for (size_t i = 0; i < S.size(); i++) {
            std::vector<int> cand;
            cand.reserve(S.size() - 1);
            for (size_t k = 0; k < S.size(); k++) if (k != i) cand.push_back(S[k]);
            if (connectedWith(N, adj, terms, cand)) { S = std::move(cand); imp = true; break; }
        }
        if (imp) continue;

        // 2) Intercambio 2 -> 1
        for (size_t i = 0; i < S.size() && !imp; i++) {
            for (size_t j = i + 1; j < S.size() && !imp; j++) {
                std::vector<int> base;
                base.reserve(S.size() - 1);
                for (size_t k = 0; k < S.size(); k++) if (k != i && k != j) base.push_back(S[k]);
                for (int c : pool) {
                    if (std::find(base.begin(), base.end(), c) != base.end()) continue;
                    base.push_back(c);
                    if (connectedWith(N, adj, terms, base)) { S = base; imp = true; break; }
                    base.pop_back();
                }
            }
        }
        if (imp) continue;

        // 3) Intercambio 3 -> 2 (para conjuntos pequenos)
        if (S.size() >= 3 && S.size() <= 9 && pool.size() <= 140) {
            for (size_t i = 0; i < S.size() && !imp; i++) {
                for (size_t j = i + 1; j < S.size() && !imp; j++) {
                    for (size_t k = j + 1; k < S.size() && !imp; k++) {
                        std::vector<int> base;
                        for (size_t m = 0; m < S.size(); m++) if (m != i && m != j && m != k) base.push_back(S[m]);
                        for (size_t a = 0; a < pool.size() && !imp; a++) {
                            int pa = pool[a];
                            if (std::find(base.begin(), base.end(), pa) != base.end()) continue;
                            base.push_back(pa);
                            for (size_t b = a + 1; b < pool.size() && !imp; b++) {
                                int pb = pool[b];
                                if (std::find(base.begin(), base.end(), pb) != base.end()) continue;
                                base.push_back(pb);
                                if (connectedWith(N, adj, terms, base)) { S = base; imp = true; break; }
                                base.pop_back();
                            }
                            if (!imp) base.pop_back();
                        }
                    }
                }
            }
        }
    }
    return S;
}

inline KmbRes treeFromSet(int N, const std::vector<std::vector<AdjItem>>& adj,
                          const std::vector<int>& terms, const std::vector<int>& S,
                          const std::vector<bool>& isT) {
    KmbRes out;
    std::vector<uint8_t> allow(N, 0);
    for (int t : terms) allow[t] = 1;
    for (int s : S) allow[s] = 1;

    std::vector<EdgeVis> E;
    for (int u = 0; u < N; u++) {
        if (!allow[u]) continue;
        for (const auto& nb : adj[u]) {
            if (nb.to > u && allow[nb.to]) E.push_back(EdgeVis{u, nb.to, nb.D});
        }
    }
    std::sort(E.begin(), E.end(), [](const EdgeVis& a, const EdgeVis& b) { return a.D < b.D; });

    std::vector<int> par(N);
    for (int i = 0; i < N; i++) par[i] = i;
    auto find = [&](int x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; };

    std::vector<EdgeVis> T;
    for (const auto& e : E) {
        int a = find(e.u), b = find(e.v);
        if (a != b) { par[a] = b; T.push_back(e); }
    }

    while (true) {
        std::unordered_map<int, int> deg;
        for (const auto& e : T) { deg[e.u]++; deg[e.v]++; }
        std::vector<EdgeVis> T2;
        for (const auto& e : T) {
            if ((!isT[e.u] && deg[e.u] == 1) || (!isT[e.v] && deg[e.v] == 1)) continue;
            T2.push_back(e);
        }
        if (T2.size() == T.size()) break;
        T.swap(T2);
    }

    std::unordered_set<int> stSet;
    double len = 0.0;
    for (const auto& e : T) {
        if (!isT[e.u]) stSet.insert(e.u);
        if (!isT[e.v]) stSet.insert(e.v);
        len += e.D;
    }
    out.edges = std::move(T);
    out.steiner.assign(stSet.begin(), stSet.end());
    std::sort(out.steiner.begin(), out.steiner.end());
    out.len = len;
    out.ok = true;
    return out;
}

inline KmbRes bestSteiner(int N, const std::vector<std::vector<AdjItem>>& adj,
                          const std::vector<int>& terms, const std::vector<bool>& isT,
                          int& outKmbRep) {
    KmbRes first = runKMB(N, adj, terms, isT);
    if (!first.ok) return first;
    outKmbRep = static_cast<int>(first.steiner.size());

    std::vector<int> pool;
    for (int i = 0; i < N; i++) if (!isT[i] && !adj[i].empty()) pool.push_back(i);

    // Arranque alternativo: cobertura voraz de terminales + KMB
    std::vector<int> cover;
    std::unordered_set<int> unc(terms.begin(), terms.end());
    while (!unc.empty()) {
        int bestC = -1, bestGain = 0;
        for (int c : pool) {
            int g = 0;
            for (const auto& nb : adj[c]) if (unc.count(nb.to)) g++;
            if (g > bestGain) { bestGain = g; bestC = c; }
        }
        if (bestC < 0 || bestGain == 0) break;
        cover.push_back(bestC);
        for (const auto& nb : adj[bestC]) unc.erase(nb.to);
    }

    std::vector<std::vector<int>> starts;
    starts.push_back(first.steiner);
    if (!cover.empty()) {
        std::vector<bool> isT2 = isT;
        std::vector<int> extTerms = terms;
        for (int c : cover) { isT2[c] = true; extTerms.push_back(c); }
        KmbRes sec = runKMB(N, adj, extTerms, isT2);
        if (sec.ok) {
            std::unordered_set<int> merged(cover.begin(), cover.end());
            merged.insert(sec.steiner.begin(), sec.steiner.end());
            starts.emplace_back(merged.begin(), merged.end());
        }
    }

    KmbRes best;
    bool hasBest = false;
    for (const auto& S0 : starts) {
        auto S = localSearch(N, adj, terms, S0, pool);
        KmbRes cand = treeFromSet(N, adj, terms, S, isT);
        if (!hasBest ||
            cand.steiner.size() < best.steiner.size() ||
            (cand.steiner.size() == best.steiner.size() && cand.len < best.len)) {
            best = std::move(cand);
            hasBest = true;
        }
    }
    return best;
}

} // namespace detail

// Orquestador completo con callback de progreso por fase (0=cand, 1=kd, 2=los, 3=done)
using ProgressFn = std::function<void(int phase, int done, int total, const RunOutput& partial)>;

inline RunOutput solveAll(const DEM& dem, const MaxPyramid& pyr,
                          const std::vector<Locality>& locs, const RFOptions& opt,
                          const ProgressFn& cb = nullptr) {
    using Clock = std::chrono::steady_clock;
    auto msSince = [](Clock::time_point t) {
        return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
    };

    auto t0 = Clock::now();
    RunOutput out;
    out.opt = opt;

    // 1. Nodos terminales y picos candidatos
    double bx0 = 1e18, by0 = 1e18, bx1 = -1e18, by1 = -1e18;
    double rCx = opt.rMax / dem.mx, rCy = opt.rMax / dem.my;
    for (size_t i = 0; i < locs.size(); i++) {
        NetNode n;
        n.id = static_cast<int>(i);
        n.name = locs[i].name;
        n.type = 'T';
        dem.toCell(locs[i].lon, locs[i].lat, n.fx, n.fy);
        n.g = dem.at(n.fx, n.fy);
        n.h = opt.hTerm;
        out.nodes.push_back(n);
        bx0 = std::min(bx0, n.fx - rCx * 0.6);
        by0 = std::min(by0, n.fy - rCy * 0.6);
        bx1 = std::max(bx1, n.fx + rCx * 0.6);
        by1 = std::max(by1, n.fy + rCy * 0.6);
    }

    auto cand = findCandidates(dem, bx0, by0, bx1, by1, opt, out.st.scanned, out.st.rawPeaks);
    for (auto& c : cand) {
        bool nearTerm = false;
        for (size_t i = 0; i < locs.size(); i++) {
            if (dem.distCells(out.nodes[i].fx, out.nodes[i].fy, c.fx, c.fy) < 300.0) { nearTerm = true; break; }
        }
        if (!nearTerm) {
            c.id = static_cast<int>(out.nodes.size());
            out.nodes.push_back(c);
        }
    }
    out.st.timeCandMs = msSince(t0);
    if (cb) cb(0, 1, 1, out);

    // 2. KD-Tree 2D (pares dentro de R_max)
    auto t1 = Clock::now();
    std::vector<KDPoint> kdPts;
    kdPts.reserve(out.nodes.size());
    for (auto& n : out.nodes) {
        n.X = n.fx * dem.mx;
        n.Y = n.fy * dem.my;
        kdPts.push_back(KDPoint{n.id, n.X, n.Y});
    }
    KDTree2D kd;
    kd.build(kdPts);
    for (const auto& n : out.nodes) {
        for (int j : kd.range(n.X, n.Y, opt.rMax)) {
            if (j > n.id) out.pairs.emplace_back(n.id, j);
        }
    }
    out.st.timeKdMs = msSince(t1);
    out.st.kdVisited = kd.visited;
    out.st.pairsAll = static_cast<long long>(out.nodes.size()) * (static_cast<long long>(out.nodes.size()) - 1) / 2;
    out.st.pairsKD = static_cast<long long>(out.pairs.size());
    if (cb) cb(1, 1, 1, out);

    // 3. QuadTree + Linea de Vista + Fresnel
    auto t2 = Clock::now();
    int totalP = static_cast<int>(out.pairs.size());
    for (int i = 0; i < totalP; i++) {
        int u = out.pairs[i].first, v = out.pairs[i].second;
        bool ok = losCheck(dem, pyr, out.nodes[u], out.nodes[v], opt, &out.st);
        double D = dem.distCells(out.nodes[u].fx, out.nodes[u].fy, out.nodes[v].fx, out.nodes[v].fy);
        if (ok) out.vis.push_back(EdgeVis{u, v, D});
        else    out.fail.push_back(EdgeVis{u, v, D});
        if (cb && (i % 300 == 299)) cb(2, i + 1, totalP, out);
    }
    out.st.timeLosMs = msSince(t2);
    out.st.vis = static_cast<long long>(out.vis.size());
    if (cb) cb(2, totalP, totalP, out);

    // 4. Arbol de Steiner + refinamiento local
    auto t3 = Clock::now();
    int N = static_cast<int>(out.nodes.size());
    std::vector<std::vector<detail::AdjItem>> adj(N);
    std::vector<bool> isT(N, false);
    for (int i = 0; i < N; i++) isT[i] = (out.nodes[i].type == 'T');
    for (const auto& e : out.vis) {
        adj[e.u].push_back({e.v, e.D});
        adj[e.v].push_back({e.u, e.D});
    }

    // Componentes conexas
    std::vector<int> comp(N, -1);
    int nc = 0;
    for (int s = 0; s < N; s++) {
        if (comp[s] >= 0) continue;
        std::vector<int> q = {s};
        comp[s] = nc;
        while (!q.empty()) {
            int u = q.back(); q.pop_back();
            for (const auto& nb : adj[u]) if (comp[nb.to] < 0) { comp[nb.to] = nc; q.push_back(nb.to); }
        }
        nc++;
    }

    std::unordered_map<int, std::vector<int>> groupsMap;
    for (int i = 0; i < N; i++) if (isT[i]) groupsMap[comp[i]].push_back(i);
    std::vector<std::vector<int>> gl;
    for (auto& kv : groupsMap) gl.push_back(std::move(kv.second));
    std::sort(gl.begin(), gl.end(), [](const auto& a, const auto& b) { return a.size() > b.size(); });

    for (const auto& g : gl) {
        if (g.size() < 2) continue;
        int kmbR = 0;
        auto r = detail::bestSteiner(N, adj, g, isT, kmbR);
        if (!r.ok) continue;
        out.res.edges.insert(out.res.edges.end(), r.edges.begin(), r.edges.end());
        out.res.steiner.insert(out.res.steiner.end(), r.steiner.begin(), r.steiner.end());
        out.res.len += r.len;
        out.res.kmbRep += kmbR;
    }
    if (gl.size() > 1) {
        for (const auto& g : gl) if (g.size() == 1) out.res.isolated.push_back(g[0]);
    }

    for (const auto& e : out.res.edges) {
        auto prof = computeProfile(dem, out.nodes[e.u], out.nodes[e.v], opt, 500);
        auto bdg = computeBudget(e.D, opt);
        out.res.links.push_back(ActiveLink{e.u, e.v, e.D, prof.minRatio, bdg.fspl, bdg.prx, bdg.margin});
    }

    out.st.timeSteinerMs = msSince(t3);
    out.st.totalMs = msSince(t0);
    out.complete = true;
    if (cb) cb(3, 1, 1, out);
    return out;
}

} // namespace tm_core
