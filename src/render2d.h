#pragma once
#include <windows.h>
#include <gdiplus.h>
#include <vector>
#include <memory>
#include <string>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <unordered_set>
#include "dem.h"
#include "steiner.h"
#include "osm.h"

// Renderizador 2D nativo WinAPI + GDI+ (doble bufer):
// - Mapa hipsometrico sombreado identico al HTML (paleta altiplano + Lago Titicaca)
// - Capas OSM vectoriales (agua, rios, carreteras, localidades)
// - Capas algorítmicas (Picos candidatos, Pares KD-Tree, Visibilidad, Red final animada)
// - Cajon inferior del Perfil Topografico + Zona de Fresnel (100% y fraccion exigida)
namespace tm_ui {

struct LayerFlags {
    bool cand  = true;
    bool pairs = false;
    bool vis   = true;
    bool tree  = true;
    bool osmWater  = true;
    bool osmRivers = true;
    bool osmRoads  = true;
    bool osmPlaces = true;
};

struct View2D {
    double x = 0.0; // offset X en pixeles del canvas
    double y = 0.0; // offset Y en pixeles del canvas
    double z = 1.0; // zoom (pixeles por celda DEM)
};

// Paleta exacta del prototipo HTML
inline void hypsometricColor(double t, uint8_t& r, uint8_t& g, uint8_t& b) {
    static const double st[6] = {0.0, 0.08, 0.25, 0.45, 0.70, 1.0};
    static const double rgb[6][3] = {
        { 94, 112,  64},
        {150, 140,  82},
        {184, 150,  94},
        {160, 112,  72},
        {118,  92,  96},
        {226, 222, 214}
    };
    t = std::max(0.0, std::min(1.0, t));
    for (int i = 1; i < 6; i++) {
        if (t <= st[i]) {
            double u = (t - st[i - 1]) / (st[i] - st[i - 1]);
            r = static_cast<uint8_t>(rgb[i - 1][0] + (rgb[i][0] - rgb[i - 1][0]) * u);
            g = static_cast<uint8_t>(rgb[i - 1][1] + (rgb[i][1] - rgb[i - 1][1]) * u);
            b = static_cast<uint8_t>(rgb[i - 1][2] + (rgb[i][2] - rgb[i - 1][2]) * u);
            return;
        }
    }
    r = 226; g = 222; b = 214;
}

// Genera el bitmap sombreado 32bpp ARGB del DEM (exactamente igual a makeBase() en el HTML)
inline std::unique_ptr<Gdiplus::Bitmap> buildBaseBitmap(const tm_core::DEM& dem) {
    auto bmp = std::make_unique<Gdiplus::Bitmap>(dem.w, dem.h, PixelFormat32bppARGB);
    Gdiplus::Rect rc(0, 0, dem.w, dem.h);
    Gdiplus::BitmapData bd;
    if (bmp->LockBits(&rc, Gdiplus::ImageLockModeWrite, PixelFormat32bppARGB, &bd) != Gdiplus::Ok)
        return bmp;

    double base = dem.hasLake ? dem.lake : dem.minElev;
    double span = std::max(50.0, dem.maxElev - base - 3.0);
    double zx = 2.2 / std::max(1.0, dem.mx);
    double zy = 2.2 / std::max(1.0, dem.my);

    for (int y = 0; y < dem.h; y++) {
        uint8_t* row = static_cast<uint8_t*>(bd.Scan0) + static_cast<size_t>(y) * bd.Stride;
        for (int x = 0; x < dem.w; x++) {
            size_t i = static_cast<size_t>(y) * dem.w + x;
            float v = dem.data[i];
            uint8_t* p = row + x * 4; // BGRA en GDI+ 32bppARGB

            if (!std::isfinite(v)) {
                p[0] = p[1] = p[2] = p[3] = 0;
                continue;
            }
            if (dem.hasLake && v <= dem.lake + 1.5) {
                double n = static_cast<double>((x * 13 + y * 7) % 17) / 17.0 * 6.0;
                p[2] = static_cast<uint8_t>(std::min(255.0, 14.0 + n * 0.3)); // R
                p[1] = static_cast<uint8_t>(std::min(255.0, 66.0 + n));       // G
                p[0] = static_cast<uint8_t>(std::min(255.0, 104.0 + n));      // B
                p[3] = 255;
                continue;
            }

            float l = (x > 0 && std::isfinite(dem.data[i - 1])) ? dem.data[i - 1] : v;
            float r = (x < dem.w - 1 && std::isfinite(dem.data[i + 1])) ? dem.data[i + 1] : v;
            float u = (y > 0 && std::isfinite(dem.data[i - dem.w])) ? dem.data[i - dem.w] : v;
            float d = (y < dem.h - 1 && std::isfinite(dem.data[i + dem.w])) ? dem.data[i + dem.w] : v;

            double gx = (r - l) * zx, gy = (d - u) * zy;
            double nz = 1.0 / std::sqrt(gx * gx + gy * gy + 1.0);
            double sh = (gx * 0.55 + gy * 0.55 + 0.63) * nz;
            sh = std::max(0.18, std::min(1.25, sh * 1.25 + 0.08));

            uint8_t cr, cg, cb;
            hypsometricColor((v - base - 2.0) / span, cr, cg, cb);
            p[2] = static_cast<uint8_t>(std::min(255.0, cr * sh));
            p[1] = static_cast<uint8_t>(std::min(255.0, cg * sh));
            p[0] = static_cast<uint8_t>(std::min(255.0, cb * sh));
            p[3] = 255;
        }
    }
    bmp->UnlockBits(&bd);
    return bmp;
}

inline void drawRoundRect(Gdiplus::Graphics& g, Gdiplus::REAL x, Gdiplus::REAL y,
                          Gdiplus::REAL w, Gdiplus::REAL h, Gdiplus::REAL rad,
                          const Gdiplus::Brush* fill, const Gdiplus::Pen* stroke) {
    Gdiplus::GraphicsPath path;
    Gdiplus::REAL d = rad * 2.0f;
    path.AddArc(x, y, d, d, 180, 90);
    path.AddArc(x + w - d, y, d, d, 270, 90);
    path.AddArc(x + w - d, y + h - d, d, d, 0, 90);
    path.AddArc(x, y + h - d, d, d, 90, 90);
    path.CloseFigure();
    if (fill) g.FillPath(fill, &path);
    if (stroke) g.DrawPath(stroke, &path);
}

inline void drawPillLabel(Gdiplus::Graphics& g, const std::wstring& txt, float cx, float cy,
                          Gdiplus::Color bg, Gdiplus::Color fg, float fontSize = 10.5f) {
    Gdiplus::Font font(L"Segoe UI", fontSize, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
    Gdiplus::RectF box;
    g.MeasureString(txt.c_str(), -1, &font, Gdiplus::PointF(0, 0), &box);
    float w = box.Width + 10.0f;
    float h = box.Height + 3.0f;
    Gdiplus::SolidBrush bBg(bg), bFg(fg);
    drawRoundRect(g, cx - w * 0.5f, cy - h * 0.5f, w, h, 4.0f, &bBg, nullptr);
    g.DrawString(txt.c_str(), -1, &font, Gdiplus::PointF(cx - box.Width * 0.5f, cy - box.Height * 0.5f), &bFg);
}

// Dibuja el mapa 2D completo con capas OSM + capas algorítmicas + leyenda
inline void drawMap2D(Gdiplus::Graphics& g, int W, int H,
                      const tm_core::DEM& dem, Gdiplus::Bitmap* baseBmp,
                      const View2D& view, const LayerFlags& layers,
                      const std::vector<tm_core::Locality>& locs,
                      const tm_core::RunOutput* run, int selectedLink,
                      const tm_osm::OsmData& osm,
                      bool hasQueryPin, double qLat, double qLon,
                      bool hasUserPin, double uLat, double uLon,
                      double animSec) {
    g.SetSmoothingMode(Gdiplus::SmoothingModeAntiAlias);
    g.SetTextRenderingHint(Gdiplus::TextRenderingHintClearTypeGridFit);

    // Fondo nocturno radial
    Gdiplus::SolidBrush bgBrush(Gdiplus::Color(255, 5, 19, 27));
    g.FillRectangle(&bgBrush, 0, 0, W, H);

    auto toSX = [&](double fx) { return static_cast<float>(view.x + fx * view.z); };
    auto toSY = [&](double fy) { return static_cast<float>(view.y + fy * view.z); };

    if (baseBmp) {
        g.SetInterpolationMode(Gdiplus::InterpolationModeBilinear);
        g.DrawImage(baseBmp,
            static_cast<Gdiplus::REAL>(view.x), static_cast<Gdiplus::REAL>(view.y),
            static_cast<Gdiplus::REAL>(dem.w * view.z), static_cast<Gdiplus::REAL>(dem.h * view.z));
    }

    // Capas vectoriales OpenStreetMap sobre el relieve 2D (estetica identica al HTML)
    // 1) Lagos y lagunas (multipoligonos con relleno even-odd + borde cian + etiqueta)
    if (layers.osmWater && !osm.water.empty()) {
        Gdiplus::SolidBrush wFill(Gdiplus::Color(148, 17, 125, 184));
        Gdiplus::Pen wStroke(Gdiplus::Color(240, 111, 220, 246), 1.35f);
        for (const auto& wf : osm.water) {
            Gdiplus::GraphicsPath path(Gdiplus::FillModeAlternate);
            int ringCnt = 0;
            for (const auto& ring : wf.rings) {
                if (ring.coords.size() < 3) continue;
                std::vector<Gdiplus::PointF> pts;
                pts.reserve(ring.coords.size());
                for (const auto& c : ring.coords) {
                    double fx, fy;
                    dem.toCell(c.lon, c.lat, fx, fy);
                    pts.emplace_back(toSX(fx), toSY(fy));
                }
                path.AddPolygon(pts.data(), static_cast<INT>(pts.size()));
                ringCnt++;
            }
            if (ringCnt > 0) {
                g.FillPath(&wFill, &path);
                g.DrawPath(&wStroke, &path);
            }
            if (wf.hasLabel && view.z > 0.18) {
                double fx, fy;
                dem.toCell(wf.labelPt.lon, wf.labelPt.lat, fx, fy);
                float sx = toSX(fx), sy = toSY(fy);
                if (sx > 0 && sy > 0 && sx < W && sy < H) {
                    drawPillLabel(g, tm_osm::utf8ToWide(wf.name), sx, sy,
                                  Gdiplus::Color(185, 5, 25, 40), Gdiplus::Color(255, 159, 232, 250), 9.5f);
                }
            }
        }
    }

    // 2) Rios y canales (#63d9f0 + etiquetas al hacer zoom)
    if (layers.osmRivers && !osm.rivers.empty()) {
        Gdiplus::Pen rPen(Gdiplus::Color(242, 99, 217, 240), 1.7f);
        rPen.SetLineJoin(Gdiplus::LineJoinRound);
        for (const auto& rv : osm.rivers) {
            if (rv.coords.size() < 2) continue;
            std::vector<Gdiplus::PointF> pts;
            pts.reserve(rv.coords.size());
            for (const auto& c : rv.coords) {
                double fx, fy;
                dem.toCell(c.lon, c.lat, fx, fy);
                pts.emplace_back(toSX(fx), toSY(fy));
            }
            g.DrawLines(&rPen, pts.data(), static_cast<INT>(pts.size()));
            if (!rv.name.empty() && view.z > 0.42) {
                const auto& mid = pts[pts.size() / 2];
                if (mid.X > 0 && mid.Y > 0 && mid.X < W && mid.Y < H) {
                    drawPillLabel(g, tm_osm::utf8ToWide(rv.name), mid.X, mid.Y - 8.0f,
                                  Gdiplus::Color(180, 5, 25, 40), Gdiplus::Color(255, 125, 232, 248), 9.0f);
                }
            }
        }
    }

    // 3) Carreteras (doble trazo: borde oscuro + linea dorada #f5d79a identica al HTML)
    if (layers.osmRoads && !osm.roads.empty()) {
        Gdiplus::Pen casing(Gdiplus::Color(210, 24, 29, 31), 3.1f);
        Gdiplus::Pen core(Gdiplus::Color(242, 245, 215, 154), 1.4f);
        casing.SetLineJoin(Gdiplus::LineJoinRound);
        core.SetLineJoin(Gdiplus::LineJoinRound);
        for (const auto& rd : osm.roads) {
            if (rd.coords.size() < 2) continue;
            std::vector<Gdiplus::PointF> pts;
            pts.reserve(rd.coords.size());
            for (const auto& c : rd.coords) {
                double fx, fy;
                dem.toCell(c.lon, c.lat, fx, fy);
                pts.emplace_back(toSX(fx), toSY(fy));
            }
            g.DrawLines(&casing, pts.data(), static_cast<INT>(pts.size()));
            g.DrawLines(&core, pts.data(), static_cast<INT>(pts.size()));
        }
    }

    // 4) Localidades OSM (ordenadas por jerarquia + anti-solapamiento en grilla)
    if (layers.osmPlaces && !osm.places.empty()) {
        auto prio = [](const std::string& pl) {
            if (pl == "city") return 0;
            if (pl == "town") return 1;
            if (pl == "village") return 2;
            if (pl == "hamlet") return 3;
            return 4;
        };
        std::vector<size_t> order(osm.places.size());
        for (size_t i = 0; i < order.size(); i++) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return prio(osm.places[a].place) < prio(osm.places[b].place);
        });

        std::unordered_set<int64_t> occupied;
        Gdiplus::SolidBrush pFill(Gdiplus::Color(255, 248, 244, 232));
        Gdiplus::Pen pStroke(Gdiplus::Color(255, 23, 35, 42), 1.2f);
        int drawn = 0;
        for (size_t idx : order) {
            if (drawn >= 90) break;
            const auto& pl = osm.places[idx];
            double fx, fy;
            dem.toCell(pl.lon, pl.lat, fx, fy);
            float sx = toSX(fx), sy = toSY(fy);
            if (sx < -20 || sy < -20 || sx > W + 20 || sy > H + 20) continue;
            int gx = static_cast<int>(std::floor(sx / 92.0f));
            int gy = static_cast<int>(std::floor(sy / 26.0f));
            int64_t cellKey = (static_cast<int64_t>(gx) << 32) | (gy & 0xffffffffLL);
            if (!occupied.insert(cellKey).second) continue;
            drawn++;
            g.FillEllipse(&pFill, sx - 3.2f, sy - 3.2f, 6.4f, 6.4f);
            g.DrawEllipse(&pStroke, sx - 3.2f, sy - 3.2f, 6.4f, 6.4f);
            if (view.z > 0.14) {
                drawPillLabel(g, tm_osm::utf8ToWide(pl.name), sx + 38.0f, sy - 9.0f,
                              Gdiplus::Color(205, 5, 19, 27), Gdiplus::Color(255, 245, 248, 250), 9.5f);
            }
        }
    }

    // Capas algoritmicas del solver
    if (run) {
        // Pares KD-Tree
        if (layers.pairs && !run->pairs.empty()) {
            Gdiplus::Pen pKd(Gdiplus::Color(48, 122, 167, 255), 1.0f);
            for (const auto& pr : run->pairs) {
                const auto& a = run->nodes[pr.first];
                const auto& b = run->nodes[pr.second];
                g.DrawLine(&pKd, toSX(a.fx), toSY(a.fy), toSX(b.fx), toSY(b.fy));
            }
        }
        // Grafo de visibilidad (enlaces con 60% Fresnel valido)
        if (layers.vis && !run->vis.empty()) {
            Gdiplus::Pen pVis(Gdiplus::Color(70, 62, 155, 175), 1.15f);
            for (const auto& e : run->vis) {
                const auto& a = run->nodes[e.u];
                const auto& b = run->nodes[e.v];
                g.DrawLine(&pVis, toSX(a.fx), toSY(a.fy), toSX(b.fx), toSY(b.fy));
            }
        }
        // Picos candidatos no seleccionados
        if (layers.cand) {
            Gdiplus::SolidBrush bCand(Gdiplus::Color(145, 201, 211, 216));
            for (const auto& n : run->nodes) {
                if (n.type != 'C') continue;
                float sx = toSX(n.fx), sy = toSY(n.fy);
                g.FillEllipse(&bCand, sx - 2.8f, sy - 2.8f, 5.6f, 5.6f);
            }
        }
        // Arbol de Steiner final (red optima)
        if (layers.tree && run->complete) {
            for (size_t i = 0; i < run->res.links.size(); i++) {
                const auto& l = run->res.links[i];
                const auto& a = run->nodes[l.u];
                const auto& b = run->nodes[l.v];
                float x1 = toSX(a.fx), y1 = toSY(a.fy), x2 = toSX(b.fx), y2 = toSY(b.fy);
                bool isSel = (static_cast<int>(i) == selectedLink);

                // Halo suave
                Gdiplus::Pen pGlow(isSel ? Gdiplus::Color(150, 242, 193, 78) : Gdiplus::Color(70, 79, 214, 232),
                                   isSel ? 8.5f : 5.5f);
                g.DrawLine(&pGlow, x1, y1, x2, y2);

                // Haz principal
                Gdiplus::Pen pBeam(isSel ? Gdiplus::Color(255, 255, 255, 255) : Gdiplus::Color(255, 79, 214, 232),
                                   isSel ? 3.0f : 2.3f);
                g.DrawLine(&pBeam, x1, y1, x2, y2);

                // Pulso viajero animado
                double ph = std::fmod(animSec * 0.45 + i * 0.21, 1.0);
                float px = x1 + static_cast<float>((x2 - x1) * ph);
                float py = y1 + static_cast<float>((y2 - y1) * ph);
                Gdiplus::SolidBrush bPulse(Gdiplus::Color(235, 242, 193, 78));
                g.FillEllipse(&bPulse, px - 3.2f, py - 3.2f, 6.4f, 6.4f);
            }

            // Torres repetidoras elegidas (triangulos magenta aguayo)
            for (size_t r = 0; r < run->res.steiner.size(); r++) {
                const auto& n = run->nodes[run->res.steiner[r]];
                float sx = toSX(n.fx), sy = toSY(n.fy);
                Gdiplus::SolidBrush halo(Gdiplus::Color(65, 232, 51, 107));
                g.FillEllipse(&halo, sx - 13.0f, sy - 13.0f, 26.0f, 26.0f);

                Gdiplus::PointF tri[3] = {{sx, sy - 9.5f}, {sx + 8.5f, sy + 6.5f}, {sx - 8.5f, sy + 6.5f}};
                Gdiplus::SolidBrush bRep(Gdiplus::Color(255, 232, 51, 107));
                Gdiplus::Pen pRep(Gdiplus::Color(255, 43, 0, 16), 2.0f);
                g.FillPolygon(&bRep, tri, 3);
                g.DrawPolygon(&pRep, tri, 3);

                std::wostringstream lb;
                lb << L"R" << (r + 1) << L" · " << static_cast<int>(std::round(n.g)) << L" m";
                drawPillLabel(g, lb.str(), sx, sy - 18.0f, Gdiplus::Color(225, 43, 6, 20), Gdiplus::Color(255, 255, 206, 224), 10.5f);
            }
        }
    }

    // Localidades terminales (oro totora)
    for (size_t i = 0; i < locs.size(); i++) {
        double fx, fy;
        dem.toCell(locs[i].lon, locs[i].lat, fx, fy);
        float sx = toSX(fx), sy = toSY(fy);
        Gdiplus::SolidBrush bHalo(Gdiplus::Color(65, 242, 193, 78));
        g.FillEllipse(&bHalo, sx - 11.0f, sy - 11.0f, 22.0f, 22.0f);

        Gdiplus::SolidBrush bLoc(Gdiplus::Color(255, 242, 193, 78));
        Gdiplus::Pen pLoc(Gdiplus::Color(255, 10, 31, 43), 2.2f);
        g.FillEllipse(&bLoc, sx - 6.0f, sy - 6.0f, 12.0f, 12.0f);
        g.DrawEllipse(&pLoc, sx - 6.0f, sy - 6.0f, 12.0f, 12.0f);

        drawPillLabel(g, tm_osm::utf8ToWide(locs[i].name), sx, sy + 17.0f,
                      Gdiplus::Color(215, 5, 19, 27), Gdiplus::Color(255, 242, 236, 210), 10.5f);
    }

    // Marcadores GPS / Identificar zona si caen en el DEM
    auto drawCrossPin = [&](double lat, double lon, Gdiplus::Color col, const std::wstring& lbl) {
        double fx, fy;
        dem.toCell(lon, lat, fx, fy);
        float sx = toSX(fx), sy = toSY(fy);
        Gdiplus::Pen p(col, 2.0f);
        g.DrawEllipse(&p, sx - 8.0f, sy - 8.0f, 16.0f, 16.0f);
        g.DrawLine(&p, sx - 12.0f, sy, sx + 12.0f, sy);
        g.DrawLine(&p, sx, sy - 12.0f, sx, sy + 12.0f);
        drawPillLabel(g, lbl, sx, sy - 16.0f, Gdiplus::Color(220, 5, 19, 27), col, 10.0f);
    };
    if (hasQueryPin) drawCrossPin(qLat, qLon, Gdiplus::Color(255, 79, 214, 232), L"Zona consultada");
    if (hasUserPin)  drawCrossPin(uLat, uLon, Gdiplus::Color(255, 127, 224, 176), L"Mi ubicacion");

    // Leyenda de elevacion abajo a la derecha
    float lw = 175.0f, lh = 52.0f;
    float lx = W - lw - 16.0f, ly = H - lh - 46.0f;
    Gdiplus::SolidBrush legBg(Gdiplus::Color(200, 5, 19, 27));
    Gdiplus::Pen legBd(Gdiplus::Color(40, 190, 225, 240), 1.0f);
    drawRoundRect(g, lx, ly, lw, lh, 10.0f, &legBg, &legBd);

    Gdiplus::Font fSmall(L"Segoe UI", 10.0f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
    Gdiplus::Font fMono(L"Consolas", 10.0f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
    Gdiplus::SolidBrush bDim(Gdiplus::Color(255, 142, 168, 180));
    Gdiplus::SolidBrush bInk(Gdiplus::Color(255, 233, 241, 243));
    g.DrawString(L"Elevacion (m s. n. m.)", -1, &fSmall, Gdiplus::PointF(lx + 10.0f, ly + 6.0f), &bInk);

    // Barra gradiente hipsometrica
    float rx = lx + 10.0f, ry = ly + 23.0f, rw = lw - 20.0f, rh = 9.0f;
    for (int i = 0; i < static_cast<int>(rw); i++) {
        uint8_t cr, cg, cb;
        hypsometricColor(static_cast<double>(i) / rw, cr, cg, cb);
        Gdiplus::SolidBrush sb(Gdiplus::Color(255, cr, cg, cb));
        g.FillRectangle(&sb, rx + i, ry, 1.5f, rh);
    }
    std::wostringstream sMin, sMax;
    sMin << static_cast<int>(std::round(dem.minElev));
    sMax << static_cast<int>(std::round(dem.maxElev));
    g.DrawString(sMin.str().c_str(), -1, &fMono, Gdiplus::PointF(rx, ry + 12.0f), &bDim);
    Gdiplus::RectF mb;
    g.MeasureString(sMax.str().c_str(), -1, &fMono, Gdiplus::PointF(0, 0), &mb);
    g.DrawString(sMax.str().c_str(), -1, &fMono, Gdiplus::PointF(rx + rw - mb.Width, ry + 12.0f), &bDim);
}

// Dibuja el cajon inferior del Perfil Topografico + Zona de Fresnel (identico a drawProfile() en el HTML)
inline void drawProfileDrawer(Gdiplus::Graphics& g, int x0, int y0, int W, int H,
                              const tm_core::LinkProfile& p,
                              const tm_core::NetNode& a, const tm_core::NetNode& b,
                              const tm_core::ActiveLink& lk, const tm_core::RFOptions& opt,
                              const std::wstring& title, RECT& outCloseRect) {
    g.SetSmoothingMode(Gdiplus::SmoothingModeAntiAlias);
    Gdiplus::SolidBrush bg(Gdiplus::Color(245, 7, 24, 34));
    Gdiplus::Pen bd(Gdiplus::Color(85, 79, 214, 232), 1.5f);
    g.FillRectangle(&bg, x0, y0, W, H);
    g.DrawLine(&bd, x0, y0, x0 + W, y0);

    // Encabezado del perfil
    Gdiplus::Font fTitle(L"Segoe UI", 13.0f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
    Gdiplus::Font fMono(L"Consolas", 11.0f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
    Gdiplus::Font fTiny(L"Consolas", 10.0f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
    Gdiplus::SolidBrush bInk(Gdiplus::Color(255, 233, 241, 243));
    Gdiplus::SolidBrush bDim(Gdiplus::Color(255, 142, 168, 180));
    Gdiplus::SolidBrush bHaz(Gdiplus::Color(255, 79, 214, 232));

    g.DrawString(title.c_str(), -1, &fTitle, Gdiplus::PointF(x0 + 16.0f, y0 + 9.0f), &bInk);

    std::wostringstream kv;
    kv << std::fixed << std::setprecision(2) << L"d " << (lk.D / 1000.0) << L" km  |  "
       << std::setprecision(0) << opt.fMHz << L" MHz  |  despeje min. " << (lk.minRatio * 100.0)
       << L"% F1  |  FSPL " << std::setprecision(1) << lk.fspl << L" dB  |  Prx "
       << lk.prx << L" dBm  |  margen " << lk.margin << L" dB";
    g.DrawString(kv.str().c_str(), -1, &fMono, Gdiplus::PointF(x0 + 210.0f, y0 + 11.0f), &bHaz);

    // Boton cerrar X
    outCloseRect = {x0 + W - 36, y0 + 6, x0 + W - 10, y0 + 30};
    Gdiplus::SolidBrush bXBg(Gdiplus::Color(255, 14, 41, 56));
    drawRoundRect(g, static_cast<float>(outCloseRect.left), static_cast<float>(outCloseRect.top),
                  26.0f, 24.0f, 6.0f, &bXBg, &bd);
    g.DrawString(L"X", -1, &fTitle, Gdiplus::PointF(outCloseRect.left + 8.0f, outCloseRect.top + 3.0f), &bInk);

    // Area del grafico
    float pl = x0 + 56.0f, pr = 22.0f, pt = y0 + 42.0f, pb = 26.0f;
    float pw = W - 56.0f - pr, ph = H - 42.0f - pb;
    if (pw < 40 || ph < 30 || p.d.size() < 2) return;

    double lo = 1e18, hi = -1e18;
    for (size_t i = 0; i < p.d.size(); i++) {
        lo = std::min({lo, p.terr[i], p.eff[i], p.ray[i] - p.f1[i]});
        hi = std::max({hi, p.eff[i], p.ray[i] + p.f1[i]});
    }
    lo -= 20.0; hi += 25.0;
    if (hi - lo < 40.0) hi = lo + 40.0;

    auto X = [&](double d) { return pl + static_cast<float>(d / std::max(1.0, p.D) * pw); };
    auto Y = [&](double z) { return pt + static_cast<float>((1.0 - (z - lo) / (hi - lo)) * ph); };

    // Rejilla elevacion
    Gdiplus::Pen pGrid(Gdiplus::Color(30, 190, 225, 240), 1.0f);
    for (int i = 0; i <= 4; i++) {
        double z = lo + (hi - lo) * i / 4.0;
        float yy = Y(z);
        g.DrawLine(&pGrid, pl, yy, pl + pw, yy);
        std::wostringstream zs; zs << static_cast<int>(std::round(z));
        g.DrawString(zs.str().c_str(), -1, &fTiny, Gdiplus::PointF(x0 + 8.0f, yy - 6.0f), &bDim);
    }
    for (int i = 0; i <= 4; i++) {
        double d = p.D * i / 4.0;
        std::wostringstream ds; ds << std::fixed << std::setprecision(1) << (d / 1000.0) << L" km";
        g.DrawString(ds.str().c_str(), -1, &fTiny, Gdiplus::PointF(X(d) - 14.0f, pt + ph + 5.0f), &bDim);
    }

    // Terreno efectivo relleno (gradiente #b8965e -> #3b2f22)
    std::vector<Gdiplus::PointF> terrPoly;
    terrPoly.reserve(p.d.size() + 2);
    terrPoly.emplace_back(X(0.0), pt + ph);
    for (size_t i = 0; i < p.d.size(); i++) terrPoly.emplace_back(X(p.d[i]), Y(p.eff[i]));
    terrPoly.emplace_back(X(p.D), pt + ph);

    Gdiplus::LinearGradientBrush terrBrush(
        Gdiplus::PointF(0, pt), Gdiplus::PointF(0, pt + ph),
        Gdiplus::Color(230, 184, 150, 94), Gdiplus::Color(245, 59, 47, 34));
    g.FillPolygon(&terrBrush, terrPoly.data(), static_cast<INT>(terrPoly.size()));

    // Terreno real (linea punteada blanca)
    std::vector<Gdiplus::PointF> realLine;
    realLine.reserve(p.d.size());
    for (size_t i = 0; i < p.d.size(); i++) realLine.emplace_back(X(p.d[i]), Y(p.terr[i]));
    Gdiplus::Pen pReal(Gdiplus::Color(110, 255, 255, 255), 1.0f);
    pReal.SetDashStyle(Gdiplus::DashStyleDash);
    g.DrawLines(&pReal, realLine.data(), static_cast<INT>(realLine.size()));

    // Zona de Fresnel exigida (relleno cian translucido)
    std::vector<Gdiplus::PointF> fPoly;
    fPoly.reserve(p.d.size() * 2);
    for (size_t i = 0; i < p.d.size(); i++) fPoly.emplace_back(X(p.d[i]), Y(p.ray[i] + p.f1[i] * opt.fresnel));
    for (int i = static_cast<int>(p.d.size()) - 1; i >= 0; i--) fPoly.emplace_back(X(p.d[i]), Y(p.ray[i] - p.f1[i] * opt.fresnel));
    Gdiplus::SolidBrush fFill(Gdiplus::Color(55, 79, 214, 232));
    g.FillPolygon(&fFill, fPoly.data(), static_cast<INT>(fPoly.size()));

    // Contorno 100% Fresnel (punteado cian)
    Gdiplus::Pen pF100(Gdiplus::Color(145, 79, 214, 232), 1.1f);
    pF100.SetDashStyle(Gdiplus::DashStyleDash);
    for (double sgn : {1.0, -1.0}) {
        std::vector<Gdiplus::PointF> fl;
        fl.reserve(p.d.size());
        for (size_t i = 0; i < p.d.size(); i++) fl.emplace_back(X(p.d[i]), Y(p.ray[i] + sgn * p.f1[i]));
        g.DrawLines(&pF100, fl.data(), static_cast<INT>(fl.size()));
    }

    // Rayo central LoS
    Gdiplus::Pen pRay(Gdiplus::Color(255, 79, 214, 232), 2.0f);
    g.DrawLine(&pRay, X(0.0), Y(p.ray.front()), X(p.D), Y(p.ray.back()));

    // Torres en ambos extremos
    auto drawMast = [&](const tm_core::NetNode& n, double distM) {
        Gdiplus::Pen pm(n.type == 'T' ? Gdiplus::Color(255, 242, 193, 78) : Gdiplus::Color(255, 232, 51, 107), 4.0f);
        g.DrawLine(&pm, X(distM), Y(n.g), X(distM), Y(n.g + n.h));
    };
    drawMast(a, 0.0);
    drawMast(b, p.D);

    // Punto critico
    int k = std::max(0, std::min(static_cast<int>(p.d.size()) - 1, p.minAt));
    bool ok = p.minRatio >= opt.fresnel;
    Gdiplus::SolidBrush bCrit(ok ? Gdiplus::Color(255, 127, 224, 176) : Gdiplus::Color(255, 255, 106, 61));
    float cx = X(p.d[k]), cy = Y(p.eff[k]);
    g.FillEllipse(&bCrit, cx - 4.5f, cy - 4.5f, 9.0f, 9.0f);

    std::wostringstream cl;
    cl << L"punto critico: " << static_cast<int>(std::round(p.minRatio * 100.0))
       << L"% F1 libre (exigido " << static_cast<int>(std::round(opt.fresnel * 100.0)) << L"%)";
    float tx = (cx > pl + pw * 0.65f) ? (cx - 215.0f) : (cx + 10.0f);
    g.DrawString(cl.str().c_str(), -1, &fTiny, Gdiplus::PointF(tx, std::max(pt + 2.0f, cy - 16.0f)), &bCrit);
}

} // namespace tm_ui
