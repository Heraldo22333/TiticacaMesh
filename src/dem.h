#pragma once
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>
#include <algorithm>
#include <windows.h>
#include "inflate.h"

#ifndef IDR_DEM_ZBIN
#define IDR_DEM_ZBIN 101
#endif

namespace tm_core {

constexpr double C_LIGHT = 299792458.0;
constexpr double R_EARTH = 6371000.0;
constexpr double PI_VAL  = 3.14159265358979323846;

struct Locality {
    std::string name;
    double lat = 0.0;
    double lon = 0.0;
};

struct Preset {
    std::string name;
    std::vector<Locality> locs;
};

struct DEM {
    int w = 0;
    int h = 0;
    double lon0 = 0.0;
    double lat0 = 0.0;
    double dlon = 0.0;
    double dlat = 0.0;
    double mx = 30.0;
    double my = 30.0;
    double minElev = 0.0;
    double maxElev = 0.0;
    bool hasLake = false;
    double lake = 0.0;
    double base = 0.0;
    size_t validCount = 0;
    size_t noDataCount = 0;
    std::string name;
    std::vector<std::string> missingTiles;
    std::vector<std::string> excludedTiles;
    std::vector<float> data; // NaN = NoData

    void finalizeStats() {
        double latc = lat0 - (h * dlat) * 0.5;
        double p = latc * PI_VAL / 180.0;
        double mLat = 111132.92 - 559.82 * std::cos(2.0 * p) + 1.175 * std::cos(4.0 * p);
        double mLon = 111412.84 * std::cos(p) - 93.5 * std::cos(3.0 * p);
        mx = dlon * mLon;
        my = dlat * mLat;

        double mn = std::numeric_limits<double>::infinity();
        double mxv = -std::numeric_limits<double>::infinity();
        size_t vc = 0;
        for (float v : data) {
            if (!std::isfinite(v)) continue;
            if (v < mn) mn = v;
            if (v > mxv) mxv = v;
            vc++;
        }
        minElev = vc ? mn : 0.0;
        maxElev = vc ? mxv : 1.0;
        validCount = vc;
        noDataCount = data.size() - vc;
        base = hasLake ? lake : minElev;
    }

    // Interpolacion bilineal exacta con propagacion segura de NoData (identica al HTML)
    double at(double fx, double fy) const {
        if (!std::isfinite(fx) || !std::isfinite(fy) || w <= 0 || h <= 0)
            return std::numeric_limits<double>::quiet_NaN();
        if (fx < 0.0) fx = 0.0;
        if (fy < 0.0) fy = 0.0;
        if (fx > w - 1) fx = w - 1;
        if (fy > h - 1) fy = h - 1;

        int x0 = static_cast<int>(fx);
        int y0 = static_cast<int>(fy);
        int x1 = (x0 < w - 1) ? x0 + 1 : x0;
        int y1 = (y0 < h - 1) ? y0 + 1 : y0;
        double tx = fx - x0;
        double ty = fy - y0;

        float v[4] = {
            data[static_cast<size_t>(y0) * w + x0],
            data[static_cast<size_t>(y0) * w + x1],
            data[static_cast<size_t>(y1) * w + x0],
            data[static_cast<size_t>(y1) * w + x1]
        };
        double q[4] = {
            (1.0 - tx) * (1.0 - ty),
            tx * (1.0 - ty),
            (1.0 - tx) * ty,
            tx * ty
        };
        double sum = 0.0, weight = 0.0;
        for (int i = 0; i < 4; i++) {
            if (q[i] <= 1e-10) continue;
            if (!std::isfinite(v[i])) return std::numeric_limits<double>::quiet_NaN();
            sum += v[i] * q[i];
            weight += q[i];
        }
        return weight > 0.0 ? sum / weight : std::numeric_limits<double>::quiet_NaN();
    }

    void toCell(double lon, double lat, double& fx, double& fy) const {
        fx = (lon - lon0) / dlon - 0.5;
        fy = (lat0 - lat) / dlat - 0.5;
    }

    void toLL(double fx, double fy, double& lon, double& lat) const {
        lon = lon0 + (fx + 0.5) * dlon;
        lat = lat0 - (fy + 0.5) * dlat;
    }

    double distCells(double fx1, double fy1, double fx2, double fy2) const {
        return std::hypot((fx1 - fx2) * mx, (fy1 - fy2) * my);
    }
};

// Escenarios predefinidos exactos del prototipo HTML (Chucuito: Juli, Pomata, Ilave)
inline std::vector<Preset> getDefaultPresets() {
    return {
        {
            "Juli y 6 comunidades de valle (demo)",
            {
                {"Juli",        -16.2167, -69.4500},
                {"Comunidad A", -16.2996, -69.3453},
                {"Comunidad B", -16.3189, -69.5319},
                {"Comunidad C", -16.1724, -69.5446},
                {"Comunidad D", -16.2436, -69.5230},
                {"Comunidad E", -16.2473, -69.3875},
                {"Comunidad F", -16.2757, -69.4667}
            }
        },
        {
            "Cabeceras Ilave, Juli, Pomata + interior",
            {
                {"Ilave",       -16.0833, -69.6333},
                {"Juli",        -16.2167, -69.4500},
                {"Pomata",      -16.2717, -69.2925},
                {"Comunidad G", -16.3950, -69.4200},
                {"Comunidad H", -16.3700, -69.5800},
                {"Comunidad I", -16.3600, -69.2500}
            }
        }
    };
}

// Carga el DEM Copernicus real 2082x1662 incrustado como recurso binario RCDATA dentro del .exe
inline bool loadEmbeddedDEM(DEM& out) {
    HRSRC hRes = FindResourceW(nullptr, MAKEINTRESOURCEW(IDR_DEM_ZBIN), MAKEINTRESOURCEW(10));
    if (!hRes) return false;
    HGLOBAL hMem = LoadResource(nullptr, hRes);
    if (!hMem) return false;
    DWORD sz = SizeofResource(nullptr, hRes);
    const uint8_t* ptr = static_cast<const uint8_t*>(LockResource(hMem));
    if (!ptr || sz == 0) return false;

    const int W = 2082, H = 1662;
    std::vector<uint8_t> raw;
    if (!tm_inflate::inflateZlib(ptr, sz, raw, static_cast<size_t>(W) * H * 2)) return false;
    if (raw.size() < static_cast<size_t>(W) * H * 2) return false;

    out = DEM{};
    out.w = W;
    out.h = H;
    out.lon0 = -69.7115802351862;
    out.lat0 = -16.014650923934628;
    out.dlon = 0.0002777777777777778;
    out.dlat = 0.0002777777777777778;
    out.name = "Chucuito \xC2\xB7 Juli\xE2\x80\x93Pomata\xE2\x80\x93Ilave";
    out.data.resize(static_cast<size_t>(W) * H);

    const int16_t* deltas = reinterpret_cast<const int16_t*>(raw.data());
    double lake = std::numeric_limits<double>::infinity();
    for (int y = 0; y < H; y++) {
        int32_t acc = 0;
        size_t o = static_cast<size_t>(y) * W;
        for (int x = 0; x < W; x++) {
            acc += deltas[o + x];
            float v = static_cast<float>(acc);
            out.data[o + x] = v;
            if (v < lake) lake = v;
        }
    }
    out.hasLake = true;
    out.lake = lake;
    out.finalizeStats();
    return true;
}

} // namespace tm_core
