#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <limits>
#include <cctype>
#include <regex>
#include "dem.h"
#include "inflate.h"

// Cargador nativo C++ de archivos DEM reales:
// - GeoTIFF (.tif / .tiff) sin compresion o DEFLATE (tiled/stripped, Float32/Int16/UInt16, Predictor 1/2/3)
// - SRTM (.hgt) de 1" (3601x3601) o 3" (1201x1201)
// - ESRI ASCII Grid (.asc)
// - Archivos .zip conteniendo multiples teselas + mosaico geografico automatico
namespace tm_io {

struct RawTile {
    int w = 0, h = 0;
    double lon0 = 0, lat0 = 0, dlon = 0, dlat = 0;
    std::string name;
    std::vector<float> data;
};

inline std::string toLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

inline std::string baseName(const std::string& path) {
    size_t pos = path.find_last_of("\\/");
    return (pos == std::string::npos) ? path : path.substr(pos + 1);
}

inline bool readAllBytes(const std::wstring& path, std::vector<uint8_t>& out) {
    std::ifstream f(path.c_str(), std::ios::binary | std::ios::ate);
    if (!f) return false;
    auto sz = f.tellg();
    if (sz <= 0) return false;
    out.resize(static_cast<size_t>(sz));
    f.seekg(0, std::ios::beg);
    return static_cast<bool>(f.read(reinterpret_cast<char*>(out.data()), sz));
}

inline uint16_t rdU16(const uint8_t* p, bool le) {
    return le ? static_cast<uint16_t>(p[0] | (p[1] << 8))
              : static_cast<uint16_t>((p[0] << 8) | p[1]);
}
inline uint32_t rdU32(const uint8_t* p, bool le) {
    return le ? (uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24))
              : ((uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]));
}
inline double rdF64(const uint8_t* p, bool le) {
    uint8_t b[8];
    if (le) std::memcpy(b, p, 8);
    else for (int i = 0; i < 8; i++) b[i] = p[7 - i];
    double v;
    std::memcpy(&v, b, 8);
    return v;
}
inline float rdF32(const uint8_t* p, bool le) {
    uint8_t b[4];
    if (le) std::memcpy(b, p, 4);
    else for (int i = 0; i < 4; i++) b[i] = p[3 - i];
    float v;
    std::memcpy(&v, b, 4);
    return v;
}

inline bool parseHGT(const std::vector<uint8_t>& bytes, const std::string& fname, RawTile& out, std::string& err) {
    int side = 0;
    if (bytes.size() == 3601ULL * 3601ULL * 2) side = 3601;
    else if (bytes.size() == 1201ULL * 1201ULL * 2) side = 1201;
    else { err = "Tamano HGT no reconocido (" + fname + ")"; return false; }

    std::string up = fname;
    for (char& c : up) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    std::smatch m;
    if (!std::regex_search(up, m, std::regex("([NS])(\\d{2})([EW])(\\d{3})"))) {
        err = "Nombre HGT sin coordenadas SRTM (" + fname + ")";
        return false;
    }
    int latDeg = std::stoi(m[2].str()) * (m[1].str() == "S" ? -1 : 1);
    int lonDeg = std::stoi(m[4].str()) * (m[3].str() == "W" ? -1 : 1);

    out = RawTile{};
    out.w = side;
    out.h = side;
    out.dlon = 1.0 / (side - 1);
    out.dlat = 1.0 / (side - 1);
    out.lon0 = lonDeg - out.dlon * 0.5;
    out.lat0 = (latDeg + 1.0) + out.dlat * 0.5;
    out.name = fname;
    out.data.resize(static_cast<size_t>(side) * side);

    for (size_t i = 0; i < out.data.size(); i++) {
        int16_t v = static_cast<int16_t>((bytes[i * 2] << 8) | bytes[i * 2 + 1]);
        out.data[i] = (v == -32768) ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(v);
    }
    return true;
}

inline bool parseASC(const std::vector<uint8_t>& bytes, const std::string& fname, RawTile& out, std::string& err) {
    std::string text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    std::istringstream iss(text);
    int ncols = 0, nrows = 0;
    double xll = -69.9, yll = -16.0, cell = 0.00027778, nodata = -9999.0;
    std::string line;
    std::streampos dataPos = 0;
    for (int i = 0; i < 8; i++) {
        dataPos = iss.tellg();
        if (!std::getline(iss, line)) break;
        std::istringstream ls(line);
        std::string k; double val = 0;
        if (!(ls >> k >> val)) { iss.seekg(dataPos); break; }
        std::string kl = toLower(k);
        if (kl == "ncols") ncols = static_cast<int>(val);
        else if (kl == "nrows") nrows = static_cast<int>(val);
        else if (kl == "xllcorner" || kl == "xllcenter") xll = val;
        else if (kl == "yllcorner" || kl == "yllcenter") yll = val;
        else if (kl == "cellsize") cell = val;
        else if (kl == "nodata_value") nodata = val;
        else { iss.seekg(dataPos); break; }
    }
    if (ncols < 8 || nrows < 8) { err = "Encabezado ASC invalido"; return false; }

    out = RawTile{};
    out.w = ncols;
    out.h = nrows;
    double stepDeg = (cell < 0.1) ? cell : (cell / 111320.0);
    out.dlon = stepDeg;
    out.dlat = stepDeg;
    out.lon0 = xll;
    out.lat0 = yll + nrows * stepDeg;
    out.name = fname;
    out.data.assign(static_cast<size_t>(ncols) * nrows, std::numeric_limits<float>::quiet_NaN());

    double v = 0;
    size_t idx = 0;
    while (idx < out.data.size() && (iss >> v)) {
        out.data[idx++] = (std::abs(v - nodata) < 1e-2) ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(v);
    }
    return true;
}

inline bool parseGeoTIFF(const std::vector<uint8_t>& bytes, const std::string& fname, RawTile& out, std::string& err) {
    if (bytes.size() < 16) { err = "Archivo TIFF demasiado corto"; return false; }
    bool le = (bytes[0] == 'I' && bytes[1] == 'I');
    if (!le && !(bytes[0] == 'M' && bytes[1] == 'M')) { err = "Firma TIFF invalida"; return false; }
    uint16_t magic = rdU16(bytes.data() + 2, le);
    if (magic != 42) { err = "Solo se soporta GeoTIFF clasico (magic 42)"; return false; }

    uint32_t ifdOff = rdU32(bytes.data() + 4, le);
    if (ifdOff + 2 > bytes.size()) { err = "IFD fuera de rango"; return false; }
    uint16_t numEnt = rdU16(bytes.data() + ifdOff, le);

    int width = 0, height = 0, bps = 32, comp = 1, pred = 1, sampFmt = 1;
    int tileW = 0, tileH = 0, rowsPerStrip = 0;
    std::vector<uint32_t> offsets, counts;
    double scaleX = 1.0 / 3600.0, scaleY = 1.0 / 3600.0;
    double tieLon = -69.9, tieLat = -16.0;
    double noDataVal = -9999.0;
    bool hasNoData = false;

    auto readU32Arr = [&](uint16_t typ, uint32_t cnt, uint32_t valOff, size_t entryOff) {
        std::vector<uint32_t> res;
        size_t sz = (typ == 3) ? 2 : (typ == 4 ? 4 : 1);
        const uint8_t* ptr = (cnt * sz <= 4) ? (bytes.data() + entryOff + 8) : (bytes.data() + valOff);
        if (ptr + cnt * sz > bytes.data() + bytes.size()) return res;
        res.reserve(cnt);
        for (uint32_t i = 0; i < cnt; i++) {
            if (typ == 3) res.push_back(rdU16(ptr + i * 2, le));
            else if (typ == 4) res.push_back(rdU32(ptr + i * 4, le));
            else res.push_back(ptr[i]);
        }
        return res;
    };

    for (uint16_t i = 0; i < numEnt; i++) {
        size_t off = ifdOff + 2 + i * 12;
        if (off + 12 > bytes.size()) break;
        uint16_t tag = rdU16(bytes.data() + off, le);
        uint16_t typ = rdU16(bytes.data() + off + 2, le);
        uint32_t cnt = rdU32(bytes.data() + off + 4, le);
        uint32_t vo  = rdU32(bytes.data() + off + 8, le);

        auto firstU32 = [&]() -> uint32_t {
            auto a = readU32Arr(typ, 1, vo, off);
            return a.empty() ? 0 : a[0];
        };

        switch (tag) {
            case 256: width = static_cast<int>(firstU32()); break;
            case 257: height = static_cast<int>(firstU32()); break;
            case 258: bps = static_cast<int>(firstU32()); break;
            case 259: comp = static_cast<int>(firstU32()); break;
            case 273: offsets = readU32Arr(typ, cnt, vo, off); break;
            case 278: rowsPerStrip = static_cast<int>(firstU32()); break;
            case 279: counts = readU32Arr(typ, cnt, vo, off); break;
            case 317: pred = static_cast<int>(firstU32()); break;
            case 322: tileW = static_cast<int>(firstU32()); break;
            case 323: tileH = static_cast<int>(firstU32()); break;
            case 324: offsets = readU32Arr(typ, cnt, vo, off); break;
            case 325: counts = readU32Arr(typ, cnt, vo, off); break;
            case 339: sampFmt = static_cast<int>(firstU32()); break;
            case 33550: // ModelPixelScaleTag
                if (typ == 12 && cnt >= 2 && vo + 16 <= bytes.size()) {
                    scaleX = rdF64(bytes.data() + vo, le);
                    scaleY = rdF64(bytes.data() + vo + 8, le);
                }
                break;
            case 33922: // ModelTiepointTag
                if (typ == 12 && cnt >= 6 && vo + 48 <= bytes.size()) {
                    tieLon = rdF64(bytes.data() + vo + 24, le);
                    tieLat = rdF64(bytes.data() + vo + 32, le);
                }
                break;
            case 42113: // GDAL_NODATA
                if (typ == 2 && cnt > 0 && vo + cnt <= bytes.size()) {
                    std::string s(reinterpret_cast<const char*>(bytes.data() + vo), cnt);
                    try { noDataVal = std::stod(s); hasNoData = true; } catch (...) {}
                }
                break;
        }
    }

    if (width <= 0 || height <= 0 || offsets.empty() || offsets.size() != counts.size()) {
        err = "Metadatos GeoTIFF incompletos (" + fname + ")";
        return false;
    }
    if (comp != 1 && comp != 8 && comp != 32946) {
        err = "Compresion TIFF no soportada (" + std::to_string(comp) + "). Usa DEFLATE o sin compresion.";
        return false;
    }

    // Factor de submuestreo si el GeoTIFF es muy grande (para mantener consumo fluido en 32-bit)
    int step = 1;
    while (static_cast<long long>(width / step) * (height / step) > 4500000LL) step++;
    int outW = (width + step - 1) / step;
    int outH = (height + step - 1) / step;

    out = RawTile{};
    out.w = outW;
    out.h = outH;
    out.dlon = scaleX * step;
    out.dlat = scaleY * step;
    out.lon0 = tieLon;
    out.lat0 = tieLat;
    out.name = fname;
    out.data.assign(static_cast<size_t>(outW) * outH, std::numeric_limits<float>::quiet_NaN());

    auto decodeBlock = [&](const std::vector<uint8_t>& blk, int bw, int bh, int x0, int y0) {
        std::vector<float> vals(static_cast<size_t>(bw) * bh, std::numeric_limits<float>::quiet_NaN());
        if (bps == 32 && sampFmt == 3) {
            if (blk.size() < static_cast<size_t>(bw) * bh * 4) return;
            if (pred == 3) {
                std::vector<uint8_t> tmp = blk;
                for (int r = 0; r < bh; r++) {
                    uint8_t* row = tmp.data() + static_cast<size_t>(r) * bw * 4;
                    for (int k = 1; k < bw * 4; k++) row[k] = static_cast<uint8_t>(row[k] + row[k - 1]);
                    for (int c = 0; c < bw; c++) {
                        uint8_t fb[4];
                        if (le) {
                            fb[3] = row[c];
                            fb[2] = row[bw + c];
                            fb[1] = row[2 * bw + c];
                            fb[0] = row[3 * bw + c];
                        } else {
                            fb[0] = row[c];
                            fb[1] = row[bw + c];
                            fb[2] = row[2 * bw + c];
                            fb[3] = row[3 * bw + c];
                        }
                        float fv;
                        std::memcpy(&fv, fb, 4);
                        vals[static_cast<size_t>(r) * bw + c] = fv;
                    }
                }
            } else {
                for (size_t k = 0; k < vals.size(); k++) vals[k] = rdF32(blk.data() + k * 4, le);
            }
        } else if (bps == 16) {
            if (blk.size() < static_cast<size_t>(bw) * bh * 2) return;
            for (int r = 0; r < bh; r++) {
                int32_t acc = 0;
                for (int c = 0; c < bw; c++) {
                    size_t idx = static_cast<size_t>(r) * bw + c;
                    uint16_t raw = rdU16(blk.data() + idx * 2, le);
                    int32_t v = (sampFmt == 2) ? static_cast<int16_t>(raw) : static_cast<int32_t>(raw);
                    if (pred == 2) { acc = (c == 0) ? v : (acc + v); v = acc; }
                    vals[idx] = (v == -32768) ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(v);
                }
            }
        }

        for (int r = 0; r < bh; r++) {
            int gy = y0 + r;
            if (gy >= height || (gy % step) != 0) continue;
            int oy = gy / step;
            for (int c = 0; c < bw; c++) {
                int gx = x0 + c;
                if (gx >= width || (gx % step) != 0) continue;
                float fv = vals[static_cast<size_t>(r) * bw + c];
                if (hasNoData && std::isfinite(fv) && std::abs(fv - noDataVal) < 1e-2)
                    fv = std::numeric_limits<float>::quiet_NaN();
                out.data[static_cast<size_t>(oy) * outW + (gx / step)] = fv;
            }
        }
    };

    bool isTiled = (tileW > 0 && tileH > 0);
    int tilesX = isTiled ? ((width + tileW - 1) / tileW) : 1;
    std::vector<uint8_t> decomp;

    for (size_t i = 0; i < offsets.size(); i++) {
        if (offsets[i] + counts[i] > bytes.size()) continue;
        const uint8_t* src = bytes.data() + offsets[i];
        std::vector<uint8_t> blk;
        if (comp == 1) {
            blk.assign(src, src + counts[i]);
        } else {
            if (!tm_inflate::inflateZlib(src, counts[i], decomp)) continue;
            blk.swap(decomp);
        }

        if (isTiled) {
            int tx = static_cast<int>(i % tilesX);
            int ty = static_cast<int>(i / tilesX);
            decodeBlock(blk, tileW, tileH, tx * tileW, ty * tileH);
        } else {
            int rps = (rowsPerStrip > 0) ? rowsPerStrip : height;
            int y0 = static_cast<int>(i) * rps;
            int bh = std::min(rps, height - y0);
            decodeBlock(blk, width, bh, 0, y0);
        }
    }
    return true;
}

inline bool extractZipTiles(const std::vector<uint8_t>& zipBytes, std::vector<RawTile>& tiles, std::string& err) {
    // Buscar End of Central Directory (0x06054b50)
    int eocd = -1;
    for (int i = static_cast<int>(zipBytes.size()) - 22; i >= std::max(0, static_cast<int>(zipBytes.size()) - 65560); i--) {
        if (rdU32(zipBytes.data() + i, true) == 0x06054b50u) { eocd = i; break; }
    }
    if (eocd < 0) { err = "Archivo ZIP invalido"; return false; }

    uint16_t count = rdU16(zipBytes.data() + eocd + 10, true);
    uint32_t cdOff = rdU32(zipBytes.data() + eocd + 16, true);
    size_t p = cdOff;

    for (uint16_t i = 0; i < count && p + 46 <= zipBytes.size(); i++) {
        if (rdU32(zipBytes.data() + p, true) != 0x02014b50u) break;
        uint16_t method = rdU16(zipBytes.data() + p + 10, true);
        uint32_t compSz = rdU32(zipBytes.data() + p + 20, true);
        uint32_t uncompSz = rdU32(zipBytes.data() + p + 24, true);
        uint16_t nameLen = rdU16(zipBytes.data() + p + 28, true);
        uint16_t extLen  = rdU16(zipBytes.data() + p + 30, true);
        uint16_t cmtLen  = rdU16(zipBytes.data() + p + 32, true);
        uint32_t locOff  = rdU32(zipBytes.data() + p + 42, true);

        std::string ename(reinterpret_cast<const char*>(zipBytes.data() + p + 46), nameLen);
        p += 46 + nameLen + extLen + cmtLen;

        std::string low = toLower(ename);
        bool isDem = (low.size() > 4 && (low.substr(low.size() - 4) == ".tif" ||
                                         low.substr(low.size() - 4) == ".hgt" ||
                                         low.substr(low.size() - 4) == ".asc")) ||
                     (low.size() > 5 && low.substr(low.size() - 5) == ".tiff");
        if (!isDem || locOff + 30 > zipBytes.size()) continue;

        uint16_t lName = rdU16(zipBytes.data() + locOff + 26, true);
        uint16_t lExt  = rdU16(zipBytes.data() + locOff + 28, true);
        size_t dataOff = locOff + 30 + lName + lExt;
        if (dataOff + compSz > zipBytes.size()) continue;

        std::vector<uint8_t> entryData;
        if (method == 0) {
            entryData.assign(zipBytes.data() + dataOff, zipBytes.data() + dataOff + compSz);
        } else if (method == 8) {
            if (!tm_inflate::inflateRaw(zipBytes.data() + dataOff, compSz, entryData, uncompSz)) continue;
        } else continue;

        RawTile tile;
        std::string subErr;
        bool ok = false;
        if (low.substr(low.size() - 4) == ".hgt") ok = parseHGT(entryData, baseName(ename), tile, subErr);
        else if (low.substr(low.size() - 4) == ".asc") ok = parseASC(entryData, baseName(ename), tile, subErr);
        else ok = parseGeoTIFF(entryData, baseName(ename), tile, subErr);
        if (ok) tiles.push_back(std::move(tile));
    }
    return !tiles.empty();
}

// Une una o varias teselas en un unico DEM georreferenciado
inline bool loadDEMFiles(const std::vector<std::wstring>& paths, tm_core::DEM& out, std::string& err) {
    std::vector<RawTile> tiles;
    for (const auto& wp : paths) {
        std::vector<uint8_t> bytes;
        if (!readAllBytes(wp, bytes)) { err = "No se pudo leer el archivo seleccionado"; return false; }

        int needed = WideCharToMultiByte(CP_UTF8, 0, wp.c_str(), -1, nullptr, 0, nullptr, nullptr);
        std::string pathUtf8(needed > 0 ? needed - 1 : 0, '\0');
        WideCharToMultiByte(CP_UTF8, 0, wp.c_str(), -1, pathUtf8.data(), needed, nullptr, nullptr);
        std::string fn = baseName(pathUtf8);
        std::string low = toLower(fn);

        if (low.size() > 4 && low.substr(low.size() - 4) == ".zip") {
            if (!extractZipTiles(bytes, tiles, err)) return false;
        } else {
            RawTile t;
            bool ok = false;
            if (low.size() > 4 && low.substr(low.size() - 4) == ".hgt") ok = parseHGT(bytes, fn, t, err);
            else if (low.size() > 4 && low.substr(low.size() - 4) == ".asc") ok = parseASC(bytes, fn, t, err);
            else ok = parseGeoTIFF(bytes, fn, t, err);
            if (!ok) return false;
            tiles.push_back(std::move(t));
        }
    }
    if (tiles.empty()) { err = "No se encontraron archivos DEM validos (.tif/.hgt/.asc/.zip)"; return false; }

    if (tiles.size() == 1) {
        const auto& t = tiles[0];
        out = tm_core::DEM{};
        out.w = t.w; out.h = t.h;
        out.lon0 = t.lon0; out.lat0 = t.lat0;
        out.dlon = t.dlon; out.dlat = t.dlat;
        out.name = t.name;
        out.data = t.data;
        out.hasLake = false;
        out.finalizeStats();
        return out.validCount > 0;
    }

    // Mosaico multi-tesela
    double minLon = 1e18, maxLon = -1e18, minLat = 1e18, maxLat = -1e18;
    double dlon = tiles[0].dlon, dlat = tiles[0].dlat;
    for (const auto& t : tiles) {
        minLon = std::min(minLon, t.lon0);
        maxLon = std::max(maxLon, t.lon0 + t.w * t.dlon);
        maxLat = std::max(maxLat, t.lat0);
        minLat = std::min(minLat, t.lat0 - t.h * t.dlat);
    }
    int W = std::max(16, static_cast<int>(std::round((maxLon - minLon) / dlon)));
    int H = std::max(16, static_cast<int>(std::round((maxLat - minLat) / dlat)));
    int scale = 1;
    while (static_cast<long long>(W / scale) * (H / scale) > 4500000LL) scale++;
    W = (W + scale - 1) / scale;
    H = (H + scale - 1) / scale;
    dlon *= scale;
    dlat *= scale;

    out = tm_core::DEM{};
    out.w = W; out.h = H;
    out.lon0 = minLon; out.lat0 = maxLat;
    out.dlon = dlon; out.dlat = dlat;
    out.name = "Mosaico (" + std::to_string(tiles.size()) + " teselas)";
    out.data.assign(static_cast<size_t>(W) * H, std::numeric_limits<float>::quiet_NaN());

    for (const auto& t : tiles) {
        for (int y = 0; y < H; y++) {
            double lat = maxLat - (y + 0.5) * dlat;
            double ty = (t.lat0 - lat) / t.dlat - 0.5;
            if (ty < 0 || ty >= t.h - 1) continue;
            int ry = static_cast<int>(std::round(ty));
            for (int x = 0; x < W; x++) {
                double lon = minLon + (x + 0.5) * dlon;
                double tx = (lon - t.lon0) / t.dlon - 0.5;
                if (tx < 0 || tx >= t.w - 1) continue;
                int rx = static_cast<int>(std::round(tx));
                float v = t.data[static_cast<size_t>(ry) * t.w + rx];
                if (std::isfinite(v)) out.data[static_cast<size_t>(y) * W + x] = v;
            }
        }
    }
    out.hasLake = false;
    out.finalizeStats();
    return out.validCount > 0;
}

} // namespace tm_io
