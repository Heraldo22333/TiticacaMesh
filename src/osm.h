#pragma once
#include <windows.h>
#include <winhttp.h>
#include <gdiplus.h>
#include <string>
#include <vector>
#include <unordered_map>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <memory>
#include "dem.h"
#include "inflate.h"

#ifndef IDR_OSM_ZBIN
#define IDR_OSM_ZBIN 102
#endif

// Cliente nativo WinHTTP para OpenStreetMap (Overpass multi-mirror, Nominatim, teselas PNG)
// + parser JSON completo en C++17 + ensamblado de multipoligonos (Lago Titicaca, rios, vias, lugares)
namespace tm_osm {

struct GeoPt { double lon = 0.0, lat = 0.0; };
struct OsmRing { std::string role; std::vector<GeoPt> coords; };
struct OsmWater { std::string name; std::vector<OsmRing> rings; GeoPt labelPt; bool hasLabel = false; };
struct OsmLine { std::string name; std::string kind; std::vector<GeoPt> coords; };
struct OsmPlace { double lon = 0.0, lat = 0.0; std::string name; std::string place; };

struct OsmData {
    std::vector<OsmWater> water;
    std::vector<OsmLine> rivers;
    std::vector<OsmLine> roads;
    std::vector<OsmPlace> places;
};

struct GeoLocateRes {
    bool ok = false;
    double lat = 0.0, lon = 0.0;
    std::string label;
    std::string err;
};

inline std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return L"";
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), w.data(), n);
    return w;
}

inline std::string wideToUtf8(const std::wstring& w) {
    if (w.empty()) return "";
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    std::string s(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
    return s;
}

inline bool httpRequest(const std::wstring& host, INTERNET_PORT port, bool useHttps,
                        const std::wstring& path, const std::wstring& method,
                        const std::string& postBody, const std::wstring& extraHeaders,
                        std::vector<uint8_t>& outBody, int timeoutMs = 25000) {
    outBody.clear();
    HINTERNET hSession = WinHttpOpen(L"TiticacaMesh-WinAPI/1.0 (Academic Project Puno)",
                                     WINHTTP_ACCESS_TYPE_DEFAULT_PROXY,
                                     WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!hSession) return false;
    WinHttpSetTimeouts(hSession, timeoutMs, timeoutMs, timeoutMs, timeoutMs);

    HINTERNET hConnect = WinHttpConnect(hSession, host.c_str(), port, 0);
    if (!hConnect) { WinHttpCloseHandle(hSession); return false; }

    DWORD flags = useHttps ? WINHTTP_FLAG_SECURE : 0;
    HINTERNET hReq = WinHttpOpenRequest(hConnect, method.c_str(), path.c_str(), nullptr,
                                        WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, flags);
    if (!hReq) { WinHttpCloseHandle(hConnect); WinHttpCloseHandle(hSession); return false; }

    BOOL ok = WinHttpSendRequest(
        hReq,
        extraHeaders.empty() ? WINHTTP_NO_ADDITIONAL_HEADERS : extraHeaders.c_str(),
        extraHeaders.empty() ? 0 : static_cast<DWORD>(extraHeaders.size()),
        postBody.empty() ? WINHTTP_NO_REQUEST_DATA : const_cast<char*>(postBody.data()),
        static_cast<DWORD>(postBody.size()),
        static_cast<DWORD>(postBody.size()),
        0
    );
    if (ok) ok = WinHttpReceiveResponse(hReq, nullptr);

    DWORD statusCode = 0, scSz = sizeof(statusCode);
    if (ok) WinHttpQueryHeaders(hReq, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                                WINHTTP_HEADER_NAME_BY_INDEX, &statusCode, &scSz, WINHTTP_NO_HEADER_INDEX);

    if (ok && statusCode >= 200 && statusCode < 300) {
        DWORD avail = 0;
        while (WinHttpQueryDataAvailable(hReq, &avail) && avail > 0) {
            size_t oldSz = outBody.size();
            outBody.resize(oldSz + avail);
            DWORD read = 0;
            if (!WinHttpReadData(hReq, outBody.data() + oldSz, avail, &read)) { ok = FALSE; break; }
            outBody.resize(oldSz + read);
        }
    } else {
        ok = FALSE;
    }

    WinHttpCloseHandle(hReq);
    WinHttpCloseHandle(hConnect);
    WinHttpCloseHandle(hSession);
    return ok != FALSE;
}

inline std::string urlEncode(const std::string& s) {
    std::ostringstream o;
    o << std::hex << std::uppercase;
    for (unsigned char c : s) {
        if (std::isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') o << c;
        else o << '%' << std::setw(2) << std::setfill('0') << static_cast<int>(c);
    }
    return o.str();
}

// ==================== PARSER JSON RECURSIVO PURO C++17 ====================
struct JVal {
    enum Kind { Null, Bool, Num, Str, Arr, Obj } kind = Null;
    double num = 0.0;
    bool b = false;
    std::string str;
    std::vector<JVal> arr;
    std::unordered_map<std::string, JVal> obj;

    const JVal* get(const std::string& k) const {
        if (kind != Obj) return nullptr;
        auto it = obj.find(k);
        return (it != obj.end()) ? &it->second : nullptr;
    }
    std::string strOf(const std::string& k) const {
        const JVal* v = get(k);
        return (v && v->kind == Str) ? v->str : "";
    }
    bool numOf(const std::string& k, double& out) const {
        const JVal* v = get(k);
        if (v && v->kind == Num) { out = v->num; return true; }
        return false;
    }
};

class JsonParser {
    const std::string& s_;
    size_t p_ = 0;

    void skipWs() {
        while (p_ < s_.size() && (s_[p_] == ' ' || s_[p_] == '\t' || s_[p_] == '\n' || s_[p_] == '\r')) p_++;
    }

    std::string parseString() {
        std::string out;
        if (p_ < s_.size() && s_[p_] == '"') p_++;
        while (p_ < s_.size()) {
            char c = s_[p_++];
            if (c == '"') break;
            if (c == '\\' && p_ < s_.size()) {
                char e = s_[p_++];
                switch (e) {
                    case '"': case '\\': case '/': out.push_back(e); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u':
                        if (p_ + 4 <= s_.size()) {
                            unsigned int code = 0;
                            for (int i = 0; i < 4; i++) {
                                char h = s_[p_++];
                                code <<= 4;
                                if (h >= '0' && h <= '9') code |= (h - '0');
                                else if (h >= 'a' && h <= 'f') code |= (h - 'a' + 10);
                                else if (h >= 'A' && h <= 'F') code |= (h - 'A' + 10);
                            }
                            if (code < 0x80) out.push_back(static_cast<char>(code));
                            else if (code < 0x800) {
                                out.push_back(static_cast<char>(0xC0 | (code >> 6)));
                                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                            } else {
                                out.push_back(static_cast<char>(0xE0 | (code >> 12)));
                                out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
                                out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                            }
                        }
                        break;
                    default: out.push_back(e); break;
                }
            } else {
                out.push_back(c);
            }
        }
        return out;
    }

    JVal parseNumber() {
        size_t start = p_;
        if (p_ < s_.size() && (s_[p_] == '-' || s_[p_] == '+')) p_++;
        while (p_ < s_.size() && (std::isdigit(static_cast<unsigned char>(s_[p_])) ||
               s_[p_] == '.' || s_[p_] == 'e' || s_[p_] == 'E' || s_[p_] == '+' || s_[p_] == '-')) p_++;
        JVal v; v.kind = JVal::Num;
        try { v.num = std::stod(s_.substr(start, p_ - start)); } catch (...) { v.num = 0.0; }
        return v;
    }

public:
    explicit JsonParser(const std::string& s) : s_(s) {}

    JVal parseValue() {
        skipWs();
        if (p_ >= s_.size()) return {};
        char c = s_[p_];
        if (c == '{') {
            p_++;
            JVal v; v.kind = JVal::Obj;
            skipWs();
            if (p_ < s_.size() && s_[p_] == '}') { p_++; return v; }
            while (p_ < s_.size()) {
                skipWs();
                if (p_ >= s_.size() || s_[p_] != '"') break;
                std::string k = parseString();
                skipWs();
                if (p_ < s_.size() && s_[p_] == ':') p_++;
                v.obj.emplace(std::move(k), parseValue());
                skipWs();
                if (p_ < s_.size() && s_[p_] == ',') { p_++; continue; }
                if (p_ < s_.size() && s_[p_] == '}') { p_++; break; }
                break;
            }
            return v;
        }
        if (c == '[') {
            p_++;
            JVal v; v.kind = JVal::Arr;
            skipWs();
            if (p_ < s_.size() && s_[p_] == ']') { p_++; return v; }
            while (p_ < s_.size()) {
                v.arr.push_back(parseValue());
                skipWs();
                if (p_ < s_.size() && s_[p_] == ',') { p_++; continue; }
                if (p_ < s_.size() && s_[p_] == ']') { p_++; break; }
                break;
            }
            return v;
        }
        if (c == '"') { JVal v; v.kind = JVal::Str; v.str = parseString(); return v; }
        if (c == 't' && s_.compare(p_, 4, "true") == 0) { p_ += 4; JVal v; v.kind = JVal::Bool; v.b = true; return v; }
        if (c == 'f' && s_.compare(p_, 5, "false") == 0) { p_ += 5; JVal v; v.kind = JVal::Bool; v.b = false; return v; }
        if (c == 'n' && s_.compare(p_, 4, "null") == 0) { p_ += 4; return {}; }
        return parseNumber();
    }
};

// ==================== ENSAMBLADO DE ANILLOS MULTIPOLIGONO (LAGO TITICACA) ====================
inline bool samePt(const GeoPt& a, const GeoPt& b) {
    return std::abs(a.lon - b.lon) < 1e-6 && std::abs(a.lat - b.lat) < 1e-6;
}

inline std::vector<GeoPt> parseGeomArray(const JVal* gArr) {
    std::vector<GeoPt> pts;
    if (!gArr || gArr->kind != JVal::Arr) return pts;
    pts.reserve(gArr->arr.size());
    for (const auto& it : gArr->arr) {
        double lat = 0, lon = 0;
        if (it.numOf("lat", lat) && it.numOf("lon", lon)) pts.push_back(GeoPt{lon, lat});
    }
    return pts;
}

inline std::vector<OsmRing> assembleRings(const JVal* members) {
    std::vector<OsmRing> rings;
    if (!members || members->kind != JVal::Arr) return rings;
    for (const char* role : {"outer", "inner"}) {
        std::vector<std::vector<GeoPt>> segs;
        for (const auto& m : members->arr) {
            std::string r = m.strOf("role");
            if (r.empty()) r = "outer";
            if (r != role) continue;
            auto pts = parseGeomArray(m.get("geometry"));
            if (pts.size() >= 2) segs.push_back(std::move(pts));
        }
        while (!segs.empty()) {
            std::vector<GeoPt> ring = std::move(segs.front());
            segs.erase(segs.begin());
            bool changed = true;
            int guard = 0;
            while (changed && guard++ < 600 && !samePt(ring.front(), ring.back())) {
                changed = false;
                for (size_t i = 0; i < segs.size(); i++) {
                    const auto& s = segs[i];
                    if (samePt(ring.back(), s.front())) {
                        ring.insert(ring.end(), s.begin() + 1, s.end());
                        segs.erase(segs.begin() + i); changed = true; break;
                    } else if (samePt(ring.back(), s.back())) {
                        for (int k = static_cast<int>(s.size()) - 2; k >= 0; k--) ring.push_back(s[k]);
                        segs.erase(segs.begin() + i); changed = true; break;
                    } else if (samePt(ring.front(), s.back())) {
                        std::vector<GeoPt> merged(s.begin(), s.end() - 1);
                        merged.insert(merged.end(), ring.begin(), ring.end());
                        ring = std::move(merged);
                        segs.erase(segs.begin() + i); changed = true; break;
                    } else if (samePt(ring.front(), s.front())) {
                        std::vector<GeoPt> merged;
                        for (int k = static_cast<int>(s.size()) - 1; k >= 1; k--) merged.push_back(s[k]);
                        merged.insert(merged.end(), ring.begin(), ring.end());
                        ring = std::move(merged);
                        segs.erase(segs.begin() + i); changed = true; break;
                    }
                }
            }
            if (ring.size() >= 4) rings.push_back(OsmRing{role, std::move(ring)});
        }
    }
    return rings;
}

inline bool parseOverpassJson(const std::string& jsonText, OsmData& out, std::string& statusMsg) {
    out = OsmData{};
    // Verificar que realmente sea JSON (rechaza paginas HTML de error 200)
    size_t firstNonWs = jsonText.find_first_not_of(" \t\r\n");
    if (firstNonWs == std::string::npos || jsonText[firstNonWs] != '{') return false;

    JsonParser parser(jsonText);
    JVal root = parser.parseValue();
    const JVal* els = root.get("elements");
    if (!els || els->kind != JVal::Arr) return false;

    for (const auto& el : els->arr) {
        std::string elType = el.strOf("type");
        const JVal* tags = el.get("tags");
        std::string name = tags ? tags->strOf("name") : "";
        if (name.empty() && tags) name = tags->strOf("name:es");

        if (elType == "node") {
            std::string pl = tags ? tags->strOf("place") : "";
            double lat = 0, lon = 0;
            if (!pl.empty() && el.numOf("lat", lat) && el.numOf("lon", lon)) {
                out.places.push_back(OsmPlace{lon, lat, name.empty() ? "Localidad" : name, pl});
            }
            continue;
        }
        if (elType == "way") {
            auto coords = parseGeomArray(el.get("geometry"));
            if (coords.size() < 2) continue;
            std::string nat = tags ? tags->strOf("natural") : "";
            std::string ww  = tags ? tags->strOf("waterway") : "";
            std::string hw  = tags ? tags->strOf("highway") : "";

            if (nat == "water" || ww == "riverbank") {
                if (coords.size() >= 4 && samePt(coords.front(), coords.back())) {
                    GeoPt c{0, 0};
                    for (const auto& p : coords) { c.lon += p.lon; c.lat += p.lat; }
                    c.lon /= coords.size(); c.lat /= coords.size();
                    OsmWater w;
                    w.name = name.empty() ? "Cuerpo de agua" : name;
                    w.rings.push_back(OsmRing{"outer", std::move(coords)});
                    w.labelPt = c; w.hasLabel = !name.empty();
                    out.water.push_back(std::move(w));
                }
            } else if (ww == "river" || ww == "canal" || ww == "stream") {
                out.rivers.push_back(OsmLine{name, ww, std::move(coords)});
            } else if (!hw.empty()) {
                out.roads.push_back(OsmLine{name, hw, std::move(coords)});
            }
            continue;
        }
        if (elType == "relation") {
            std::string nat = tags ? tags->strOf("natural") : "";
            std::string ww  = tags ? tags->strOf("waterway") : "";
            if (nat == "water" || ww == "riverbank") {
                auto rings = assembleRings(el.get("members"));
                if (!rings.empty()) {
                    const auto& ref = rings[0].coords;
                    GeoPt c{0, 0};
                    for (const auto& p : ref) { c.lon += p.lon; c.lat += p.lat; }
                    c.lon /= ref.size(); c.lat /= ref.size();
                    OsmWater w;
                    w.name = name.empty() ? "Cuerpo de agua" : name;
                    w.rings = std::move(rings);
                    w.labelPt = c; w.hasLabel = !name.empty();
                    out.water.push_back(std::move(w));
                }
            }
        }
    }

    if (out.roads.size() > 800)  out.roads.resize(800);
    if (out.rivers.size() > 500) out.rivers.resize(500);
    if (out.places.size() > 500) out.places.resize(500);

    std::ostringstream sm;
    sm << "Cartografia cargada: " << out.water.size() << " cuerpos de agua, "
       << out.rivers.size() << " rios/canales, " << out.roads.size()
       << " carreteras y " << out.places.size() << " localidades. (c) OSM";
    statusMsg = sm.str();
    return true;
}

// Carga la cartografia OSM real precargada para el DEM inicial de Chucuito (instantanea y 100% offline-safe)
inline bool loadEmbeddedOSM(OsmData& out, std::string& statusMsg) {
    HRSRC hRes = FindResourceW(nullptr, MAKEINTRESOURCEW(IDR_OSM_ZBIN), MAKEINTRESOURCEW(10));
    if (!hRes) return false;
    HGLOBAL hMem = LoadResource(nullptr, hRes);
    if (!hMem) return false;
    DWORD sz = SizeofResource(nullptr, hRes);
    const uint8_t* ptr = static_cast<const uint8_t*>(LockResource(hMem));
    if (!ptr || sz == 0) return false;

    std::vector<uint8_t> raw;
    if (!tm_inflate::inflateZlib(ptr, sz, raw, 1300000)) return false;
    std::string text(reinterpret_cast<const char*>(raw.data()), raw.size());
    return parseOverpassJson(text, out, statusMsg);
}

inline bool isDefaultChucuitoExtent(const tm_core::DEM& dem) {
    return dem.w == 2082 && dem.h == 1662 && std::abs(dem.lon0 - (-69.7115802351862)) < 0.01;
}

// 1) "Identificar zona" usando Nominatim (OpenStreetMap)
inline GeoLocateRes reverseGeocode(double lat, double lon) {
    GeoLocateRes r;
    r.lat = lat; r.lon = lon;
    std::wostringstream path;
    path << L"/reverse?format=jsonv2&lat=" << std::fixed << std::setprecision(6) << lat
         << L"&lon=" << lon << L"&zoom=14&accept-language=es";
    std::vector<uint8_t> body;
    if (!httpRequest(L"nominatim.openstreetmap.org", INTERNET_DEFAULT_HTTPS_PORT, true,
                     path.str(), L"GET", "", L"Accept: application/json\r\n", body, 12000)) {
        r.err = "Sin conexion a Nominatim (OpenStreetMap)";
        return r;
    }
    std::string j(reinterpret_cast<const char*>(body.data()), body.size());
    JsonParser p(j);
    JVal root = p.parseValue();
    r.label = root.strOf("display_name");
    if (r.label.empty()) r.label = root.strOf("name");
    r.ok = !r.label.empty();
    if (!r.ok) r.err = "Sin nombre registrado en OSM para ese punto";
    return r;
}

// 2) "Mi ubicacion GPS" nativa via geolocalizacion IP
inline GeoLocateRes detectUserLocation() {
    GeoLocateRes r;
    std::vector<uint8_t> body;
    bool got = httpRequest(L"ip-api.com", INTERNET_DEFAULT_HTTP_PORT, false,
                           L"/json/?fields=status,lat,lon,city,regionName,country",
                           L"GET", "", L"Accept: application/json\r\n", body, 9000);
    if (got) {
        std::string j(reinterpret_cast<const char*>(body.data()), body.size());
        JsonParser p(j);
        JVal root = p.parseValue();
        if (root.numOf("lat", r.lat) && root.numOf("lon", r.lon)) {
            std::string city = root.strOf("city");
            std::string reg  = root.strOf("regionName");
            std::string ctry = root.strOf("country");
            r.label = city;
            if (!reg.empty()) r.label += (r.label.empty() ? "" : ", ") + reg;
            if (!ctry.empty()) r.label += (r.label.empty() ? "" : ", ") + ctry;
            r.ok = true;
            return r;
        }
    }
    r.err = "No se pudo obtener la ubicacion (verifica tu conexion a internet)";
    return r;
}

// 3) Consulta Overpass multi-mirror (identica al HTML) con validacion JSON real + fallback local Chucuito
inline bool fetchOverpassLayers(const tm_core::DEM& dem, OsmData& out, std::string& statusMsg) {
    double lo0, la0, lo1, la1;
    dem.toLL(-0.5, -0.5, lo0, la0);
    dem.toLL(dem.w - 0.5, dem.h - 0.5, lo1, la1);
    double south = std::min(la0, la1), north = std::max(la0, la1);
    double west  = std::min(lo0, lo1), east  = std::max(lo0, lo1);

    std::ostringstream bb;
    bb << std::fixed << std::setprecision(5) << south << "," << west << "," << north << "," << east;
    std::string bbox = bb.str();

    // Consulta exacta de titicacamesh_copernicus_auto.html
    std::string query =
        "[out:json][timeout:45];("
        "way[\"natural\"=\"water\"](" + bbox + ");"
        "relation[\"natural\"=\"water\"](" + bbox + ");"
        "way[\"waterway\"=\"riverbank\"](" + bbox + ");"
        "relation[\"waterway\"=\"riverbank\"](" + bbox + ");"
        "way[\"waterway\"~\"^(river|canal)$\"](" + bbox + ");"
        "way[\"highway\"~\"^(motorway|trunk|primary|secondary|tertiary)$\"][\"name\"](" + bbox + ");"
        "node[\"place\"~\"^(city|town|village|hamlet)$\"](" + bbox + ");"
        ");out geom;";

    std::string post = "data=" + urlEncode(query);
    std::wstring hdrs = L"Content-Type: application/x-www-form-urlencoded;charset=UTF-8\r\nAccept: application/json\r\n";

    struct Mirror { const wchar_t* host; const wchar_t* path; };
    Mirror mirrors[4] = {
        {L"maps.mail.ru",             L"/osm/tools/overpass/api/interpreter"},
        {L"overpass-api.de",          L"/api/interpreter"},
        {L"overpass.kumi.systems",    L"/api/interpreter"},
        {L"overpass.private.coffee",  L"/api/interpreter"}
    };

    for (const auto& m : mirrors) {
        std::vector<uint8_t> body;
        if (!httpRequest(m.host, INTERNET_DEFAULT_HTTPS_PORT, true, m.path, L"POST", post, hdrs, body, 35000))
            continue;
        std::string text(reinterpret_cast<const char*>(body.data()), body.size());
        if (parseOverpassJson(text, out, statusMsg)) {
            return true;
        }
    }

    // Fallback instantaneo si es la zona de Chucuito (para no fallar nunca en presentacion)
    if (isDefaultChucuitoExtent(dem) && loadEmbeddedOSM(out, statusMsg)) {
        statusMsg += " (cache local)";
        return true;
    }

    statusMsg = "No se pudo consultar OpenStreetMap (servidores ocupados o sin internet). Reintenta.";
    return false;
}

// 4) Mini-mapa OSM nativo (teselas PNG con WinHTTP + GDI+)
struct OsmMiniMap {
    std::unique_ptr<Gdiplus::Bitmap> composed;
    double lonMin = 0, lonMax = 0, latMin = 0, latMax = 0;
    bool loaded = false;
    int zoom = 10;

    static double lon2tileX(double lon, int z) { return (lon + 180.0) / 360.0 * (1 << z); }
    static double lat2tileY(double lat, int z) {
        double r = lat * tm_core::PI_VAL / 180.0;
        return (1.0 - std::log(std::tan(r) + 1.0 / std::cos(r)) / tm_core::PI_VAL) * 0.5 * (1 << z);
    }
    static double tileX2lon(double x, int z) { return x / (1 << z) * 360.0 - 180.0; }
    static double tileY2lat(double y, int z) {
        double n = tm_core::PI_VAL - 2.0 * tm_core::PI_VAL * y / (1 << z);
        return 180.0 / tm_core::PI_VAL * std::atan(0.5 * (std::exp(n) - std::exp(-n)));
    }

    bool fetchForDEM(const tm_core::DEM& dem) {
        double lo0, la0, lo1, la1;
        dem.toLL(-0.5, -0.5, lo0, la0);
        dem.toLL(dem.w - 0.5, dem.h - 0.5, lo1, la1);
        double cLon = (lo0 + lo1) * 0.5;
        double cLat = (la0 + la1) * 0.5;
        double spanLon = std::max(0.05, std::abs(lo1 - lo0));

        int z = 10;
        for (int candZ = 13; candZ >= 6; candZ--) {
            double degPerTile = 360.0 / (1 << candZ);
            if (degPerTile * 2.2 >= spanLon) { z = candZ; break; }
        }
        zoom = z;

        int cx = static_cast<int>(std::floor(lon2tileX(cLon, z)));
        int cy = static_cast<int>(std::floor(lat2tileY(cLat, z)));
        int tx0 = cx - 1, ty0 = cy - 1;
        const int cols = 3, rows = 3;

        auto bmp = std::make_unique<Gdiplus::Bitmap>(cols * 256, rows * 256, PixelFormat32bppARGB);
        Gdiplus::Graphics g(bmp.get());
        g.Clear(Gdiplus::Color(255, 220, 230, 232));

        int gotAny = 0;
        for (int dy = 0; dy < rows; dy++) {
            for (int dx = 0; dx < cols; dx++) {
                int tx = tx0 + dx, ty = ty0 + dy;
                int maxT = (1 << z);
                if (ty < 0 || ty >= maxT) continue;
                tx = ((tx % maxT) + maxT) % maxT;

                std::wostringstream p;
                p << L"/" << z << L"/" << tx << L"/" << ty << L".png";
                std::vector<uint8_t> png;
                if (!httpRequest(L"tile.openstreetmap.org", INTERNET_DEFAULT_HTTPS_PORT, true,
                                 p.str(), L"GET", "", L"", png, 8000)) continue;
                if (png.size() < 64) continue;

                HGLOBAL hMem = GlobalAlloc(GMEM_MOVEABLE, png.size());
                if (!hMem) continue;
                void* dst = GlobalLock(hMem);
                std::memcpy(dst, png.data(), png.size());
                GlobalUnlock(hMem);

                IStream* pStream = nullptr;
                if (SUCCEEDED(CreateStreamOnHGlobal(hMem, TRUE, &pStream))) {
                    std::unique_ptr<Gdiplus::Image> tileImg(Gdiplus::Image::FromStream(pStream));
                    if (tileImg && tileImg->GetLastStatus() == Gdiplus::Ok) {
                        g.DrawImage(tileImg.get(), dx * 256, dy * 256, 256, 256);
                        gotAny++;
                    }
                    pStream->Release();
                } else {
                    GlobalFree(hMem);
                }
            }
        }

        if (gotAny == 0) return false;
        lonMin = tileX2lon(tx0, z);
        lonMax = tileX2lon(tx0 + cols, z);
        latMax = tileY2lat(ty0, z);
        latMin = tileY2lat(ty0 + rows, z);
        composed = std::move(bmp);
        loaded = true;
        return true;
    }
};

} // namespace tm_osm
