#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <windowsx.h>
#include <commdlg.h>
#include <shellapi.h>
#include <gdiplus.h>

#include <string>
#include <vector>
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <cmath>
#include <algorithm>
#include <chrono>

#include "dem.h"
#include "quadtree.h"
#include "kdtree.h"
#include "fresnel.h"
#include "steiner.h"
#include "dem_io.h"
#include "osm.h"
#include "render2d.h"
#include "render3d.h"

namespace {

constexpr UINT WM_APP_SOLVE_UPDATE = WM_APP + 1;
constexpr UINT WM_APP_OSM_DONE     = WM_APP + 2;
constexpr UINT WM_APP_GEO_DONE     = WM_APP + 3;
constexpr UINT WM_APP_MINIMAP_DONE = WM_APP + 4;
constexpr UINT_PTR TIMER_ANIM      = 1;

constexpr int SIDE_W   = 392;
constexpr int DRAWER_H = 225;

// Hit-testable UI elements drawn with GDI+
struct HitBox {
    RECT rc;
    std::string id;
    int tag = 0;
};

struct SliderDef {
    std::string id;
    std::wstring label;
    double minVal, maxVal, step;
    double* ptr;
    std::wstring suffix;
    int decimals;
    RECT trackRc{};
};

struct AppState {
    HWND hMain = nullptr;
    HWND hGl   = nullptr;
    ULONG_PTR gdipToken = 0;

    tm_core::DEM dem;
    tm_core::MaxPyramid pyr;
    std::unique_ptr<Gdiplus::Bitmap> baseBmp;

    std::vector<tm_core::Preset> presets;
    int presetIdx = 0;
    std::vector<tm_core::Locality> locs;

    tm_core::RFOptions opt;
    double rMaxKm = 12.0;
    double fresnelPct = 60.0;
    double maxCandD = 140.0;

    tm_ui::View2D view;
    tm_ui::LayerFlags layers;
    bool mode3D = false;

    // Resultados y progreso
    std::mutex mtx;
    std::unique_ptr<tm_core::RunOutput> run;
    std::atomic<bool> solving{false};
    int phaseState[4] = {0, 0, 0, 0}; // 0=idle, 1=run, 2=done
    std::wstring phaseTxt[4];
    double progFrac = 0.0;

    // Perfil inferior
    int selectedLink = -1;
    bool drawerOpen = false;
    tm_core::LinkProfile curProf;
    RECT closeDrawerRc{};

    // OpenStreetMap + GPS + Mini-Mapa nativo
    tm_osm::OsmData osm;
    std::wstring osmDataStatus = L"Cargando referencias desde OpenStreetMap...";
    int osmStatusKind = 0; // 0=info, 1=ok, 2=err
    tm_osm::OsmMiniMap miniMap;
    bool showMiniMap = false;
    bool loadingMiniMap = false;

    std::wstring loadStatus = L"DEM inicial Copernicus GLO-30 cargado. Selecciona archivos para reemplazarlo.";
    int loadStatusKind = 1;
    std::wstring geoStatus = L"Mueve el cursor sobre el relieve y pulsa \"Identificar zona\", o solicita tu ubicacion GPS.";
    std::string geoUrl;
    bool hasCursorLL = false;
    double cursorLat = 0, cursorLon = 0, cursorElev = 0;
    bool hasQueryPin = false;
    double queryLat = 0, queryLon = 0;
    bool hasUserPin = false;
    double userLat = 0, userLon = 0;

    // Interaccion 2D / 3D / Sidebar
    int dragLocIdx = -1;
    bool panning2D = false;
    bool dragging3D = false;
    bool rightDrag3D = false;
    POINT lastPt{};
    POINT downPt{};
    bool movedDrag = false;

    int sideScrollY = 0;
    int sideContentH = 1200;
    std::string activeSliderId;

    std::vector<HitBox> topHits;
    std::vector<HitBox> sideHits;
    std::vector<SliderDef> sliders;

    // Toast efimero
    std::wstring toastMsg;
    DWORD toastUntil = 0;

    // OpenGL 3D
    tm_gl::Terrain3DView gl3d;
    bool glReady = false;
    std::chrono::steady_clock::time_point tStart = std::chrono::steady_clock::now();
};

AppState G;

// ======================== UTILIDADES ========================
void showToast(const std::wstring& msg) {
    G.toastMsg = msg;
    G.toastUntil = GetTickCount() + 2600;
    InvalidateRect(G.hMain, nullptr, FALSE);
}

void copyTextToClipboard(const std::string& utf8) {
    std::wstring w = tm_osm::utf8ToWide(utf8);
    if (!OpenClipboard(G.hMain)) return;
    EmptyClipboard();
    HGLOBAL hMem = GlobalAlloc(GMEM_MOVEABLE, (w.size() + 1) * sizeof(wchar_t));
    if (hMem) {
        std::memcpy(GlobalLock(hMem), w.c_str(), (w.size() + 1) * sizeof(wchar_t));
        GlobalUnlock(hMem);
        SetClipboardData(CF_UNICODETEXT, hMem);
    }
    CloseClipboard();
    showToast(L"Copiado al portapapeles");
}

std::string dmsStr(double v, char pos, char neg) {
    char s = (v < 0) ? neg : pos;
    double a = std::abs(v);
    int d = static_cast<int>(std::floor(a));
    int m = static_cast<int>(std::floor((a - d) * 60.0));
    double sec = ((a - d) * 60.0 - m) * 60.0;
    std::ostringstream o;
    o << d << "\xC2\xB0" << std::setw(2) << std::setfill('0') << m << "'"
      << std::fixed << std::setprecision(1) << std::setw(4) << sec << "\"" << s;
    return o.str();
}

std::string nodeLabel(const tm_core::RunOutput& R, int idx) {
    if (R.nodes[idx].type == 'T' && idx < static_cast<int>(G.locs.size())) return G.locs[idx].name;
    auto it = std::find(R.res.steiner.begin(), R.res.steiner.end(), idx);
    int rNum = (it != R.res.steiner.end()) ? static_cast<int>(it - R.res.steiner.begin()) + 1 : idx;
    return "R" + std::to_string(rNum);
}

std::string buildCSV() {
    if (!G.run || !G.run->complete) return "";
    const auto& R = *G.run;
    std::vector<int> used;
    for (const auto& l : R.res.links) {
        if (std::find(used.begin(), used.end(), l.u) == used.end()) used.push_back(l.u);
        if (std::find(used.begin(), used.end(), l.v) == used.end()) used.push_back(l.v);
    }
    std::sort(used.begin(), used.end(), [&](int a, int b) {
        if (R.nodes[a].type != R.nodes[b].type) return R.nodes[a].type > R.nodes[b].type;
        return a < b;
    });
    std::ostringstream o;
    o << "tipo,nombre,lat,lon,elev_m,altura_antena_m\n";
    for (int id : used) {
        const auto& n = R.nodes[id];
        double lo, la;
        G.dem.toLL(n.fx, n.fy, lo, la);
        o << (n.type == 'T' ? "Localidad" : "Repetidora") << "," << nodeLabel(R, id) << ","
          << std::fixed << std::setprecision(6) << la << "," << lo << ","
          << std::setprecision(0) << n.g << "," << n.h << "\n";
    }
    o << "\ndesde,hasta,dist_km,despeje_min_F1_pct,FSPL_dB,margen_dB\n";
    for (const auto& l : R.res.links) {
        o << nodeLabel(R, l.u) << "," << nodeLabel(R, l.v) << ","
          << std::fixed << std::setprecision(3) << (l.D / 1000.0) << ","
          << std::setprecision(0) << (l.minRatio * 100.0) << ","
          << std::setprecision(1) << l.fspl << "," << l.margin << "\n";
    }
    return o.str();
}

std::string buildRadioMobileText() {
    if (!G.run || !G.run->complete) return "";
    const auto& R = *G.run;
    std::vector<int> used;
    for (const auto& l : R.res.links) {
        if (std::find(used.begin(), used.end(), l.u) == used.end()) used.push_back(l.u);
        if (std::find(used.begin(), used.end(), l.v) == used.end()) used.push_back(l.v);
    }
    std::sort(used.begin(), used.end(), [&](int a, int b) {
        if (R.nodes[a].type != R.nodes[b].type) return R.nodes[a].type > R.nodes[b].type;
        return a < b;
    });
    std::ostringstream o;
    o << "TiticacaMesh \xC2\xB7 red para validar en Radio Mobile / CloudRF\n"
      << "Frecuencia " << static_cast<int>(R.opt.fMHz) << " MHz \xC2\xB7 k=" << std::fixed << std::setprecision(3) << R.opt.k
      << " \xC2\xB7 despeje exigido " << static_cast<int>(std::round(R.opt.fresnel * 100)) << "% F1\n\nUNIDADES\n";
    for (int id : used) {
        const auto& n = R.nodes[id];
        double lo, la;
        G.dem.toLL(n.fx, n.fy, lo, la);
        std::string nm = nodeLabel(R, id);
        if (nm.size() < 16) nm.append(16 - nm.size(), ' ');
        o << nm << " " << dmsStr(la, 'N', 'S') << " " << dmsStr(lo, 'E', 'W')
          << "  (" << std::fixed << std::setprecision(5) << la << ", " << lo << ")  elev "
          << std::setprecision(0) << n.g << " m  antena " << n.h << " m\n";
    }
    o << "\nENLACES\n";
    for (const auto& l : R.res.links) {
        o << nodeLabel(R, l.u) << " <-> " << nodeLabel(R, l.v) << ": "
          << std::fixed << std::setprecision(2) << (l.D / 1000.0) << " km, despeje min. "
          << std::setprecision(0) << (l.minRatio * 100.0) << "% F1, FSPL "
          << std::setprecision(1) << l.fspl << " dB\n";
    }
    return o.str();
}

void saveCSVDialog() {
    std::string data = buildCSV();
    if (data.empty()) return;
    wchar_t fileBuf[MAX_PATH] = L"titicacamesh_red.csv";
    OPENFILENAMEW ofn = {};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = G.hMain;
    ofn.lpstrFilter = L"CSV (*.csv)\0*.csv\0Todos (*.*)\0*.*\0";
    ofn.lpstrFile = fileBuf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrDefExt = L"csv";
    ofn.Flags = OFN_OVERWRITEPROMPT;
    if (GetSaveFileNameW(&ofn)) {
        std::ofstream f(fileBuf, std::ios::binary);
        f.write(data.data(), static_cast<std::streamsize>(data.size()));
        showToast(L"CSV guardado correctamente");
    }
}

void fitView2D() {
    RECT rc;
    GetClientRect(G.hMain, &rc);
    int stageW = std::max(200, static_cast<int>(rc.right) - SIDE_W);
    int stageH = std::max(200, static_cast<int>(rc.bottom) - (G.drawerOpen ? DRAWER_H : 0));
    if (G.dem.w <= 0 || G.dem.h <= 0) return;
    double sc = std::min(stageW * 0.94 / G.dem.w, stageH * 0.90 / G.dem.h);
    G.view.z = sc;
    G.view.x = (stageW - G.dem.w * sc) * 0.5;
    G.view.y = (stageH - G.dem.h * sc) * 0.5;
}

void invalidateRun() {
    if (G.solving) return;
    G.run.reset();
    G.selectedLink = -1;
    G.drawerOpen = false;
    for (int i = 0; i < 4; i++) { G.phaseState[i] = 0; G.phaseTxt[i].clear(); }
    G.progFrac = 0.0;
}

void startFetchOSM() {
    G.osmDataStatus = L"Consultando OpenStreetMap (Overpass API)...";
    G.osmStatusKind = 0;
    InvalidateRect(G.hMain, nullptr, FALSE);
    tm_core::DEM demCopy;
    demCopy.w = G.dem.w; demCopy.h = G.dem.h;
    demCopy.lon0 = G.dem.lon0; demCopy.lat0 = G.dem.lat0;
    demCopy.dlon = G.dem.dlon; demCopy.dlat = G.dem.dlat;

    std::thread([demCopy]() {
        tm_osm::OsmData data;
        std::string msg;
        bool ok = tm_osm::fetchOverpassLayers(demCopy, data, msg);
        {
            std::lock_guard<std::mutex> lk(G.mtx);
            if (ok) G.osm = std::move(data);
            G.osmDataStatus = tm_osm::utf8ToWide(msg);
            G.osmStatusKind = ok ? 1 : 2;
        }
        PostMessageW(G.hMain, WM_APP_OSM_DONE, 0, 0);
    }).detach();
}

void startFetchMiniMap() {
    if (G.loadingMiniMap) return;
    G.loadingMiniMap = true;
    tm_core::DEM demCopy;
    demCopy.w = G.dem.w; demCopy.h = G.dem.h;
    demCopy.lon0 = G.dem.lon0; demCopy.lat0 = G.dem.lat0;
    demCopy.dlon = G.dem.dlon; demCopy.dlat = G.dem.dlat;

    std::thread([demCopy]() {
        tm_osm::OsmMiniMap mm;
        bool ok = mm.fetchForDEM(demCopy);
        {
            std::lock_guard<std::mutex> lk(G.mtx);
            if (ok) G.miniMap = std::move(mm);
            G.loadingMiniMap = false;
        }
        PostMessageW(G.hMain, WM_APP_MINIMAP_DONE, ok ? 1 : 0, 0);
    }).detach();
}

void applyNewDEM(tm_core::DEM&& newDem, bool keepPresets) {
    G.dem = std::move(newDem);
    G.pyr.build(G.dem);
    G.baseBmp = tm_ui::buildBaseBitmap(G.dem);
    G.gl3d.buildMesh(G.dem);
    invalidateRun();
    G.miniMap.loaded = false;
    G.osm = tm_osm::OsmData{};

    if (keepPresets && !G.presets.empty()) {
        G.presetIdx = 0;
        G.locs = G.presets[0].locs;
    } else {
        G.presetIdx = -1;
        G.locs.clear();
        // Sembrar 5 localidades ejemplo bien distribuidas sobre tierra valida del nuevo DEM
        double lo0, la0, lo1, la1;
        G.dem.toLL(G.dem.w * 0.2, G.dem.h * 0.2, lo0, la0);
        G.dem.toLL(G.dem.w * 0.8, G.dem.h * 0.8, lo1, la1);
        double pts[5][2] = {{0.25,0.28},{0.72,0.26},{0.48,0.52},{0.26,0.74},{0.74,0.72}};
        for (int i = 0; i < 5; i++) {
            double fx = G.dem.w * pts[i][0], fy = G.dem.h * pts[i][1];
            if (std::isfinite(G.dem.at(fx, fy))) {
                double lo, la;
                G.dem.toLL(fx, fy, lo, la);
                G.locs.push_back({"Localidad " + std::to_string(i + 1), la, lo});
            }
        }
    }
    fitView2D();
    startFetchOSM();
    if (G.showMiniMap) startFetchMiniMap();
    InvalidateRect(G.hMain, nullptr, FALSE);
}

void openDEMDialog() {
    std::vector<wchar_t> buf(32768, L'\0');
    OPENFILENAMEW ofn = {};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = G.hMain;
    ofn.lpstrFilter = L"DEM (*.tif;*.tiff;*.hgt;*.asc;*.zip)\0*.tif;*.tiff;*.hgt;*.asc;*.zip\0Todos (*.*)\0*.*\0";
    ofn.lpstrFile = buf.data();
    ofn.nMaxFile = static_cast<DWORD>(buf.size());
    ofn.Flags = OFN_ALLOWMULTISELECT | OFN_EXPLORER | OFN_FILEMUSTEXIST;
    if (!GetOpenFileNameW(&ofn)) return;

    std::vector<std::wstring> paths;
    const wchar_t* p = buf.data();
    std::wstring first(p);
    p += first.size() + 1;
    if (*p == L'\0') {
        paths.push_back(first);
    } else {
        while (*p) {
            std::wstring fn(p);
            paths.push_back(first + L"\\" + fn);
            p += fn.size() + 1;
        }
    }

    tm_core::DEM loaded;
    std::string err;
    G.loadStatus = L"Cargando archivos DEM...";
    G.loadStatusKind = 0;
    InvalidateRect(G.hMain, nullptr, FALSE);
    UpdateWindow(G.hMain);

    if (tm_io::loadDEMFiles(paths, loaded, err)) {
        G.loadStatus = L"DEM cargado: " + tm_osm::utf8ToWide(loaded.name);
        G.loadStatusKind = 1;
        applyNewDEM(std::move(loaded), false);
        showToast(L"DEM reemplazado correctamente");
    } else {
        G.loadStatus = L"Error: " + tm_osm::utf8ToWide(err);
        G.loadStatusKind = 2;
        showToast(L"Error al leer el archivo DEM");
        InvalidateRect(G.hMain, nullptr, FALSE);
    }
}

void startSolve() {
    if (G.solving) return;
    if (G.locs.size() < 2) { showToast(L"Agrega al menos 2 localidades"); return; }

    G.solving = true;
    G.selectedLink = -1;
    G.drawerOpen = false;
    G.opt.rMax = G.rMaxKm * 1000.0;
    G.opt.fresnel = G.fresnelPct / 100.0;
    G.opt.maxCand = static_cast<int>(std::round(G.maxCandD));

    for (int i = 0; i < 4; i++) { G.phaseState[i] = 0; G.phaseTxt[i].clear(); }
    G.phaseState[0] = 1;
    G.progFrac = 0.08;
    InvalidateRect(G.hMain, nullptr, FALSE);

    auto locsCopy = G.locs;
    auto optCopy  = G.opt;

    std::thread([locsCopy, optCopy]() {
        auto cb = [&](int phase, int done, int total, const tm_core::RunOutput& part) {
            std::lock_guard<std::mutex> lk(G.mtx);
            if (phase == 0) {
                G.phaseState[0] = 2; G.phaseState[1] = 1;
                G.phaseTxt[0] = std::to_wstring(part.nodes.size() - locsCopy.size()) + L" picos";
                G.progFrac = 0.22;
            } else if (phase == 1) {
                G.phaseState[1] = 2; G.phaseState[2] = 1;
                G.phaseTxt[1] = std::to_wstring(part.st.pairsKD) + L" de " + std::to_wstring(part.st.pairsAll);
                G.progFrac = 0.34;
            } else if (phase == 2) {
                G.phaseTxt[2] = std::to_wstring(part.vis.size()) + L" visibles / " + std::to_wstring(done);
                G.progFrac = 0.34 + 0.56 * (total > 0 ? static_cast<double>(done) / total : 1.0);
                if (done >= total) { G.phaseState[2] = 2; G.phaseState[3] = 1; }
            } else if (phase == 3) {
                G.phaseState[3] = 2;
                G.phaseTxt[3] = std::to_wstring(part.res.steiner.size()) + L" repetidoras";
                G.progFrac = 1.0;
            }
            PostMessageW(G.hMain, WM_APP_SOLVE_UPDATE, phase, 0);
        };

        auto result = std::make_unique<tm_core::RunOutput>(tm_core::solveAll(G.dem, G.pyr, locsCopy, optCopy, cb));
        {
            std::lock_guard<std::mutex> lk(G.mtx);
            G.run = std::move(result);
            G.solving = false;
        }
        PostMessageW(G.hMain, WM_APP_SOLVE_UPDATE, 3, 1);
    }).detach();
}

void openProfile(int linkIdx) {
    if (!G.run || !G.run->complete) return;
    if (linkIdx < 0 || linkIdx >= static_cast<int>(G.run->res.links.size())) return;
    G.selectedLink = linkIdx;
    const auto& l = G.run->res.links[linkIdx];
    G.curProf = tm_core::computeProfile(G.dem, G.run->nodes[l.u], G.run->nodes[l.v], G.run->opt, 900);
    G.drawerOpen = true;
    InvalidateRect(G.hMain, nullptr, FALSE);
}

void updateGlWindowLayout() {
    if (!G.hGl) return;
    RECT rc;
    GetClientRect(G.hMain, &rc);
    int stageW = std::max(100, static_cast<int>(rc.right) - SIDE_W);
    int stageH = std::max(100, static_cast<int>(rc.bottom) - (G.drawerOpen ? DRAWER_H : 0));
    int topOff = 56;
    if (G.mode3D) {
        MoveWindow(G.hGl, 0, topOff, stageW, std::max(50, stageH - topOff), TRUE);
        ShowWindow(G.hGl, SW_SHOW);
        InvalidateRect(G.hGl, nullptr, FALSE);
    } else {
        ShowWindow(G.hGl, SW_HIDE);
    }
}

// Dialogo simple Win32 para renombrar localidad
std::wstring gRenameResult;
bool gRenameAccepted = false;

LRESULT CALLBACK RenameDlgProc(HWND hw, UINT msg, WPARAM wp, LPARAM lp) {
    if (msg == WM_COMMAND && LOWORD(wp) == IDOK) {
        wchar_t buf[128] = {};
        GetWindowTextW(GetDlgItem(hw, 1001), buf, 127);
        if (buf[0]) { gRenameResult = buf; gRenameAccepted = true; }
        DestroyWindow(hw);
        return 0;
    }
    if (msg == WM_COMMAND && LOWORD(wp) == IDCANCEL) { DestroyWindow(hw); return 0; }
    if (msg == WM_CLOSE) { DestroyWindow(hw); return 0; }
    return DefWindowProcW(hw, msg, wp, lp);
}

std::string promptRename(const std::string& current) {
    gRenameResult = tm_osm::utf8ToWide(current);
    gRenameAccepted = false;

    const wchar_t* cls = L"TM_RenameDlg";
    static bool reg = false;
    if (!reg) {
        WNDCLASSW wc = {};
        wc.lpfnWndProc = RenameDlgProc;
        wc.hInstance = GetModuleHandleW(nullptr);
        wc.hbrBackground = CreateSolidBrush(RGB(10, 31, 43));
        wc.lpszClassName = cls;
        RegisterClassW(&wc);
        reg = true;
    }

    RECT prc; GetWindowRect(G.hMain, &prc);
    int dw = 300, dh = 125;
    int dx = (prc.left + prc.right - dw) / 2, dy = (prc.top + prc.bottom - dh) / 2;
    HWND dlg = CreateWindowExW(WS_EX_DLGMODALFRAME, cls, L"Renombrar localidad",
        WS_POPUP | WS_CAPTION | WS_SYSMENU | WS_VISIBLE, dx, dy, dw, dh, G.hMain, nullptr, GetModuleHandleW(nullptr), nullptr);
    HWND hEdit = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", gRenameResult.c_str(),
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 16, 18, 252, 26, dlg, (HMENU)1001, GetModuleHandleW(nullptr), nullptr);
    CreateWindowW(L"BUTTON", L"Guardar", WS_CHILD | WS_VISIBLE | BS_DEFPUSHBUTTON,
        112, 56, 76, 28, dlg, (HMENU)IDOK, GetModuleHandleW(nullptr), nullptr);
    CreateWindowW(L"BUTTON", L"Cancelar", WS_CHILD | WS_VISIBLE,
        194, 56, 74, 28, dlg, (HMENU)IDCANCEL, GetModuleHandleW(nullptr), nullptr);

    SetFocus(hEdit);
    SendMessageW(hEdit, EM_SETSEL, 0, -1);
    EnableWindow(G.hMain, FALSE);

    MSG m;
    while (IsWindow(dlg) && GetMessageW(&m, nullptr, 0, 0)) {
        if (m.message == WM_KEYDOWN && m.wParam == VK_RETURN) { PostMessageW(dlg, WM_COMMAND, IDOK, 0); continue; }
        if (m.message == WM_KEYDOWN && m.wParam == VK_ESCAPE) { PostMessageW(dlg, WM_COMMAND, IDCANCEL, 0); continue; }
        TranslateMessage(&m);
        DispatchMessageW(&m);
    }
    EnableWindow(G.hMain, TRUE);
    SetForegroundWindow(G.hMain);
    return gRenameAccepted ? tm_osm::wideToUtf8(gRenameResult) : current;
}

// ======================== DIBUJO BARRA SUPERIOR + PANEL DERECHO ========================
void drawTopBar(Gdiplus::Graphics& g, int stageW) {
    G.topHits.clear();
    Gdiplus::Font fBrand(L"Segoe UI", 15.0f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
    Gdiplus::Font fMono(L"Consolas", 10.5f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
    Gdiplus::Font fBtn(L"Segoe UI", 12.0f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
    Gdiplus::Font fChip(L"Segoe UI", 11.0f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);

    Gdiplus::SolidBrush pillBg(Gdiplus::Color(215, 5, 19, 27));
    Gdiplus::SolidBrush onBg(Gdiplus::Color(255, 14, 41, 56));
    Gdiplus::Pen bd(Gdiplus::Color(48, 190, 225, 240), 1.0f);
    Gdiplus::Pen bdOn(Gdiplus::Color(220, 79, 214, 232), 1.2f);
    Gdiplus::SolidBrush bInk(Gdiplus::Color(255, 233, 241, 243));
    Gdiplus::SolidBrush bDim(Gdiplus::Color(255, 142, 168, 180));
    Gdiplus::SolidBrush bHaz(Gdiplus::Color(255, 79, 214, 232));

    // 1) Marca
    float x = 14.0f, y = 10.0f;
    float bw = 278.0f, bh = 36.0f;
    tm_ui::drawRoundRect(g, x, y, bw, bh, 10.0f, &pillBg, &bd);
    g.DrawString(L"Titicaca", -1, &fBrand, Gdiplus::PointF(x + 12.0f, y + 8.0f), &bInk);
    g.DrawString(L"Mesh", -1, &fBrand, Gdiplus::PointF(x + 69.0f, y + 8.0f), &bHaz);

    std::wostringstream zt;
    zt << L"DEM " << static_cast<int>(std::round(G.dem.mx)) << L" m";
    g.DrawString(zt.str().c_str(), -1, &fMono, Gdiplus::PointF(x + 122.0f, y + 11.0f), &bDim);

    // 2) Selector 2D / 3D
    x += bw + 10.0f;
    tm_ui::drawRoundRect(g, x, y, 168.0f, bh, 10.0f, &pillBg, &bd);
    RECT r2d = {static_cast<LONG>(x + 3), static_cast<LONG>(y + 3), static_cast<LONG>(x + 83), static_cast<LONG>(y + 33)};
    RECT r3d = {static_cast<LONG>(x + 85), static_cast<LONG>(y + 3), static_cast<LONG>(x + 165), static_cast<LONG>(y + 33)};
    if (!G.mode3D) tm_ui::drawRoundRect(g, (float)r2d.left, (float)r2d.top, 80, 30, 8, &onBg, &bdOn);
    else           tm_ui::drawRoundRect(g, (float)r3d.left, (float)r3d.top, 80, 30, 8, &onBg, &bdOn);
    g.DrawString(L"Mapa 2D", -1, &fBtn, Gdiplus::PointF(r2d.left + 13.0f, r2d.top + 6.0f), !G.mode3D ? &bInk : &bDim);
    g.DrawString(L"Relieve 3D", -1, &fBtn, Gdiplus::PointF(r3d.left + 8.0f, r3d.top + 6.0f), G.mode3D ? &bInk : &bDim);
    G.topHits.push_back({r2d, "mode2d", 0});
    G.topHits.push_back({r3d, "mode3d", 0});

    // 3) Chips de capas (si hay ancho)
    x += 178.0f;
    struct ChipSpec { const wchar_t* lbl; const char* id; bool on; Gdiplus::Color dot; float w; };
    ChipSpec chips[4] = {
        {L"Picos",       "l_cand",  G.layers.cand,  Gdiplus::Color(255,201,211,216), 68},
        {L"KD-Tree",     "l_pairs", G.layers.pairs, Gdiplus::Color(255,122,167,255), 82},
        {L"Visibilidad", "l_vis",   G.layers.vis,   Gdiplus::Color(255, 62,155,175), 92},
        {L"Red final",   "l_tree",  G.layers.tree,  Gdiplus::Color(255, 79,214,232), 86}
    };
    for (const auto& ch : chips) {
        if (x + ch.w > stageW - 10) break;
        RECT rc = {static_cast<LONG>(x), static_cast<LONG>(y + 3), static_cast<LONG>(x + ch.w), static_cast<LONG>(y + 33)};
        tm_ui::drawRoundRect(g, (float)rc.left, (float)rc.top, ch.w, 30, 14, ch.on ? &onBg : &pillBg, ch.on ? &bdOn : &bd);
        Gdiplus::SolidBrush db(ch.dot);
        g.FillEllipse(&db, rc.left + 9.0f, rc.top + 11.0f, 8.0f, 8.0f);
        g.DrawString(ch.lbl, -1, &fChip, Gdiplus::PointF(rc.left + 21.0f, rc.top + 7.0f), ch.on ? &bInk : &bDim);
        G.topHits.push_back({rc, ch.id, 0});
        x += ch.w + 6.0f;
    }
}

void drawSidebar(Gdiplus::Graphics& g, int x0, int W, int H) {
    G.sideHits.clear();
    G.sliders.clear();

    Gdiplus::SolidBrush bg(Gdiplus::Color(255, 10, 31, 43));
    Gdiplus::SolidBrush cardBg(Gdiplus::Color(255, 14, 41, 56));
    Gdiplus::SolidBrush btnActive(Gdiplus::Color(255, 22, 66, 86));
    Gdiplus::Pen border(Gdiplus::Color(40, 190, 225, 240), 1.0f);
    Gdiplus::Pen activeBd(Gdiplus::Color(220, 79, 214, 232), 1.3f);

    g.FillRectangle(&bg, x0, 0, W, H);
    g.DrawLine(&border, x0, 0, x0, H);

    Gdiplus::Font fH3(L"Segoe UI", 11.5f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
    Gdiplus::Font fBody(L"Segoe UI", 12.0f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
    Gdiplus::Font fBold(L"Segoe UI", 12.0f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
    Gdiplus::Font fSmall(L"Segoe UI", 10.5f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
    Gdiplus::Font fMono(L"Consolas", 11.0f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
    Gdiplus::Font fBig(L"Segoe UI", 21.0f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);

    Gdiplus::SolidBrush bInk(Gdiplus::Color(255, 233, 241, 243));
    Gdiplus::SolidBrush bDim(Gdiplus::Color(255, 142, 168, 180));
    Gdiplus::SolidBrush bHaz(Gdiplus::Color(255, 79, 214, 232));
    Gdiplus::SolidBrush bOro(Gdiplus::Color(255, 242, 193, 78));
    Gdiplus::SolidBrush bAgu(Gdiplus::Color(255, 232, 51, 107));
    Gdiplus::SolidBrush bOk(Gdiplus::Color(255, 127, 224, 176));
    Gdiplus::SolidBrush bBad(Gdiplus::Color(255, 255, 106, 61));

    int pad = 16;
    int cw = W - pad * 2 - 6;
    int y = 14 - G.sideScrollY;

    auto drawBtn = [&](int bx, int by, int bw, int bh, const std::wstring& txt,
                       const std::string& id, bool active = false, int tag = 0) {
        RECT rc = {bx, by, bx + bw, by + bh};
        tm_ui::drawRoundRect(g, (float)bx, (float)by, (float)bw, (float)bh, 8.0f,
                             active ? &btnActive : &cardBg, active ? &activeBd : &border);
        Gdiplus::RectF box;
        g.MeasureString(txt.c_str(), -1, &fSmall, Gdiplus::PointF(0, 0), &box);
        g.DrawString(txt.c_str(), -1, &fSmall,
                     Gdiplus::PointF(bx + (bw - box.Width) * 0.5f, by + (bh - box.Height) * 0.5f),
                     active ? &bInk : &bInk);
        G.sideHits.push_back({rc, id, tag});
    };

    auto sep = [&]() {
        y += 10;
        g.DrawLine(&border, x0, y, x0 + W, y);
        y += 12;
    };

    // ==================== SECCION 1: ZONA DE ESTUDIO ====================
    g.DrawString(L"ZONA DE ESTUDIO", -1, &fH3, Gdiplus::PointF((float)(x0 + pad), (float)y), &bDim);
    {
        std::wostringstream sz; sz << G.dem.w << L"x" << G.dem.h << L" celdas";
        g.DrawString(sz.str().c_str(), -1, &fMono, Gdiplus::PointF((float)(x0 + pad + cw - 110), (float)y), &bDim);
    }
    y += 20;
    {
        double lo0, la0, lo1, la1;
        G.dem.toLL(-0.5, -0.5, lo0, la0);
        G.dem.toLL(G.dem.w - 0.5, G.dem.h - 0.5, lo1, la1);
        std::wostringstream info;
        info << tm_osm::utf8ToWide(G.dem.name) << L"\nLat " << std::fixed << std::setprecision(3) << la1
             << L" a " << la0 << L" | Lon " << lo0 << L" a " << lo1 << L"\nElevacion "
             << std::setprecision(0) << G.dem.minElev << L"-" << G.dem.maxElev << L" m";
        if (G.dem.hasLake) info << L" | lago ~" << G.dem.lake << L" m";
        Gdiplus::RectF tr((float)(x0 + pad), (float)y, (float)cw, 52.0f);
        g.DrawString(info.str().c_str(), -1, &fSmall, tr, nullptr, &bInk);
    }
    y += 54;
    drawBtn(x0 + pad, y, cw, 30, L"Seleccionar DEM(s) (.tif / .hgt / .asc / .zip)", "choose_dem");
    y += 36;
    {
        Gdiplus::SolidBrush sb(G.loadStatusKind == 1 ? Gdiplus::Color(25, 127, 224, 176) :
                               G.loadStatusKind == 2 ? Gdiplus::Color(35, 255, 106, 61) : Gdiplus::Color(25, 79, 214, 232));
        tm_ui::drawRoundRect(g, (float)(x0 + pad), (float)y, (float)cw, 30, 7, &sb, &border);
        Gdiplus::RectF sr((float)(x0 + pad + 8), (float)(y + 6), (float)(cw - 16), 22);
        g.DrawString(G.loadStatus.c_str(), -1, &fSmall, sr, nullptr, G.loadStatusKind == 2 ? &bBad : &bOk);
    }
    y += 34;
    sep();

    // ==================== SECCION 2: UBICACION Y OSM ====================
    g.DrawString(L"UBICACION Y REFERENCIAS GEOGRAFICAS", -1, &fH3, Gdiplus::PointF((float)(x0 + pad), (float)y), &bDim);
    y += 20;
    int bw3 = (cw - 10) / 3;
    drawBtn(x0 + pad, y, bw3, 28, L"Mi GPS", "gps_btn");
    drawBtn(x0 + pad + bw3 + 5, y, bw3, 28, L"Identificar", "ident_btn");
    drawBtn(x0 + pad + (bw3 + 5) * 2, y, bw3, 28, L"Mapa OSM", "toggle_mm", G.showMiniMap);
    y += 34;

    {
        Gdiplus::RectF gr((float)(x0 + pad), (float)y, (float)cw, 34);
        g.DrawString(G.geoStatus.c_str(), -1, &fSmall, gr, nullptr, &bDim);
    }
    y += 36;

    // Mini-Mapa OSM nativo (reemplaza Leaflet con teselas PNG reales + contorno DEM amarillo!)
    if (G.showMiniMap) {
        int mh = 185;
        RECT mrc = {x0 + pad, y, x0 + pad + cw, y + mh};
        tm_ui::drawRoundRect(g, (float)mrc.left, (float)mrc.top, (float)cw, (float)mh, 9, &cardBg, &activeBd);

        std::lock_guard<std::mutex> lk(G.mtx);
        if (G.miniMap.loaded && G.miniMap.composed) {
            g.SetClip(Gdiplus::Rect(mrc.left + 2, mrc.top + 2, cw - 4, mh - 4));
            g.DrawImage(G.miniMap.composed.get(), mrc.left + 2, mrc.top + 2, cw - 4, mh - 4);

            auto mx = [&](double lon) {
                return mrc.left + 2.0f + static_cast<float>((lon - G.miniMap.lonMin) / std::max(1e-6, G.miniMap.lonMax - G.miniMap.lonMin) * (cw - 4));
            };
            auto my = [&](double lat) {
                return mrc.top + 2.0f + static_cast<float>((G.miniMap.latMax - lat) / std::max(1e-6, G.miniMap.latMax - G.miniMap.latMin) * (mh - 4));
            };

            // Contorno amarillo del DEM
            double lo0, la0, lo1, la1;
            G.dem.toLL(-0.5, -0.5, lo0, la0);
            G.dem.toLL(G.dem.w - 0.5, G.dem.h - 0.5, lo1, la1);
            float rx0 = mx(lo0), ry0 = my(la0), rx1 = mx(lo1), ry1 = my(la1);
            Gdiplus::Pen pDem(Gdiplus::Color(255, 242, 193, 78), 2.2f);
            Gdiplus::SolidBrush fDem(Gdiplus::Color(45, 242, 193, 78));
            g.FillRectangle(&fDem, rx0, ry0, rx1 - rx0, ry1 - ry0);
            g.DrawRectangle(&pDem, rx0, ry0, rx1 - rx0, ry1 - ry0);

            // Localidades en el mini-mapa
            for (const auto& loc : G.locs) {
                float px = mx(loc.lon), py = my(loc.lat);
                g.FillEllipse(&bOro, px - 3.5f, py - 3.5f, 7.0f, 7.0f);
            }
            if (G.hasUserPin) {
                float px = mx(G.userLon), py = my(G.userLat);
                g.FillEllipse(&bOk, px - 4.5f, py - 4.5f, 9.0f, 9.0f);
            }
            g.ResetClip();
        } else {
            g.DrawString(G.loadingMiniMap ? L"Descargando teselas OpenStreetMap..." : L"Sin teselas OSM (verifica internet)",
                         -1, &fSmall, Gdiplus::PointF((float)(mrc.left + 16), (float)(mrc.top + 82)), &bDim);
        }
        y += mh + 6;
        drawBtn(x0 + pad, y, cw, 26, L"Abrir mapa completo en OpenStreetMap", "open_osm");
        y += 32;
    }

    // Panel capas vectoriales OSM sobre el 2D
    drawBtn(x0 + pad, y, cw, 26, L"Cargar / actualizar capas OSM sobre 2D", "load_osm");
    y += 31;
    int bw4 = (cw - 15) / 4;
    drawBtn(x0 + pad,                 y, bw4, 24, L"Lago",   "osm_water",  G.layers.osmWater);
    drawBtn(x0 + pad + bw4 + 5,       y, bw4, 24, L"Rios",   "osm_rivers", G.layers.osmRivers);
    drawBtn(x0 + pad + (bw4 + 5) * 2, y, bw4, 24, L"Vias",   "osm_roads",  G.layers.osmRoads);
    drawBtn(x0 + pad + (bw4 + 5) * 3, y, bw4, 24, L"Lugares","osm_places", G.layers.osmPlaces);
    y += 28;
    {
        std::lock_guard<std::mutex> lk(G.mtx);
        Gdiplus::RectF osr((float)(x0 + pad), (float)y, (float)cw, 26);
        g.DrawString(G.osmDataStatus.c_str(), -1, &fSmall, osr, nullptr,
                     G.osmStatusKind == 1 ? &bOk : (G.osmStatusKind == 2 ? &bBad : &bDim));
    }
    y += 28;
    sep();

    // ==================== SECCION 3: LOCALIDADES ====================
    g.DrawString(L"LOCALIDADES A CONECTAR", -1, &fH3, Gdiplus::PointF((float)(x0 + pad), (float)y), &bDim);
    {
        std::wostringstream lc; lc << G.locs.size() << L" / 10";
        g.DrawString(lc.str().c_str(), -1, &fMono, Gdiplus::PointF((float)(x0 + pad + cw - 48), (float)y), &bOro);
    }
    y += 20;
    {
        std::wstring pName = (G.presetIdx >= 0 && G.presetIdx < static_cast<int>(G.presets.size()))
            ? tm_osm::utf8ToWide(G.presets[G.presetIdx].name)
            : L"Vacio / personalizado";
        drawBtn(x0 + pad, y, cw, 28, L"Escenario: " + pName + L"  v", "pick_preset");
    }
    y += 34;

    for (size_t i = 0; i < G.locs.size(); i++) {
        double fx, fy;
        G.dem.toCell(G.locs[i].lon, G.locs[i].lat, fx, fy);
        double el = G.dem.at(fx, fy);
        RECT rRow = {x0 + pad, y, x0 + pad + cw - 28, y + 24};
        tm_ui::drawRoundRect(g, (float)(x0 + pad), (float)y, (float)cw, 24, 6, &cardBg, &border);
        g.FillEllipse(&bOro, (float)(x0 + pad + 7), (float)(y + 8), 8.0f, 8.0f);
        g.DrawString(tm_osm::utf8ToWide(G.locs[i].name).c_str(), -1, &fSmall,
                     Gdiplus::PointF((float)(x0 + pad + 20), (float)(y + 4)), &bInk);
        std::wostringstream es;
        if (std::isfinite(el)) es << static_cast<int>(std::round(el)) << L" m"; else es << L"--";
        g.DrawString(es.str().c_str(), -1, &fMono, Gdiplus::PointF((float)(x0 + pad + cw - 76), (float)(y + 5)), &bDim);
        G.sideHits.push_back({rRow, "rename_loc", static_cast<int>(i)});

        RECT rDel = {x0 + pad + cw - 24, y, x0 + pad + cw, y + 24};
        g.DrawString(L"x", -1, &fBold, Gdiplus::PointF((float)(rDel.left + 7), (float)(y + 3)), &bBad);
        G.sideHits.push_back({rDel, "del_loc", static_cast<int>(i)});
        y += 28;
    }
    sep();

    // ==================== SECCION 4: PARAMETROS DE RADIO ====================
    g.DrawString(L"PARAMETROS DE RADIO", -1, &fH3, Gdiplus::PointF((float)(x0 + pad), (float)y), &bDim);
    y += 20;

    int hw = (cw - 8) / 2;
    {
        std::wstring fqLbl = (G.opt.fMHz < 1000) ? L"Frec: 915 MHz v" : (G.opt.fMHz < 3000 ? L"Frec: 2.4 GHz v" : L"Frec: 5.8 GHz v");
        std::wstring kLbl  = (G.opt.k > 1.2) ? L"k: 4/3 (std) v" : (G.opt.k > 0.9 ? L"k: 1.0 v" : L"k: 2/3 v");
        drawBtn(x0 + pad, y, hw, 26, fqLbl, "pick_freq");
        drawBtn(x0 + pad + hw + 8, y, hw, 26, kLbl, "pick_k");
    }
    y += 34;

    // 5 Sliders interactivos
    auto addSlider = [&](const std::string& id, const std::wstring& lbl, double mn, double mx, double st,
                         double* ptr, const std::wstring& suf, int dec) {
        g.DrawString(lbl.c_str(), -1, &fSmall, Gdiplus::PointF((float)(x0 + pad), (float)y), &bDim);
        std::wostringstream vs;
        vs << std::fixed << std::setprecision(dec) << (*ptr) << suf;
        g.DrawString(vs.str().c_str(), -1, &fMono, Gdiplus::PointF((float)(x0 + pad + cw - 58), (float)y), &bInk);

        int tx = x0 + pad + 112, tw = cw - 178, ty = y + 6;
        RECT trc = {tx, ty - 6, tx + tw, ty + 10};
        Gdiplus::SolidBrush trBg(Gdiplus::Color(55, 190, 225, 240));
        g.FillRectangle(&trBg, tx, ty, tw, 4);
        double frac = std::max(0.0, std::min(1.0, (*ptr - mn) / (mx - mn)));
        int fillW = static_cast<int>(frac * tw);
        g.FillRectangle(&bHaz, tx, ty, fillW, 4);
        g.FillEllipse(&bInk, (float)(tx + fillW - 6), (float)(ty - 4), 12.0f, 12.0f);
        G.sliders.push_back({id, lbl, mn, mx, st, ptr, suf, dec, trc});
        y += 26;
    };

    addSlider("rmax", L"Alcance Rmax",     3.0,  25.0,  0.5, &G.rMaxKm,     L" km", 1);
    addSlider("ht",   L"Torre localidad",  3.0,  40.0,  1.0, &G.opt.hTerm,  L" m",  0);
    addSlider("hr",   L"Torre repetidora", 6.0,  60.0,  1.0, &G.opt.hRep,   L" m",  0);
    addSlider("fr",   L"Despeje Fresnel", 20.0, 100.0,  5.0, &G.fresnelPct, L" %",  0);
    addSlider("nc",   L"Picos candidatos",20.0, 300.0, 10.0, &G.maxCandD,   L"",    0);

    y += 4;
    // Boton principal: Calcular topologia minima
    {
        RECT rcGo = {x0 + pad, y, x0 + pad + cw, y + 38};
        Gdiplus::LinearGradientBrush goBr(
            Gdiplus::PointF((float)rcGo.left, (float)rcGo.top),
            Gdiplus::PointF((float)rcGo.right, (float)rcGo.top),
            Gdiplus::Color(255, 79, 214, 232), Gdiplus::Color(255, 122, 167, 255));
        tm_ui::drawRoundRect(g, (float)rcGo.left, (float)rcGo.top, (float)cw, 38, 10, &goBr, nullptr);
        Gdiplus::SolidBrush darkInk(Gdiplus::Color(255, 4, 24, 33));
        std::wstring gTxt = G.solving ? L"Calculando topologia..." : L"Calcular topologia minima";
        Gdiplus::RectF gb; g.MeasureString(gTxt.c_str(), -1, &fBold, Gdiplus::PointF(0, 0), &gb);
        g.DrawString(gTxt.c_str(), -1, &fBold,
                     Gdiplus::PointF(rcGo.left + (cw - gb.Width) * 0.5f, rcGo.top + (38 - gb.Height) * 0.5f), &darkInk);
        G.sideHits.push_back({rcGo, "solve_go", 0});
    }
    y += 46;

    // 4 Fases + barra de progreso
    const wchar_t* phNames[4] = {
        L"Picos candidatos en el DEM",
        L"KD-Tree: pares dentro de Rmax",
        L"QuadTree: LoS + Fresnel",
        L"Arbol de Steiner + refinamiento"
    };
    {
        std::lock_guard<std::mutex> lk(G.mtx);
        for (int i = 0; i < 4; i++) {
            Gdiplus::Color dc = (G.phaseState[i] == 2) ? Gdiplus::Color(255, 127, 224, 176) :
                                (G.phaseState[i] == 1) ? Gdiplus::Color(255, 79, 214, 232) : Gdiplus::Color(255, 100, 125, 138);
            Gdiplus::SolidBrush db(dc);
            if (G.phaseState[i] == 2) g.FillEllipse(&db, (float)(x0 + pad + 2), (float)(y + 4), 8.0f, 8.0f);
            else { Gdiplus::Pen dp(dc, 1.5f); g.DrawEllipse(&dp, (float)(x0 + pad + 2), (float)(y + 4), 8.0f, 8.0f); }
            g.DrawString(phNames[i], -1, &fSmall, Gdiplus::PointF((float)(x0 + pad + 16), (float)y),
                         G.phaseState[i] > 0 ? &bInk : &bDim);
            if (!G.phaseTxt[i].empty()) {
                Gdiplus::RectF pb; g.MeasureString(G.phaseTxt[i].c_str(), -1, &fMono, Gdiplus::PointF(0, 0), &pb);
                g.DrawString(G.phaseTxt[i].c_str(), -1, &fMono,
                             Gdiplus::PointF((float)(x0 + pad + cw - pb.Width), (float)y), &bHaz);
            }
            y += 18;
        }
        Gdiplus::SolidBrush pTrack(Gdiplus::Color(40, 190, 225, 240));
        g.FillRectangle(&pTrack, x0 + pad, y + 3, cw, 4);
        g.FillRectangle(&bHaz, x0 + pad, y + 3, static_cast<int>(cw * G.progFrac), 4);
    }
    y += 14;

    // ==================== SECCION 5: RESULTADOS ====================
    if (G.run && G.run->complete) {
        sep();
        const auto& R = *G.run;
        g.DrawString(L"RESULTADO", -1, &fH3, Gdiplus::PointF((float)(x0 + pad), (float)y), &bDim);
        std::wostringstream rt; rt << static_cast<int>(std::round(R.st.totalMs)) << L" ms";
        g.DrawString(rt.str().c_str(), -1, &fMono, Gdiplus::PointF((float)(x0 + pad + cw - 55), (float)y), &bOk);
        y += 22;

        // 4 KPIs (2x2)
        int kw = (cw - 8) / 2, kh = 54;
        auto drawKpi = [&](int kx, int ky, const std::wstring& big, const std::wstring& sub, bool magenta) {
            tm_ui::drawRoundRect(g, (float)kx, (float)ky, (float)kw, (float)kh, 9, &cardBg, &border);
            g.DrawString(big.c_str(), -1, &fBig, Gdiplus::PointF((float)(kx + 10), (float)(ky + 5)), magenta ? &bAgu : &bInk);
            Gdiplus::RectF sr((float)(kx + 10), (float)(ky + 31), (float)(kw - 16), 20);
            g.DrawString(sub.c_str(), -1, &fSmall, sr, nullptr, &bDim);
        };
        std::wostringstream k1s, k2s, k3b, k4b;
        k1s << L"repetidoras (KMB: " << R.res.kmbRep << L")";
        k2s << std::fixed << std::setprecision(1) << L"enlaces | " << (R.res.len / 1000.0) << L" km";
        double kdPct = R.st.pairsAll > 0 ? 100.0 * (1.0 - static_cast<double>(R.st.pairsKD) / R.st.pairsAll) : 0.0;
        double qtSp  = (R.st.quad + R.st.exact) > 0 ? static_cast<double>(R.st.uniform) / (R.st.quad + R.st.exact) : 1.0;
        k3b << static_cast<int>(std::round(kdPct)) << L"%";
        k4b << std::fixed << std::setprecision(1) << L"x" << qtSp;

        drawKpi(x0 + pad,          y, std::to_wstring(R.res.steiner.size()), k1s.str(), true);
        drawKpi(x0 + pad + kw + 8, y, std::to_wstring(R.res.links.size()),   k2s.str(), false);
        y += kh + 8;
        drawKpi(x0 + pad,          y, k3b.str(), L"pares podados KD-Tree", false);
        drawKpi(x0 + pad + kw + 8, y, k4b.str(), L"menos eval. QuadTree",  false);
        y += kh + 12;

        // Lista de enlaces clicables para abrir perfil Fresnel
        for (size_t i = 0; i < R.res.links.size(); i++) {
            const auto& l = R.res.links[i];
            bool sel = (static_cast<int>(i) == G.selectedLink);
            RECT lr = {x0 + pad, y, x0 + pad + cw, y + 36};
            tm_ui::drawRoundRect(g, (float)lr.left, (float)lr.top, (float)cw, 36, 8,
                                 sel ? &btnActive : &cardBg, sel ? &activeBd : &border);
            std::wstring route = tm_osm::utf8ToWide(nodeLabel(R, l.u) + " <-> " + nodeLabel(R, l.v));
            g.DrawString(route.c_str(), -1, &fBold, Gdiplus::PointF((float)(lr.left + 9), (float)(lr.top + 4)), &bInk);

            std::wostringstream meta;
            meta << std::fixed << std::setprecision(2) << (l.D / 1000.0) << L" km   |   "
                 << std::setprecision(0) << (l.minRatio * 100.0) << L"% F1   |   margen "
                 << std::setprecision(1) << l.margin << L" dB";
            g.DrawString(meta.str().c_str(), -1, &fMono, Gdiplus::PointF((float)(lr.left + 9), (float)(lr.top + 20)), &bDim);
            G.sideHits.push_back({lr, "pick_link", static_cast<int>(i)});
            y += 40;
        }

        y += 6;
        int ew = (cw - 10) / 3;
        drawBtn(x0 + pad,                y, ew, 28, L"Radio Mobile", "cp_rm");
        drawBtn(x0 + pad + ew + 5,       y, ew, 28, L"Copiar CSV",   "cp_csv");
        drawBtn(x0 + pad + (ew + 5) * 2, y, ew, 28, L"Guardar CSV",  "dl_csv");
        y += 38;
    }

    G.sideContentH = y + G.sideScrollY + 24;

    // Barra de scroll sutil a la derecha
    if (G.sideContentH > H) {
        float barH = std::max(30.0f, static_cast<float>(H) * H / G.sideContentH);
        float maxScroll = static_cast<float>(G.sideContentH - H);
        float barY = (G.sideScrollY / maxScroll) * (H - barH);
        Gdiplus::SolidBrush sb(Gdiplus::Color(90, 79, 214, 232));
        g.FillRectangle(&sb, (float)(x0 + W - 5), barY, 3.5f, barH);
    }
}

void paintMain(HWND hwnd) {
    PAINTSTRUCT ps;
    HDC hdc = BeginPaint(hwnd, &ps);
    RECT rc;
    GetClientRect(hwnd, &rc);
    int W = rc.right, H = rc.bottom;
    if (W <= 0 || H <= 0) { EndPaint(hwnd, &ps); return; }

    HDC memDC = CreateCompatibleDC(hdc);
    HBITMAP memBmp = CreateCompatibleBitmap(hdc, W, H);
    HGDIOBJ oldBmp = SelectObject(memDC, memBmp);

    {
        Gdiplus::Graphics g(memDC);
        int stageW = std::max(200, W - SIDE_W);
        int mapH   = G.drawerOpen ? std::max(150, H - DRAWER_H) : H;

        // 1) Escenario izquierdo (2D GDI+ o fondo de barra superior para 3D)
        if (!G.mode3D) {
            double animSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - G.tStart).count();
            std::lock_guard<std::mutex> lk(G.mtx);
            g.SetClip(Gdiplus::Rect(0, 0, stageW, mapH));
            tm_ui::drawMap2D(g, stageW, mapH, G.dem, G.baseBmp.get(), G.view, G.layers, G.locs,
                             G.run.get(), G.selectedLink, G.osm,
                             G.hasQueryPin, G.queryLat, G.queryLon,
                             G.hasUserPin, G.userLat, G.userLon, animSec);
            g.ResetClip();
        } else {
            Gdiplus::SolidBrush bg3(Gdiplus::Color(255, 5, 19, 27));
            g.FillRectangle(&bg3, 0, 0, stageW, 56);
        }

        // Barra flotante superior
        drawTopBar(g, stageW);

        // Barra de lectura de coordenadas y ayuda abajo del mapa 2D
        if (!G.mode3D) {
            Gdiplus::Font fMono(L"Consolas", 11.0f, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
            Gdiplus::SolidBrush pill(Gdiplus::Color(210, 5, 19, 27));
            Gdiplus::Pen bd(Gdiplus::Color(40, 190, 225, 240), 1.0f);
            Gdiplus::SolidBrush bInk(Gdiplus::Color(255, 233, 241, 243));
            Gdiplus::SolidBrush bDim(Gdiplus::Color(255, 142, 168, 180));

            std::wostringstream rd;
            if (G.hasCursorLL) {
                rd << std::fixed << std::setprecision(5) << L"Lat " << G.cursorLat << L"  Lon " << G.cursorLon
                   << L"   |   Elev " << std::setprecision(0) << (std::isfinite(G.cursorElev) ? G.cursorElev : 0.0) << L" m";
            } else {
                rd << L"Clic: agregar localidad  |  Arrastrar: mover/pan  |  Rueda: zoom";
            }
            tm_ui::drawRoundRect(g, 14.0f, (float)(mapH - 36), 410.0f, 26.0f, 8.0f, &pill, &bd);
            g.DrawString(rd.str().c_str(), -1, &fMono, Gdiplus::PointF(24.0f, (float)(mapH - 30)), G.hasCursorLL ? &bInk : &bDim);
        }

        // 2) Cajon inferior del perfil de Fresnel
        if (G.drawerOpen && G.run && G.selectedLink >= 0 && G.selectedLink < static_cast<int>(G.run->res.links.size())) {
            const auto& l = G.run->res.links[G.selectedLink];
            std::wstring ttl = tm_osm::utf8ToWide(nodeLabel(*G.run, l.u) + " <-> " + nodeLabel(*G.run, l.v));
            tm_ui::drawProfileDrawer(g, 0, mapH, stageW, H - mapH, G.curProf,
                                     G.run->nodes[l.u], G.run->nodes[l.v], l, G.run->opt, ttl, G.closeDrawerRc);
        }

        // 3) Panel lateral derecho
        g.SetClip(Gdiplus::Rect(stageW, 0, SIDE_W, H));
        drawSidebar(g, stageW, SIDE_W, H);
        g.ResetClip();

        // 4) Toast flotante
        if (!G.toastMsg.empty() && GetTickCount() < G.toastUntil) {
            Gdiplus::Font fT(L"Segoe UI", 12.0f, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
            Gdiplus::RectF tb; g.MeasureString(G.toastMsg.c_str(), -1, &fT, Gdiplus::PointF(0, 0), &tb);
            float tw = tb.Width + 28.0f, th = 34.0f;
            float tx = (stageW - tw) * 0.5f, ty = (float)(H - 60);
            Gdiplus::SolidBrush tBg(Gdiplus::Color(240, 14, 41, 56));
            Gdiplus::Pen tBd(Gdiplus::Color(220, 79, 214, 232), 1.4f);
            Gdiplus::SolidBrush bInk(Gdiplus::Color(255, 233, 241, 243));
            tm_ui::drawRoundRect(g, tx, ty, tw, th, 9.0f, &tBg, &tBd);
            g.DrawString(G.toastMsg.c_str(), -1, &fT, Gdiplus::PointF(tx + 14.0f, ty + 8.0f), &bInk);
        }
    }

    BitBlt(hdc, 0, 0, W, H, memDC, 0, 0, SRCCOPY);
    SelectObject(memDC, oldBmp);
    DeleteObject(memBmp);
    DeleteDC(memDC);
    EndPaint(hwnd, &ps);
}

// ======================== HANDLERS DE CLICS DEL PANEL ========================
void applySliderFromX(const SliderDef& s, int mx) {
    double frac = static_cast<double>(mx - s.trackRc.left) / std::max(1L, s.trackRc.right - s.trackRc.left);
    frac = std::max(0.0, std::min(1.0, frac));
    double raw = s.minVal + frac * (s.maxVal - s.minVal);
    double snapped = std::round(raw / s.step) * s.step;
    snapped = std::max(s.minVal, std::min(s.maxVal, snapped));
    *s.ptr = snapped;
    invalidateRun();
    InvalidateRect(G.hMain, nullptr, FALSE);
}

void handleSideCommand(const HitBox& hb) {
    if (hb.id == "choose_dem") {
        openDEMDialog();
    } else if (hb.id == "solve_go") {
        startSolve();
    } else if (hb.id == "load_osm") {
        startFetchOSM();
    } else if (hb.id == "osm_water")  { G.layers.osmWater  = !G.layers.osmWater;  InvalidateRect(G.hMain, nullptr, FALSE); }
    else if (hb.id == "osm_rivers")   { G.layers.osmRivers = !G.layers.osmRivers; InvalidateRect(G.hMain, nullptr, FALSE); }
    else if (hb.id == "osm_roads")    { G.layers.osmRoads  = !G.layers.osmRoads;  InvalidateRect(G.hMain, nullptr, FALSE); }
    else if (hb.id == "osm_places")   { G.layers.osmPlaces = !G.layers.osmPlaces; InvalidateRect(G.hMain, nullptr, FALSE); }
    else if (hb.id == "toggle_mm") {
        G.showMiniMap = !G.showMiniMap;
        if (G.showMiniMap && !G.miniMap.loaded) startFetchMiniMap();
        InvalidateRect(G.hMain, nullptr, FALSE);
    } else if (hb.id == "open_osm") {
        double lo, la;
        if (G.hasQueryPin) { la = G.queryLat; lo = G.queryLon; }
        else G.dem.toLL(G.dem.w * 0.5, G.dem.h * 0.5, lo, la);
        std::wostringstream u;
        u << std::fixed << std::setprecision(6) << L"https://www.openstreetmap.org/?mlat=" << la << L"&mlon=" << lo << L"#map=12/" << la << L"/" << lo;
        ShellExecuteW(G.hMain, L"open", u.str().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
    } else if (hb.id == "gps_btn") {
        G.geoStatus = L"Detectando ubicacion GPS aproximada...";
        InvalidateRect(G.hMain, nullptr, FALSE);
        std::thread([]() {
            auto r = tm_osm::detectUserLocation();
            {
                std::lock_guard<std::mutex> lk(G.mtx);
                if (r.ok) {
                    G.hasUserPin = true; G.userLat = r.lat; G.userLon = r.lon;
                    std::ostringstream ss;
                    ss << "Ubicacion: " << r.label << " (" << std::fixed << std::setprecision(4) << r.lat << ", " << r.lon << ")";
                    G.geoStatus = tm_osm::utf8ToWide(ss.str());
                } else {
                    G.geoStatus = tm_osm::utf8ToWide(r.err);
                }
            }
            PostMessageW(G.hMain, WM_APP_GEO_DONE, 0, 0);
        }).detach();
    } else if (hb.id == "ident_btn") {
        double la, lo;
        if (G.hasCursorLL) { la = G.cursorLat; lo = G.cursorLon; }
        else G.dem.toLL(G.dem.w * 0.5, G.dem.h * 0.5, lo, la);
        G.hasQueryPin = true; G.queryLat = la; G.queryLon = lo;
        G.geoStatus = L"Consultando nombre en OpenStreetMap...";
        InvalidateRect(G.hMain, nullptr, FALSE);
        std::thread([la, lo]() {
            auto r = tm_osm::reverseGeocode(la, lo);
            {
                std::lock_guard<std::mutex> lk(G.mtx);
                if (r.ok) {
                    std::ostringstream ss;
                    ss << r.label << " (" << std::fixed << std::setprecision(4) << la << ", " << lo << ")";
                    G.geoStatus = tm_osm::utf8ToWide(ss.str());
                } else {
                    G.geoStatus = tm_osm::utf8ToWide(r.err);
                }
            }
            PostMessageW(G.hMain, WM_APP_GEO_DONE, 0, 0);
        }).detach();
    } else if (hb.id == "pick_preset") {
        HMENU hm = CreatePopupMenu();
        for (size_t i = 0; i < G.presets.size(); i++)
            AppendMenuW(hm, MF_STRING, 100 + i, tm_osm::utf8ToWide(G.presets[i].name).c_str());
        AppendMenuW(hm, MF_STRING, 199, L"Vacio: marca tus localidades");
        POINT pt = {hb.rc.left, hb.rc.bottom};
        ClientToScreen(G.hMain, &pt);
        int cmd = TrackPopupMenu(hm, TPM_RETURNCMD | TPM_NONOTIFY, pt.x, pt.y, 0, G.hMain, nullptr);
        DestroyMenu(hm);
        if (cmd >= 100 && cmd < 100 + static_cast<int>(G.presets.size())) {
            G.presetIdx = cmd - 100;
            G.locs = G.presets[G.presetIdx].locs;
            invalidateRun();
            InvalidateRect(G.hMain, nullptr, FALSE);
        } else if (cmd == 199) {
            G.presetIdx = -1;
            G.locs.clear();
            invalidateRun();
            InvalidateRect(G.hMain, nullptr, FALSE);
        }
    } else if (hb.id == "pick_freq") {
        HMENU hm = CreatePopupMenu();
        AppendMenuW(hm, MF_STRING, 1, L"915 MHz (LoRa)");
        AppendMenuW(hm, MF_STRING, 2, L"2.4 GHz");
        AppendMenuW(hm, MF_STRING, 3, L"5.8 GHz");
        POINT pt = {hb.rc.left, hb.rc.bottom}; ClientToScreen(G.hMain, &pt);
        int cmd = TrackPopupMenu(hm, TPM_RETURNCMD | TPM_NONOTIFY, pt.x, pt.y, 0, G.hMain, nullptr);
        DestroyMenu(hm);
        if (cmd == 1) { G.opt.fMHz = 915.0; invalidateRun(); }
        if (cmd == 2) { G.opt.fMHz = 2400.0; invalidateRun(); }
        if (cmd == 3) { G.opt.fMHz = 5800.0; invalidateRun(); }
        InvalidateRect(G.hMain, nullptr, FALSE);
    } else if (hb.id == "pick_k") {
        HMENU hm = CreatePopupMenu();
        AppendMenuW(hm, MF_STRING, 1, L"4/3 (estandar)");
        AppendMenuW(hm, MF_STRING, 2, L"1 (sin refraccion)");
        AppendMenuW(hm, MF_STRING, 3, L"2/3 (pesimista)");
        POINT pt = {hb.rc.left, hb.rc.bottom}; ClientToScreen(G.hMain, &pt);
        int cmd = TrackPopupMenu(hm, TPM_RETURNCMD | TPM_NONOTIFY, pt.x, pt.y, 0, G.hMain, nullptr);
        DestroyMenu(hm);
        if (cmd == 1) { G.opt.k = 4.0 / 3.0; invalidateRun(); }
        if (cmd == 2) { G.opt.k = 1.0;       invalidateRun(); }
        if (cmd == 3) { G.opt.k = 2.0 / 3.0; invalidateRun(); }
        InvalidateRect(G.hMain, nullptr, FALSE);
    } else if (hb.id == "del_loc") {
        if (hb.tag >= 0 && hb.tag < static_cast<int>(G.locs.size())) {
            G.locs.erase(G.locs.begin() + hb.tag);
            invalidateRun();
            InvalidateRect(G.hMain, nullptr, FALSE);
        }
    } else if (hb.id == "rename_loc") {
        if (hb.tag >= 0 && hb.tag < static_cast<int>(G.locs.size())) {
            G.locs[hb.tag].name = promptRename(G.locs[hb.tag].name);
            InvalidateRect(G.hMain, nullptr, FALSE);
        }
    } else if (hb.id == "pick_link") {
        openProfile(hb.tag);
        if (G.mode3D) updateGlWindowLayout();
    } else if (hb.id == "cp_rm") {
        copyTextToClipboard(buildRadioMobileText());
    } else if (hb.id == "cp_csv") {
        copyTextToClipboard(buildCSV());
    } else if (hb.id == "dl_csv") {
        saveCSVDialog();
    }
}

// ======================== WNDPROC OPENGL 3D ========================
LRESULT CALLBACK GlWndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_PAINT: {
            PAINTSTRUCT ps;
            BeginPaint(hwnd, &ps);
            RECT rc; GetClientRect(hwnd, &rc);
            if (G.glReady) {
                G.gl3d.render(rc.right, rc.bottom, G.dem, G.locs, G.run.get(), G.selectedLink);
            }
            EndPaint(hwnd, &ps);
            return 0;
        }
        case WM_LBUTTONDOWN:
            G.dragging3D = true; G.rightDrag3D = false;
            G.lastPt = {GET_X_LPARAM(lp), GET_Y_LPARAM(lp)};
            SetCapture(hwnd);
            return 0;
        case WM_RBUTTONDOWN:
            G.dragging3D = true; G.rightDrag3D = true;
            G.lastPt = {GET_X_LPARAM(lp), GET_Y_LPARAM(lp)};
            SetCapture(hwnd);
            return 0;
        case WM_MOUSEMOVE:
            if (G.dragging3D) {
                int x = GET_X_LPARAM(lp), y = GET_Y_LPARAM(lp);
                int dx = x - G.lastPt.x, dy = y - G.lastPt.y;
                G.lastPt = {x, y};
                if (!G.rightDrag3D) {
                    G.gl3d.theta -= dx * 0.008;
                    G.gl3d.phi = std::max(0.18, std::min(1.48, G.gl3d.phi - dy * 0.008));
                } else {
                    double sc = G.gl3d.dist * 0.0012;
                    G.gl3d.tx -= (dx * std::cos(G.gl3d.theta) + dy * std::sin(G.gl3d.theta)) * sc;
                    G.gl3d.tz -= (-dx * std::sin(G.gl3d.theta) + dy * std::cos(G.gl3d.theta)) * sc;
                }
                InvalidateRect(hwnd, nullptr, FALSE);
            }
            return 0;
        case WM_LBUTTONUP:
        case WM_RBUTTONUP:
            if (G.dragging3D) { G.dragging3D = false; ReleaseCapture(); }
            return 0;
        case WM_MOUSEWHEEL: {
            int delta = GET_WHEEL_DELTA_WPARAM(wp);
            G.gl3d.dist *= (delta > 0 ? 0.88 : 1.14);
            G.gl3d.dist = std::max(2500.0, std::min(250000.0, G.gl3d.dist));
            InvalidateRect(hwnd, nullptr, FALSE);
            return 0;
        }
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

// ======================== WNDPROC PRINCIPAL ========================
LRESULT CALLBACK MainWndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_SIZE:
            updateGlWindowLayout();
            InvalidateRect(hwnd, nullptr, FALSE);
            return 0;

        case WM_PAINT:
            paintMain(hwnd);
            return 0;

        case WM_TIMER:
            if (wp == TIMER_ANIM) {
                if (!G.mode3D && G.run && G.run->complete) InvalidateRect(hwnd, nullptr, FALSE);
                else if (!G.toastMsg.empty() && GetTickCount() >= G.toastUntil) {
                    G.toastMsg.clear();
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;

        case WM_APP_SOLVE_UPDATE:
            if (wp == 3 && lp == 1 && G.mode3D && G.hGl) InvalidateRect(G.hGl, nullptr, FALSE);
            InvalidateRect(hwnd, nullptr, FALSE);
            return 0;

        case WM_APP_OSM_DONE:
        case WM_APP_GEO_DONE:
        case WM_APP_MINIMAP_DONE:
            InvalidateRect(hwnd, nullptr, FALSE);
            return 0;

        case WM_LBUTTONDOWN: {
            int mx = GET_X_LPARAM(lp), my = GET_Y_LPARAM(lp);
            RECT rc; GetClientRect(hwnd, &rc);
            int stageW = std::max(200, static_cast<int>(rc.right) - SIDE_W);
            int mapH   = G.drawerOpen ? std::max(150, static_cast<int>(rc.bottom) - DRAWER_H) : rc.bottom;
            POINT pt = {mx, my};

            // 1) Cerrar cajon de perfil
            if (G.drawerOpen && PtInRect(&G.closeDrawerRc, pt)) {
                G.drawerOpen = false;
                G.selectedLink = -1;
                updateGlWindowLayout();
                InvalidateRect(hwnd, nullptr, FALSE);
                return 0;
            }

            // 2) Barra superior flotante
            for (const auto& hb : G.topHits) {
                if (PtInRect(&hb.rc, pt)) {
                    if (hb.id == "mode2d") { G.mode3D = false; updateGlWindowLayout(); }
                    else if (hb.id == "mode3d") { G.mode3D = true; updateGlWindowLayout(); }
                    else if (hb.id == "l_cand")  G.layers.cand  = !G.layers.cand;
                    else if (hb.id == "l_pairs") G.layers.pairs = !G.layers.pairs;
                    else if (hb.id == "l_vis")   G.layers.vis   = !G.layers.vis;
                    else if (hb.id == "l_tree")  G.layers.tree  = !G.layers.tree;
                    InvalidateRect(hwnd, nullptr, FALSE);
                    return 0;
                }
            }

            // 3) Panel lateral derecho
            if (mx >= stageW) {
                for (const auto& s : G.sliders) {
                    if (PtInRect(&s.trackRc, pt)) {
                        G.activeSliderId = s.id;
                        applySliderFromX(s, mx);
                        SetCapture(hwnd);
                        return 0;
                    }
                }
                for (const auto& hb : G.sideHits) {
                    if (PtInRect(&hb.rc, pt)) {
                        handleSideCommand(hb);
                        return 0;
                    }
                }
                return 0;
            }

            // 4) Interaccion en mapa 2D
            if (!G.mode3D && my < mapH) {
                G.downPt = pt;
                G.lastPt = pt;
                G.movedDrag = false;
                // Ver si agarro una localidad existente para arrastrarla
                G.dragLocIdx = -1;
                for (size_t i = 0; i < G.locs.size(); i++) {
                    double fx, fy;
                    G.dem.toCell(G.locs[i].lon, G.locs[i].lat, fx, fy);
                    double sx = G.view.x + fx * G.view.z;
                    double sy = G.view.y + fy * G.view.z;
                    if (std::hypot(sx - mx, sy - my) <= 13.0) {
                        G.dragLocIdx = static_cast<int>(i);
                        break;
                    }
                }
                G.panning2D = (G.dragLocIdx < 0);
                SetCapture(hwnd);
            }
            return 0;
        }

        case WM_MOUSEMOVE: {
            int mx = GET_X_LPARAM(lp), my = GET_Y_LPARAM(lp);
            RECT rc; GetClientRect(hwnd, &rc);
            int stageW = std::max(200, static_cast<int>(rc.right) - SIDE_W);
            int mapH   = G.drawerOpen ? std::max(150, static_cast<int>(rc.bottom) - DRAWER_H) : rc.bottom;

            if (!G.activeSliderId.empty()) {
                for (const auto& s : G.sliders) {
                    if (s.id == G.activeSliderId) { applySliderFromX(s, mx); break; }
                }
                return 0;
            }

            if (G.dragLocIdx >= 0) {
                G.movedDrag = true;
                double fx = (mx - G.view.x) / G.view.z;
                double fy = (my - G.view.y) / G.view.z;
                if (fx >= 0 && fy >= 0 && fx < G.dem.w && fy < G.dem.h && std::isfinite(G.dem.at(fx, fy))) {
                    double lo, la;
                    G.dem.toLL(fx, fy, lo, la);
                    G.locs[G.dragLocIdx].lon = lo;
                    G.locs[G.dragLocIdx].lat = la;
                    invalidateRun();
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
                return 0;
            }

            if (G.panning2D) {
                int dx = mx - G.lastPt.x, dy = my - G.lastPt.y;
                if (std::hypot(mx - G.downPt.x, my - G.downPt.y) > 4.0) G.movedDrag = true;
                G.view.x += dx;
                G.view.y += dy;
                G.lastPt = {mx, my};
                InvalidateRect(hwnd, nullptr, FALSE);
                return 0;
            }

            // Actualizar lectura de coordenadas bajo el cursor
            if (!G.mode3D && mx < stageW && my < mapH) {
                double fx = (mx - G.view.x) / G.view.z;
                double fy = (my - G.view.y) / G.view.z;
                if (fx >= 0 && fy >= 0 && fx < G.dem.w && fy < G.dem.h) {
                    G.hasCursorLL = true;
                    G.dem.toLL(fx, fy, G.cursorLon, G.cursorLat);
                    G.cursorElev = G.dem.at(fx, fy);
                    InvalidateRect(hwnd, nullptr, FALSE);
                } else if (G.hasCursorLL) {
                    G.hasCursorLL = false;
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;
        }

        case WM_LBUTTONUP: {
            int mx = GET_X_LPARAM(lp), my = GET_Y_LPARAM(lp);
            if (!G.activeSliderId.empty()) {
                G.activeSliderId.clear();
                ReleaseCapture();
                return 0;
            }
            bool wasPan = G.panning2D;
            bool wasDragLoc = (G.dragLocIdx >= 0);
            G.panning2D = false;
            G.dragLocIdx = -1;
            if (wasPan || wasDragLoc) ReleaseCapture();

            // Clic limpio (sin arrastre) en el mapa 2D: seleccionar enlace o agregar localidad
            if (wasPan && !G.movedDrag && !G.mode3D) {
                // Primero revisar si hizo clic sobre un enlace activo
                if (G.run && G.run->complete) {
                    int bestIdx = -1;
                    double bestD = 10.0;
                    for (size_t i = 0; i < G.run->res.links.size(); i++) {
                        const auto& l = G.run->res.links[i];
                        const auto& a = G.run->nodes[l.u];
                        const auto& b = G.run->nodes[l.v];
                        double x1 = G.view.x + a.fx * G.view.z, y1 = G.view.y + a.fy * G.view.z;
                        double x2 = G.view.x + b.fx * G.view.z, y2 = G.view.y + b.fy * G.view.z;
                        double dx = x2 - x1, dy = y2 - y1, l2 = dx * dx + dy * dy;
                        double t = l2 > 1e-6 ? std::max(0.0, std::min(1.0, ((mx - x1) * dx + (my - y1) * dy) / l2)) : 0.0;
                        double d = std::hypot(mx - (x1 + t * dx), my - (y1 + t * dy));
                        if (d < bestD) { bestD = d; bestIdx = static_cast<int>(i); }
                    }
                    if (bestIdx >= 0) { openProfile(bestIdx); return 0; }
                }

                // Agregar nueva localidad (maximo 10)
                if (G.locs.size() >= 10) { showToast(L"Maximo 10 localidades"); return 0; }
                double fx = (mx - G.view.x) / G.view.z;
                double fy = (my - G.view.y) / G.view.z;
                if (fx >= 0 && fy >= 0 && fx < G.dem.w && fy < G.dem.h) {
                    double ev = G.dem.at(fx, fy);
                    if (!std::isfinite(ev)) { showToast(L"Zona sin datos de elevacion"); return 0; }
                    if (G.dem.hasLake && ev <= G.dem.lake + 1.5) { showToast(L"Ese punto cae sobre el lago"); return 0; }
                    double lo, la;
                    G.dem.toLL(fx, fy, lo, la);
                    G.locs.push_back({"Localidad " + std::to_string(G.locs.size() + 1), la, lo});
                    invalidateRun();
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;
        }

        case WM_MOUSEWHEEL: {
            POINT pt = {GET_X_LPARAM(lp), GET_Y_LPARAM(lp)};
            ScreenToClient(hwnd, &pt);
            RECT rc; GetClientRect(hwnd, &rc);
            int stageW = std::max(200, static_cast<int>(rc.right) - SIDE_W);
            int delta = GET_WHEEL_DELTA_WPARAM(wp);

            if (pt.x >= stageW) {
                int maxScroll = std::max(0, G.sideContentH - static_cast<int>(rc.bottom));
                G.sideScrollY = std::max(0, std::min(maxScroll, G.sideScrollY - (delta > 0 ? 48 : -48)));
                InvalidateRect(hwnd, nullptr, FALSE);
            } else if (!G.mode3D) {
                double factor = (delta > 0) ? 1.18 : (1.0 / 1.18);
                double newZ = std::max(0.15, std::min(12.0, G.view.z * factor));
                double fx = (pt.x - G.view.x) / G.view.z;
                double fy = (pt.y - G.view.y) / G.view.z;
                G.view.z = newZ;
                G.view.x = pt.x - fx * newZ;
                G.view.y = pt.y - fy * newZ;
                InvalidateRect(hwnd, nullptr, FALSE);
            }
            return 0;
        }

        case WM_DESTROY:
            KillTimer(hwnd, TIMER_ANIM);
            G.gl3d.shutdown();
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

} // namespace

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE, PWSTR, int nShow) {
    Gdiplus::GdiplusStartupInput gdipIn;
    Gdiplus::GdiplusStartup(&G.gdipToken, &gdipIn, nullptr);

    G.presets = tm_core::getDefaultPresets();
    if (!tm_core::loadEmbeddedDEM(G.dem)) {
        MessageBoxW(nullptr, L"No se pudo descomprimir el DEM Copernicus incrustado.", L"TiticacaMesh", MB_ICONERROR);
        return 1;
    }
    G.pyr.build(G.dem);
    G.baseBmp = tm_ui::buildBaseBitmap(G.dem);
    G.locs = G.presets[0].locs;

    WNDCLASSEXW wc = {};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = MainWndProc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = L"TiticacaMeshMainWnd";
    RegisterClassExW(&wc);

    WNDCLASSEXW wgl = {};
    wgl.cbSize = sizeof(wgl);
    wgl.style = CS_OWNDC;
    wgl.lpfnWndProc = GlWndProc;
    wgl.hInstance = hInst;
    wgl.hCursor = LoadCursorW(nullptr, IDC_SIZEALL);
    wgl.lpszClassName = L"TiticacaMeshGLWnd";
    RegisterClassExW(&wgl);

    G.hMain = CreateWindowExW(
        0, L"TiticacaMeshMainWnd",
        L"TiticacaMesh \x00B7 Planificador geogr\x00E1fico (C++ / WinAPI)",
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
        CW_USEDEFAULT, CW_USEDEFAULT, 1340, 820,
        nullptr, nullptr, hInst, nullptr
    );

    G.hGl = CreateWindowExW(
        0, L"TiticacaMeshGLWnd", L"",
        WS_CHILD | WS_CLIPSIBLINGS | WS_CLIPCHILDREN,
        0, 56, 800, 600, G.hMain, nullptr, hInst, nullptr
    );
    G.glReady = G.gl3d.init(G.hGl);
    if (G.glReady) G.gl3d.buildMesh(G.dem);

    ShowWindow(G.hMain, nShow);
    UpdateWindow(G.hMain);

    fitView2D();
    SetTimer(G.hMain, TIMER_ANIM, 45, nullptr);
    // Cargar cartografia OSM real incrustada al instante para Chucuito (rios, lagos, vias y localidades visibles desde el primer segundo)
    {
        std::string initOsmMsg;
        if (tm_osm::loadEmbeddedOSM(G.osm, initOsmMsg)) {
            G.osmDataStatus = tm_osm::utf8ToWide(initOsmMsg);
            G.osmStatusKind = 1;
        } else {
            startFetchOSM();
        }
    }
    // El calculo de topologia queda en espera hasta que el usuario ajuste parametros y pulse "Calcular topologia minima"
    InvalidateRect(G.hMain, nullptr, FALSE);

    MSG msg;
    while (GetMessageW(&msg, nullptr, 0, 0)) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }

    G.baseBmp.reset();
    G.miniMap.composed.reset();
    Gdiplus::GdiplusShutdown(G.gdipToken);
    return 0;
}
