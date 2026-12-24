#pragma once
#include <windows.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <vector>
#include <cmath>
#include <algorithm>
#include "dem.h"
#include "steiner.h"
#include "render2d.h"

// Vista 3D interactiva del relieve en OpenGL nativo de WinAPI (opengl32.lib + glu32.lib)
// Equivalente directo de la vista Three.js del HTML: malla triangulada con coloracion
// hipsometrica + sombreado, camara orbital (arrastrar + rueda), torres 3D y haces RF.
namespace tm_gl {

struct Vertex3D {
    float x, y, z;
    uint8_t r, g, b;
};

class Terrain3DView {
    HDC hdc_ = nullptr;
    HGLRC hrc_ = nullptr;
    HWND hwnd_ = nullptr;

    int gridW_ = 0, gridH_ = 0;
    std::vector<Vertex3D> verts_;
    std::vector<uint32_t> indices_;
    double cx_ = 0.0, cy_ = 0.0, baseElev_ = 0.0;
    double mx_ = 30.0, my_ = 30.0;
    double exag_ = 2.6;

public:
    // Camara orbital
    double theta = 0.72;   // azimut
    double phi   = 0.88;   // elevacion
    double dist  = 42000.0;// distancia al objetivo
    double tx = 0.0, ty = 0.0, tz = 0.0;

    bool init(HWND hwnd) {
        hwnd_ = hwnd;
        hdc_ = GetDC(hwnd);
        if (!hdc_) return false;

        PIXELFORMATDESCRIPTOR pfd = {};
        pfd.nSize = sizeof(pfd);
        pfd.nVersion = 1;
        pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
        pfd.iPixelType = PFD_TYPE_RGBA;
        pfd.cColorBits = 32;
        pfd.cDepthBits = 24;
        pfd.iLayerType = PFD_MAIN_PLANE;

        int pf = ChoosePixelFormat(hdc_, &pfd);
        if (!pf || !SetPixelFormat(hdc_, pf, &pfd)) return false;

        hrc_ = wglCreateContext(hdc_);
        if (!hrc_) return false;
        wglMakeCurrent(hdc_, hrc_);
        glEnable(GL_DEPTH_TEST);
        glClearColor(5.0f / 255.0f, 19.0f / 255.0f, 27.0f / 255.0f, 1.0f);
        return true;
    }

    void shutdown() {
        if (hrc_) {
            wglMakeCurrent(nullptr, nullptr);
            wglDeleteContext(hrc_);
            hrc_ = nullptr;
        }
        if (hdc_ && hwnd_) {
            ReleaseDC(hwnd_, hdc_);
            hdc_ = nullptr;
        }
    }

    void buildMesh(const tm_core::DEM& dem) {
        verts_.clear();
        indices_.clear();
        if (dem.w < 2 || dem.h < 2) return;

        // Malla submuestreada (~220x180) para 60 FPS fluidos en OpenGL 1.1 nativo
        int step = std::max(1, std::max(dem.w, dem.h) / 220);
        gridW_ = (dem.w - 1) / step + 1;
        gridH_ = (dem.h - 1) / step + 1;

        cx_ = dem.w * 0.5;
        cy_ = dem.h * 0.5;
        mx_ = dem.mx;
        my_ = dem.my;
        baseElev_ = dem.hasLake ? dem.lake : dem.minElev;
        double span = std::max(50.0, dem.maxElev - baseElev_ - 3.0);
        double zx = 2.2 / std::max(1.0, dem.mx);
        double zy = 2.2 / std::max(1.0, dem.my);

        verts_.resize(static_cast<size_t>(gridW_) * gridH_);
        for (int gy = 0; gy < gridH_; gy++) {
            int y = std::min(dem.h - 1, gy * step);
            for (int gx = 0; gx < gridW_; gx++) {
                int x = std::min(dem.w - 1, gx * step);
                size_t di = static_cast<size_t>(y) * dem.w + x;
                float v = dem.data[di];
                if (!std::isfinite(v)) v = static_cast<float>(baseElev_);

                Vertex3D vt;
                vt.x = static_cast<float>((x - cx_) * mx_);
                vt.y = static_cast<float>((v - baseElev_) * exag_);
                vt.z = static_cast<float>((y - cy_) * my_);

                if (dem.hasLake && v <= dem.lake + 1.5) {
                    vt.r = 16; vt.g = 68; vt.b = 106;
                } else {
                    float l = (x > 0 && std::isfinite(dem.data[di - 1])) ? dem.data[di - 1] : v;
                    float r = (x < dem.w - 1 && std::isfinite(dem.data[di + 1])) ? dem.data[di + 1] : v;
                    float u = (y > 0 && std::isfinite(dem.data[di - dem.w])) ? dem.data[di - dem.w] : v;
                    float d = (y < dem.h - 1 && std::isfinite(dem.data[di + dem.w])) ? dem.data[di + dem.w] : v;
                    double dgx = (r - l) * zx, dgy = (d - u) * zy;
                    double nz = 1.0 / std::sqrt(dgx * dgx + dgy * dgy + 1.0);
                    double sh = std::max(0.22, std::min(1.22, (dgx * 0.55 + dgy * 0.55 + 0.63) * nz * 1.25 + 0.08));
                    uint8_t cr, cg, cb;
                    tm_ui::hypsometricColor((v - baseElev_ - 2.0) / span, cr, cg, cb);
                    vt.r = static_cast<uint8_t>(std::min(255.0, cr * sh));
                    vt.g = static_cast<uint8_t>(std::min(255.0, cg * sh));
                    vt.b = static_cast<uint8_t>(std::min(255.0, cb * sh));
                }
                verts_[static_cast<size_t>(gy) * gridW_ + gx] = vt;
            }
        }

        indices_.reserve(static_cast<size_t>(gridW_ - 1) * (gridH_ - 1) * 6);
        for (int gy = 0; gy < gridH_ - 1; gy++) {
            for (int gx = 0; gx < gridW_ - 1; gx++) {
                uint32_t i0 = static_cast<uint32_t>(gy * gridW_ + gx);
                uint32_t i1 = i0 + 1;
                uint32_t i2 = i0 + gridW_;
                uint32_t i3 = i2 + 1;
                indices_.push_back(i0); indices_.push_back(i2); indices_.push_back(i1);
                indices_.push_back(i1); indices_.push_back(i2); indices_.push_back(i3);
            }
        }

        double diag = std::hypot(dem.w * dem.mx, dem.h * dem.my);
        dist = diag * 0.72;
        tx = ty = tz = 0.0;
        theta = 0.65;
        phi = 0.92;
    }

    void render(int W, int H, const tm_core::DEM& dem,
                const std::vector<tm_core::Locality>& locs,
                const tm_core::RunOutput* run, int selectedLink) {
        if (!hrc_ || !hdc_ || W <= 0 || H <= 0) return;
        wglMakeCurrent(hdc_, hrc_);
        glViewport(0, 0, W, H);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        gluPerspective(44.0, static_cast<double>(W) / std::max(1, H), 50.0, dist * 8.0 + 100000.0);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        double camX = tx + dist * std::sin(phi) * std::sin(theta);
        double camY = ty + dist * std::cos(phi);
        double camZ = tz + dist * std::sin(phi) * std::cos(theta);
        gluLookAt(camX, camY, camZ, tx, ty, tz, 0.0, 1.0, 0.0);

        // Terreno 3D
        if (!verts_.empty() && !indices_.empty()) {
            glEnableClientState(GL_VERTEX_ARRAY);
            glEnableClientState(GL_COLOR_ARRAY);
            glVertexPointer(3, GL_FLOAT, sizeof(Vertex3D), &verts_[0].x);
            glColorPointer(3, GL_UNSIGNED_BYTE, sizeof(Vertex3D), &verts_[0].r);
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(indices_.size()), GL_UNSIGNED_INT, indices_.data());
            glDisableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_VERTEX_ARRAY);
        }

        auto pt3 = [&](double fx, double fy, double z, float& ox, float& oy, float& oz) {
            ox = static_cast<float>((fx - cx_) * mx_);
            oy = static_cast<float>((z - baseElev_) * exag_);
            oz = static_cast<float>((fy - cy_) * my_);
        };

        // Torres de localidades (oro totora)
        glLineWidth(3.0f);
        glBegin(GL_LINES);
        for (const auto& loc : locs) {
            double fx, fy;
            dem.toCell(loc.lon, loc.lat, fx, fy);
            double g = dem.at(fx, fy);
            if (!std::isfinite(g)) g = baseElev_;
            float x0, y0, z0, x1, y1, z1;
            pt3(fx, fy, g, x0, y0, z0);
            pt3(fx, fy, g + 160.0, x1, y1, z1);
            glColor3ub(242, 193, 78);
            glVertex3f(x0, y0, z0);
            glVertex3f(x1, y1, z1);
        }
        glEnd();

        // Repetidoras y enlaces 3D
        if (run && run->complete) {
            // Torres repetidoras (magenta aguayo)
            glLineWidth(4.5f);
            glBegin(GL_LINES);
            for (int ri : run->res.steiner) {
                const auto& n = run->nodes[ri];
                float x0, y0, z0, x1, y1, z1;
                pt3(n.fx, n.fy, n.g, x0, y0, z0);
                pt3(n.fx, n.fy, n.g + 260.0, x1, y1, z1);
                glColor3ub(232, 51, 107);
                glVertex3f(x0, y0, z0);
                glVertex3f(x1, y1, z1);
            }
            glEnd();

            // Haces RF 3D
            for (size_t i = 0; i < run->res.links.size(); i++) {
                const auto& l = run->res.links[i];
                const auto& a = run->nodes[l.u];
                const auto& b = run->nodes[l.v];
                bool sel = (static_cast<int>(i) == selectedLink);
                glLineWidth(sel ? 4.5f : 2.5f);
                glBegin(GL_LINES);
                if (sel) glColor3ub(255, 240, 120);
                else     glColor3ub(79, 214, 232);
                float x0, y0, z0, x1, y1, z1;
                pt3(a.fx, a.fy, a.g + (a.type == 'T' ? 160.0 : 260.0), x0, y0, z0);
                pt3(b.fx, b.fy, b.g + (b.type == 'T' ? 160.0 : 260.0), x1, y1, z1);
                glVertex3f(x0, y0, z0);
                glVertex3f(x1, y1, z1);
                glEnd();
            }
        }

        SwapBuffers(hdc_);
    }
};

} // namespace tm_gl
