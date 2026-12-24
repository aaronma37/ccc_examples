#include "ccc/plugin_cpp.hpp"
#include "space_viz.h"
#include "space_ctrl.h"

#include <GL/gl.h>
#include <SDL.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace space_viz::v1;
using namespace space_ctrl::v1;

namespace {

constexpr float kPi = 3.14159265358979323846f;

struct Vec3 { float x, y, z; };
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float len3(Vec3 a) { return std::sqrt(dot3(a, a) + 1e-12f); }
inline Vec3 cross3(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Vec3 norm3(Vec3 a) {
    float l = len3(a);
    return {a.x / l, a.y / l, a.z / l};
}
inline Vec3 q_rot(CccQuatf q, Vec3 v) {
    Vec3 qv{q.x, q.y, q.z};
    Vec3 t = cross3(qv, v) * 2.0f;
    return v + t * q.w + cross3(qv, t);
}

void set_perspective(float fovy_deg, float aspect, float znear, float zfar) {
    float f = 1.0f / std::tan(fovy_deg * kPi / 360.0f);
    float m[16] = {
        f / aspect, 0, 0, 0,
        0, f, 0, 0,
        0, 0, (zfar + znear) / (znear - zfar), -1,
        0, 0, (2.0f * zfar * znear) / (znear - zfar), 0
    };
    glLoadMatrixf(m);
}

void set_look_at(Vec3 eye, Vec3 center, Vec3 up) {
    Vec3 f = norm3(center - eye);
    Vec3 s = norm3(cross3(f, up));
    Vec3 u = cross3(s, f);
    float m[16] = {
        s.x, u.x, -f.x, 0,
        s.y, u.y, -f.y, 0,
        s.z, u.z, -f.z, 0,
        -dot3(s, eye), -dot3(u, eye), dot3(f, eye), 1
    };
    glLoadMatrixf(m);
}

void draw_sphere(Vec3 c, float r, int stacks = 12, int slices = 18) {
    for (int i = 0; i < stacks; ++i) {
        float lat0 = kPi * (-0.5f + static_cast<float>(i) / stacks);
        float lat1 = kPi * (-0.5f + static_cast<float>(i + 1) / stacks);
        float z0 = std::sin(lat0), zr0 = std::cos(lat0);
        float z1 = std::sin(lat1), zr1 = std::cos(lat1);
        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= slices; ++j) {
            float lng = 2.0f * kPi * static_cast<float>(j) / slices;
            float x = std::cos(lng), y = std::sin(lng);
            glNormal3f(x * zr0, y * zr0, z0);
            glVertex3f(c.x + r * x * zr0, c.y + r * y * zr0, c.z + r * z0);
            glNormal3f(x * zr1, y * zr1, z1);
            glVertex3f(c.x + r * x * zr1, c.y + r * y * zr1, c.z + r * z1);
        }
        glEnd();
    }
}

void draw_starfield() {
    glDisable(GL_LIGHTING);
    glPointSize(1.8f);
    glBegin(GL_POINTS);
    for (uint32_t i = 0; i < 420; ++i) {
        uint32_t h1 = (i * 0x9E3779B9u) ^ 0x85EBCA6Bu;
        h1 ^= h1 >> 16; h1 *= 0x7FEB352Du;
        uint32_t h2 = h1 * 0x846CA68Bu;
        float theta = (static_cast<float>(h1 & 0xFFFFu) / 65535.0f) * 2.0f * kPi;
        float z = (static_cast<float>((h1 >> 16) & 0xFFFFu) / 65535.0f) * 2.0f - 1.0f;
        float r_xy = std::sqrt(std::max(0.0f, 1.0f - z * z));
        float br = 0.35f + 0.55f * (static_cast<float>(h2 & 0xFFu) / 255.0f);
        glColor4f(br, br * 0.98f, br * 1.05f, 0.75f);
        glVertex3f(680.0f * r_xy * std::cos(theta), 680.0f * r_xy * std::sin(theta), 680.0f * z);
    }
    glEnd();
}

void draw_gravity_grid(const SpaceVizFrame& f) {
    const int N = 40;
    const float span = 185.0f;
    const float base_z = -55.0f;

    auto pot_z = [&](float x, float y) -> float {
        float dip = 0.0f;
        for (uint32_t i = 0; i < f.body_count && i < 8; ++i) {
            const auto& b = f.bodies[i];
            float dx = x - b.pos.x;
            float dy = y - b.pos.y;
            float d = std::sqrt(dx * dx + dy * dy + b.radius * b.radius * 0.8f);
            dip += (b.mu / 14000.0f) * (240.0f / (d + 12.0f));
        }
        return base_z - std::min(dip, 42.0f);
    };

    glDisable(GL_LIGHTING);
    glLineWidth(1.0f);
    for (int i = 0; i <= N; ++i) {
        float u = -span + (2.0f * span * i) / N;
        glBegin(GL_LINE_STRIP);
        for (int j = 0; j <= N; ++j) {
            float v = -span + (2.0f * span * j) / N;
            float z = pot_z(u, v);
            float depth = std::clamp((base_z - z) / 35.0f, 0.0f, 1.0f);
            glColor4f(0.12f + 0.38f * depth, 0.25f + 0.48f * depth, 0.55f + 0.35f * depth, 0.35f);
            glVertex3f(u, v, z);
        }
        glEnd();

        glBegin(GL_LINE_STRIP);
        for (int j = 0; j <= N; ++j) {
            float v = -span + (2.0f * span * j) / N;
            float z = pot_z(v, u);
            float depth = std::clamp((base_z - z) / 35.0f, 0.0f, 1.0f);
            glColor4f(0.12f + 0.38f * depth, 0.25f + 0.48f * depth, 0.55f + 0.35f * depth, 0.35f);
            glVertex3f(v, u, z);
        }
        glEnd();
    }
}

void draw_ring_gate(const GateViz& g, float sim_t) {
    Vec3 center{g.pos.x, g.pos.y, g.pos.z};
    Vec3 ux = q_rot(g.quat, {1, 0, 0});
    Vec3 uy = q_rot(g.quat, {0, 1, 0});
    Vec3 uz = q_rot(g.quat, {0, 0, 1});

    float r = g.radius;
    float pulse = 0.78f + 0.22f * std::sin(sim_t * 5.5f);

    if (g.state == 1) {
        if (g.gate_flags & 2u) glColor4f(1.0f * pulse, 0.75f, 0.15f, 0.95f);
        else                   glColor4f(0.15f, 0.95f * pulse, 1.0f, 0.95f);
        glLineWidth(3.5f);
    } else if (g.state == 2) {
        glColor4f(0.20f, 0.85f, 0.40f, 0.45f);
        glLineWidth(2.0f);
    } else {
        glColor4f(0.35f, 0.45f, 0.75f, 0.50f);
        glLineWidth(1.8f);
    }

    const int segs = 32;
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < segs; ++i) {
        float a = 2.0f * kPi * i / segs;
        Vec3 p = center + ux * (r * std::cos(a)) + uy * (r * std::sin(a));
        glVertex3f(p.x, p.y, p.z);
    }
    glEnd();

    if (g.gate_flags & 1u) {
        glBegin(GL_LINES);
        Vec3 p0 = center + ux * (r * 0.7f), p1 = center + ux * (r * 1.15f);
        Vec3 p2 = center - ux * (r * 0.7f), p3 = center - ux * (r * 1.15f);
        glVertex3f(p0.x, p0.y, p0.z); glVertex3f(p1.x, p1.y, p1.z);
        glVertex3f(p2.x, p2.y, p2.z); glVertex3f(p3.x, p3.y, p3.z);
        glEnd();
    }
    if (g.gate_flags & 2u) {
        glBegin(GL_LINES);
        Vec3 tip = center - uz * 5.0f;
        glVertex3f(center.x, center.y, center.z);
        glVertex3f(tip.x, tip.y, tip.z);
        glEnd();
    }
}

void draw_spacecraft_pose(Vec3 p, CccQuatf q, float throttle, const float gimbal[2], uint16_t rcs_bits, Vec3 hull_rgb, float alpha, bool wireframe_ghost) {
    Vec3 fx = q_rot(q, {1, 0, 0});
    Vec3 fy = q_rot(q, {0, 1, 0});
    Vec3 fz = q_rot(q, {0, 0, 1});

    Vec3 nose = p + fx * 3.4f;
    Vec3 tail = p - fx * 2.1f;
    Vec3 lw   = p - fx * 1.2f - fy * 2.6f;
    Vec3 rw   = p - fx * 1.2f + fy * 2.6f;
    Vec3 top  = p - fx * 0.8f + fz * 1.15f;
    Vec3 bot  = p - fx * 0.8f - fz * 0.75f;

    if (wireframe_ghost) {
        glDisable(GL_LIGHTING);
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glLineWidth(1.3f);
        glColor4f(hull_rgb.x, hull_rgb.y, hull_rgb.z, alpha);
    } else {
        glEnable(GL_LIGHTING);
        glColor4f(hull_rgb.x, hull_rgb.y, hull_rgb.z, 1.0f);
    }

    glBegin(GL_TRIANGLES);
    auto tri = [&](Vec3 a, Vec3 b, Vec3 c) {
        Vec3 n = norm3(cross3(b - a, c - a));
        glNormal3f(n.x, n.y, n.z);
        glVertex3f(a.x, a.y, a.z); glVertex3f(b.x, b.y, b.z); glVertex3f(c.x, c.y, c.z);
    };
    tri(nose, top, lw);
    tri(nose, rw, top);
    tri(nose, lw, bot);
    tri(nose, bot, rw);
    tri(tail, lw, top);
    tri(tail, top, rw);
    tri(tail, bot, lw);
    tri(tail, rw, bot);
    glEnd();

    if (wireframe_ghost) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        return;
    }

    glDisable(GL_LIGHTING);
    if (throttle > 0.02f) {
        float plen = 2.0f + 9.5f * throttle;
        Vec3 gdir = norm3(fx * (-1.0f) + fy * (-gimbal[1]) + fz * (-gimbal[0]));
        Vec3 tip = tail + gdir * plen;
        glBegin(GL_TRIANGLE_FAN);
        glColor4f(0.45f, 0.85f, 1.0f, 0.95f);
        glVertex3f(tip.x, tip.y, tip.z);
        glColor4f(1.0f, 0.55f, 0.15f, 0.85f);
        for (int i = 0; i <= 10; ++i) {
            float a = 2.0f * kPi * i / 10;
            Vec3 ring = tail + (fy * std::cos(a) + fz * std::sin(a)) * (0.65f * throttle + 0.2f);
            glVertex3f(ring.x, ring.y, ring.z);
        }
        glEnd();
    }

    if (rcs_bits != 0) {
        glLineWidth(2.4f);
        glColor4f(0.75f, 0.95f, 1.0f, 0.9f);
        glBegin(GL_LINES);
        for (int b = 0; b < 12; ++b) {
            if (!(rcs_bits & (1u << b))) continue;
            Vec3 dir = (b % 2 == 0) ? fz : (fz * -1.0f);
            if (b >= 6 && b <= 7) dir = (b == 6) ? (fx * -1.0f) : fx;
            if (b >= 8 && b <= 9) dir = (b == 8) ? (fy * -1.0f) : fy;
            Vec3 p0 = p + fx * ((b < 6) ? 1.5f : 0.0f);
            Vec3 p1 = p0 + dir * 2.4f;
            glVertex3f(p0.x, p0.y, p0.z);
            glVertex3f(p1.x, p1.y, p1.z);
        }
        glEnd();
    }
}

void draw_laser_beam(Vec3 a, Vec3 b, Vec3 rgb) {
    glDisable(GL_LIGHTING);
    glLineWidth(5.5f);
    glColor4f(rgb.x, rgb.y, rgb.z, 0.45f);
    glBegin(GL_LINES);
    glVertex3f(a.x, a.y, a.z); glVertex3f(b.x, b.y, b.z);
    glEnd();

    glLineWidth(2.0f);
    glColor4f(1.0f, 1.0f, 1.0f, 0.95f);
    glBegin(GL_LINES);
    glVertex3f(a.x, a.y, a.z); glVertex3f(b.x, b.y, b.z);
    glEnd();
}

void draw_rect_2d(float x, float y, float w, float h, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();
}

void draw_bar_2d(float x, float y, float w, float h, float frac, float r, float g, float b) {
    draw_rect_2d(x, y, w, h, 0.06f, 0.09f, 0.14f, 0.82f);
    float f = std::clamp(frac, 0.0f, 1.0f);
    draw_rect_2d(x + 2, y + 2, (w - 4) * f, h - 4, r, g, b, 0.92f);
    glColor4f(0.45f, 0.60f, 0.78f, 0.55f);
    glLineWidth(1.0f);
    glBegin(GL_LINE_LOOP);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
}

void draw_hud_overlay(int width, int height, const SpaceVizFrame& f) {
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, width, height, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    if (f.enemy_present) {
        // Unpack Blue & Red HP/Heat/Overheat from gates_cleared / gate_total
        float b_hp   = static_cast<float>((f.gates_cleared >> 16u) & 0xFFu) / 100.0f;
        float b_heat = static_cast<float>((f.gates_cleared >> 8u)  & 0xFFu) / 100.0f;
        bool  b_ovh  = (f.gates_cleared & 1u) != 0u;

        float r_hp   = static_cast<float>((f.gate_total >> 16u) & 0xFFu) / 100.0f;
        float r_heat = static_cast<float>((f.gate_total >> 8u)  & 0xFFu) / 100.0f;
        bool  r_ovh  = (f.gate_total & 1u) != 0u;

        // Top-left: Blue Fighter Panel
        draw_rect_2d(16, 16, 240, 68, 0.03f, 0.06f, 0.11f, 0.72f);
        draw_bar_2d(24, 24, 224, 18, b_hp, 0.20f, 0.85f, 1.0f);
        draw_bar_2d(24, 48, 224, 12, b_heat, b_ovh ? 1.0f : 1.0f, b_ovh ? 0.15f : 0.65f, 0.15f);
        int b_kills = std::min(12, static_cast<int>(f.score));
        for (int k = 0; k < b_kills; ++k) {
            draw_rect_2d(24.0f + k * 16.0f, 66.0f, 11.0f, 10.0f, 0.25f, 0.92f, 1.0f, 0.95f);
        }

        // Top-right: Red Fighter Panel
        float rx = static_cast<float>(width) - 256.0f;
        draw_rect_2d(rx, 16, 240, 68, 0.11f, 0.04f, 0.05f, 0.72f);
        draw_bar_2d(rx + 8, 24, 224, 18, r_hp, 0.96f, 0.30f, 0.28f);
        draw_bar_2d(rx + 8, 48, 224, 12, r_heat, 1.0f, r_ovh ? 0.15f : 0.60f, 0.15f);
        int r_kills = std::min(12, static_cast<int>(f.enemy_score));
        for (int k = 0; k < r_kills; ++k) {
            draw_rect_2d(rx + 220.0f - k * 16.0f, 66.0f, 11.0f, 10.0f, 1.0f, 0.38f, 0.30f, 0.95f);
        }
    } else {
        // Solo Orbital Acrobatics Telemetry Panel (Bottom-left)
        float by = static_cast<float>(height) - 108.0f;
        draw_rect_2d(16, by, 236, 92, 0.03f, 0.05f, 0.10f, 0.72f);
        float fuel_frac = f.fuel_kg / 80.0f;
        draw_bar_2d(24, by + 10, 220, 14, fuel_frac, fuel_frac < 0.25f ? 1.0f : 0.22f, 0.85f, 0.95f);
        draw_bar_2d(24, by + 30, 220, 12, f.throttle_act, 1.0f, 0.62f, 0.18f);

        // 3-Axis Reaction Wheel Saturation Bars
        float wx = std::abs(f.wheel_h.x) / 18.0f;
        float wy = std::abs(f.wheel_h.y) / 18.0f;
        float wz = std::abs(f.wheel_h.z) / 18.0f;
        draw_bar_2d(24,  by + 50, 68, 10, wx, wx > 0.8f ? 1.0f : 0.40f, 0.78f, 0.95f);
        draw_bar_2d(100, by + 50, 68, 10, wy, wy > 0.8f ? 1.0f : 0.40f, 0.78f, 0.95f);
        draw_bar_2d(176, by + 50, 68, 10, wz, wz > 0.8f ? 1.0f : 0.40f, 0.78f, 0.95f);

        // Gate progress bar
        float gfrac = (f.gate_total > 0) ? static_cast<float>(f.gates_cleared % f.gate_total) / f.gate_total : 0.0f;
        draw_bar_2d(24, by + 68, 220, 12, gfrac, 0.25f, 0.92f, 0.50f);

        if (f.rcs_fault_mask != 0) {
            float pulse = 0.5f + 0.5f * std::sin(f.sim_time_s * 12.0f);
            draw_rect_2d(262, by + 10, 18, 70, 1.0f, 0.15f, 0.15f, 0.4f + 0.55f * pulse);
        }
    }

    glEnable(GL_DEPTH_TEST);
}

} // namespace

struct OpenGLSpaceViz {
    static constexpr const char* kName = "opengl_space_viz";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("viz_sink", SPACE_VIZ_V1_CONTRACT_REF),
            ccc::uses("ctrl_out", SPACE_CTRL_V1_CONTRACT_REF)
        );
    }

    ISpaceCtrlSinkClient ctrl_out{};
    SDL_Window* window = nullptr;
    SDL_GLContext gl_ctx = nullptr;
    int width = 1280;
    int height = 720;

    SpaceVizFrame latest_frame{};
    GhostVizBatch latest_ghosts{};
    bool has_frame = false;
    bool has_ghosts = false;
    std::vector<Vec3> trail_blue;
    std::vector<Vec3> trail_red;

    // Camera modes: 0 = Smart Tactical (Chase in solo, Dual-Ship Framing in 1v1), 1 = Close Chase, 2 = Arena Orbit
    int   cam_mode = 0;
    float cam_yaw = 0.65f;
    float cam_pitch = 0.42f;
    float cam_dist = 92.0f;
    Vec3  smooth_target{0, 0, 0};
    float smooth_dist = 92.0f;
    bool  dragging = false;
    int   last_mx = 0, last_my = 0;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        width  = static_cast<int>(cfg.i64("width", 1280));
        height = static_cast<int>(cfg.i64("height", 720));
        ctrl_out = ctx.use<ISpaceCtrlSinkClient>("ctrl_out");
        return ctx.provide<ISpaceVizSink>("viz_sink", this);
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            ctx.error(SDL_GetError());
            return false;
        }
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
        window = SDL_CreateWindow("ccc Orbital Acrobatics & 1v1 Dogfight — 2048-Env GPU RL",
                                  SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                  width, height, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE);
        if (!window) {
            ctx.error(SDL_GetError());
            return false;
        }
        gl_ctx = SDL_GL_CreateContext(window);
        SDL_GL_SetSwapInterval(1);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (gl_ctx) SDL_GL_DeleteContext(gl_ctx);
        if (window) SDL_DestroyWindow(window);
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
    }

    bool on_frame(const SpaceVizFrame& frame) {
        latest_frame = frame;
        has_frame = true;

        Vec3 pb{frame.ship_pos.x, frame.ship_pos.y, frame.ship_pos.z};
        if (!trail_blue.empty() && len3(pb - trail_blue.back()) > 35.0f) trail_blue.clear();
        if (trail_blue.empty() || len3(pb - trail_blue.back()) > 1.2f) {
            trail_blue.push_back(pb);
            if (trail_blue.size() > 260) trail_blue.erase(trail_blue.begin());
        }

        if (frame.enemy_present) {
            Vec3 pr{frame.enemy_pos.x, frame.enemy_pos.y, frame.enemy_pos.z};
            if (!trail_red.empty() && len3(pr - trail_red.back()) > 35.0f) trail_red.clear();
            if (trail_red.empty() || len3(pr - trail_red.back()) > 1.2f) {
                trail_red.push_back(pr);
                if (trail_red.size() > 260) trail_red.erase(trail_red.begin());
            }
        }
        return true;
    }

    bool on_ghosts(const GhostVizBatch& ghosts) {
        latest_ghosts = ghosts;
        has_ghosts = true;
        return true;
    }

    void send_ctrl(uint32_t kind, uint32_t arg_u32 = 0) {
        if (!ctrl_out.valid()) return;
        SpaceCtrlCmd cmd{};
        cmd.stamp = latest_frame.stamp;
        cmd.kind = kind;
        cmd.arg_u32 = arg_u32;
        ctrl_out.on_ctrl(cmd);
    }

    bool tick(ccc::Context&) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) return false;
            if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_RESIZED) {
                width = ev.window.data1;
                height = ev.window.data2;
            }
            if (ev.type == SDL_MOUSEBUTTONDOWN && ev.button.button == SDL_BUTTON_LEFT) {
                dragging = true;
                last_mx = ev.button.x;
                last_my = ev.button.y;
            }
            if (ev.type == SDL_MOUSEBUTTONUP && ev.button.button == SDL_BUTTON_LEFT) {
                dragging = false;
            }
            if (ev.type == SDL_MOUSEMOTION && dragging) {
                cam_yaw   -= (ev.motion.x - last_mx) * 0.008f;
                cam_pitch  = std::clamp(cam_pitch + (ev.motion.y - last_my) * 0.008f, -1.4f, 1.4f);
                last_mx = ev.motion.x;
                last_my = ev.motion.y;
            }
            if (ev.type == SDL_MOUSEWHEEL) {
                cam_dist = std::clamp(cam_dist * (ev.wheel.y > 0 ? 0.9f : 1.1f), 18.0f, 380.0f);
            }
            if (ev.type == SDL_KEYDOWN) {
                switch (ev.key.keysym.sym) {
                    case SDLK_c: cam_mode = (cam_mode + 1) % 3; break;
                    case SDLK_b: send_ctrl(1u); break;
                    case SDLK_f: send_ctrl(3u, 0x05u); break;
                    case SDLK_x: trail_blue.clear(); trail_red.clear(); send_ctrl(4u); break;
                    case SDLK_s: send_ctrl(5u); break;
                    case SDLK_t: send_ctrl(6u); break;
                    case SDLK_ESCAPE: return false;
                    default: break;
                }
            }
        }

        glViewport(0, 0, width, height);
        glClearColor(0.012f, 0.018f, 0.038f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        set_perspective(55.0f, static_cast<float>(width) / std::max(1, height), 0.5f, 1600.0f);

        glMatrixMode(GL_MODELVIEW);
        Vec3 desired_target{0, 0, 0};
        float desired_dist = cam_dist;
        if (has_frame) {
            Vec3 pb{latest_frame.ship_pos.x, latest_frame.ship_pos.y, latest_frame.ship_pos.z};
            if (cam_mode == 0 && latest_frame.enemy_present) {
                Vec3 pr{latest_frame.enemy_pos.x, latest_frame.enemy_pos.y, latest_frame.enemy_pos.z};
                desired_target = (pb + pr) * 0.5f;
                desired_dist = std::clamp(len3(pr - pb) * 1.15f + 45.0f, 65.0f, 260.0f);
            } else if (cam_mode <= 1) {
                desired_target = pb;
                desired_dist = (cam_mode == 1) ? std::min(cam_dist, 55.0f) : cam_dist;
            }
        }
        smooth_target = smooth_target + (desired_target - smooth_target) * 0.14f;
        smooth_dist   = smooth_dist + (desired_dist - smooth_dist) * 0.10f;

        Vec3 eye{
            smooth_target.x + smooth_dist * std::cos(cam_pitch) * std::cos(cam_yaw),
            smooth_target.y + smooth_dist * std::cos(cam_pitch) * std::sin(cam_yaw),
            smooth_target.z + smooth_dist * std::sin(cam_pitch)
        };
        set_look_at(eye, smooth_target, {0, 0, 1});

        draw_starfield();

        const float light_pos[4] = {120.0f, -80.0f, 160.0f, 1.0f};
        const float amb[4] = {0.25f, 0.28f, 0.35f, 1.0f};
        const float diff[4] = {0.95f, 0.92f, 0.88f, 1.0f};
        glEnable(GL_LIGHT0);
        glLightfv(GL_LIGHT0, GL_POSITION, light_pos);
        glLightfv(GL_LIGHT0, GL_AMBIENT, amb);
        glLightfv(GL_LIGHT0, GL_DIFFUSE, diff);
        glEnable(GL_COLOR_MATERIAL);

        if (has_frame) {
            char title[224];
            if (latest_frame.enemy_present) {
                uint32_t bhp = (latest_frame.gates_cleared >> 16u) & 0xFFu;
                uint32_t rhp = (latest_frame.gate_total >> 16u) & 0xFFu;
                std::snprintf(title, sizeof(title),
                              "ccc 1v1 Space Dogfight | t=%.1fs | Blue HP=%u Kills=%.0f vs Red HP=%u Kills=%.0f | Envs %u | [C]am [B]KillCam [S]Ace/League [T]Train [X]Reset",
                              latest_frame.sim_time_s, bhp, latest_frame.score, rhp, latest_frame.enemy_score, latest_frame.active_envs);
            } else {
                std::snprintf(title, sizeof(title),
                              "ccc Orbital Acrobatics | t=%.1fs | Gates %u/%u | Score %.0f | Fuel %.1fkg | Envs %u (%.2fms) | [C]am [B]Branch [F]Fault [T]Train [X]Reset",
                              latest_frame.sim_time_s, latest_frame.gates_cleared, latest_frame.gate_total,
                              latest_frame.score, latest_frame.fuel_kg, latest_frame.active_envs, latest_frame.rl_step_ms);
            }
            SDL_SetWindowTitle(window, title);

            draw_gravity_grid(latest_frame);

            glEnable(GL_LIGHTING);
            for (uint32_t i = 0; i < latest_frame.body_count && i < 8; ++i) {
                const auto& b = latest_frame.bodies[i];
                if (b.kind == 1) glColor4f(0.45f, 0.55f, 0.85f, 1.0f);
                else             glColor4f(0.62f, 0.54f, 0.46f, 1.0f);
                draw_sphere({b.pos.x, b.pos.y, b.pos.z}, b.radius);
            }

            glDisable(GL_LIGHTING);
            if (latest_frame.gate_count > 1) {
                glColor4f(0.25f, 0.35f, 0.55f, 0.25f);
                glLineWidth(1.2f);
                glBegin(GL_LINE_LOOP);
                for (uint32_t i = 0; i < latest_frame.gate_count && i < 16; ++i) {
                    const auto& g = latest_frame.gates[i];
                    glVertex3f(g.pos.x, g.pos.y, g.pos.z);
                }
                glEnd();
            }
            for (uint32_t i = 0; i < latest_frame.gate_count && i < 16; ++i) {
                draw_ring_gate(latest_frame.gates[i], latest_frame.sim_time_s);
            }

            // Blue trail
            if (trail_blue.size() > 1) {
                glLineWidth(2.2f);
                glBegin(GL_LINE_STRIP);
                for (size_t i = 0; i < trail_blue.size(); ++i) {
                    float t = static_cast<float>(i) / trail_blue.size();
                    glColor4f(0.2f, 0.85f, 1.0f, 0.08f + 0.72f * t);
                    glVertex3f(trail_blue[i].x, trail_blue[i].y, trail_blue[i].z);
                }
                glEnd();
            }

            // Red trail (1v1 mode)
            if (latest_frame.enemy_present && trail_red.size() > 1) {
                glLineWidth(2.2f);
                glBegin(GL_LINE_STRIP);
                for (size_t i = 0; i < trail_red.size(); ++i) {
                    float t = static_cast<float>(i) / trail_red.size();
                    glColor4f(1.0f, 0.32f, 0.28f, 0.08f + 0.72f * t);
                    glVertex3f(trail_red[i].x, trail_red[i].y, trail_red[i].z);
                }
                glEnd();
            }

            // Bullet-Time / Kill-Cam Ghost Multiverse ribbons + wireframe ghost ships
            if (has_ghosts && latest_ghosts.count > 0) {
                const float zero_g[2] = {0.0f, 0.0f};
                for (uint32_t r = 0; r < latest_ghosts.count && r < 64; ++r) {
                    const auto& rib = latest_ghosts.ribbons[r];
                    glDisable(GL_LIGHTING);
                    glLineWidth(rib.is_winner ? 3.2f : 1.1f);
                    if (rib.is_winner) glColor4f(1.0f, 0.88f, 0.15f, 0.95f);
                    else               glColor4f(0.58f, 0.35f, 1.0f, 0.25f);
                    glBegin(GL_LINE_STRIP);
                    for (int k = 0; k < 24; ++k) {
                        glVertex3f(rib.pts[k].x, rib.pts[k].y, rib.pts[k].z);
                    }
                    glEnd();

                    if (rib.is_winner || (r % 8 == 0)) {
                        Vec3 tip{rib.pts[23].x, rib.pts[23].y, rib.pts[23].z};
                        Vec3 prev{rib.pts[21].x, rib.pts[21].y, rib.pts[21].z};
                        Vec3 dir = norm3(tip - prev);
                        // Approximate ghost orientation along trajectory
                        CccQuatf gq = latest_frame.ship_quat;
                        (void)dir;
                        draw_spacecraft_pose(tip, gq, 0.0f, zero_g, 0u,
                                             rib.is_winner ? Vec3{1.0f, 0.88f, 0.2f} : Vec3{0.65f, 0.45f, 1.0f},
                                             rib.is_winner ? 0.85f : 0.30f, true);
                    }
                }
            }

            // Blue Hero Spacecraft
            draw_spacecraft_pose(
                {latest_frame.ship_pos.x, latest_frame.ship_pos.y, latest_frame.ship_pos.z},
                latest_frame.ship_quat, latest_frame.throttle_act, latest_frame.gimbal, latest_frame.rcs_bits,
                {0.75f, 0.88f, 1.0f}, 1.0f, false
            );

            // Red Enemy Spacecraft & Pulse Lasers
            if (latest_frame.enemy_present) {
                const float zero_g[2] = {0.0f, 0.0f};
                Vec3 pb{latest_frame.ship_pos.x, latest_frame.ship_pos.y, latest_frame.ship_pos.z};
                Vec3 pr{latest_frame.enemy_pos.x, latest_frame.enemy_pos.y, latest_frame.enemy_pos.z};
                draw_spacecraft_pose(pr, latest_frame.enemy_quat, latest_frame.enemy_throttle,
                                     zero_g, 0u, {0.98f, 0.34f, 0.30f}, 1.0f, false);

                if (latest_frame.blue_laser) {
                    Vec3 bn = q_rot(latest_frame.ship_quat, {1, 0, 0});
                    Vec3 end_pt = pb + bn * std::min(145.0f, len3(pr - pb));
                    draw_laser_beam(pb + bn * 3.5f, end_pt, {0.20f, 0.92f, 1.0f});
                }
                if (latest_frame.red_laser) {
                    Vec3 rn = q_rot(latest_frame.enemy_quat, {1, 0, 0});
                    Vec3 end_pt = pr + rn * std::min(145.0f, len3(pb - pr));
                    draw_laser_beam(pr + rn * 3.5f, end_pt, {1.0f, 0.25f, 0.25f});
                }
            }

            draw_hud_overlay(width, height, latest_frame);
        }

        SDL_GL_SwapWindow(window);
        return true;
    }
};

CCC_REGISTER_PLUGIN(OpenGLSpaceViz)
