#include "ccc/plugin_cpp.hpp"
#include "sim_telemetry.h"

#include <GL/gl.h>
#include <SDL.h>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace sim_telemetry::v1;

namespace {

constexpr float kPi = 3.14159265358979323846f;

void set_perspective(float fov_deg, float aspect, float znear, float zfar) {
    float f = 1.0f / std::tan(fov_deg * 0.5f * kPi / 180.0f);
    float m[16] = {
        f / aspect, 0, 0, 0,
        0, f, 0, 0,
        0, 0, (zfar + znear) / (znear - zfar), -1.0f,
        0, 0, (2.0f * zfar * znear) / (znear - zfar), 0,
    };
    glLoadMatrixf(m);
}

void set_look_at(float ex, float ey, float ez,
                 float cx, float cy, float cz,
                 float ux, float uy, float uz) {
    float fx = cx - ex, fy = cy - ey, fz = cz - ez;
    float fl = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (fl > 1e-6f) { fx /= fl; fy /= fl; fz /= fl; }

    float sx = fy * uz - fz * uy;
    float sy = fz * ux - fx * uz;
    float sz = fx * uy - fy * ux;
    float sl = std::sqrt(sx * sx + sy * sy + sz * sz);
    if (sl > 1e-6f) { sx /= sl; sy /= sl; sz /= sl; }

    float rx = sy * fz - sz * fy;
    float ry = sz * fx - sx * fz;
    float rz = sx * fy - sy * fx;

    float m[16] = {
        sx, rx, -fx, 0.0f,
        sy, ry, -fy, 0.0f,
        sz, rz, -fz, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    };
    glMultMatrixf(m);
    glTranslatef(-ex, -ey, -ez);
}

void mult_quat_matrix(const CccQuatf& q) {
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    float m[16] = {
        1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz),        2.0f * (xz - wy),        0.0f,
        2.0f * (xy - wz),        1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx),        0.0f,
        2.0f * (xz + wy),        2.0f * (yz - wx),        1.0f - 2.0f * (xx + yy), 0.0f,
        0.0f,                    0.0f,                    0.0f,                    1.0f,
    };
    glMultMatrixf(m);
}

void draw_box(float hx, float hy, float hz) {
    glBegin(GL_QUADS);
    // +Z (top)
    glColor3f(0.25f, 0.75f, 0.95f);
    glVertex3f(-hx, -hy, hz); glVertex3f(hx, -hy, hz); glVertex3f(hx, hy, hz); glVertex3f(-hx, hy, hz);
    // -Z (bottom)
    glColor3f(0.15f, 0.35f, 0.55f);
    glVertex3f(-hx, -hy, -hz); glVertex3f(-hx, hy, -hz); glVertex3f(hx, hy, -hz); glVertex3f(hx, -hy, -hz);
    // +X (front nose - bright orange)
    glColor3f(0.98f, 0.52f, 0.18f);
    glVertex3f(hx, -hy, -hz); glVertex3f(hx, hy, -hz); glVertex3f(hx, hy, hz); glVertex3f(hx, -hy, hz);
    // -X (back)
    glColor3f(0.20f, 0.45f, 0.65f);
    glVertex3f(-hx, -hy, -hz); glVertex3f(-hx, -hy, hz); glVertex3f(-hx, hy, hz); glVertex3f(-hx, hy, -hz);
    // +Y (left)
    glColor3f(0.20f, 0.60f, 0.80f);
    glVertex3f(-hx, hy, -hz); glVertex3f(-hx, hy, hz); glVertex3f(hx, hy, hz); glVertex3f(hx, hy, -hz);
    // -Y (right)
    glColor3f(0.20f, 0.60f, 0.80f);
    glVertex3f(-hx, -hy, -hz); glVertex3f(hx, -hy, -hz); glVertex3f(hx, -hy, hz); glVertex3f(-hx, -hy, hz);
    glEnd();
}

void draw_axes(float len) {
    glLineWidth(2.5f);
    glBegin(GL_LINES);
    glColor3f(1.0f, 0.25f, 0.25f); glVertex3f(0, 0, 0); glVertex3f(len, 0, 0); // X red
    glColor3f(0.25f, 1.0f, 0.35f); glVertex3f(0, 0, 0); glVertex3f(0, len, 0); // Y green
    glColor3f(0.30f, 0.55f, 1.0f); glVertex3f(0, 0, 0); glVertex3f(0, 0, len); // Z blue
    glEnd();
}

void draw_ground_grid(int half_extent, float step) {
    glLineWidth(1.0f);
    glColor3f(0.22f, 0.25f, 0.30f);
    glBegin(GL_LINES);
    float lim = half_extent * step;
    for (int i = -half_extent; i <= half_extent; ++i) {
        float c = i * step;
        glVertex3f(c, -lim, 0.0f); glVertex3f(c, lim, 0.0f);
        glVertex3f(-lim, c, 0.0f); glVertex3f(lim, c, 0.0f);
    }
    glEnd();
}

} // namespace

// OpenGL 3D Visualizer Plugin implementing `SimTelemetry::ISimTelemetrySink`.
// Drop-in replacement for `telemetry_sink.so` on a non-RT visualization thread!
struct OpenGl6DofViz {
    static constexpr const char* kName = "opengl_6dof_viz";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE; // GPU/Display capability

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("sink_api", SIM_TELEMETRY_V1_CONTRACT_REF));
    }

    int width = 900;
    int height = 640;
    bool headless = false;
    bool follow_camera = true;

    bool gl_attempted = false;
    bool gl_ready = false;
    bool window_closed = false;
    SDL_Window* window = nullptr;
    SDL_GLContext gl_ctx = nullptr;

    float cam_yaw = -0.8f;
    float cam_pitch = 0.45f;
    float cam_dist = 8.0f;
    bool dragging = false;

    StateFrame latest{};
    bool has_state = false;
    bool rewound = false;
    uint32_t frames_received = 0;
    uint32_t frames_rendered = 0;
    std::vector<CccVec3f> trail;
    std::vector<CccVec3f> rewind_trail;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        width = static_cast<int>(cfg.i64("width", 900));
        height = static_cast<int>(cfg.i64("height", 640));
        headless = cfg.flag("headless", false);
        follow_camera = cfg.flag("follow_camera", true);
        latest.quat = { 1.0f, 0.0f, 0.0f, 0.0f };
        trail.reserve(512);
        rewind_trail.reserve(512);
        return ctx.provide<ISimTelemetrySink>("sink_api", this);
    }

    bool on_state(StateFrame f) {
        if (has_state && f.step_idx < latest.step_idx) {
            rewound = true;
            rewind_trail.clear();
        }
        latest = f;
        has_state = true;
        ++frames_received;
        if (rewound) {
            if (rewind_trail.size() >= 512) rewind_trail.erase(rewind_trail.begin());
            rewind_trail.push_back(f.pos);
        } else {
            if (trail.size() >= 512) trail.erase(trail.begin());
            trail.push_back(f.pos);
        }
        return true;
    }

    void ensure_gl_init(ccc::Context& ctx) {
        if (gl_attempted || headless) return;
        gl_attempted = true;

        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            ctx.warn("SDL_Init(VIDEO) failed; falling back to headless mode");
            headless = true;
            return;
        }
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
        window = SDL_CreateWindow("ccc 6-DOF Visualizer (Drag=Orbit, Scroll=Zoom, R=Reset)",
                                  SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                  width, height,
                                  SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_SHOWN);
        if (!window) {
            ctx.warn("SDL_CreateWindow failed; falling back to headless mode");
            SDL_Quit();
            headless = true;
            return;
        }
        gl_ctx = SDL_GL_CreateContext(window);
        if (!gl_ctx) {
            ctx.warn("SDL_GL_CreateContext failed; falling back to headless mode");
            SDL_DestroyWindow(window);
            window = nullptr;
            SDL_Quit();
            headless = true;
            return;
        }
        SDL_GL_SetSwapInterval(0); // Do not block ccc's periodic thread loop
        glEnable(GL_DEPTH_TEST);
        glClearColor(0.08f, 0.10f, 0.14f, 1.0f);
        gl_ready = true;
        ctx.info("OpenGL 6-DOF visualizer window opened");
    }

    void tick(ccc::Context& ctx) {
        ensure_gl_init(ctx);
        if (!gl_ready || window_closed) return;

        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) {
                window_closed = true;
            } else if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
                width = ev.window.data1;
                height = ev.window.data2;
            } else if (ev.type == SDL_MOUSEBUTTONDOWN && ev.button.button == SDL_BUTTON_LEFT) {
                dragging = true;
            } else if (ev.type == SDL_MOUSEBUTTONUP && ev.button.button == SDL_BUTTON_LEFT) {
                dragging = false;
            } else if (ev.type == SDL_MOUSEMOTION && dragging) {
                cam_yaw -= ev.motion.xrel * 0.008f;
                cam_pitch += ev.motion.yrel * 0.008f;
                if (cam_pitch > 1.45f) cam_pitch = 1.45f;
                if (cam_pitch < -1.45f) cam_pitch = -1.45f;
            } else if (ev.type == SDL_MOUSEWHEEL) {
                cam_dist *= (ev.wheel.y > 0) ? 0.9f : 1.1f;
                if (cam_dist < 1.5f) cam_dist = 1.5f;
                if (cam_dist > 80.0f) cam_dist = 80.0f;
            } else if (ev.type == SDL_KEYDOWN) {
                if (ev.key.keysym.sym == SDLK_r) {
                    cam_yaw = -0.8f; cam_pitch = 0.45f; cam_dist = 8.0f;
                } else if (ev.key.keysym.sym == SDLK_ESCAPE) {
                    window_closed = true;
                }
            }
        }
        if (window_closed) return;

        if (width < 1) width = 1;
        if (height < 1) height = 1;
        glViewport(0, 0, width, height);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        set_perspective(55.0f, static_cast<float>(width) / static_cast<float>(height), 0.1f, 300.0f);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        float tx = follow_camera ? latest.pos.x : 0.0f;
        float ty = follow_camera ? latest.pos.y : 0.0f;
        float tz = follow_camera ? latest.pos.z : 0.0f;
        float ex = tx + cam_dist * std::cos(cam_pitch) * std::cos(cam_yaw);
        float ey = ty + cam_dist * std::cos(cam_pitch) * std::sin(cam_yaw);
        float ez = tz + cam_dist * std::sin(cam_pitch);
        set_look_at(ex, ey, ez, tx, ty, tz, 0.0f, 0.0f, 1.0f);

        // World ground grid & origin axes
        draw_ground_grid(20, 1.0f);
        draw_axes(2.0f);

        // Original trajectory trail (cyan)
        if (trail.size() >= 2) {
            glLineWidth(2.0f);
            glColor3f(0.20f, 0.92f, 0.85f);
            glBegin(GL_LINE_STRIP);
            for (const auto& p : trail) {
                glVertex3f(p.x, p.y, p.z);
            }
            glEnd();
        }

        // Post-rewind replayed trajectory trail (bright gold, overlapping bit-for-bit!)
        if (rewind_trail.size() >= 2) {
            glLineWidth(3.5f);
            glColor3f(1.0f, 0.82f, 0.15f);
            glBegin(GL_LINE_STRIP);
            for (const auto& p : rewind_trail) {
                glVertex3f(p.x, p.y, p.z);
            }
            glEnd();
        }

        // 6-DOF Rigid Body
        glPushMatrix();
        glTranslatef(latest.pos.x, latest.pos.y, latest.pos.z);
        mult_quat_matrix(latest.quat);
        draw_box(0.45f, 0.30f, 0.12f);

        // Quadrotor-style X arms
        glLineWidth(3.0f);
        glColor3f(0.85f, 0.88f, 0.92f);
        glBegin(GL_LINES);
        glVertex3f(-0.7f, -0.7f, 0.05f); glVertex3f(0.7f,  0.7f, 0.05f);
        glVertex3f(-0.7f,  0.7f, 0.05f); glVertex3f(0.7f, -0.7f, 0.05f);
        glEnd();

        // Body-frame XYZ axes
        draw_axes(1.1f);
        glPopMatrix();

        SDL_GL_SwapWindow(window);
        ++frames_rendered;
    }

    void shutdown(ccc::Context& ctx) {
        if (gl_ctx) {
            SDL_GL_DeleteContext(gl_ctx);
            gl_ctx = nullptr;
        }
        if (window) {
            SDL_DestroyWindow(window);
            window = nullptr;
        }
        if (gl_ready) {
            SDL_Quit();
            gl_ready = false;
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "viz shutdown (rx_states=%u, gl_frames=%u)",
                      frames_received, frames_rendered);
        ctx.info(buf);
    }
};

CCC_REGISTER_PLUGIN(OpenGl6DofViz)
