#include "ccc/plugin_cpp.hpp"
#include "arm_viz.h"
#include "rhea_debug.h"

#include <GL/gl.h>
#include <SDL.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace arm_viz_stream::v1;
using namespace rhea_debug::v1;

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float L0 = 0.24f, L1 = 0.36f, L2 = 0.34f, L3 = 0.22f, L4 = 0.10f;

struct Vec3 { float x, y, z; };
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross3(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Vec3 norm3(Vec3 a) {
    float l = std::sqrt(dot3(a, a) + 1e-12f);
    return {a.x / l, a.y / l, a.z / l};
}

struct Mat3 { float m[3][3]; };
inline Mat3 mul3(Mat3 a, Mat3 b) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    return r;
}
inline Vec3 mul3z(Mat3 a, float len) { return {a.m[0][2] * len, a.m[1][2] * len, a.m[2][2] * len}; }
inline Mat3 rot_z(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}
inline Mat3 rot_y(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
}

void compute_arm_pts(CccVec3f base, float yaw, const float q[7], Vec3 pts[6]) {
    pts[0] = {base.x, base.y, base.z};
    Vec3 p = {base.x, base.y, base.z + L0};
    pts[1] = p;
    Mat3 R = mul3(rot_z(yaw + q[0]), rot_y(q[1]));
    p = p + mul3z(R, L1); pts[2] = p;
    R = mul3(R, mul3(rot_z(q[2]), rot_y(q[3])));
    p = p + mul3z(R, L2); pts[3] = p;
    R = mul3(R, mul3(rot_z(q[4]), rot_y(q[5])));
    p = p + mul3z(R, L3); pts[4] = p;
    R = mul3(R, rot_z(q[6]));
    p = p + mul3z(R, L4); pts[5] = p;
}

void draw_sphere(Vec3 c, float r, int stacks = 8, int slices = 12) {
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

void draw_capsule(Vec3 a, Vec3 b, float r, int segs = 12) {
    Vec3 d = b - a;
    float len = std::sqrt(dot3(d, d));
    if (len < 1e-5f) {
        draw_sphere(a, r, 6, segs);
        return;
    }
    Vec3 dir = d * (1.0f / len);
    Vec3 up = (std::fabs(dir.z) < 0.9f) ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    Vec3 u = norm3(cross3(up, dir));
    Vec3 v = cross3(dir, u);

    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= segs; ++i) {
        float ang = 2.0f * kPi * static_cast<float>(i) / segs;
        float ca = std::cos(ang), sa = std::sin(ang);
        Vec3 n = u * ca + v * sa;
        Vec3 off = n * r;
        glNormal3f(n.x, n.y, n.z);
        glVertex3f(a.x + off.x, a.y + off.y, a.z + off.z);
        glVertex3f(b.x + off.x, b.y + off.y, b.z + off.z);
    }
    glEnd();
    draw_sphere(a, r, 5, segs);
    draw_sphere(b, r, 5, segs);
}

void get_glyph_5x7(char ch, uint8_t rows[7]) {
    const unsigned char u = static_cast<unsigned char>(std::toupper(static_cast<unsigned char>(ch)));
    auto set = [&](uint8_t r0, uint8_t r1, uint8_t r2, uint8_t r3, uint8_t r4, uint8_t r5, uint8_t r6) {
        rows[0]=r0; rows[1]=r1; rows[2]=r2; rows[3]=r3; rows[4]=r4; rows[5]=r5; rows[6]=r6;
    };
    switch (u) {
        case 'A': set(0x0E,0x11,0x11,0x1F,0x11,0x11,0x11); break;
        case 'B': set(0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E); break;
        case 'C': set(0x0E,0x11,0x10,0x10,0x10,0x11,0x0E); break;
        case 'D': set(0x1C,0x12,0x11,0x11,0x11,0x12,0x1C); break;
        case 'E': set(0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F); break;
        case 'F': set(0x1F,0x10,0x10,0x1E,0x10,0x10,0x10); break;
        case 'G': set(0x0E,0x11,0x10,0x17,0x11,0x11,0x0F); break;
        case 'H': set(0x11,0x11,0x11,0x1F,0x11,0x11,0x11); break;
        case 'I': set(0x0E,0x04,0x04,0x04,0x04,0x04,0x0E); break;
        case 'J': set(0x07,0x02,0x02,0x02,0x12,0x12,0x0C); break;
        case 'K': set(0x11,0x12,0x14,0x18,0x14,0x12,0x11); break;
        case 'L': set(0x10,0x10,0x10,0x10,0x10,0x10,0x1F); break;
        case 'M': set(0x11,0x1B,0x15,0x15,0x11,0x11,0x11); break;
        case 'N': set(0x11,0x19,0x15,0x13,0x11,0x11,0x11); break;
        case 'O': set(0x0E,0x11,0x11,0x11,0x11,0x11,0x0E); break;
        case 'P': set(0x1E,0x11,0x11,0x1E,0x10,0x10,0x10); break;
        case 'Q': set(0x0E,0x11,0x11,0x11,0x15,0x12,0x0D); break;
        case 'R': set(0x1E,0x11,0x11,0x1E,0x14,0x12,0x11); break;
        case 'S': set(0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E); break;
        case 'T': set(0x1F,0x04,0x04,0x04,0x04,0x04,0x04); break;
        case 'U': set(0x11,0x11,0x11,0x11,0x11,0x11,0x0E); break;
        case 'V': set(0x11,0x11,0x11,0x11,0x11,0x0A,0x04); break;
        case 'W': set(0x11,0x11,0x11,0x15,0x15,0x1B,0x11); break;
        case 'X': set(0x11,0x11,0x0A,0x04,0x0A,0x11,0x11); break;
        case 'Y': set(0x11,0x11,0x0A,0x04,0x04,0x04,0x04); break;
        case 'Z': set(0x1F,0x01,0x02,0x04,0x08,0x10,0x1F); break;
        case '0': set(0x0E,0x11,0x13,0x15,0x19,0x11,0x0E); break;
        case '1': set(0x04,0x0C,0x04,0x04,0x04,0x04,0x0E); break;
        case '2': set(0x0E,0x11,0x01,0x06,0x08,0x10,0x1F); break;
        case '3': set(0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E); break;
        case '4': set(0x02,0x06,0x0A,0x12,0x1F,0x02,0x02); break;
        case '5': set(0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E); break;
        case '6': set(0x0E,0x10,0x1E,0x11,0x11,0x11,0x0E); break;
        case '7': set(0x1F,0x01,0x02,0x04,0x08,0x08,0x08); break;
        case '8': set(0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E); break;
        case '9': set(0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C); break;
        case '-': set(0x00,0x00,0x00,0x1F,0x00,0x00,0x00); break;
        case ':': set(0x00,0x04,0x04,0x00,0x04,0x04,0x00); break;
        case '.': set(0x00,0x00,0x00,0x00,0x00,0x0C,0x0C); break;
        case '/': set(0x01,0x02,0x02,0x04,0x08,0x08,0x10); break;
        case '|': set(0x04,0x04,0x04,0x04,0x04,0x04,0x04); break;
        default:  set(0,0,0,0,0,0,0); break;
    }
}

void draw_text_2d(float x, float y, float scale, const char* txt) {
    glBegin(GL_QUADS);
    float cx = x;
    for (const char* p = txt; *p; ++p) {
        uint8_t rows[7];
        get_glyph_5x7(*p, rows);
        for (int r = 0; r < 7; ++r) {
            for (int c = 0; c < 5; ++c) {
                if (rows[r] & (1u << (4 - c))) {
                    float px = cx + c * scale;
                    float py = y + r * scale;
                    glVertex2f(px, py);
                    glVertex2f(px + scale, py);
                    glVertex2f(px + scale, py + scale);
                    glVertex2f(px, py + scale);
                }
            }
        }
        cx += 6.0f * scale;
    }
    glEnd();
}

void set_perspective(float fov_deg, float aspect, float znear, float zfar) {
    float f = 1.0f / std::tan(fov_deg * 0.5f * kPi / 180.0f);
    float m[16] = {};
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (zfar + znear) / (znear - zfar);
    m[11] = -1.0f;
    m[14] = (2.0f * zfar * znear) / (znear - zfar);
    glMultMatrixf(m);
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
    glMultMatrixf(m);
}

} // namespace

struct OpenGlArmViz {
    static constexpr const char* kName = "opengl_arm_viz";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("frame_in", ARM_VIZ_STREAM_V1_CONTRACT_REF),
            ccc::provides("rhea_in", RHEA_DEBUG_V1_CONTRACT_REF)
        );
    }

    int width = 1280;
    int height = 780;
    float cam_yaw = 0.65f;
    float cam_pitch = 0.52f;
    float cam_dist = 4.2f;
    bool dragging = false;
    bool show_ribbons = true;
    bool show_hud = true;

    SDL_Window* win = nullptr;
    SDL_GLContext gl_ctx = nullptr;
    bool gl_ok = false;

    bool has_frame = false;
    ArmVizFrame frame{};
    bool has_ribbons = false;
    RheaVizBatch ribbons{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        width = static_cast<int>(cfg.i64("width", 1280));
        height = static_cast<int>(cfg.i64("height", 780));
        cam_dist = static_cast<float>(cfg.f64("cam_dist", 4.2));
        bool ok = ctx.provide<IArmVizSink>("frame_in", this);
        ok = ok && ctx.provide<IRheaVizSink>("rhea_in", this);
        return ok;
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            ctx.warn("opengl_arm_viz: SDL_Init failed (headless mode)");
            return true;
        }
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
        win = SDL_CreateWindow(
            "ccc Wave32 Vulkan Genetic RHEA - Multi-Arm Manipulation",
            SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
            width, height, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE);
        if (!win) {
            ctx.warn("opengl_arm_viz: SDL_CreateWindow failed (headless mode)");
            return true;
        }
        gl_ctx = SDL_GL_CreateContext(win);
        if (!gl_ctx) {
            SDL_DestroyWindow(win);
            win = nullptr;
            ctx.warn("opengl_arm_viz: SDL_GL_CreateContext failed");
            return true;
        }
        SDL_GL_SetSwapInterval(1);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gl_ok = true;
        ctx.info("opengl_arm_viz: OpenGL 3D window ready");
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (gl_ctx) { SDL_GL_DeleteContext(gl_ctx); gl_ctx = nullptr; }
        if (win) { SDL_DestroyWindow(win); win = nullptr; }
        if (gl_ok) { SDL_QuitSubSystem(SDL_INIT_VIDEO); }
        gl_ok = false;
    }

    bool on_frame(ArmVizFrame f) {
        frame = f;
        has_frame = true;
        return true;
    }

    bool on_ribbons(RheaVizBatch b) {
        ribbons = b;
        has_ribbons = true;
        return true;
    }

    void poll_events() {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
                width = ev.window.data1;
                height = ev.window.data2;
            } else if (ev.type == SDL_MOUSEBUTTONDOWN && ev.button.button == SDL_BUTTON_LEFT) {
                dragging = true;
            } else if (ev.type == SDL_MOUSEBUTTONUP && ev.button.button == SDL_BUTTON_LEFT) {
                dragging = false;
            } else if (ev.type == SDL_MOUSEMOTION && dragging) {
                cam_yaw -= ev.motion.xrel * 0.008f;
                cam_pitch = std::clamp(cam_pitch + ev.motion.yrel * 0.008f, 0.12f, 1.45f);
            } else if (ev.type == SDL_MOUSEWHEEL) {
                cam_dist = std::clamp(cam_dist * (ev.wheel.y > 0 ? 0.9f : 1.11f), 1.4f, 18.0f);
            } else if (ev.type == SDL_KEYDOWN) {
                if (ev.key.keysym.sym == SDLK_g) show_ribbons = !show_ribbons;
                if (ev.key.keysym.sym == SDLK_h) show_hud = !show_hud;
                if (ev.key.keysym.sym == SDLK_r) { cam_yaw = 0.65f; cam_pitch = 0.52f; cam_dist = 4.2f; }
            }
        }
    }

    void tick(ccc::Context&) {
        if (!gl_ok) return;
        poll_events();

        glViewport(0, 0, width, height);
        glClearColor(0.07f, 0.09f, 0.13f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        set_perspective(48.0f, static_cast<float>(width) / std::max(1, height), 0.1f, 60.0f);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        Vec3 eye{
            cam_dist * std::cos(cam_pitch) * std::cos(cam_yaw),
            cam_dist * std::cos(cam_pitch) * std::sin(cam_yaw),
            cam_dist * std::sin(cam_pitch) + 0.35f
        };
        set_look_at(eye, {0.0f, 0.0f, 0.38f}, {0.0f, 0.0f, 1.0f});

        // Subtle studio lighting
        glEnable(GL_LIGHTING);
        glEnable(GL_LIGHT0);
        glEnable(GL_COLOR_MATERIAL);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        float lpos[4] = {3.0f, -2.5f, 5.5f, 1.0f};
        float lamb[4] = {0.32f, 0.34f, 0.38f, 1.0f};
        float ldif[4] = {0.88f, 0.90f, 0.94f, 1.0f};
        glLightfv(GL_LIGHT0, GL_POSITION, lpos);
        glLightfv(GL_LIGHT0, GL_AMBIENT, lamb);
        glLightfv(GL_LIGHT0, GL_DIFFUSE, ldif);

        // Floor grid
        glDisable(GL_LIGHTING);
        glColor4f(0.18f, 0.22f, 0.28f, 0.65f);
        glBegin(GL_LINES);
        for (int i = -6; i <= 6; ++i) {
            float v = static_cast<float>(i) * 0.5f;
            glVertex3f(v, -3.0f, 0.0f); glVertex3f(v, 3.0f, 0.0f);
            glVertex3f(-3.0f, v, 0.0f); glVertex3f(3.0f, v, 0.0f);
        }
        glEnd();
        glEnable(GL_LIGHTING);

        if (has_frame) {
            // Draw workspace obstacles (amber gantry / red static barrier)
            const uint32_t no = std::min<uint32_t>(frame.obstacle_count, 16u);
            for (uint32_t o = 0; o < no; ++o) {
                const auto& ob = frame.obstacles[o];
                if (ob.kind == 1u) glColor4f(0.95f, 0.62f, 0.15f, 0.92f);
                else glColor4f(0.85f, 0.28f, 0.24f, 0.90f);
                draw_capsule({ob.p0.x, ob.p0.y, ob.p0.z}, {ob.p1.x, ob.p1.y, ob.p1.z}, ob.radius, 12);
            }

            // Draw articulated 7-DOF arms + targets
            const uint32_t na = std::min<uint32_t>(frame.agent_count, 64u);
            for (uint32_t i = 0; i < na; ++i) {
                const auto& a = frame.arms[i];
                Vec3 pts[6];
                compute_arm_pts(a.base_pos, a.base_yaw, a.q, pts);

                float hue = std::fmod(static_cast<float>(i) * 0.6180339f, 1.0f);
                float r = 0.45f + 0.45f * std::cos(6.28318f * (hue));
                float g = 0.45f + 0.45f * std::cos(6.28318f * (hue + 0.33f));
                float b = 0.45f + 0.45f * std::cos(6.28318f * (hue + 0.66f));
                if (a.in_fallback) { r = 1.0f; g = 0.2f; b = 0.2f; }

                // Pedestal
                glColor4f(0.28f, 0.31f, 0.36f, 1.0f);
                draw_capsule(pts[0], pts[1], 0.055f, 10);

                // Articulated links
                glColor4f(r, g, b, 1.0f);
                draw_capsule(pts[1], pts[2], 0.048f, 10);
                glColor4f(r * 0.85f + 0.15f, g * 0.85f + 0.15f, b * 0.85f + 0.15f, 1.0f);
                draw_capsule(pts[2], pts[3], 0.042f, 10);
                glColor4f(r, g, b, 1.0f);
                draw_capsule(pts[3], pts[4], 0.036f, 8);
                glColor4f(0.95f, 0.95f, 0.98f, 1.0f);
                draw_capsule(pts[4], pts[5], 0.028f, 8);

                // Target sphere
                glColor4f(0.25f, 0.95f, 0.55f, 0.85f);
                draw_sphere({a.target_pos.x, a.target_pos.y, a.target_pos.z}, 0.042f, 6, 8);
            }
        }

        // Draw live RHEA elite + ghost trajectory ribbons
        if (show_ribbons && has_ribbons) {
            glDisable(GL_LIGHTING);
            const uint32_t nr = std::min<uint32_t>(ribbons.count, 32u);
            for (uint32_t i = 0; i < nr; ++i) {
                const auto& rb = ribbons.ribbons[i];
                if (rb.is_elite) {
                    glLineWidth(2.4f);
                    glColor4f(0.18f, 0.92f, 1.0f, 0.85f);
                } else {
                    glLineWidth(1.2f);
                    glColor4f(0.95f, 0.35f, 0.85f, 0.32f);
                }
                glBegin(GL_LINE_STRIP);
                for (int t = 0; t < 16; ++t) {
                    glVertex3f(rb.ee_pts[t].x, rb.ee_pts[t].y, rb.ee_pts[t].z);
                }
                glEnd();
            }
            glLineWidth(1.0f);
        }

        // 2D HUD Overlay
        if (show_hud && has_frame) {
            glDisable(GL_LIGHTING);
            glDisable(GL_DEPTH_TEST);
            glMatrixMode(GL_PROJECTION);
            glLoadIdentity();
            glOrtho(0, width, height, 0, -1, 1);
            glMatrixMode(GL_MODELVIEW);
            glLoadIdentity();

            glColor4f(0.05f, 0.07f, 0.11f, 0.78f);
            glBegin(GL_QUADS);
            glVertex2f(14, 14); glVertex2f(540, 14);
            glVertex2f(540, 118); glVertex2f(14, 118);
            glEnd();

            char line1[128], line2[128], line3[128], line4[128];
            std::snprintf(line1, sizeof(line1),
                "PLANNER: %s | ARMS: %u | STEP: %u",
                frame.planner_mode == 0 ? "WAVE32 GENETIC RHEA" : "IK-APF BASELINE",
                frame.agent_count, frame.step_idx);
            std::snprintf(line2, sizeof(line2),
                "GPU: %.2f MS | ROLLOUTS: %.2f M/S",
                frame.gpu_dispatch_ms, frame.rollouts_per_sec / 1e6f);
            std::snprintf(line3, sizeof(line3),
                "MIN CLR: %.3f M | COLS: %u | GOALS: %u/%u | WD: %u",
                frame.min_clearance_m, frame.collision_count, frame.arms_at_goal,
                frame.agent_count, frame.watchdog_trips);
            std::snprintf(line4, sizeof(line4),
                "DRAG: ORBIT | SCROLL: ZOOM | G: RIBBONS | H: HUD | R: RESET");

            glColor4f(0.25f, 0.95f, 1.0f, 1.0f);
            draw_text_2d(24, 24, 2.0f, line1);
            glColor4f(0.92f, 0.95f, 0.98f, 1.0f);
            draw_text_2d(24, 48, 1.8f, line2);
            glColor4f(0.35f, 0.95f, 0.60f, 1.0f);
            draw_text_2d(24, 72, 1.8f, line3);
            glColor4f(0.68f, 0.74f, 0.82f, 1.0f);
            draw_text_2d(24, 96, 1.5f, line4);

            glEnable(GL_DEPTH_TEST);
        }

        SDL_GL_SwapWindow(win);
    }
};

CCC_REGISTER_PLUGIN(OpenGlArmViz)
