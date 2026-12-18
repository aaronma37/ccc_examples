#include "ccc/plugin_cpp.hpp"
#include "sim_control.h"
#include "viz_stream.h"

#include <GL/gl.h>
#include <SDL.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

using namespace viz_stream::v1;
using namespace sim_control::v1;

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr uint32_t kMaxAgents = 8;
constexpr size_t kMaxTrailPts = 90;
constexpr size_t kMaxHistoryFrames = 1000; // ~40s at 25 Hz

constexpr uint32_t kVizBeginFrame = 0;
constexpr uint32_t kVizEntity     = 1;
constexpr uint32_t kVizRay        = 2;
constexpr uint32_t kVizSegment    = 3;
constexpr uint32_t kVizEndFrame   = 4;

struct Color4f { float r, g, b, a; };

Color4f unpack_rgba(uint32_t c) {
    return {
        ((c >> 24) & 0xFFu) / 255.0f,
        ((c >> 16) & 0xFFu) / 255.0f,
        ((c >>  8) & 0xFFu) / 255.0f,
        ((c >>  0) & 0xFFu) / 255.0f
    };
}

// Crisp zero-dependency 5x7 HUD bitmap font (uppercase + digits + punctuation)
void get_glyph_5x7(char ch, uint8_t rows[7]) {
    const unsigned char u = static_cast<unsigned char>(std::toupper(static_cast<unsigned char>(ch)));
    static const uint8_t kBlank[7] = {0,0,0,0,0,0,0};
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
        case '[': set(0x0E,0x08,0x08,0x08,0x08,0x08,0x0E); break;
        case ']': set(0x0E,0x02,0x02,0x02,0x02,0x02,0x0E); break;
        case '-': set(0x00,0x00,0x00,0x1F,0x00,0x00,0x00); break;
        case '+': set(0x00,0x04,0x04,0x1F,0x04,0x04,0x00); break;
        case ':': set(0x00,0x04,0x04,0x00,0x04,0x04,0x00); break;
        case '.': set(0x00,0x00,0x00,0x00,0x00,0x0C,0x0C); break;
        case '/': set(0x01,0x02,0x02,0x04,0x08,0x08,0x10); break;
        case '=': set(0x00,0x00,0x1F,0x00,0x1F,0x00,0x00); break;
        case '#': set(0x0A,0x0A,0x1F,0x0A,0x1F,0x0A,0x0A); break;
        case '<': set(0x02,0x04,0x08,0x10,0x08,0x04,0x02); break;
        case '>': set(0x08,0x04,0x02,0x01,0x02,0x04,0x08); break;
        case '|': set(0x04,0x04,0x04,0x04,0x04,0x04,0x04); break;
        case '(': set(0x02,0x04,0x08,0x08,0x08,0x04,0x02); break;
        case ')': set(0x08,0x04,0x02,0x02,0x02,0x04,0x08); break;
        default:  std::memcpy(rows, kBlank, 7); break;
    }
}

void draw_hud_rect(float x, float y, float w, float h, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();
}

void draw_hud_border(float x, float y, float w, float h, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_LINE_LOOP);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();
}

void draw_hud_text(float x, float y, float scale, const char* text, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    float cx = x;
    for (const char* p = text; *p; ++p) {
        uint8_t rows[7];
        get_glyph_5x7(*p, rows);
        for (int row = 0; row < 7; ++row) {
            uint8_t bits = rows[row];
            for (int col = 0; col < 5; ++col) {
                if (bits & (1u << (4 - col))) {
                    float px = cx + col * scale;
                    float py = y + row * scale;
                    glVertex2f(px,         py);
                    glVertex2f(px + scale, py);
                    glVertex2f(px + scale, py + scale);
                    glVertex2f(px,         py + scale);
                }
            }
        }
        cx += 6.0f * scale;
    }
    glEnd();
}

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
    float fl = std::sqrt(fx*fx + fy*fy + fz*fz);
    if (fl > 1e-6f) { fx /= fl; fy /= fl; fz /= fl; }

    float sx = fy * uz - fz * uy;
    float sy = fz * ux - fx * uz;
    float sz = fx * uy - fy * ux;
    float sl = std::sqrt(sx*sx + sy*sy + sz*sz);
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

void draw_lit_box(float hx, float hy, float hz) {
    glBegin(GL_QUADS);
    glNormal3f( 0,  0,  1);
    glVertex3f(-hx, -hy,  hz); glVertex3f( hx, -hy,  hz); glVertex3f( hx,  hy,  hz); glVertex3f(-hx,  hy,  hz);
    glNormal3f( 0,  0, -1);
    glVertex3f(-hx, -hy, -hz); glVertex3f(-hx,  hy, -hz); glVertex3f( hx,  hy, -hz); glVertex3f( hx, -hy, -hz);
    glNormal3f( 1,  0,  0);
    glVertex3f( hx, -hy, -hz); glVertex3f( hx,  hy, -hz); glVertex3f( hx,  hy,  hz); glVertex3f( hx, -hy,  hz);
    glNormal3f(-1,  0,  0);
    glVertex3f(-hx, -hy, -hz); glVertex3f(-hx, -hy,  hz); glVertex3f(-hx,  hy,  hz); glVertex3f(-hx,  hy, -hz);
    glNormal3f( 0,  1,  0);
    glVertex3f(-hx,  hy, -hz); glVertex3f(-hx,  hy,  hz); glVertex3f( hx,  hy,  hz); glVertex3f( hx,  hy, -hz);
    glNormal3f( 0, -1,  0);
    glVertex3f(-hx, -hy, -hz); glVertex3f( hx, -hy, -hz); glVertex3f( hx, -hy,  hz); glVertex3f(-hx, -hy,  hz);
    glEnd();
}

void draw_cylinder(float r, float half_h, int segs) {
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= segs; ++i) {
        float a = (2.0f * kPi * i) / segs;
        float ca = std::cos(a), sa = std::sin(a);
        glNormal3f(ca, sa, 0.0f);
        glVertex3f(r * ca, r * sa, -half_h);
        glVertex3f(r * ca, r * sa,  half_h);
    }
    glEnd();
    glBegin(GL_TRIANGLE_FAN);
    glNormal3f(0.0f, 0.0f, 1.0f);
    glVertex3f(0.0f, 0.0f, half_h);
    for (int i = 0; i <= segs; ++i) {
        float a = (2.0f * kPi * i) / segs;
        glVertex3f(r * std::cos(a), r * std::sin(a), half_h);
    }
    glEnd();
    glBegin(GL_TRIANGLE_FAN);
    glNormal3f(0.0f, 0.0f, -1.0f);
    glVertex3f(0.0f, 0.0f, -half_h);
    for (int i = segs; i >= 0; --i) {
        float a = (2.0f * kPi * i) / segs;
        glVertex3f(r * std::cos(a), r * std::sin(a), -half_h);
    }
    glEnd();
}

void draw_sphere(float r, int slices, int stacks) {
    for (int i = 0; i < stacks; ++i) {
        float lat0 = kPi * (-0.5f + (float)i / stacks);
        float z0 = std::sin(lat0), zr0 = std::cos(lat0);
        float lat1 = kPi * (-0.5f + (float)(i + 1) / stacks);
        float z1 = std::sin(lat1), zr1 = std::cos(lat1);

        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= slices; ++j) {
            float lng = 2.0f * kPi * (float)j / slices;
            float x = std::cos(lng), y = std::sin(lng);
            glNormal3f(x * zr0, y * zr0, z0);
            glVertex3f(r * x * zr0, r * y * zr0, r * z0);
            glNormal3f(x * zr1, y * zr1, z1);
            glVertex3f(r * x * zr1, r * y * zr1, r * z1);
        }
        glEnd();
    }
}

void draw_ring_xy(float r, float z, int segs) {
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < segs; ++i) {
        float a = (2.0f * kPi * i) / segs;
        glVertex3f(r * std::cos(a), r * std::sin(a), z);
    }
    glEnd();
}

void draw_shadow_disc(float x, float y, float r, float alpha) {
    glColor4f(0.02f, 0.04f, 0.08f, alpha);
    glBegin(GL_TRIANGLE_FAN);
    glVertex3f(x, y, 0.015f);
    glColor4f(0.02f, 0.04f, 0.08f, 0.0f);
    for (int i = 0; i <= 20; ++i) {
        float a = (2.0f * kPi * i) / 20.0f;
        glVertex3f(x + r * std::cos(a), y + r * std::sin(a), 0.015f);
    }
    glEnd();
}

void draw_ground_stage(int half_extent, float step) {
    glDisable(GL_LIGHTING);
    float lim = half_extent * step;

    glColor4f(0.06f, 0.09f, 0.14f, 1.0f);
    glBegin(GL_QUADS);
    glVertex3f(-lim, -lim, -0.01f);
    glVertex3f( lim, -lim, -0.01f);
    glVertex3f( lim,  lim, -0.01f);
    glVertex3f(-lim,  lim, -0.01f);
    glEnd();

    glBegin(GL_LINES);
    for (int i = -half_extent; i <= half_extent; ++i) {
        float c = i * step;
        if (i % 5 == 0) glColor4f(0.18f, 0.24f, 0.34f, 0.85f);
        else            glColor4f(0.11f, 0.15f, 0.22f, 0.65f);
        glVertex3f(c, -lim, 0.002f); glVertex3f(c, lim, 0.002f);
        glVertex3f(-lim, c, 0.002f); glVertex3f(lim, c, 0.002f);
    }
    glEnd();

    glLineWidth(1.5f);
    glColor4f(0.22f, 0.38f, 0.55f, 0.45f);
    draw_ring_xy(9.5f, 0.005f, 64);
    glLineWidth(1.0f);
}

void draw_quadrotor(const VizPacket& qp, bool is_focused) {
    const Color4f col = unpack_rgba(qp.rgba);
    const float spin = qp.f0 * 24.0f;

    glDisable(GL_LIGHTING);
    float shadow_scale = 0.62f + 0.06f * qp.p0.z;
    float shadow_alpha = std::max(0.12f, 0.48f - 0.07f * qp.p0.z);
    draw_shadow_disc(qp.p0.x, qp.p0.y, shadow_scale, shadow_alpha);

    glPushMatrix();
    glTranslatef(qp.p0.x, qp.p0.y, qp.p0.z);
    mult_quat_matrix(qp.q0);

    glEnable(GL_LIGHTING);
    glColor4f(0.16f, 0.20f, 0.28f, 1.0f);
    draw_lit_box(0.22f, 0.16f, 0.06f);

    glColor4f(col.r, col.g, col.b, 1.0f);
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, 0.065f);
    draw_lit_box(0.14f, 0.11f, 0.035f);
    glPopMatrix();

    glColor4f(1.0f, 0.95f, 0.85f, 1.0f);
    glPushMatrix();
    glTranslatef(0.22f, 0.0f, 0.02f);
    draw_lit_box(0.05f, 0.05f, 0.03f);
    glPopMatrix();

    glDisable(GL_LIGHTING);
    glLineWidth(3.2f);
    glColor4f(0.75f, 0.80f, 0.88f, 1.0f);
    glBegin(GL_LINES);
    glVertex3f(-0.32f, -0.32f, 0.02f); glVertex3f( 0.32f,  0.32f, 0.02f);
    glVertex3f(-0.32f,  0.32f, 0.02f); glVertex3f( 0.32f, -0.32f, 0.02f);
    glEnd();

    const float rx[4] = {  0.32f,  0.32f, -0.32f, -0.32f };
    const float ry[4] = {  0.32f, -0.32f,  0.32f, -0.32f };
    for (int m = 0; m < 4; ++m) {
        glPushMatrix();
        glTranslatef(rx[m], ry[m], 0.055f);
        glColor4f(col.r, col.g, col.b, 0.28f);
        glBegin(GL_TRIANGLE_FAN);
        glVertex3f(0, 0, 0);
        for (int s = 0; s <= 16; ++s) {
            float a = (2.0f * kPi * s) / 16.0f;
            glVertex3f(0.18f * std::cos(a), 0.18f * std::sin(a), 0.0f);
        }
        glEnd();
        glLineWidth(1.5f);
        glColor4f(col.r, col.g, col.b, 0.85f);
        draw_ring_xy(0.18f, 0.0f, 16);
        float dir = (m % 2 == 0) ? 1.0f : -1.0f;
        float ba = spin * dir + m * 0.7f;
        glColor4f(0.95f, 0.98f, 1.0f, 0.75f);
        glBegin(GL_LINES);
        glVertex3f(-0.16f * std::cos(ba), -0.16f * std::sin(ba), 0.005f);
        glVertex3f( 0.16f * std::cos(ba),  0.16f * std::sin(ba), 0.005f);
        glEnd();
        glPopMatrix();
    }

    if (qp.flags != 0 || is_focused) {
        glLineWidth(is_focused ? 2.5f : 1.6f);
        if (is_focused) glColor4f(1.0f, 1.0f, 1.0f, 0.90f);
        else            glColor4f(0.98f, 0.72f, 0.15f, 0.70f);
        draw_ring_xy(is_focused ? 0.62f : 0.54f, 0.0f, 28);
    }

    glPopMatrix();
    glLineWidth(1.0f);
}

struct VizFrame {
    uint32_t step_idx = 0;
    uint32_t agent_count = 0;
    uint32_t active_tracks = 0;
    float sim_time_s = 0.0f;
    float min_sep_m = 99.0f;
    uint32_t collisions = 0;
    std::vector<VizPacket> entities;
    std::vector<VizPacket> rays;
    std::vector<VizPacket> segments;
};

} // namespace

// Generic SDL2 + OpenGL 3D Robotics Visualizer implementing `VizStream::IVizSink`.
// Includes on-screen HUD hotkey labels, per-drone perception POV, and interactive
// DVR playback (Pause, Rewind, Fast-Forward, Slow-Mo, and Clickable Timeline Scrubbing).
struct OpenGlRoboticsViz {
    static constexpr const char* kName = "opengl_robotics_viz";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE; // GPU/Display capability

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("sink_api", VIZ_STREAM_V1_CONTRACT_REF),
            ccc::uses("sim_ctrl", SIM_CONTROL_V1_CONTRACT_REF)
        );
    }

    ISimControlSinkClient sim_ctrl;
    ccc::Context ctx_ref{nullptr};

    SDL_Window* window = nullptr;
    SDL_GLContext gl_ctx = nullptr;
    bool headless = false;
    bool gl_attempted = false;
    bool gl_ready = false;
    bool window_closed = false;
    int width = 1280;
    int height = 780;

    // Camera state
    float cam_yaw = -0.75f;
    float cam_pitch = 0.62f;
    float cam_dist = 22.0f;
    float target_x = 0.0f, target_y = 0.0f, target_z = 2.0f;
    bool dragging_orbit = false;
    bool dragging_pan = false;
    bool dragging_timeline = false;

    // Visualization toggles ("See what the robot sees")
    int  focus_agent = -1;      // -1 = all swarm, 0..7 = isolate drone k
    bool show_lidar = true;     // [L]
    bool show_perceived = true; // [P]
    int  truth_mode = 1;        // [G] 0=hidden, 1=ghost/translucent, 2=solid
    bool show_plans = true;     // [V]
    bool show_hud = true;       // [H]

    // DVR Playback state (Pause / Rewind / Fast-Forward / Timeline Scrub)
    bool paused = false;        // [Space]
    bool follow_live = true;    // [Enter] returns to live edge
    int  speed_idx = 2;         // 0=0.25x, 1=0.5x, 2=1.0x, 3=2.0x, 4=4.0x
    static constexpr float kSpeeds[5] = { 0.25f, 0.5f, 1.0f, 2.0f, 4.0f };
    double playhead = 0.0;      // floating frame index inside `history`

    VizFrame staging;
    std::deque<VizFrame> history;

    uint32_t frames_rx = 0;
    uint32_t frames_drawn = 0;
    uint32_t title_tick = 0;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        ctx_ref = ctx;
        sim_ctrl = ctx.use<ISimControlSinkClient>("sim_ctrl");
        width  = static_cast<int>(cfg.i64("width",  1280));
        height = static_cast<int>(cfg.i64("height", 780));
        cam_dist = static_cast<float>(cfg.f64("cam_dist", 22.0));
        headless = cfg.flag("headless", false);
        return ctx.provide<IVizSink>("sink_api", this);
    }

    void send_sim_playback() {
        if (!sim_ctrl.valid()) return;
        SimControlCmd cmd{};
        cmd.stamp = ctx_ref.now_ns();
        cmd.action = 0u; // SET_PLAYBACK
        cmd.paused = paused ? 1u : 0u;
        cmd.param = 0u;
        cmd.speed_scale = kSpeeds[speed_idx];
        (void)sim_ctrl.on_control(cmd);
    }

    void send_sim_step(uint32_t ticks) {
        if (!sim_ctrl.valid()) return;
        SimControlCmd cmd{};
        cmd.stamp = ctx_ref.now_ns();
        cmd.action = 1u; // STEP_ONCE
        cmd.paused = paused ? 1u : 0u;
        cmd.param = ticks;
        cmd.speed_scale = kSpeeds[speed_idx];
        (void)sim_ctrl.on_control(cmd);
    }

    void send_sim_rewind(float seconds) {
        if (!sim_ctrl.valid()) return;
        SimControlCmd cmd{};
        cmd.stamp = ctx_ref.now_ns();
        cmd.action = 2u; // REWIND
        cmd.paused = paused ? 1u : 0u;
        cmd.param = 0u;
        cmd.speed_scale = seconds;
        (void)sim_ctrl.on_control(cmd);
    }

    void send_sim_reset() {
        if (!sim_ctrl.valid()) return;
        SimControlCmd cmd{};
        cmd.stamp = ctx_ref.now_ns();
        cmd.action = 3u; // RESET
        cmd.paused = paused ? 1u : 0u;
        cmd.param = 0u;
        cmd.speed_scale = 0.0f;
        (void)sim_ctrl.on_control(cmd);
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
        window = SDL_CreateWindow(
            "ccc 3D Robotics Visualizer — Multi-Agent Perception & Navigation",
            SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
            width, height,
            SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_SHOWN
        );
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
        SDL_GL_SetSwapInterval(0); // Let ccc's 60 Hz viz_bg scheduler pace frames
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_LINE_SMOOTH);
        glEnable(GL_NORMALIZE);
        glEnable(GL_COLOR_MATERIAL);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

        const float light_pos[4]  = { 12.0f, -14.0f, 22.0f, 0.0f };
        const float light_diff[4] = { 0.92f, 0.95f, 1.0f, 1.0f };
        const float light_amb[4]  = { 0.34f, 0.38f, 0.46f, 1.0f };
        glEnable(GL_LIGHT0);
        glLightfv(GL_LIGHT0, GL_POSITION, light_pos);
        glLightfv(GL_LIGHT0, GL_DIFFUSE,  light_diff);
        glLightfv(GL_LIGHT0, GL_AMBIENT,  light_amb);

        glClearColor(0.043f, 0.067f, 0.125f, 1.0f);
        gl_ready = true;
        ctx.info("OpenGL 3D robotics visualizer window opened");
    }

    bool on_packet(VizPacket pkt) {
        if (pkt.kind == kVizBeginFrame) {
            staging.entities.clear();
            staging.rays.clear();
            staging.segments.clear();
            staging.step_idx = pkt.id;
            staging.agent_count = pkt.subtype;
            staging.active_tracks = pkt.flags;
            staging.sim_time_s = pkt.p0.x;
            staging.min_sep_m = pkt.p0.y;
            staging.collisions = static_cast<uint32_t>(pkt.p0.z + 0.5f);
        } else if (pkt.kind == kVizEntity) {
            staging.entities.push_back(pkt);
        } else if (pkt.kind == kVizRay) {
            staging.rays.push_back(pkt);
        } else if (pkt.kind == kVizSegment) {
            staging.segments.push_back(pkt);
        } else if (pkt.kind == kVizEndFrame) {
            // If the real physics_rt sim rewound or reset, trim trail history to match!
            while (!history.empty() && history.back().step_idx >= staging.step_idx) {
                history.pop_back();
            }
            history.push_back(staging);
            if (history.size() > kMaxHistoryFrames) {
                history.pop_front();
                if (!follow_live) {
                    playhead = std::max(0.0, playhead - 1.0);
                }
            }
            if (follow_live || sim_ctrl.valid()) {
                playhead = static_cast<double>(history.size() - 1);
            }
            ++frames_rx;
        }
        return true;
    }

    size_t current_frame_idx() const {
        if (history.empty()) return 0;
        double clamped = std::max(0.0, std::min(playhead, static_cast<double>(history.size() - 1)));
        return static_cast<size_t>(clamped + 0.5);
    }

    void scrub_to_mouse_x(int mx) {
        if (history.empty()) return;
        float bar_x = 18.0f;
        float bar_w = std::max(100.0f, static_cast<float>(width) - 36.0f);
        float u = (static_cast<float>(mx) - bar_x) / bar_w;
        u = std::max(0.0f, std::min(1.0f, u));
        playhead = static_cast<double>(u) * static_cast<double>(history.size() - 1);
        follow_live = (u >= 0.995f && !paused);
    }

    void draw_hud_overlay(const VizFrame& cur, size_t cur_idx) {
        if (!show_hud) return;

        glDisable(GL_LIGHTING);
        glDisable(GL_DEPTH_TEST);

        glMatrixMode(GL_PROJECTION);
        glPushMatrix();
        glLoadIdentity();
        glOrtho(0.0, static_cast<double>(width), static_cast<double>(height), 0.0, -1.0, 1.0);

        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();
        glLoadIdentity();

        // --- TOP-LEFT TELEMETRY & PLAYBACK STATUS PANEL ---
        const float px = 14.0f, py = 14.0f, pw = 560.0f, ph = 64.0f;
        draw_hud_rect(px, py, pw, ph, 0.04f, 0.07f, 0.13f, 0.82f);
        draw_hud_border(px, py, pw, ph, 0.22f, 0.35f, 0.52f, 0.85f);

        // Status pill (LIVE / PAUSED / REPLAY)
        char mode_buf[32];
        float mr = 0.15f, mg = 0.85f, mb = 0.52f;
        if (paused) {
            std::snprintf(mode_buf, sizeof(mode_buf), "PAUSED");
            mr = 0.96f; mg = 0.68f; mb = 0.14f;
        } else if (!follow_live) {
            std::snprintf(mode_buf, sizeof(mode_buf), "REPLAY %.2fX", kSpeeds[speed_idx]);
            mr = 0.22f; mg = 0.76f; mb = 0.98f;
        } else {
            std::snprintf(mode_buf, sizeof(mode_buf), "LIVE %.2fX", kSpeeds[speed_idx]);
        }
        draw_hud_rect(px + 10.0f, py + 10.0f, 136.0f, 22.0f, mr * 0.25f, mg * 0.25f, mb * 0.25f, 0.95f);
        draw_hud_border(px + 10.0f, py + 10.0f, 136.0f, 22.0f, mr, mg, mb, 0.95f);
        draw_hud_text(px + 18.0f, py + 15.0f, 1.7f, mode_buf, mr, mg, mb, 1.0f);

        char stats_buf[128];
        std::snprintf(stats_buf, sizeof(stats_buf), "T=%.1FS  SEP=%.2FM  COL=%u  TRK=%u",
                      cur.sim_time_s, cur.min_sep_m, cur.collisions, cur.active_tracks);
        draw_hud_text(px + 158.0f, py + 15.0f, 1.7f, stats_buf, 0.88f, 0.93f, 0.98f, 1.0f);

        char pov_buf[96];
        const char* gstr = (truth_mode == 0) ? "OFF" : (truth_mode == 1 ? "GHOST" : "SOLID");
        if (focus_agent < 0) {
            std::snprintf(pov_buf, sizeof(pov_buf), "POV: ALL SWARM   LIDAR:%s  PERC:%s  TRUTH:%s  PLANS:%s",
                          show_lidar ? "ON" : "OFF", show_perceived ? "ON" : "OFF", gstr, show_plans ? "ON" : "OFF");
        } else {
            std::snprintf(pov_buf, sizeof(pov_buf), "POV: DRONE #%d    LIDAR:%s  PERC:%s  TRUTH:%s  PLANS:%s",
                          focus_agent + 1, show_lidar ? "ON" : "OFF", show_perceived ? "ON" : "OFF", gstr, show_plans ? "ON" : "OFF");
        }
        draw_hud_text(px + 12.0f, py + 42.0f, 1.5f, pov_buf, 0.65f, 0.82f, 0.95f, 0.95f);

        // --- BOTTOM HOTKEY LEGEND + CLICKABLE DVR TIMELINE BAR ---
        const float bh = 74.0f;
        const float by = static_cast<float>(height) - bh - 12.0f;
        const float bx = 14.0f;
        const float bw = static_cast<float>(width) - 28.0f;
        draw_hud_rect(bx, by, bw, bh, 0.04f, 0.07f, 0.13f, 0.84f);
        draw_hud_border(bx, by, bw, bh, 0.22f, 0.35f, 0.52f, 0.85f);

        // Timeline scrubber track
        const float tx = bx + 12.0f;
        const float ty = by + 12.0f;
        const float tw = std::max(80.0f, bw - 24.0f);
        const float th = 10.0f;
        draw_hud_rect(tx, ty, tw, th, 0.12f, 0.17f, 0.26f, 0.95f);

        float frac = (history.size() > 1)
            ? static_cast<float>(cur_idx) / static_cast<float>(history.size() - 1)
            : 1.0f;
        draw_hud_rect(tx, ty, tw * frac, th, mr, mg, mb, 0.85f);
        // Playhead knob
        float kx = tx + tw * frac;
        draw_hud_rect(kx - 3.0f, ty - 3.0f, 6.0f, th + 6.0f, 1.0f, 1.0f, 1.0f, 0.98f);

        // Hotkey legend lines (two crisp rows)
        draw_hud_text(
            bx + 12.0f, by + 32.0f, 1.55f,
            "[1-6] DRONE POV   [0] ALL   [L] LIDAR   [P] PERCEIVED   [G] TRUTH   [V] PLANS   [H] HUD   [R] RESET CAM",
            0.84f, 0.90f, 0.96f, 0.96f
        );
        draw_hud_text(
            bx + 12.0f, by + 51.0f, 1.55f,
            "[SPACE] PAUSE SIM   [> STEP]  [< / B] REWIND SIM   [[ / ]] SIM SPEED (0.25X-4X)   [X] RESET SIM   [ENTER] 1X LIVE",
            0.60f, 0.82f, 0.98f, 0.95f
        );

        glPopMatrix();
        glMatrixMode(GL_PROJECTION);
        glPopMatrix();
        glMatrixMode(GL_MODELVIEW);
        glEnable(GL_DEPTH_TEST);
    }

    void update_window_title(const VizFrame& cur) {
        if (!window) return;
        char title[220];
        std::snprintf(
            title, sizeof(title),
            "ccc Swarm Perception | t=%.1fs | MinSep=%.2fm | Col=%u | %s | Speed=%.2fx | %s",
            cur.sim_time_s, cur.min_sep_m, cur.collisions,
            paused ? "PAUSED" : (follow_live ? "LIVE" : "REPLAY"),
            kSpeeds[speed_idx],
            (focus_agent < 0) ? "ALL SWARM" : "DRONE POV"
        );
        SDL_SetWindowTitle(window, title);
    }

    void tick(ccc::Context& ctx) {
        ensure_gl_init(ctx);
        if (!gl_ready || window_closed) return;

        // Advance playback head when in REPLAY mode (not paused & not pinned to live)
        if (!paused && !follow_live && !history.empty()) {
            // Sim streams viz at ~25 Hz, viz ticks at 60 Hz -> 25/60 = 0.4167 frames/tick at 1.0x
            playhead += (25.0 / 60.0) * static_cast<double>(kSpeeds[speed_idx]);
            if (playhead >= static_cast<double>(history.size() - 1)) {
                playhead = static_cast<double>(history.size() - 1);
                follow_live = true;
            }
        }

        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) {
                window_closed = true;
            } else if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
                width = ev.window.data1;
                height = ev.window.data2;
            } else if (ev.type == SDL_MOUSEBUTTONDOWN) {
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    // Check if click landed on the bottom DVR timeline bar
                    float bar_top = static_cast<float>(height) - 86.0f;
                    float bar_bot = static_cast<float>(height) - 52.0f;
                    if (show_hud && ev.button.y >= bar_top && ev.button.y <= bar_bot) {
                        dragging_timeline = true;
                        scrub_to_mouse_x(ev.button.x);
                    } else {
                        dragging_orbit = true;
                    }
                }
                if (ev.button.button == SDL_BUTTON_RIGHT) dragging_pan = true;
            } else if (ev.type == SDL_MOUSEBUTTONUP) {
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    dragging_orbit = false;
                    dragging_timeline = false;
                }
                if (ev.button.button == SDL_BUTTON_RIGHT) dragging_pan = false;
            } else if (ev.type == SDL_MOUSEMOTION) {
                if (dragging_timeline) {
                    scrub_to_mouse_x(ev.motion.x);
                } else if (dragging_orbit) {
                    cam_yaw -= ev.motion.xrel * 0.007f;
                    cam_pitch += ev.motion.yrel * 0.007f;
                    if (cam_pitch > 1.48f) cam_pitch = 1.48f;
                    if (cam_pitch < 0.08f) cam_pitch = 0.08f;
                } else if (dragging_pan && focus_agent < 0) {
                    float s = cam_dist * 0.0015f;
                    target_x += (-std::sin(cam_yaw) * ev.motion.xrel - std::cos(cam_yaw) * ev.motion.yrel) * s;
                    target_y += ( std::cos(cam_yaw) * ev.motion.xrel - std::sin(cam_yaw) * ev.motion.yrel) * s;
                }
            } else if (ev.type == SDL_MOUSEWHEEL) {
                cam_dist *= (ev.wheel.y > 0) ? 0.90f : 1.10f;
                if (cam_dist < 4.0f) cam_dist = 4.0f;
                if (cam_dist > 65.0f) cam_dist = 65.0f;
            } else if (ev.type == SDL_KEYDOWN) {
                SDL_Keycode k = ev.key.keysym.sym;
                if (k == SDLK_ESCAPE) window_closed = true;
                else if (k == SDLK_l) show_lidar = !show_lidar;
                else if (k == SDLK_p) show_perceived = !show_perceived;
                else if (k == SDLK_g) truth_mode = (truth_mode + 1) % 3;
                else if (k == SDLK_v) show_plans = !show_plans;
                else if (k == SDLK_h) show_hud = !show_hud;
                else if (k == SDLK_SPACE) {
                    paused = !paused;
                    if (sim_ctrl.valid()) {
                        follow_live = true;
                        send_sim_playback();
                    } else if (!paused && !history.empty() && playhead >= static_cast<double>(history.size() - 2)) {
                        follow_live = true;
                    }
                } else if (k == SDLK_LEFT) {
                    if (sim_ctrl.valid()) {
                        follow_live = true;
                        send_sim_rewind(0.75f);
                    } else {
                        follow_live = false;
                        playhead = std::max(0.0, playhead - (paused ? 1.0 : 12.0));
                    }
                } else if (k == SDLK_RIGHT) {
                    if (sim_ctrl.valid()) {
                        if (paused) send_sim_step(4u); // Step real sim by 0.04s
                    } else if (!history.empty()) {
                        playhead = std::min(static_cast<double>(history.size() - 1), playhead + (paused ? 1.0 : 12.0));
                        if (playhead >= static_cast<double>(history.size() - 1) && !paused) follow_live = true;
                    }
                } else if (k == SDLK_b || k == SDLK_BACKSPACE) {
                    if (sim_ctrl.valid()) {
                        follow_live = true;
                        send_sim_rewind(3.0f);
                    } else {
                        follow_live = false;
                        playhead = std::max(0.0, playhead - 75.0);
                    }
                } else if (k == SDLK_x) {
                    if (sim_ctrl.valid()) {
                        follow_live = true;
                        send_sim_reset();
                    }
                } else if (k == SDLK_LEFTBRACKET || k == SDLK_MINUS) {
                    if (speed_idx > 0) --speed_idx;
                    if (sim_ctrl.valid()) {
                        follow_live = true;
                        send_sim_playback();
                    } else if (speed_idx < 2) {
                        follow_live = false;
                    }
                } else if (k == SDLK_RIGHTBRACKET || k == SDLK_EQUALS) {
                    if (speed_idx < 4) ++speed_idx;
                    if (sim_ctrl.valid()) {
                        follow_live = true;
                        send_sim_playback();
                    }
                } else if (k == SDLK_RETURN || k == SDLK_END) {
                    paused = false;
                    follow_live = true;
                    speed_idx = 2;
                    if (sim_ctrl.valid()) send_sim_playback();
                    if (!history.empty()) playhead = static_cast<double>(history.size() - 1);
                } else if (k == SDLK_r) {
                    cam_yaw = -0.75f; cam_pitch = 0.62f; cam_dist = 22.0f;
                    target_x = 0.0f; target_y = 0.0f; target_z = 2.0f;
                    focus_agent = -1;
                } else if (k == SDLK_0) {
                    focus_agent = -1;
                    cam_dist = 22.0f;
                } else if (k >= SDLK_1 && k <= SDLK_8) {
                    int idx = static_cast<int>(k - SDLK_1);
                    if (!history.empty() && idx < static_cast<int>(history[current_frame_idx()].agent_count)) {
                        focus_agent = idx;
                        if (cam_dist > 14.0f) cam_dist = 11.5f;
                    }
                }
            }
        }
        if (window_closed) return;

        if (width < 1) width = 1;
        if (height < 1) height = 1;
        glViewport(0, 0, width, height);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        if (history.empty()) {
            SDL_GL_SwapWindow(window);
            return;
        }

        const size_t cur_idx = current_frame_idx();
        const VizFrame& cur = history[cur_idx];

        if (++title_tick >= 12) {
            title_tick = 0;
            update_window_title(cur);
        }

        // Smooth camera tracking when focused on a single drone
        if (focus_agent >= 0) {
            for (const auto& e : cur.entities) {
                if (e.layer == 0 && e.subtype == 0 && static_cast<int>(e.id) == focus_agent) {
                    target_x += (e.p0.x - target_x) * 0.14f;
                    target_y += (e.p0.y - target_y) * 0.14f;
                    target_z += (e.p0.z - target_z) * 0.14f;
                    break;
                }
            }
        } else {
            target_z += (2.0f - target_z) * 0.08f;
        }

        glMatrixMode(GL_PROJECTION);
        set_perspective(50.0f, static_cast<float>(width) / static_cast<float>(height), 0.1f, 220.0f);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        float ex = target_x + cam_dist * std::cos(cam_pitch) * std::cos(cam_yaw);
        float ey = target_y + cam_dist * std::cos(cam_pitch) * std::sin(cam_yaw);
        float ez = target_z + cam_dist * std::sin(cam_pitch);
        set_look_at(ex, ey, ez, target_x, target_y, target_z, 0.0f, 0.0f, 1.0f);

        draw_ground_stage(18, 1.0f);

        // PASS 1: Solid opaque entities
        for (const auto& e : cur.entities) {
            if (e.layer == 0 && e.subtype == 0) {
                draw_quadrotor(e, static_cast<int>(e.id) == focus_agent);
            } else if (e.layer == 0 && e.subtype == 4) {
                if (focus_agent >= 0 && static_cast<int>(e.flags) != focus_agent) continue;
                Color4f c = unpack_rgba(e.rgba);
                glDisable(GL_LIGHTING);
                glLineWidth(1.8f);
                glColor4f(c.r, c.g, c.b, 0.55f);
                glPushMatrix();
                glTranslatef(e.p0.x, e.p0.y, e.p0.z);
                draw_ring_xy(0.45f, 0.0f, 24);
                glPopMatrix();
                glColor4f(c.r, c.g, c.b, 0.22f);
                glBegin(GL_LINES);
                glVertex3f(e.p0.x, e.p0.y, 0.02f);
                glVertex3f(e.p0.x, e.p0.y, e.p0.z);
                glEnd();
            } else if (e.layer == 0 && e.subtype >= 1 && e.subtype <= 3 && truth_mode == 2) {
                Color4f c = unpack_rgba(e.rgba);
                glEnable(GL_LIGHTING);
                glColor4f(c.r, c.g, c.b, 1.0f);
                glPushMatrix();
                glTranslatef(e.p0.x, e.p0.y, e.p0.z);
                if (e.subtype == 1)      draw_cylinder(e.p1.x, e.p1.z, 24);
                else if (e.subtype == 2) draw_sphere(e.p1.x, 18, 12);
                else                     draw_lit_box(e.p1.x, e.p1.y, e.p1.z);
                glPopMatrix();
            }
        }

        // PASS 2: Flight trails (computed directly from history so rewind trails stay exact!) & planner segments
        glDisable(GL_LIGHTING);
        if (show_plans) {
            size_t start_f = (cur_idx > kMaxTrailPts) ? (cur_idx - kMaxTrailPts) : 0;
            for (uint32_t i = 0; i < cur.agent_count && i < kMaxAgents; ++i) {
                if (focus_agent >= 0 && static_cast<int>(i) != focus_agent) continue;
                Color4f col{ 0.3f, 0.8f, 1.0f, 1.0f };
                for (const auto& e : cur.entities) {
                    if (e.layer == 0 && e.subtype == 0 && e.id == i) { col = unpack_rgba(e.rgba); break; }
                }
                glLineWidth(2.0f);
                glBegin(GL_LINE_STRIP);
                for (size_t f = start_f; f <= cur_idx; ++f) {
                    for (const auto& e : history[f].entities) {
                        if (e.layer == 0 && e.subtype == 0 && e.id == i) {
                            float a = 0.08f + 0.55f * static_cast<float>(f - start_f) / static_cast<float>(std::max<size_t>(1, cur_idx - start_f));
                            glColor4f(col.r, col.g, col.b, a);
                            glVertex3f(e.p0.x, e.p0.y, e.p0.z);
                            break;
                        }
                    }
                }
                glEnd();
            }

            for (const auto& s : cur.segments) {
                if (focus_agent >= 0 && static_cast<int>(s.id) != focus_agent && s.subtype != 2) continue;
                Color4f c = unpack_rgba(s.rgba);
                glLineWidth(s.f0 > 0.5f ? s.f0 : 1.8f);
                glBegin(GL_LINES);
                glColor4f(c.r, c.g, c.b, c.a * 0.90f);
                glVertex3f(s.p0.x, s.p0.y, s.p0.z);
                glColor4f(c.r, c.g, c.b, c.a * 0.45f);
                glVertex3f(s.p1.x, s.p1.y, s.p1.z);
                glEnd();
            }
        }

        // PASS 3: Live LiDAR rays & glowing hit point cloud
        if (show_lidar) {
            glLineWidth(1.0f);
            glBegin(GL_LINES);
            for (const auto& r : cur.rays) {
                if (focus_agent >= 0 && static_cast<int>(r.id) != focus_agent) continue;
                if (r.flags != 0) {
                    if (r.subtype == 3)      glColor4f(1.00f, 0.65f, 0.15f, focus_agent >= 0 ? 0.55f : 0.24f);
                    else if (r.subtype == 2) glColor4f(0.98f, 0.30f, 0.35f, focus_agent >= 0 ? 0.60f : 0.28f);
                    else                     glColor4f(0.22f, 0.92f, 0.88f, focus_agent >= 0 ? 0.45f : 0.16f);
                } else {
                    if (focus_agent < 0) continue;
                    glColor4f(0.25f, 0.45f, 0.65f, 0.08f);
                }
                glVertex3f(r.p0.x, r.p0.y, r.p0.z);
                glVertex3f(r.p1.x, r.p1.y, r.p1.z);
            }
            glEnd();

            glPointSize(focus_agent >= 0 ? 6.0f : 4.2f);
            glBegin(GL_POINTS);
            for (const auto& r : cur.rays) {
                if (r.flags == 0) continue;
                if (focus_agent >= 0 && static_cast<int>(r.id) != focus_agent) continue;
                if (r.subtype == 3)      glColor4f(1.00f, 0.78f, 0.25f, 0.95f);
                else if (r.subtype == 2) glColor4f(0.98f, 0.35f, 0.40f, 0.95f);
                else                     glColor4f(0.35f, 1.00f, 0.92f, 0.90f);
                glVertex3f(r.p1.x, r.p1.y, r.p1.z);
            }
            glEnd();
            glPointSize(1.0f);
        }

        // PASS 4: Translucent Ground Truth (Ghost mode) + Perceived Obstacle Volumes
        glDepthMask(GL_FALSE);
        if (truth_mode == 1) {
            for (const auto& e : cur.entities) {
                if (e.layer != 0 || e.subtype < 1 || e.subtype > 3) continue;
                Color4f c = unpack_rgba(e.rgba);
                glEnable(GL_LIGHTING);
                glColor4f(c.r, c.g, c.b, e.flags ? 0.38f : 0.20f);
                glPushMatrix();
                glTranslatef(e.p0.x, e.p0.y, e.p0.z);
                if (e.subtype == 1)      draw_cylinder(e.p1.x, e.p1.z, 20);
                else if (e.subtype == 2) draw_sphere(e.p1.x, 16, 10);
                else                     draw_lit_box(e.p1.x, e.p1.y, e.p1.z);
                glPopMatrix();

                if (e.flags) {
                    glDisable(GL_LIGHTING);
                    draw_shadow_disc(e.p0.x, e.p0.y, e.p1.x * 1.15f, 0.35f);
                }
            }
        }

        if (show_perceived) {
            for (const auto& e : cur.entities) {
                if (e.layer != 1) continue;
                if (focus_agent >= 0 && static_cast<int>(e.flags) != focus_agent) continue;

                Color4f c = unpack_rgba(e.rgba);
                float conf = std::max(0.10f, std::min(1.0f, e.f0));
                float fill_a = (focus_agent >= 0 ? 0.34f : 0.14f) * conf;

                glEnable(GL_LIGHTING);
                glColor4f(c.r, c.g, c.b, fill_a);
                glPushMatrix();
                glTranslatef(e.p0.x, e.p0.y, e.p0.z);
                if (e.subtype == 1) draw_cylinder(e.p1.x, e.p1.z, 18);
                else                draw_sphere(e.p1.x, 14, 10);

                glDisable(GL_LIGHTING);
                glLineWidth(focus_agent >= 0 ? 1.8f : 1.1f);
                glColor4f(c.r, c.g, c.b, (focus_agent >= 0 ? 0.85f : 0.42f) * conf);
                draw_ring_xy(e.p1.x, 0.0f, 20);
                if (e.subtype == 1) {
                    draw_ring_xy(e.p1.x,  e.p1.z * 0.65f, 20);
                    draw_ring_xy(e.p1.x, -e.p1.z * 0.65f, 20);
                }
                glPopMatrix();
            }
        }

        glDepthMask(GL_TRUE);
        glLineWidth(1.0f);

        // PASS 5: Crisp 2D HUD overlay with hotkey labels & clickable DVR scrubber
        draw_hud_overlay(cur, cur_idx);

        SDL_GL_SwapWindow(window);
        ++frames_drawn;
    }

    void shutdown(ccc::Context& ctx) {
        if (gl_ctx) { SDL_GL_DeleteContext(gl_ctx); gl_ctx = nullptr; }
        if (window) { SDL_DestroyWindow(window); window = nullptr; }
        if (gl_ready) { SDL_Quit(); gl_ready = false; }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "viz_robotics_3d shutdown (rx_frames=%u, drawn=%u)",
                      frames_rx, frames_drawn);
        ctx.info(buf);
    }
};

CCC_REGISTER_PLUGIN(OpenGlRoboticsViz)
