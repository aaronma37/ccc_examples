#include "ccc/plugin_cpp.hpp"
#include "ornithopter_sim.h"
#include "ornithopter_ui.h"

#include <GL/gl.h>
#include <SDL.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

using namespace ornithopter_sim::v1;
using namespace ornithopter_ui::v1;

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr size_t kMaxTrail = 220;
constexpr size_t kMaxGpsDots = 45;
constexpr size_t kMaxScope = 140;

struct BoxObs {
    CccVec3f center;
    CccVec3f half;
};

struct ThermalCol {
    CccVec3f center;
    float radius;
    float height;
    float updraft;
};

struct SkyGate {
    CccVec3f pos;
    CccVec3f tangent;
    float radius;
    float flash_timer;
};

struct RibbonSample {
    CccVec3f pt;
    CccVec3f side;
};

CccVec3f v_add(CccVec3f a, CccVec3f b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
CccVec3f v_sub(CccVec3f a, CccVec3f b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
CccVec3f v_scale(CccVec3f a, float s) { return {a.x * s, a.y * s, a.z * s}; }
CccVec3f v_cross(CccVec3f a, CccVec3f b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float v_norm(CccVec3f a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
CccVec3f v_normed(CccVec3f a) {
    float n = v_norm(a);
    return n > 1e-6f ? v_scale(a, 1.0f / n) : CccVec3f{0.0f, 0.0f, 1.0f};
}

CccVec3f quat_rotate(CccQuatf q, CccVec3f v) {
    float tx = 2.0f * (q.y * v.z - q.z * v.y);
    float ty = 2.0f * (q.z * v.x - q.x * v.z);
    float tz = 2.0f * (q.x * v.y - q.y * v.x);
    return {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx)
    };
}

void quat_to_euler(CccQuatf q, float& roll, float& pitch, float& yaw) {
    float sinr_cosp = 2.0f * (q.w * q.x + q.y * q.z);
    float cosr_cosp = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    roll = std::atan2(sinr_cosp, cosr_cosp);
    float sinp = 2.0f * (q.w * q.y - q.z * q.x);
    pitch = std::fabs(sinp) >= 1.0f ? std::copysign(kPi * 0.5f, sinp) : std::asin(sinp);
    float siny_cosp = 2.0f * (q.w * q.z + q.x * q.y);
    float cosy_cosp = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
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
    float fl = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (fl > 1e-6f) { fx /= fl; fy /= fl; fz /= fl; }
    float sx = fy * uz - fz * uy, sy = fz * ux - fx * uz, sz = fx * uy - fy * ux;
    float sl = std::sqrt(sx * sx + sy * sy + sz * sz);
    if (sl > 1e-6f) { sx /= sl; sy /= sl; sz /= sl; }
    float rx = sy * fz - sz * fy, ry = sz * fx - sx * fz, rz = sx * fy - sy * fx;
    float m[16] = {
        sx, rx, -fx, 0,
        sy, ry, -fy, 0,
        sz, rz, -fz, 0,
        0, 0, 0, 1
    };
    glMultMatrixf(m);
    glTranslatef(-ex, -ey, -ez);
}

void mult_quat_matrix(CccQuatf q) {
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

// 5x7 HUD bitmap font
void get_glyph_5x7(char ch, uint8_t rows[7]) {
    unsigned char u = static_cast<unsigned char>(std::toupper(static_cast<unsigned char>(ch)));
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
        case '>': set(0x08,0x04,0x02,0x01,0x02,0x04,0x08); break;
        case '!': set(0x04,0x04,0x04,0x04,0x04,0x00,0x04); break;
        case '|': set(0x04,0x04,0x04,0x04,0x04,0x04,0x04); break;
        case '(': set(0x02,0x04,0x08,0x08,0x08,0x04,0x02); break;
        case ')': set(0x08,0x04,0x02,0x02,0x02,0x04,0x08); break;
        default:  std::memcpy(rows, kBlank, 7); break;
    }
}

void draw_hud_rect(float x, float y, float w, float h, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
}

void draw_hud_border(float x, float y, float w, float h, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_LINE_LOOP);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
}

void draw_hud_text(float x, float y, float scale, const char* text, float r, float g, float b, float a = 1.0f) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    float cx = x;
    for (const char* p = text; *p; ++p) {
        uint8_t rows[7];
        get_glyph_5x7(*p, rows);
        for (int row = 0; row < 7; ++row) {
            for (int col = 0; col < 5; ++col) {
                if (rows[row] & (1u << (4 - col))) {
                    float px = cx + col * scale;
                    float py = y + row * scale;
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

// Sculpted alpine valley heightfield: flat meadow inside r < 48m, dramatic mountain rim outside!
float valley_height(float x, float y) {
    float r = std::sqrt(x * x + y * y);
    float rim = std::max(0.0f, (r - 50.0f) / 48.0f);
    float ridge = rim * rim * (24.0f + 12.0f * std::sin(x * 0.045f + 0.7f) * std::cos(y * 0.042f - 0.3f)
                             + 6.5f * std::sin(x * 0.11f - y * 0.09f));
    float gentle = (r < 50.0f) ? 0.0f : (1.5f * std::sin(x * 0.08f) * std::cos(y * 0.08f));
    return std::max(0.0f, ridge + gentle);
}

void draw_sky_backdrop(int w, int h) {
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, w, h, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    // Rich golden-hour alpine twilight sky gradient
    glBegin(GL_QUADS);
    // Deep twilight zenith
    glColor3f(0.06f, 0.11f, 0.24f);
    glVertex2f(0, 0);
    glVertex2f(static_cast<float>(w), 0);
    // Mid azure
    glColor3f(0.18f, 0.31f, 0.48f);
    glVertex2f(static_cast<float>(w), h * 0.48f);
    glVertex2f(0, h * 0.48f);

    // Horizon warm golden-amber glow
    glColor3f(0.18f, 0.31f, 0.48f);
    glVertex2f(0, h * 0.48f);
    glVertex2f(static_cast<float>(w), h * 0.48f);
    glColor3f(0.76f, 0.50f, 0.32f);
    glVertex2f(static_cast<float>(w), static_cast<float>(h));
    glVertex2f(0, static_cast<float>(h));
    glEnd();

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glEnable(GL_DEPTH_TEST);
}

void draw_alpine_terrain() {
    const int N = 46;
    const float span = 165.0f;
    const float step = (2.0f * span) / static_cast<float>(N);

    for (int j = 0; j < N; ++j) {
        float y0 = -span + j * step;
        float y1 = y0 + step;
        glBegin(GL_TRIANGLE_STRIP);
        for (int i = 0; i <= N; ++i) {
            float x = -span + i * step;
            for (int k = 0; k < 2; ++k) {
                float y = (k == 0) ? y0 : y1;
                float z = valley_height(x, y);
                float zx = valley_height(x + 2.0f, y) - valley_height(x - 2.0f, y);
                float zy = valley_height(x, y + 2.0f) - valley_height(x, y - 2.0f);
                CccVec3f n = v_normed({-zx, -zy, 4.0f});
                glNormal3f(n.x, n.y, n.z);

                // Biome shading by altitude: lush valley floor -> warm sandstone/pine -> snowy alpine peaks
                if (z < 0.8f) {
                    float checker = 0.025f * (std::sin(x * 0.25f) * std::sin(y * 0.25f));
                    glColor3f(0.15f + checker, 0.30f + checker, 0.19f);
                } else if (z < 12.0f) {
                    float t = (z - 0.8f) / 11.2f;
                    glColor3f(0.18f + 0.22f * t, 0.31f - 0.04f * t, 0.20f + 0.04f * t);
                } else if (z < 26.0f) {
                    float t = (z - 12.0f) / 14.0f;
                    glColor3f(0.40f + 0.16f * t, 0.33f + 0.16f * t, 0.30f + 0.20f * t);
                } else {
                    glColor3f(0.86f, 0.89f, 0.94f);
                }
                glVertex3f(x, y, z);
            }
        }
        glEnd();
    }

    // Winding shimmering alpine river through the valley floor
    glDisable(GL_LIGHTING);
    glBegin(GL_TRIANGLE_STRIP);
    for (int i = -28; i <= 28; ++i) {
        float t = static_cast<float>(i) * 2.2f;
        float cx = t;
        float cy = 11.0f * std::sin(t * 0.075f) - 4.0f;
        float w = 3.2f + 0.8f * std::cos(t * 0.12f);
        glColor4f(0.14f, 0.44f, 0.64f, 0.85f);
        glVertex3f(cx, cy - w, 0.04f);
        glColor4f(0.24f, 0.58f, 0.78f, 0.85f);
        glVertex3f(cx, cy + w, 0.04f);
    }
    glEnd();
    glEnable(GL_LIGHTING);
}

void draw_lit_box(CccVec3f c, CccVec3f h, float r, float g, float b, float a = 1.0f) {
    float x0 = c.x - h.x, x1 = c.x + h.x;
    float y0 = c.y - h.y, y1 = c.y + h.y;
    float z0 = c.z - h.z, z1 = c.z + h.z;
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    glNormal3f(0, 0, 1);
    glVertex3f(x0, y0, z1); glVertex3f(x1, y0, z1); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1);
    glNormal3f(0, 0, -1);
    glVertex3f(x0, y0, z0); glVertex3f(x0, y1, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y0, z0);
    glNormal3f(1, 0, 0);
    glVertex3f(x1, y0, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x1, y0, z1);
    glNormal3f(-1, 0, 0);
    glVertex3f(x0, y0, z0); glVertex3f(x0, y0, z1); glVertex3f(x0, y1, z1); glVertex3f(x0, y1, z0);
    glNormal3f(0, 1, 0);
    glVertex3f(x0, y1, z0); glVertex3f(x0, y1, z1); glVertex3f(x1, y1, z1); glVertex3f(x1, y1, z0);
    glNormal3f(0, -1, 0);
    glVertex3f(x0, y0, z0); glVertex3f(x1, y0, z0); glVertex3f(x1, y0, z1); glVertex3f(x0, y0, z1);
    glEnd();
}

void draw_canyon_spire(const BoxObs& obs) {
    // Stepped sandstone/basalt canyon mesa instead of a plain grey box!
    draw_lit_box(obs.center, obs.half, 0.54f, 0.42f, 0.34f, 1.0f);
    // Darker rocky base collar
    CccVec3f base_c = {obs.center.x, obs.center.y, obs.half.z * 0.22f};
    CccVec3f base_h = {obs.half.x * 1.15f, obs.half.y * 1.15f, obs.half.z * 0.22f};
    draw_lit_box(base_c, base_h, 0.36f, 0.31f, 0.28f, 1.0f);
    // Sunlit grassy/sandstone cap
    CccVec3f cap_c = {obs.center.x, obs.center.y, obs.center.z + obs.half.z + 0.35f};
    CccVec3f cap_h = {obs.half.x * 0.88f, obs.half.y * 0.88f, 0.35f};
    draw_lit_box(cap_c, cap_h, 0.72f, 0.56f, 0.40f, 1.0f);
}

void draw_sky_gate(const SkyGate& g, bool is_next, float time_s) {
    glDisable(GL_LIGHTING);
    CccVec3f fwd = v_normed(g.tangent);
    CccVec3f up = {0.0f, 0.0f, 1.0f};
    CccVec3f right = v_normed(v_cross(fwd, up));
    up = v_cross(right, fwd);

    float pulse = 0.78f + 0.22f * std::sin(time_s * 4.5f);
    float r, gr, b, a;
    if (g.flash_timer > 0.0f) {
        r = 0.20f; gr = 1.00f; b = 0.48f; a = 0.95f;
    } else if (is_next) {
        r = 0.25f; gr = 0.92f * pulse; b = 1.00f; a = 0.92f;
    } else {
        r = 0.95f; gr = 0.72f; b = 0.28f; a = 0.42f;
    }

    // Thick glowing 3D ring ribbon
    const int segs = 32;
    const float r_in = g.radius - 0.32f;
    const float r_out = g.radius + 0.32f;
    glColor4f(r, gr, b, a);
    glBegin(GL_TRIANGLE_STRIP);
    for (int i = 0; i <= segs; ++i) {
        float ang = static_cast<float>(i) * 2.0f * kPi / static_cast<float>(segs);
        CccVec3f dir = v_add(v_scale(right, std::cos(ang)), v_scale(up, std::sin(ang)));
        CccVec3f p_in  = v_add(g.pos, v_scale(dir, r_in));
        CccVec3f p_out = v_add(g.pos, v_scale(dir, r_out));
        glVertex3f(p_in.x, p_in.y, p_in.z);
        glVertex3f(p_out.x, p_out.y, p_out.z);
    }
    glEnd();
    glEnable(GL_LIGHTING);
}

void draw_sculpted_wing(float sgn, float flap_rad, float outer_rad, float twist_rad) {
    glPushMatrix();
    glTranslatef(0.05f, sgn * 0.07f, 0.025f);
    glRotatef(sgn * flap_rad * 180.0f / kPi, 1.0f, 0.0f, 0.0f);
    glRotatef(twist_rad * 180.0f / kPi, 0.0f, 1.0f, 0.0f);

    // Inner wing: cambered 3D airfoil (root -> wrist at L1=0.48m)
    const float L1 = 0.48f;
    glBegin(GL_QUADS);
    // Upper front camber (metallic slate-cobalt)
    glNormal3f(0.20f, 0.0f, 0.98f);
    glColor3f(0.16f, 0.38f, 0.64f);
    glVertex3f( 0.16f, 0.0f,     0.008f);
    glVertex3f( 0.13f, sgn * L1, 0.006f);
    glColor3f(0.24f, 0.50f, 0.78f);
    glVertex3f( 0.03f, sgn * L1, 0.026f);
    glVertex3f( 0.04f, 0.0f,     0.032f);

    // Upper aft camber (warm golden raptor plumage)
    glNormal3f(-0.18f, 0.0f, 0.98f);
    glColor3f(0.24f, 0.50f, 0.78f);
    glVertex3f( 0.04f, 0.0f,     0.032f);
    glVertex3f( 0.03f, sgn * L1, 0.026f);
    glColor3f(0.88f, 0.62f, 0.24f);
    glVertex3f(-0.16f, sgn * L1, 0.000f);
    glVertex3f(-0.18f, 0.0f,     0.000f);

    // Underwing (warm sunlit ivory/cream)
    glNormal3f(0.0f, 0.0f, -1.0f);
    glColor3f(0.95f, 0.86f, 0.68f);
    glVertex3f( 0.16f, 0.0f,     -0.004f);
    glVertex3f(-0.18f, 0.0f,     -0.004f);
    glVertex3f(-0.16f, sgn * L1, -0.003f);
    glVertex3f( 0.13f, sgn * L1, -0.004f);
    glEnd();

    // Articulated outer wingtip (wrist -> tip at L2=0.44m, visibly tucks during turns & upstroke!)
    glTranslatef(0.0f, sgn * L1, 0.0f);
    glRotatef(sgn * outer_rad * 180.0f / kPi, 1.0f, 0.0f, 0.0f);
    glRotatef(twist_rad * 0.85f * 180.0f / kPi, 0.0f, 1.0f, 0.0f);

    const float L2 = 0.44f;
    glBegin(GL_TRIANGLES);
    glNormal3f(0.0f, 0.0f, 1.0f);
    glColor3f(0.16f, 0.36f, 0.60f);
    glVertex3f( 0.13f, 0.0f, 0.012f);
    glColor3f(0.98f, 0.56f, 0.18f);
    glVertex3f( 0.02f, sgn * L2, 0.006f);
    glColor3f(0.86f, 0.60f, 0.24f);
    glVertex3f(-0.16f, 0.0f, 0.000f);
    glEnd();

    // 6 sculpted individual primary tip feathers (fanned blades!)
    glNormal3f(0.0f, 0.0f, 1.0f);
    for (int f = 0; f < 6; ++f) {
        float t = static_cast<float>(f) / 5.0f;
        float x0 = 0.03f - 0.16f * t;
        float y0 = sgn * (L2 * (0.85f - 0.55f * t));
        float x1 = x0 - 0.14f - 0.04f * t;
        float y1 = y0 + sgn * (0.20f * (1.0f - 0.35f * t));
        float z1 = 0.015f - 0.018f * t;
        glBegin(GL_TRIANGLES);
        glColor3f(0.94f - 0.55f * t, 0.56f - 0.25f * t, 0.20f);
        glVertex3f(x0 + 0.025f, y0, 0.004f);
        glVertex3f(x0 - 0.025f, y0, 0.002f);
        glColor3f(0.16f, 0.18f, 0.24f);
        glVertex3f(x1, y1, z1);
        glEnd();
    }

    glPopMatrix();
}

void draw_sculpted_ornithopter(const OrnithopterVizFrame& f) {
    // Sleek lofted raptor fuselage (8-sided ring sections along X)
    struct Ring { float x, ry, rz, zoff; float r, g, b; };
    const Ring rings[] = {
        { -0.60f, 0.018f, 0.015f,  0.020f, 0.22f, 0.42f, 0.66f },
        { -0.32f, 0.055f, 0.048f,  0.010f, 0.20f, 0.44f, 0.68f },
        {  0.02f, 0.092f, 0.076f,  0.000f, 0.24f, 0.48f, 0.72f },
        {  0.24f, 0.072f, 0.062f,  0.012f, 0.90f, 0.92f, 0.96f },
        {  0.40f, 0.044f, 0.040f,  0.022f, 0.94f, 0.95f, 0.98f },
        {  0.56f, 0.005f, 0.005f,  0.005f, 1.00f, 0.58f, 0.14f }, // curved beak tip
    };
    const int nrings = static_cast<int>(sizeof(rings) / sizeof(rings[0]));
    const int nsides = 10;

    for (int r = 0; r < nrings - 1; ++r) {
        glBegin(GL_TRIANGLE_STRIP);
        for (int s = 0; s <= nsides; ++s) {
            float a = static_cast<float>(s) * 2.0f * kPi / static_cast<float>(nsides);
            float ca = std::cos(a), sa = std::sin(a);
            for (int k = 0; k < 2; ++k) {
                const Ring& rg = rings[r + k];
                glNormal3f(0.1f, ca, sa);
                if (sa < -0.15f && r + k < nrings - 1) {
                    glColor3f(0.95f, 0.88f, 0.72f); // warm ivory belly
                } else {
                    glColor3f(rg.r, rg.g, rg.b);
                }
                glVertex3f(rg.x, rg.ry * ca, rg.zoff + rg.rz * sa);
            }
        }
        glEnd();
    }

    // Glowing cyan GPS + IMU avionics pod on dorsal spine
    draw_lit_box({-0.05f, 0.0f, 0.082f}, {0.07f, 0.032f, 0.020f}, 0.18f, 0.92f, 0.82f, 1.0f);

    // Sculpted cambered wings
    draw_sculpted_wing(+1.0f, f.left_flap_rad,  f.left_outer_rad,  f.left_twist_rad);
    draw_sculpted_wing(-1.0f, f.right_flap_rad, f.right_outer_rad, f.right_twist_rad);

    // Articulated 5-feather fan-tail (pitch elevator + yaw rudder + subtle roll twist)
    glPushMatrix();
    glTranslatef(-0.58f, 0.0f, 0.02f);
    glRotatef(-f.elevator_rad * 180.0f / kPi, 0.0f, 1.0f, 0.0f);
    glRotatef( f.rudder_rad   * 180.0f / kPi, 0.0f, 0.0f, 1.0f);
    glNormal3f(0.0f, 0.0f, 1.0f);
    for (int tf = -2; tf <= 2; ++tf) {
        float ang = static_cast<float>(tf) * 0.24f;
        float len = 0.36f - 0.03f * std::fabs(static_cast<float>(tf));
        float x1 = -len * std::cos(ang);
        float y1 =  len * std::sin(ang);
        glBegin(GL_TRIANGLES);
        glColor3f(0.92f, 0.58f, 0.18f);
        glVertex3f(0.0f, 0.0f, 0.0f);
        glColor3f(0.18f, 0.38f, 0.62f);
        glVertex3f(x1, y1 + 0.048f, 0.015f);
        glVertex3f(x1, y1 - 0.048f, 0.015f);
        glEnd();
    }
    glPopMatrix();
}

CccVec3f compute_wingtip_world(const OrnithopterVizFrame& f, float sgn) {
    float phi = (sgn > 0.0f) ? f.left_flap_rad : f.right_flap_rad;
    float outer = (sgn > 0.0f) ? f.left_outer_rad : f.right_outer_rad;
    float L1 = 0.48f, L2 = 0.44f;
    float y1 = sgn * (0.07f + L1 * std::cos(phi));
    float z1 = 0.025f + L1 * std::sin(phi);
    float phi2 = phi + outer;
    float y2 = y1 + sgn * (L2 * std::cos(phi2));
    float z2 = z1 + L2 * std::sin(phi2);
    return v_add(f.pos, quat_rotate(f.quat, {0.02f, y2, z2}));
}

void draw_vortex_ribbon(const std::deque<RibbonSample>& trail, float r, float g, float b, float max_alpha) {
    if (trail.size() < 2) return;
    glDisable(GL_LIGHTING);
    glBegin(GL_TRIANGLE_STRIP);
    const size_t n = trail.size();
    for (size_t i = 0; i < n; ++i) {
        float t = static_cast<float>(i) / static_cast<float>(n - 1);
        float w = 0.03f + 0.14f * t * (1.0f - 0.3f * t);
        float a = max_alpha * t * t;
        glColor4f(r, g, b, a);
        CccVec3f p1 = v_add(trail[i].pt, v_scale(trail[i].side,  w));
        CccVec3f p2 = v_add(trail[i].pt, v_scale(trail[i].side, -w));
        glVertex3f(p1.x, p1.y, p1.z);
        glVertex3f(p2.x, p2.y, p2.z);
    }
    glEnd();
    glEnable(GL_LIGHTING);
}

void draw_scope_trace(float x, float y, float w, float h, const std::deque<float>& vals,
                      float vmin, float vmax, float r, float g, float b, float lw = 1.8f) {
    if (vals.size() < 2) return;
    glLineWidth(lw);
    glColor4f(r, g, b, 0.95f);
    glBegin(GL_LINE_STRIP);
    for (size_t i = 0; i < vals.size(); ++i) {
        float fx = x + (static_cast<float>(i) / static_cast<float>(kMaxScope - 1)) * w;
        float norm = std::clamp((vals[i] - vmin) / (vmax - vmin), 0.0f, 1.0f);
        float fy = y + h * (1.0f - norm);
        glVertex2f(fx, fy);
    }
    glEnd();
}

} // namespace

struct OpenGlOrnithopterViz {
    static constexpr const char* kName = "opengl_ornithopter_viz";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("viz_in", ORNITHOPTER_SIM_V1_CONTRACT_REF),
            ccc::uses_optional("ui_out", ORNITHOPTER_UI_V1_CONTRACT_REF)
        );
    }

    IOrnithopterUiSinkClient ui_out{};
    SDL_Window* window = nullptr;
    SDL_GLContext gl_ctx = nullptr;
    int width = 1280;
    int height = 800;

    OrnithopterVizFrame latest{};
    bool has_frame = false;

    std::vector<BoxObs> obstacles;
    std::vector<ThermalCol> thermals;
    std::vector<CccVec3f> planned_path;
    std::vector<SkyGate> gates;
    size_t next_gate_idx = 0;
    uint32_t gates_cleared = 0;

    std::deque<RibbonSample> left_ribbon;
    std::deque<RibbonSample> right_ribbon;
    std::deque<CccVec3f> gps_dots;

    // Live oscilloscope ring buffers
    std::deque<float> scope_az_raw;
    std::deque<float> scope_az_filt;
    std::deque<float> scope_lift;

    // Cinematic spring-damped camera state
    int cam_mode = 0; // 0=Cinematic Chase, 1=Wingtip Action, 2=Free Orbit, 3=Canyon Tower
    float cam_yaw = 0.65f;
    float cam_pitch = 0.30f;
    float cam_dist = 8.5f;
    CccVec3f smooth_eye{-44.0f, -30.0f, 12.0f};
    CccVec3f smooth_center{-36.0f, -24.0f, 6.0f};
    bool cam_initialized = false;
    bool dragging_left = false;

    // Display toggles
    bool show_eskf = true;
    bool show_forces = true;
    bool show_trails = true;
    bool show_hud = true;
    bool gps_jam_ui = false;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        width  = static_cast<int>(cfg.i64("width", 1280));
        height = static_cast<int>(cfg.i64("height", 800));
        ui_out = ctx.use<IOrnithopterUiSinkClient>("ui_out");
        return ctx.provide<IOrnithopterVizSink>("viz_in", this);
    }

    void on_thread_start(ccc::Context&) {
        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            std::fprintf(stderr, "[viz_ornithopter_3d] SDL_Init failed: %s\n", SDL_GetError());
            return;
        }
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 4);
        window = SDL_CreateWindow(
            "CCC Ornithopter 3D — Golden-Hour Canyon Flight + ESKF & Biquad Scope",
            SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
            width, height,
            SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_SHOWN
        );
        if (!window) {
            std::fprintf(stderr, "[viz_ornithopter_3d] SDL_CreateWindow failed: %s\n", SDL_GetError());
            return;
        }
        gl_ctx = SDL_GL_CreateContext(window);
        if (gl_ctx) {
            SDL_GL_SetSwapInterval(1);
            glEnable(GL_DEPTH_TEST);
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glEnable(GL_NORMALIZE);
            glShadeModel(GL_SMOOTH);

            // Warm golden-hour directional sunlight + cool alpine sky ambient
            glEnable(GL_LIGHTING);
            glEnable(GL_LIGHT0);
            glEnable(GL_COLOR_MATERIAL);
            glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
            const float light_pos[4]  = { 0.55f, -0.45f, 0.70f, 0.0f };
            const float light_diff[4] = { 1.05f,  0.92f, 0.76f, 1.0f };
            const float light_amb[4]  = { 0.30f,  0.34f, 0.44f, 1.0f };
            glLightfv(GL_LIGHT0, GL_POSITION, light_pos);
            glLightfv(GL_LIGHT0, GL_DIFFUSE,  light_diff);
            glLightfv(GL_LIGHT0, GL_AMBIENT,  light_amb);

            // Warm twilight atmospheric distance fog
            const float fog_col[4] = { 0.44f, 0.40f, 0.44f, 1.0f };
            glFogfv(GL_FOG_COLOR, fog_col);
            glFogi(GL_FOG_MODE, GL_LINEAR);
            glFogf(GL_FOG_START, 75.0f);
            glFogf(GL_FOG_END, 215.0f);
        }
    }

    void on_thread_stop(ccc::Context&) {
        if (gl_ctx) { SDL_GL_DeleteContext(gl_ctx); gl_ctx = nullptr; }
        if (window) { SDL_DestroyWindow(window); window = nullptr; }
        SDL_Quit();
    }

    void rebuild_sky_gates() {
        gates.clear();
        if (planned_path.size() < 12) return;
        const size_t n_gates = 6;
        for (size_t g = 0; g < n_gates; ++g) {
            size_t idx = ((g + 1) * planned_path.size()) / (n_gates + 1);
            size_t idx_next = (idx + 2) % planned_path.size();
            CccVec3f tan = v_normed(v_sub(planned_path[idx_next], planned_path[idx]));
            gates.push_back(SkyGate{planned_path[idx], tan, 6.2f, 0.0f});
        }
        next_gate_idx = 0;
    }

    bool on_viz_frame(OrnithopterVizFrame frame) {
        if (frame.kind == 1) {
            if (frame.seq == 0) obstacles.clear();
            obstacles.push_back(BoxObs{frame.pos, frame.vel_world});
            return true;
        }
        if (frame.kind == 2) {
            if (frame.seq == 0) planned_path.clear();
            planned_path.push_back(frame.pos);
            if (frame.seq + 1 >= frame.total) rebuild_sky_gates();
            return true;
        }
        if (frame.kind == 3) {
            if (frame.seq == 0) thermals.clear();
            thermals.push_back(ThermalCol{frame.pos, frame.vel_world.x, frame.vel_world.y, frame.vel_world.z});
            return true;
        }

        latest = frame;
        has_frame = true;

        if (!frame.paused) {
            CccVec3f up_b = quat_rotate(frame.quat, {0.0f, 0.0f, 1.0f});
            left_ribbon.push_back(RibbonSample{compute_wingtip_world(frame, +1.0f), up_b});
            right_ribbon.push_back(RibbonSample{compute_wingtip_world(frame, -1.0f), up_b});
            if (left_ribbon.size() > kMaxTrail) left_ribbon.pop_front();
            if (right_ribbon.size() > kMaxTrail) right_ribbon.pop_front();

            if (frame.gps_fresh) {
                gps_dots.push_back(frame.gps_pos);
                if (gps_dots.size() > kMaxGpsDots) gps_dots.pop_front();
            }

            scope_az_raw.push_back(frame.accel_z_raw);
            scope_az_filt.push_back(frame.accel_z_filt);
            scope_lift.push_back(frame.lift_n);
            if (scope_az_raw.size() > kMaxScope) scope_az_raw.pop_front();
            if (scope_az_filt.size() > kMaxScope) scope_az_filt.pop_front();
            if (scope_lift.size() > kMaxScope) scope_lift.pop_front();

            // Check sky gate pass-through!
            if (!gates.empty()) {
                for (auto& g : gates) {
                    if (g.flash_timer > 0.0f) g.flash_timer = std::max(0.0f, g.flash_timer - 0.01f);
                }
                SkyGate& ng = gates[next_gate_idx];
                float dist = v_norm(v_sub(frame.pos, ng.pos));
                if (dist < ng.radius + 1.8f) {
                    ng.flash_timer = 1.6f;
                    ++gates_cleared;
                    next_gate_idx = (next_gate_idx + 1) % gates.size();
                }
            }
        }
        return true;
    }

    void send_ui(CccTimestampNs now, uint32_t action, float param = 0.0f) {
        if (ui_out.valid()) ui_out.on_ui_cmd(OrnithopterUiCmd{now, action, param});
    }

    void handle_events(CccTimestampNs now) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) {
                std::exit(0);
            } else if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
                width = ev.window.data1;
                height = ev.window.data2;
            } else if (ev.type == SDL_MOUSEBUTTONDOWN && ev.button.button == SDL_BUTTON_LEFT) {
                dragging_left = true;
            } else if (ev.type == SDL_MOUSEBUTTONUP && ev.button.button == SDL_BUTTON_LEFT) {
                dragging_left = false;
            } else if (ev.type == SDL_MOUSEMOTION && dragging_left) {
                cam_yaw -= ev.motion.xrel * 0.008f;
                cam_pitch = std::clamp(cam_pitch + ev.motion.yrel * 0.008f, -0.9f, 1.45f);
            } else if (ev.type == SDL_MOUSEWHEEL) {
                cam_dist = std::clamp(cam_dist * (ev.wheel.y > 0 ? 0.88f : 1.14f), 2.5f, 80.0f);
            } else if (ev.type == SDL_KEYDOWN) {
                switch (ev.key.keysym.sym) {
                    case SDLK_ESCAPE: std::exit(0); break;
                    case SDLK_c: cam_mode = (cam_mode + 1) % 4; break;
                    case SDLK_e: show_eskf = !show_eskf; break;
                    case SDLK_f: show_forces = !show_forces; break;
                    case SDLK_t: show_trails = !show_trails; break;
                    case SDLK_h: show_hud = !show_hud; break;
                    case SDLK_r: cam_yaw = 0.65f; cam_pitch = 0.30f; cam_dist = 8.5f; break;
                    case SDLK_SPACE: send_ui(now, 1); break;
                    case SDLK_x:
                        left_ribbon.clear(); right_ribbon.clear(); gps_dots.clear();
                        gates_cleared = 0; next_gate_idx = 0; gps_jam_ui = false;
                        send_ui(now, 2);
                        break;
                    case SDLK_w: send_ui(now, 3); break;
                    case SDLK_g: send_ui(now, 4); break;
                    case SDLK_j: gps_jam_ui = !gps_jam_ui; send_ui(now, 7); break;
                    case SDLK_EQUALS:
                    case SDLK_PLUS: send_ui(now, 5); break;
                    case SDLK_MINUS: send_ui(now, 6); break;
                    default: break;
                }
            }
        }
    }

    void tick(ccc::Context& ctx) {
        if (!window || !gl_ctx) return;
        const CccTimestampNs now = ctx.now_ns();
        const float time_s = static_cast<float>(now % 100000000000ULL) * 1e-9f;
        handle_events(now);

        glViewport(0, 0, width, height);
        glClear(GL_DEPTH_BUFFER_BIT);

        // 1. Golden-hour twilight sky gradient
        draw_sky_backdrop(width, height);

        // 2. 3D Projection + Fog + Lighting
        glMatrixMode(GL_PROJECTION);
        set_perspective(52.0f, static_cast<float>(width) / std::max(1, height), 0.15f, 340.0f);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();

        CccVec3f bird_pos = has_frame ? latest.pos : CccVec3f{0.0f, 0.0f, 10.0f};
        CccVec3f desired_eye{}, desired_center{};
        if (cam_mode == 0 && has_frame) {
            // Cinematic spring-damped Chase Camera
            CccVec3f vel_dir = v_norm(latest.vel_world) > 1.0f ? v_normed(latest.vel_world) : quat_rotate(latest.quat, {1, 0, 0});
            desired_eye = {
                bird_pos.x - vel_dir.x * (cam_dist * 0.72f) + std::cos(cam_yaw) * 1.4f,
                bird_pos.y - vel_dir.y * (cam_dist * 0.72f) + std::sin(cam_yaw) * 1.4f,
                std::max(1.8f, bird_pos.z + cam_dist * 0.28f)
            };
            desired_center = v_add(bird_pos, v_scale(vel_dir, 2.2f));
        } else if (cam_mode == 1 && has_frame) {
            // Dramatic Wingtip Action Camera
            CccVec3f offset = quat_rotate(latest.quat, {-1.4f, 2.2f, 0.75f});
            desired_eye = v_add(bird_pos, offset);
            desired_center = bird_pos;
        } else if (cam_mode == 3) {
            // Canyon Cliff Overlook Tower
            desired_eye = {-48.0f, -44.0f, 24.0f};
            desired_center = bird_pos;
        } else {
            desired_center = bird_pos;
            desired_eye = {
                bird_pos.x + cam_dist * std::cos(cam_pitch) * std::cos(cam_yaw),
                bird_pos.y + cam_dist * std::cos(cam_pitch) * std::sin(cam_yaw),
                std::max(1.5f, bird_pos.z + cam_dist * std::sin(cam_pitch))
            };
        }

        if (!cam_initialized) {
            smooth_eye = desired_eye;
            smooth_center = desired_center;
            cam_initialized = true;
        } else {
            float k = (cam_mode == 1) ? 0.25f : 0.10f;
            smooth_eye    = v_add(smooth_eye,    v_scale(v_sub(desired_eye,    smooth_eye),    k));
            smooth_center = v_add(smooth_center, v_scale(v_sub(desired_center, smooth_center), 0.18f));
        }
        set_look_at(smooth_eye.x, smooth_eye.y, smooth_eye.z,
                    smooth_center.x, smooth_center.y, smooth_center.z, 0.0f, 0.0f, 1.0f);

        glEnable(GL_LIGHTING);
        glEnable(GL_FOG);
        const float light_pos[4] = { 0.55f, -0.45f, 0.70f, 0.0f };
        glLightfv(GL_LIGHT0, GL_POSITION, light_pos);

        // 3. Sculpted Alpine Valley Terrain & River
        draw_alpine_terrain();

        // 4. Stepped Canyon Sandstone Spires
        for (const auto& obs : obstacles) draw_canyon_spire(obs);

        // 5. Drifting high-altitude clouds
        glDisable(GL_LIGHTING);
        for (int c = 0; c < 6; ++c) {
            float cx = std::fmod(c * 45.0f + time_s * 1.4f + 120.0f, 240.0f) - 120.0f;
            float cy = -75.0f + (c % 3) * 65.0f;
            float cz = 46.0f + (c % 2) * 8.0f;
            draw_lit_box({cx, cy, cz}, {11.0f, 5.5f, 1.4f}, 0.96f, 0.86f, 0.80f, 0.42f);
        }

        // 6. Glowing Sky Gates along the circuit
        for (size_t i = 0; i < gates.size(); ++i) {
            draw_sky_gate(gates[i], i == next_gate_idx, time_s);
        }

        // 7. Rising golden thermal updraft rings
        if (!thermals.empty()) {
            glDisable(GL_LIGHTING);
            float phase = std::fmod(time_s * 0.45f, 1.0f);
            glLineWidth(1.8f);
            for (const auto& th : thermals) {
                for (int r = 0; r < 5; ++r) {
                    float frac = std::fmod((static_cast<float>(r) / 5.0f) + phase, 1.0f);
                    float z = 1.5f + frac * th.height;
                    float rad = th.radius * (0.42f + 0.36f * frac);
                    float alpha = 0.42f * std::sin(frac * kPi);
                    glColor4f(1.0f, 0.74f, 0.25f, alpha);
                    glBegin(GL_LINE_LOOP);
                    for (int k = 0; k < 28; ++k) {
                        float a = static_cast<float>(k) * 2.0f * kPi / 28.0f;
                        glVertex3f(th.center.x + rad * std::cos(a), th.center.y + rad * std::sin(a), z);
                    }
                    glEnd();
                }
            }
            glEnable(GL_LIGHTING);
        }

        // 8. Planned 3D trajectory ribbon
        if (show_trails && planned_path.size() >= 2) {
            glDisable(GL_LIGHTING);
            glLineWidth(2.0f);
            glColor4f(0.22f, 0.88f, 0.98f, 0.42f);
            glBegin(GL_LINE_STRIP);
            for (const auto& p : planned_path) glVertex3f(p.x, p.y, p.z);
            glEnd();
            glEnable(GL_LIGHTING);
        }

        if (has_frame) {
            // Soft bird ground shadow
            glDisable(GL_LIGHTING);
            glColor4f(0.03f, 0.05f, 0.06f, 0.45f);
            float sh = 0.95f + 0.025f * latest.pos.z;
            glBegin(GL_TRIANGLE_FAN);
            glVertex3f(latest.pos.x, latest.pos.y, 0.06f);
            for (int k = 0; k <= 18; ++k) {
                float a = static_cast<float>(k) * 2.0f * kPi / 18.0f;
                glVertex3f(latest.pos.x + sh * std::cos(a), latest.pos.y + sh * std::sin(a), 0.06f);
            }
            glEnd();

            // Visible Wind Gust Streak Particles whenever a gust hits!
            float wind_horiz = std::sqrt(latest.wind_world.x * latest.wind_world.x + latest.wind_world.y * latest.wind_world.y);
            if (wind_horiz > 1.2f) {
                CccVec3f wdir = v_normed(latest.wind_world);
                glLineWidth(2.2f);
                glBegin(GL_LINES);
                for (int s = 0; s < 18; ++s) {
                    float ox = std::fmod(s * 3.7f + time_s * 14.0f, 16.0f) - 8.0f;
                    float oy = ((s % 5) - 2) * 2.8f;
                    float oz = ((s % 3) - 1) * 1.9f;
                    CccVec3f p0 = v_add(latest.pos, {ox, oy, oz});
                    CccVec3f p1 = v_add(p0, v_scale(wdir, 3.2f));
                    glColor4f(0.85f, 0.96f, 1.0f, 0.68f);
                    glVertex3f(p0.x, p0.y, p0.z);
                    glColor4f(0.85f, 0.96f, 1.0f, 0.05f);
                    glVertex3f(p1.x, p1.y, p1.z);
                }
                glEnd();
            }

            // Wide translucent 3D wingtip vortex ribbons
            if (show_trails) {
                draw_vortex_ribbon(left_ribbon,  0.30f, 0.92f, 1.00f, 0.58f);
                draw_vortex_ribbon(right_ribbon, 1.00f, 0.62f, 0.24f, 0.58f);
            }

            // ESKF Estimated Pose Ghost & Raw 10 Hz GPS Fix Dots
            if (show_eskf) {
                glDisable(GL_LIGHTING);
                glPushMatrix();
                glTranslatef(latest.est_pos.x, latest.est_pos.y, latest.est_pos.z);
                mult_quat_matrix(latest.est_quat);
                glLineWidth(2.6f);
                glBegin(GL_LINES);
                glColor4f(0.25f, 1.0f, 0.45f, 0.92f); glVertex3f(0, 0, 0); glVertex3f(1.0f, 0, 0);
                glColor4f(0.25f, 1.0f, 0.45f, 0.72f); glVertex3f(0, 0, 0); glVertex3f(0, 1.0f, 0);
                glColor4f(0.25f, 1.0f, 0.45f, 0.72f); glVertex3f(0, 0, 0); glVertex3f(0, 0, 1.0f);
                glEnd();
                glPopMatrix();

                glPointSize(5.5f);
                glBegin(GL_POINTS);
                for (size_t i = 0; i < gps_dots.size(); ++i) {
                    float a = 0.25f + 0.75f * (static_cast<float>(i) / std::max<size_t>(1, gps_dots.size()));
                    glColor4f(1.0f, 0.28f, 0.85f, a);
                    glVertex3f(gps_dots[i].x, gps_dots[i].y, gps_dots[i].z);
                }
                glEnd();
            }

            // Aerodynamic Lift (green) & Thrust (orange) vectors
            if (show_forces) {
                glDisable(GL_LIGHTING);
                CccVec3f lift_w   = quat_rotate(latest.quat, {0.0f, 0.0f, latest.lift_n * 0.14f});
                CccVec3f thrust_w = quat_rotate(latest.quat, {latest.thrust_n * 0.28f, 0.0f, 0.0f});
                glLineWidth(3.2f);
                glBegin(GL_LINES);
                glColor3f(0.25f, 0.98f, 0.45f);
                glVertex3f(latest.pos.x, latest.pos.y, latest.pos.z);
                glVertex3f(latest.pos.x + lift_w.x, latest.pos.y + lift_w.y, latest.pos.z + lift_w.z);
                glColor3f(1.00f, 0.56f, 0.15f);
                glVertex3f(latest.pos.x, latest.pos.y, latest.pos.z);
                glVertex3f(latest.pos.x + thrust_w.x, latest.pos.y + thrust_w.y, latest.pos.z + thrust_w.z);
                glEnd();
            }

            // Sculpted, Lit 3D Raptor Ornithopter!
            glEnable(GL_LIGHTING);
            glPushMatrix();
            glTranslatef(latest.pos.x, latest.pos.y, latest.pos.z);
            mult_quat_matrix(latest.quat);
            draw_sculpted_ornithopter(latest);
            glPopMatrix();
        }

        // 9. 2D Avionics & Live Core-Stack Oscilloscope HUD
        if (show_hud) {
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_LIGHTING);
            glDisable(GL_FOG);
            glMatrixMode(GL_PROJECTION);
            glLoadIdentity();
            glOrtho(0, width, height, 0, -1, 1);
            glMatrixMode(GL_MODELVIEW);
            glLoadIdentity();

            // Top-Left Flight Telemetry Card
            draw_hud_rect(14, 14, 465, 178, 0.04f, 0.07f, 0.12f, 0.80f);
            draw_hud_border(14, 14, 465, 178, 0.25f, 0.52f, 0.72f, 0.65f);

            const char* mode_str = "CRUISE";
            if (latest.flight_mode == 0) mode_str = "LAUNCH";
            else if (latest.flight_mode == 1) mode_str = "CLIMB";
            else if (latest.flight_mode == 3) mode_str = "SOAR/GLIDE";
            else if (latest.flight_mode == 4) mode_str = "SAFETY";
            const char* cam_str = (cam_mode == 0) ? "CHASE" : (cam_mode == 1 ? "WINGTIP" : (cam_mode == 2 ? "ORBIT" : "TOWER"));

            char line[128];
            std::snprintf(line, sizeof(line), "ORNITHOPTER  MODE:%s  CAM:%s%s",
                          mode_str, cam_str, latest.paused ? " [PAUSED]" : "");
            draw_hud_text(26, 26, 2.0f, line, 1.0f, 0.86f, 0.30f);

            std::snprintf(line, sizeof(line), "ALT:%5.2f M   SPD:%5.2f M/S   FLAP:%4.2f HZ",
                          latest.pos.z, latest.airspeed_mps, latest.flap_freq_hz);
            draw_hud_text(26, 52, 2.0f, line, 0.92f, 0.97f, 1.0f);

            std::snprintf(line, sizeof(line), "LIFT:%5.1f N  THRUST:%4.1f N  GATES:%u",
                          latest.lift_n, latest.thrust_n, gates_cleared);
            draw_hud_text(26, 76, 2.0f, line, 0.42f, 0.96f, 0.58f);

            std::snprintf(line, sizeof(line), "ESKF ERR:%4.2f M  CONF:%4.2f  SAFE:%u%s",
                          latest.est_pos_err_m, latest.est_confidence, latest.safety_mode,
                          gps_jam_ui ? " [GPS JAM!]" : "");
            draw_hud_text(26, 100, 2.0f, line,
                          gps_jam_ui ? 1.0f : 0.35f, gps_jam_ui ? 0.35f : 0.92f, gps_jam_ui ? 0.35f : 0.98f);

            std::snprintf(line, sizeof(line), "IMU AZ RAW:%5.2f -> BIQUAD:%5.2f M/S2",
                          latest.accel_z_raw, latest.accel_z_filt);
            draw_hud_text(26, 124, 2.0f, line, 1.0f, 0.66f, 0.38f);

            std::snprintf(line, sizeof(line), "THERMAL WZ:%+4.2f M/S  AOA:%+5.1f DEG",
                          latest.wind_world.z, latest.aoa_rad * 180.0f / kPi);
            draw_hud_text(26, 148, 2.0f, line, 0.82f, 0.88f, 0.96f);

            // Top-Right Live Core-Stack Oscilloscopes!
            float sx = static_cast<float>(width - 334);
            draw_hud_rect(sx, 14, 320, 178, 0.04f, 0.07f, 0.12f, 0.80f);
            draw_hud_border(sx, 14, 320, 178, 0.25f, 0.52f, 0.72f, 0.65f);

            draw_hud_text(sx + 10, 22, 1.6f, "BIQUAD FILTER: RAW (ORG) VS FILT (CYN)", 0.88f, 0.94f, 1.0f);
            draw_hud_rect(sx + 10, 38, 300, 62, 0.02f, 0.04f, 0.08f, 0.85f);
            draw_scope_trace(sx + 10, 38, 300, 62, scope_az_raw,  -15.0f, 35.0f, 1.00f, 0.52f, 0.20f, 1.4f);
            draw_scope_trace(sx + 10, 38, 300, 62, scope_az_filt, -15.0f, 35.0f, 0.25f, 0.95f, 1.00f, 2.2f);

            draw_hud_text(sx + 10, 108, 1.6f, "AERO LIFT (GRN) VS WEIGHT 10.8N (WHT)", 0.88f, 0.94f, 1.0f);
            draw_hud_rect(sx + 10, 124, 300, 58, 0.02f, 0.04f, 0.08f, 0.85f);
            // Weight reference line at 10.8 N in [-5, 35]
            float wy = 124.0f + 58.0f * (1.0f - (10.8f - (-5.0f)) / 40.0f);
            glLineWidth(1.0f);
            glColor4f(1.0f, 1.0f, 1.0f, 0.45f);
            glBegin(GL_LINES); glVertex2f(sx + 10, wy); glVertex2f(sx + 310, wy); glEnd();
            draw_scope_trace(sx + 10, 124, 300, 58, scope_lift, -5.0f, 35.0f, 0.30f, 0.98f, 0.48f, 2.0f);

            // Bottom-Right Compact Artificial Horizon (from ESKF estimated attitude!)
            if (has_frame) {
                float hx = static_cast<float>(width - 124);
                float hy = static_cast<float>(height - 154);
                draw_hud_rect(hx, hy, 110, 102, 0.04f, 0.07f, 0.12f, 0.82f);
                draw_hud_border(hx, hy, 110, 102, 0.25f, 0.52f, 0.72f, 0.65f);
                draw_hud_text(hx + 10, hy + 6, 1.4f, "ESKF HORIZON", 0.72f, 0.88f, 0.98f);
                float er = 0, ep = 0, ey = 0;
                quat_to_euler(latest.est_quat, er, ep, ey);
                float cx = hx + 55.0f, cy = hy + 58.0f;
                float pitch_px = std::clamp(-ep * 55.0f, -26.0f, 26.0f);
                float dx = 36.0f * std::cos(er), dy = 36.0f * std::sin(er);
                glLineWidth(2.4f);
                glColor4f(0.30f, 0.92f, 1.0f, 0.95f);
                glBegin(GL_LINES);
                glVertex2f(cx - dx, cy + pitch_px - dy);
                glVertex2f(cx + dx, cy + pitch_px + dy);
                glEnd();
                // Fixed aircraft reticle
                glColor4f(1.0f, 0.82f, 0.22f, 1.0f);
                glBegin(GL_LINES);
                glVertex2f(cx - 14, cy); glVertex2f(cx - 4, cy);
                glVertex2f(cx + 4, cy);  glVertex2f(cx + 14, cy);
                glEnd();
            }

            // Bottom Controls Strip
            draw_hud_rect(14, static_cast<float>(height - 40), static_cast<float>(width - 28), 26, 0.04f, 0.07f, 0.12f, 0.82f);
            draw_hud_text(22, static_cast<float>(height - 33), 1.65f,
                          "[C] CAM  [W] WIND GUST  [J] GPS JAM  [G] GLIDE  [E] ESKF+GPS  [F] FORCES  [T] RIBBONS  [+/-] ALT  [SPACE] PAUSE  [X] RESET",
                          0.86f, 0.92f, 0.98f);

            glEnable(GL_DEPTH_TEST);
        }

        SDL_GL_SwapWindow(window);
    }
};

CCC_REGISTER_PLUGIN(OpenGlOrnithopterViz)
