#include "ccc/plugin_cpp.hpp"
#include "rl_train_viz.h"

#include <GL/gl.h>
#include <SDL.h>
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

#define STB_TRUETYPE_IMPLEMENTATION
#include "stb_truetype.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

using namespace rl_train_viz::v1;

namespace {

constexpr float kPi = 3.14159265358979323846f;

std::string pod_str(const uint8_t* buf, size_t max_len) {
    size_t n = 0;
    while (n < max_len && buf[n] != 0) ++n;
    return std::string(reinterpret_cast<const char*>(buf), n);
}

// ---- TrueType Antialiased OpenGL Font Atlas (stb_truetype, zero DT_NEEDED) ----
struct FtFont {
    GLuint tex = 0;
    int atlas_w = 512;
    int atlas_h = 512;
    float px_size = 15.0f;
    stbtt_bakedchar cdata[96]{};
    bool ready = false;

    bool init(const char* ttf_path, float size_px) {
        px_size = size_px;
        std::ifstream ifs(ttf_path, std::ios::binary | std::ios::ate);
        if (!ifs) return false;
        std::streamsize sz = ifs.tellg();
        if (sz <= 0) return false;
        ifs.seekg(0, std::ios::beg);
        std::vector<unsigned char> ttf(static_cast<size_t>(sz));
        if (!ifs.read(reinterpret_cast<char*>(ttf.data()), sz)) return false;

        atlas_w = 512;
        atlas_h = (size_px > 20.0f) ? 512 : 256;
        std::vector<unsigned char> alpha(static_cast<size_t>(atlas_w) * atlas_h, 0u);
        if (stbtt_BakeFontBitmap(ttf.data(), 0, size_px, alpha.data(), atlas_w, atlas_h, 32, 96, cdata) <= 0) {
            return false;
        }

        std::vector<unsigned char> rgba(static_cast<size_t>(atlas_w) * atlas_h * 4u, 255u);
        for (size_t i = 0; i < alpha.size(); ++i) {
            rgba[i * 4u + 3u] = alpha[i];
        }

        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, atlas_w, atlas_h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        glBindTexture(GL_TEXTURE_2D, 0);
        ready = true;
        return true;
    }

    void destroy() {
        if (tex) { glDeleteTextures(1, &tex); tex = 0; }
        ready = false;
    }

    float measure_w(const char* s) const {
        if (!ready || !s) return 0.0f;
        float x = 0.0f, y = 0.0f;
        for (const unsigned char* p = reinterpret_cast<const unsigned char*>(s); *p; ++p) {
            if (*p >= 32 && *p < 128) {
                stbtt_aligned_quad q;
                stbtt_GetBakedQuad(cdata, atlas_w, atlas_h, *p - 32, &x, &y, &q, 1);
            }
        }
        return x;
    }

    void draw(float x, float y_top, const char* s, float r, float g, float b, float a = 0.96f) const {
        if (!ready || !s || !*s) return;
        float cx = std::floor(x);
        float cy = std::floor(y_top + px_size * 0.82f);
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, tex);
        glColor4f(r, g, b, a);
        glBegin(GL_QUADS);
        for (const unsigned char* p = reinterpret_cast<const unsigned char*>(s); *p; ++p) {
            if (*p >= 32 && *p < 128) {
                stbtt_aligned_quad q;
                stbtt_GetBakedQuad(cdata, atlas_w, atlas_h, *p - 32, &cx, &cy, &q, 1);
                glTexCoord2f(q.s0, q.t0); glVertex2f(q.x0, q.y0);
                glTexCoord2f(q.s1, q.t0); glVertex2f(q.x1, q.y0);
                glTexCoord2f(q.s1, q.t1); glVertex2f(q.x1, q.y1);
                glTexCoord2f(q.s0, q.t1); glVertex2f(q.x0, q.y1);
            }
        }
        glEnd();
        glBindTexture(GL_TEXTURE_2D, 0);
        glDisable(GL_TEXTURE_2D);
    }
};

struct Vec3 { float x, y, z; };
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross3(Vec3 a, Vec3 b) { return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x}; }
inline Vec3 norm3(Vec3 a) { float l = std::sqrt(dot3(a,a) + 1e-12f); return {a.x/l, a.y/l, a.z/l}; }

void draw_rect(float x, float y, float w, float h, float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
}

void draw_panel(float x, float y, float w, float h) {
    draw_rect(x, y, w, h, 0.065f, 0.088f, 0.132f, 0.96f);
    glColor4f(0.18f, 0.26f, 0.38f, 0.85f);
    glLineWidth(1.0f);
    glBegin(GL_LINE_LOOP);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
}

void heatmap_color(float t, float& r, float& g, float& b) {
    t = std::clamp(t, 0.0f, 1.0f);
    if (t < 0.25f) {
        float u = t / 0.25f;
        r = 0.72f * (1.0f - u) + 0.14f * u;
        g = 0.14f * (1.0f - u) + 0.17f * u;
        b = 0.20f * (1.0f - u) + 0.38f * u;
    } else if (t < 0.65f) {
        float u = (t - 0.25f) / 0.40f;
        r = 0.14f * (1.0f - u) + 0.12f * u;
        g = 0.17f * (1.0f - u) + 0.74f * u;
        b = 0.38f * (1.0f - u) + 0.90f * u;
    } else {
        float u = (t - 0.65f) / 0.35f;
        r = 0.12f * (1.0f - u) + 1.00f * u;
        g = 0.74f * (1.0f - u) + 0.88f * u;
        b = 0.90f * (1.0f - u) + 0.22f * u;
    }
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

void draw_wire_sphere(Vec3 c, float r) {
    const int segs = 18;
    for (int plane = 0; plane < 3; ++plane) {
        glBegin(GL_LINE_LOOP);
        for (int i = 0; i < segs; ++i) {
            float a = 2.0f * kPi * i / segs;
            float ca = r * std::cos(a), sa = r * std::sin(a);
            if (plane == 0)      glVertex3f(c.x + ca, c.y + sa, c.z);
            else if (plane == 1) glVertex3f(c.x + ca, c.y, c.z + sa);
            else                 glVertex3f(c.x, c.y + ca, c.z + sa);
        }
        glEnd();
    }
}

struct HistPoint {
    uint32_t iter;
    float mean_r, ema_r, best_r, p10_r, p90_r;
    float metrics[4];
    uint8_t event_flag;
};

struct UiRect { float x, y, w, h; };
bool hit(const UiRect& r, int mx, int my) {
    return mx >= r.x && mx <= r.x + r.w && my >= r.y && my <= r.y + r.h;
}

} // namespace

struct RlTrainDashboard {
    static constexpr const char* kName = "rl_train_dashboard";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("train_sink", RL_TRAIN_VIZ_V1_CONTRACT_REF)
        );
    }

    SDL_Window* window = nullptr;
    SDL_GLContext gl_ctx = nullptr;
    int width = 1400;
    int height = 820;

    FtFont font_sm;
    FtFont font_md;
    FtFont font_lg;
    FtFont font_mono;

    // Generic run metadata
    std::string run_name = "RL Training Run";
    std::string algo_name = "Generic RL";
    std::string env_name = "Environment";
    std::string metric_names[4] = {"Metric 0", "Metric 1", "Metric 2", "Metric 3"};
    std::string best_ckpt_path;
    std::string eval_launch_cmd;

    TrainStepFrame latest{};
    bool has_step = false;
    float ema_return = 0.0f;
    std::vector<HistPoint> history;

    // Best-model eval run history
    std::vector<EvalRunFrame> eval_runs;
    int selected_eval_idx = -1; // -1 = follow latest
    float eval_play_phase = 0.0f;
    float eval_yaw = 0.65f;
    float eval_pitch = 0.48f;
    float eval_zoom = 1.0f;
    bool dragging_eval = false;
    int last_mx = 0, last_my = 0;

    int active_metric_tab = 0;

    // Cached clickable UI regions
    UiRect btn_launch_3d{};
    UiRect btn_prev_eval{};
    UiRect btn_next_eval{};
    UiRect tab_rects[4]{};
    UiRect eval_viewport{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        width  = static_cast<int>(cfg.i64("width", 1400));
        height = static_cast<int>(cfg.i64("height", 820));
        return ctx.provide<IRlTrainVizSink>("train_sink", this);
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            ctx.error(SDL_GetError());
            return false;
        }
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
        window = SDL_CreateWindow("ccc RL Training Dashboard",
                                  SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                  width, height, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE);
        if (!window) {
            ctx.error(SDL_GetError());
            return false;
        }
        gl_ctx = SDL_GL_CreateContext(window);
        SDL_GL_SetSwapInterval(1);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        const char* sans_reg  = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";
        const char* sans_bold = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf";
        const char* mono_reg  = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf";
        font_sm.init(sans_reg, 13.0f);
        font_md.init(sans_bold, 15.0f);
        font_lg.init(sans_bold, 24.0f);
        font_mono.init(mono_reg, 13.0f);
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        font_sm.destroy();
        font_md.destroy();
        font_lg.destroy();
        font_mono.destroy();
        if (gl_ctx) SDL_GL_DeleteContext(gl_ctx);
        if (window) SDL_DestroyWindow(window);
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
    }

    bool on_run_meta(const TrainRunMeta& m) {
        auto s = pod_str(m.run_name, 48);  if (!s.empty()) run_name = s;
        s = pod_str(m.algo_name, 32);      if (!s.empty()) algo_name = s;
        s = pod_str(m.env_name, 32);       if (!s.empty()) env_name = s;
        s = pod_str(m.metric0_name, 24);   if (!s.empty()) metric_names[0] = s;
        s = pod_str(m.metric1_name, 24);   if (!s.empty()) metric_names[1] = s;
        s = pod_str(m.metric2_name, 24);   if (!s.empty()) metric_names[2] = s;
        s = pod_str(m.metric3_name, 24);   if (!s.empty()) metric_names[3] = s;
        best_ckpt_path  = pod_str(m.best_ckpt_path, 128);
        eval_launch_cmd = pod_str(m.eval_launch_cmd, 128);
        return true;
    }

    bool on_train_step(const TrainStepFrame& f) {
        if (!has_step) ema_return = f.mean_return;
        else           ema_return = 0.85f * ema_return + 0.15f * f.mean_return;
        latest = f;
        has_step = true;
        HistPoint hp{
            f.iter, f.mean_return, ema_return, f.best_return,
            f.p10_return, f.p90_return,
            {f.metrics[0], f.metrics[1], f.metrics[2], f.metrics[3]},
            f.event_flag
        };
        history.push_back(hp);
        if (history.size() > 800) history.erase(history.begin());
        return true;
    }

    bool on_eval_run(const EvalRunFrame& e) {
        eval_runs.push_back(e);
        if (eval_runs.size() > 32) {
            eval_runs.erase(eval_runs.begin());
            if (selected_eval_idx > 0) selected_eval_idx -= 1;
        }
        return true;
    }

    void launch_external_3d_eval() {
        if (eval_launch_cmd.empty()) return;
        // Double-fork + close all inherited fds (>=3) so the child never inherits
        // our X11/Wayland/Vulkan/SDL sockets or blocks window close!
        pid_t pid = fork();
        if (pid == 0) {
            setsid();
            pid_t pid2 = fork();
            if (pid2 == 0) {
                int max_fd = static_cast<int>(sysconf(_SC_OPEN_MAX));
                if (max_fd < 0 || max_fd > 4096) max_fd = 4096;
                for (int fd = 3; fd < max_fd; ++fd) close(fd);
                int devnull = open("/dev/null", O_RDWR);
                if (devnull >= 0) {
                    dup2(devnull, STDIN_FILENO);
                    dup2(devnull, STDOUT_FILENO);
                    dup2(devnull, STDERR_FILENO);
                    if (devnull > 2) close(devnull);
                }
                execl("/bin/sh", "sh", "-c", eval_launch_cmd.c_str(), static_cast<char*>(nullptr));
                _exit(127);
            }
            _exit(0);
        } else if (pid > 0) {
            waitpid(pid, nullptr, 0);
        }
    }

    void render_eval_3d(const EvalRunFrame& er, const UiRect& vp) {
        glEnable(GL_SCISSOR_TEST);
        int sx = static_cast<int>(vp.x);
        int sy = height - static_cast<int>(vp.y + vp.h);
        int sw = std::max(1, static_cast<int>(vp.w));
        int sh = std::max(1, static_cast<int>(vp.h));
        glScissor(sx, sy, sw, sh);
        glViewport(sx, sy, sw, sh);

        glClearColor(0.03f, 0.045f, 0.075f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);

        // Auto-compute bounding center & radius of trajectory + landmarks
        Vec3 c{0, 0, 0};
        int cnt = 0;
        for (uint32_t i = 0; i < er.traj_count && i < 96; ++i) {
            c = c + Vec3{er.traj_pts[i].x, er.traj_pts[i].y, er.traj_pts[i].z};
            cnt++;
        }
        for (uint32_t i = 0; i < er.opp_count && i < 96; ++i) {
            c = c + Vec3{er.opp_pts[i].x, er.opp_pts[i].y, er.opp_pts[i].z};
            cnt++;
        }
        if (cnt > 0) c = c * (1.0f / static_cast<float>(cnt));

        float max_r = 45.0f;
        for (uint32_t i = 0; i < er.traj_count && i < 96; ++i) {
            Vec3 d = Vec3{er.traj_pts[i].x, er.traj_pts[i].y, er.traj_pts[i].z} - c;
            max_r = std::max(max_r, std::sqrt(dot3(d, d)));
        }
        for (uint32_t i = 0; i < er.opp_count && i < 96; ++i) {
            Vec3 d = Vec3{er.opp_pts[i].x, er.opp_pts[i].y, er.opp_pts[i].z} - c;
            max_r = std::max(max_r, std::sqrt(dot3(d, d)));
        }
        float cam_d = std::clamp(max_r * 2.15f * eval_zoom, 30.0f, 650.0f);

        glMatrixMode(GL_PROJECTION);
        set_perspective(50.0f, static_cast<float>(sw) / static_cast<float>(sh), 0.5f, 2000.0f);
        glMatrixMode(GL_MODELVIEW);
        Vec3 eye{
            c.x + cam_d * std::cos(eval_pitch) * std::cos(eval_yaw),
            c.y + cam_d * std::cos(eval_pitch) * std::sin(eval_yaw),
            c.z + cam_d * std::sin(eval_pitch)
        };
        set_look_at(eye, c, {0, 0, 1});

        // Subtle reference ground grid
        glLineWidth(1.0f);
        glColor4f(0.16f, 0.24f, 0.36f, 0.35f);
        float gspan = max_r * 1.15f;
        float gz = c.z - max_r * 0.45f;
        glBegin(GL_LINES);
        for (int i = -6; i <= 6; ++i) {
            float u = gspan * (static_cast<float>(i) / 6.0f);
            glVertex3f(c.x + u, c.y - gspan, gz); glVertex3f(c.x + u, c.y + gspan, gz);
            glVertex3f(c.x - gspan, c.y + u, gz); glVertex3f(c.x + gspan, c.y + u, gz);
        }
        glEnd();

        // Landmarks (asteroids, goals, gates)
        for (uint32_t i = 0; i < er.landmark_count && i < 16; ++i) {
            Vec3 lp{er.landmark_pts[i].x, er.landmark_pts[i].y, er.landmark_pts[i].z};
            float lr = std::max(er.landmark_radii[i], 3.0f);
            glLineWidth(1.2f);
            glColor4f(0.65f, 0.58f, 0.48f, 0.45f);
            draw_wire_sphere(lp, lr);
        }

        // Hero trajectory (cyan)
        if (er.traj_count > 1) {
            glLineWidth(2.6f);
            glBegin(GL_LINE_STRIP);
            for (uint32_t i = 0; i < er.traj_count && i < 96; ++i) {
                float u = static_cast<float>(i) / static_cast<float>(er.traj_count - 1);
                glColor4f(0.18f, 0.85f, 1.0f, 0.25f + 0.75f * u);
                glVertex3f(er.traj_pts[i].x, er.traj_pts[i].y, er.traj_pts[i].z);
            }
            glEnd();

            uint32_t pi = static_cast<uint32_t>(eval_play_phase * (er.traj_count - 1));
            pi = std::min(pi, er.traj_count - 1);
            Vec3 pp{er.traj_pts[pi].x, er.traj_pts[pi].y, er.traj_pts[pi].z};
            glLineWidth(2.2f);
            glColor4f(0.35f, 0.98f, 1.0f, 0.98f);
            draw_wire_sphere(pp, std::max(3.5f, max_r * 0.045f));
        }

        // Optional opponent/target trajectory (crimson)
        if (er.opp_count > 1) {
            glLineWidth(2.4f);
            glBegin(GL_LINE_STRIP);
            for (uint32_t i = 0; i < er.opp_count && i < 96; ++i) {
                float u = static_cast<float>(i) / static_cast<float>(er.opp_count - 1);
                glColor4f(1.0f, 0.34f, 0.30f, 0.25f + 0.75f * u);
                glVertex3f(er.opp_pts[i].x, er.opp_pts[i].y, er.opp_pts[i].z);
            }
            glEnd();

            uint32_t pi = static_cast<uint32_t>(eval_play_phase * (er.opp_count - 1));
            pi = std::min(pi, er.opp_count - 1);
            Vec3 pp{er.opp_pts[pi].x, er.opp_pts[pi].y, er.opp_pts[pi].z};
            glLineWidth(2.2f);
            glColor4f(1.0f, 0.42f, 0.35f, 0.98f);
            draw_wire_sphere(pp, std::max(3.5f, max_r * 0.045f));
        }

        glDisable(GL_DEPTH_TEST);
        glDisable(GL_SCISSOR_TEST);
        glViewport(0, 0, width, height);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(0, width, height, 0, -1, 1);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
    }

    bool tick(ccc::Context&) {
        eval_play_phase = std::fmod(eval_play_phase + 0.008f, 1.0f);
        if (!dragging_eval) eval_yaw += 0.004f;

        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) return false;
            if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_RESIZED) {
                width = ev.window.data1;
                height = ev.window.data2;
            }
            if (ev.type == SDL_MOUSEBUTTONDOWN && ev.button.button == SDL_BUTTON_LEFT) {
                int mx = ev.button.x, my = ev.button.y;
                if (hit(btn_launch_3d, mx, my)) {
                    launch_external_3d_eval();
                } else if (hit(btn_prev_eval, mx, my) && !eval_runs.empty()) {
                    if (selected_eval_idx < 0) selected_eval_idx = static_cast<int>(eval_runs.size()) - 1;
                    selected_eval_idx = std::max(0, selected_eval_idx - 1);
                } else if (hit(btn_next_eval, mx, my) && !eval_runs.empty()) {
                    if (selected_eval_idx >= 0) {
                        selected_eval_idx += 1;
                        if (selected_eval_idx >= static_cast<int>(eval_runs.size()) - 1) selected_eval_idx = -1;
                    }
                } else if (hit(eval_viewport, mx, my)) {
                    dragging_eval = true;
                    last_mx = mx; last_my = my;
                } else {
                    for (int t = 0; t < 4; ++t) {
                        if (hit(tab_rects[t], mx, my)) active_metric_tab = t;
                    }
                }
            }
            if (ev.type == SDL_MOUSEBUTTONUP && ev.button.button == SDL_BUTTON_LEFT) {
                dragging_eval = false;
            }
            if (ev.type == SDL_MOUSEMOTION && dragging_eval) {
                eval_yaw   -= (ev.motion.x - last_mx) * 0.01f;
                eval_pitch  = std::clamp(eval_pitch + (ev.motion.y - last_my) * 0.01f, -1.35f, 1.35f);
                last_mx = ev.motion.x; last_my = ev.motion.y;
            }
            if (ev.type == SDL_MOUSEWHEEL) {
                eval_zoom = std::clamp(eval_zoom * (ev.wheel.y > 0 ? 0.9f : 1.1f), 0.35f, 2.5f);
            }
            if (ev.type == SDL_KEYDOWN) {
                switch (ev.key.keysym.sym) {
                    case SDLK_1: active_metric_tab = 0; break;
                    case SDLK_2: active_metric_tab = 1; break;
                    case SDLK_3: active_metric_tab = 2; break;
                    case SDLK_4: active_metric_tab = 3; break;
                    case SDLK_v: launch_external_3d_eval(); break;
                    case SDLK_LEFT:
                        if (!eval_runs.empty()) {
                            if (selected_eval_idx < 0) selected_eval_idx = static_cast<int>(eval_runs.size()) - 1;
                            selected_eval_idx = std::max(0, selected_eval_idx - 1);
                        }
                        break;
                    case SDLK_RIGHT:
                        if (selected_eval_idx >= 0) {
                            selected_eval_idx += 1;
                            if (selected_eval_idx >= static_cast<int>(eval_runs.size()) - 1) selected_eval_idx = -1;
                        }
                        break;
                    case SDLK_ESCAPE: return false;
                    default: break;
                }
            }
        }

        glViewport(0, 0, width, height);
        glClearColor(0.032f, 0.044f, 0.072f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(0, width, height, 0, -1, 1);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();

        const float W = static_cast<float>(width);
        const float H = static_cast<float>(height);
        const float pad = 14.0f;

        // ---- Top Title & Control Bar ----
        const float top_h = 46.0f;
        draw_panel(pad, pad, W - 2 * pad, top_h);
        font_md.draw(pad + 14, pad + 14, run_name.c_str(), 0.96f, 0.98f, 1.0f);

        char badge[160];
        std::snprintf(badge, sizeof(badge), "ALGO: %s   |   ENV: %s", algo_name.c_str(), env_name.c_str());
        font_sm.draw(pad + 270, pad + 16, badge, 0.60f, 0.78f, 0.95f);

        btn_launch_3d = {W - pad - 210.0f, pad + 7.0f, 196.0f, 32.0f};
        bool has_cmd = !eval_launch_cmd.empty();
        draw_rect(btn_launch_3d.x, btn_launch_3d.y, btn_launch_3d.w, btn_launch_3d.h,
                  has_cmd ? 0.14f : 0.10f, has_cmd ? 0.45f : 0.14f, has_cmd ? 0.62f : 0.20f, 0.95f);
        font_sm.draw(btn_launch_3d.x + 14, btn_launch_3d.y + 9, "[V] Launch 3D Best Model", 0.96f, 0.98f, 1.0f);

        // ---- KPI Card Strip ----
        const float kpi_y = pad + top_h + 10.0f;
        const float kpi_h = 74.0f;
        const int n_cards = 5;
        const float cw = (W - pad * (n_cards + 1)) / n_cards;
        for (int i = 0; i < n_cards; ++i) {
            draw_panel(pad + i * (cw + pad), kpi_y, cw, kpi_h);
        }

        char buf[128];
        if (has_step) {
            // Card 0: Iteration
            font_sm.draw(pad + 12, kpi_y + 10, "Iteration", 0.56f, 0.70f, 0.86f);
            std::snprintf(buf, sizeof(buf), "%u", latest.iter);
            font_lg.draw(pad + 12, kpi_y + 28, buf, 0.96f, 0.98f, 1.0f);
            std::snprintf(buf, sizeof(buf), "Horizon: %u steps", latest.horizon_steps);
            font_sm.draw(pad + 12, kpi_y + 54, buf, 0.55f, 0.65f, 0.78f);

            // Card 1: Throughput
            float c1 = pad + 1 * (cw + pad);
            font_sm.draw(c1 + 12, kpi_y + 10, "GPU Throughput", 0.56f, 0.70f, 0.86f);
            std::snprintf(buf, sizeof(buf), "%.2fM / s", latest.env_steps_per_sec * 1e-6f);
            font_lg.draw(c1 + 12, kpi_y + 28, buf, 0.24f, 0.95f, 0.72f);
            std::snprintf(buf, sizeof(buf), "%.0f ms / iter", latest.iter_ms);
            font_sm.draw(c1 + 12, kpi_y + 54, buf, 0.55f, 0.65f, 0.78f);

            // Card 2: Parallelism
            float c2 = pad + 2 * (cw + pad);
            font_sm.draw(c2 + 12, kpi_y + 10, "Parallelism", 0.56f, 0.70f, 0.86f);
            std::snprintf(buf, sizeof(buf), "%u envs", latest.env_count);
            font_lg.draw(c2 + 12, kpi_y + 28, buf, 0.34f, 0.86f, 1.0f);
            std::snprintf(buf, sizeof(buf), "%.1fM total env-steps", latest.total_env_steps_m);
            font_sm.draw(c2 + 12, kpi_y + 54, buf, 0.55f, 0.65f, 0.78f);

            // Card 3: Episode Return
            float c3 = pad + 3 * (cw + pad);
            font_sm.draw(c3 + 12, kpi_y + 10, "Episode Return", 0.56f, 0.70f, 0.86f);
            std::snprintf(buf, sizeof(buf), "%+.1f", latest.mean_return);
            font_lg.draw(c3 + 12, kpi_y + 28, buf, 1.0f, 0.86f, 0.24f);
            std::snprintf(buf, sizeof(buf), "Best: %+.0f  |  EMA: %+.1f", latest.best_return, ema_return);
            font_sm.draw(c3 + 12, kpi_y + 54, buf, 0.55f, 0.65f, 0.78f);

            // Card 4: Custom Primary Metric
            float c4 = pad + 4 * (cw + pad);
            font_sm.draw(c4 + 12, kpi_y + 10, metric_names[0].c_str(), 0.56f, 0.70f, 0.86f);
            std::snprintf(buf, sizeof(buf), "%.2f", latest.metrics[0]);
            font_lg.draw(c4 + 12, kpi_y + 28, buf, 0.86f, 0.52f, 1.0f);
            std::snprintf(buf, sizeof(buf), "%s: %.2f", metric_names[1].c_str(), latest.metrics[1]);
            font_sm.draw(c4 + 12, kpi_y + 54, buf, 0.55f, 0.65f, 0.78f);
        } else {
            font_md.draw(pad + 18, kpi_y + 28, "Waiting for live training telemetry...", 0.65f, 0.80f, 0.96f);
        }

        // ---- Main Split: Left = Charts (56%), Right = Best Model Eval 3D + Heatmap (44%) ----
        const float body_y = kpi_y + kpi_h + 10.0f;
        const float body_h = H - body_y - pad;
        const float left_w = (W - pad * 3.0f) * 0.56f;
        const float right_x = pad * 2.0f + left_w;
        const float right_w = W - right_x - pad;

        const float ret_h = body_h * 0.54f - 5.0f;
        const float met_y = body_y + ret_h + 10.0f;
        const float met_h = body_h - ret_h - 10.0f;

        const float eval_h = body_h * 0.54f - 5.0f;
        const float heat_y = body_y + eval_h + 10.0f;
        const float heat_h = body_h - eval_h - 10.0f;

        draw_panel(pad, body_y, left_w, ret_h);
        draw_panel(pad, met_y, left_w, met_h);
        draw_panel(right_x, body_y, right_w, eval_h);
        draw_panel(right_x, heat_y, right_w, heat_h);

        // ---- Left Top: Return Curve ----
        font_md.draw(pad + 14, body_y + 10, "Episode Return", 0.90f, 0.94f, 1.0f);
        font_sm.draw(pad + 150, body_y + 12, "Cyan: Mean   Gold: EMA   Shaded: P10-P90   Purple: Milestone", 0.55f, 0.68f, 0.82f);
        if (history.size() >= 2) {
            float px0 = pad + 58.0f, py0 = body_y + 36.0f;
            float pw = left_w - 72.0f, ph = ret_h - 50.0f;
            float ymin = 1e9f, ymax = -1e9f;
            for (const auto& h : history) {
                ymin = std::min(ymin, std::min(h.p10_r, h.mean_r));
                ymax = std::max(ymax, std::max(h.p90_r, h.mean_r));
            }
            float mrg = std::max((ymax - ymin) * 0.12f, 15.0f);
            ymin -= mrg; ymax += mrg;
            auto map_y = [&](float v) { return py0 + ph * (1.0f - (v - ymin) / (ymax - ymin)); };
            auto map_x = [&](size_t i) { return px0 + pw * static_cast<float>(i) / static_cast<float>(history.size() - 1); };

            for (int g = 0; g <= 4; ++g) {
                float frac = static_cast<float>(g) / 4.0f;
                float y = py0 + ph * frac;
                float val = ymax - frac * (ymax - ymin);
                glColor4f(0.16f, 0.22f, 0.32f, 0.65f);
                glLineWidth(1.0f);
                glBegin(GL_LINES); glVertex2f(px0, y); glVertex2f(px0 + pw, y); glEnd();
                std::snprintf(buf, sizeof(buf), "%.0f", val);
                font_mono.draw(pad + 8, y - 7, buf, 0.55f, 0.66f, 0.78f);
            }

            glColor4f(0.20f, 0.72f, 0.96f, 0.16f);
            glBegin(GL_QUAD_STRIP);
            for (size_t i = 0; i < history.size(); ++i) {
                float x = map_x(i);
                glVertex2f(x, map_y(history[i].p90_r));
                glVertex2f(x, map_y(history[i].p10_r));
            }
            glEnd();

            glLineWidth(1.2f);
            glBegin(GL_LINES);
            for (size_t i = 0; i < history.size(); ++i) {
                if (history[i].event_flag == 2u) {
                    glColor4f(0.76f, 0.36f, 1.0f, 0.55f);
                    float x = map_x(i); glVertex2f(x, py0); glVertex2f(x, py0 + ph);
                } else if (history[i].event_flag == 1u) {
                    glColor4f(0.25f, 0.92f, 0.55f, 0.30f);
                    float x = map_x(i); glVertex2f(x, py0); glVertex2f(x, py0 + ph);
                }
            }
            glEnd();

            glColor4f(0.22f, 0.85f, 1.0f, 0.85f);
            glLineWidth(1.8f);
            glBegin(GL_LINE_STRIP);
            for (size_t i = 0; i < history.size(); ++i) glVertex2f(map_x(i), map_y(history[i].mean_r));
            glEnd();

            glColor4f(1.0f, 0.86f, 0.20f, 0.98f);
            glLineWidth(2.6f);
            glBegin(GL_LINE_STRIP);
            for (size_t i = 0; i < history.size(); ++i) glVertex2f(map_x(i), map_y(history[i].ema_r));
            glEnd();
        }

        // ---- Left Bottom: Generic Selectable Custom Metric Plot ----
        float tx = pad + 12.0f;
        for (int t = 0; t < 4; ++t) {
            float tw = std::max(105.0f, font_sm.measure_w(metric_names[t].c_str()) + 22.0f);
            tab_rects[t] = {tx, met_y + 8.0f, tw, 24.0f};
            bool sel = (t == active_metric_tab);
            draw_rect(tx, met_y + 8.0f, tw, 24.0f,
                      sel ? 0.22f : 0.10f, sel ? 0.34f : 0.14f, sel ? 0.52f : 0.22f, 0.95f);
            font_sm.draw(tx + 10, met_y + 13, metric_names[t].c_str(),
                         sel ? 0.98f : 0.65f, sel ? 0.98f : 0.74f, sel ? 1.0f : 0.85f);
            tx += tw + 8.0f;
        }
        if (history.size() >= 2) {
            float px0 = pad + 58.0f, py0 = met_y + 42.0f;
            float pw = left_w - 72.0f, ph = met_h - 56.0f;
            float ymin = 1e9f, ymax = -1e9f;
            for (const auto& h : history) {
                float v = h.metrics[active_metric_tab];
                ymin = std::min(ymin, v);
                ymax = std::max(ymax, v);
            }
            float mrg = std::max((ymax - ymin) * 0.15f, 0.5f);
            ymin -= mrg; ymax += mrg;
            auto map_y = [&](float v) { return py0 + ph * (1.0f - (v - ymin) / (ymax - ymin)); };
            auto map_x = [&](size_t i) { return px0 + pw * static_cast<float>(i) / static_cast<float>(history.size() - 1); };

            for (int g = 0; g <= 3; ++g) {
                float frac = static_cast<float>(g) / 3.0f;
                float y = py0 + ph * frac;
                float val = ymax - frac * (ymax - ymin);
                glColor4f(0.16f, 0.22f, 0.32f, 0.65f);
                glLineWidth(1.0f);
                glBegin(GL_LINES); glVertex2f(px0, y); glVertex2f(px0 + pw, y); glEnd();
                std::snprintf(buf, sizeof(buf), "%.1f", val);
                font_mono.draw(pad + 8, y - 7, buf, 0.55f, 0.66f, 0.78f);
            }

            glColor4f(0.86f, 0.50f, 1.0f, 0.95f);
            glLineWidth(2.4f);
            glBegin(GL_LINE_STRIP);
            for (size_t i = 0; i < history.size(); ++i) {
                glVertex2f(map_x(i), map_y(history[i].metrics[active_metric_tab]));
            }
            glEnd();
        }

        // ---- Right Top: Latest Best Model Run (Generic 3D Trajectory Preview) ----
        font_md.draw(right_x + 14, body_y + 10, "Best Model Trajectory Preview", 0.90f, 0.95f, 1.0f);
        btn_prev_eval = {right_x + right_w - 134.0f, body_y + 7.0f, 58.0f, 24.0f};
        btn_next_eval = {right_x + right_w - 70.0f,  body_y + 7.0f, 58.0f, 24.0f};
        draw_rect(btn_prev_eval.x, btn_prev_eval.y, btn_prev_eval.w, btn_prev_eval.h, 0.12f, 0.18f, 0.28f, 0.95f);
        draw_rect(btn_next_eval.x, btn_next_eval.y, btn_next_eval.w, btn_next_eval.h, 0.12f, 0.18f, 0.28f, 0.95f);
        font_sm.draw(btn_prev_eval.x + 12, btn_prev_eval.y + 5, "< Prev", 0.85f, 0.92f, 1.0f);
        font_sm.draw(btn_next_eval.x + 12, btn_next_eval.y + 5, "Next >", 0.85f, 0.92f, 1.0f);

        eval_viewport = {right_x + 10.0f, body_y + 36.0f, right_w - 20.0f, eval_h - 68.0f};
        if (!eval_runs.empty()) {
            int idx = (selected_eval_idx < 0 || selected_eval_idx >= static_cast<int>(eval_runs.size()))
                ? static_cast<int>(eval_runs.size()) - 1 : selected_eval_idx;
            const auto& er = eval_runs[idx];
            render_eval_3d(er, eval_viewport);
            std::string sum = pod_str(er.summary, 64);
            std::snprintf(buf, sizeof(buf), "[%d/%zu] Iter %u | %s",
                          idx + 1, eval_runs.size(), er.iter, sum.c_str());
            font_mono.draw(right_x + 14, body_y + eval_h - 24.0f, buf,
                           er.success ? 0.35f : 0.95f, er.success ? 0.96f : 0.78f, er.success ? 0.58f : 0.35f);
        } else {
            draw_rect(eval_viewport.x, eval_viewport.y, eval_viewport.w, eval_viewport.h, 0.035f, 0.05f, 0.08f, 1.0f);
            font_sm.draw(eval_viewport.x + 20, eval_viewport.y + eval_viewport.h * 0.45f,
                         "Waiting for first best-model evaluation rollout...", 0.55f, 0.68f, 0.82f);
        }

        // ---- Right Bottom: Live GPU Parallelism Heatmap ----
        std::snprintf(buf, sizeof(buf), "Parallel Population Heatmap (%u live cells)",
                      has_step ? latest.heatmap_count : 0u);
        font_md.draw(right_x + 14, heat_y + 10, buf, 0.90f, 0.94f, 1.0f);
        if (has_step && latest.heatmap_count > 0) {
            float hx0 = right_x + 12.0f, hy0 = heat_y + 34.0f;
            float hw = right_w - 24.0f, hh = heat_h - 66.0f;
            uint32_t hcnt = std::min<uint32_t>(latest.heatmap_count, 2048u);
            uint32_t cols = (hcnt <= 1024u) ? 32u : 64u;
            uint32_t rows = (hcnt + cols - 1u) / cols;
            float cell_w = hw / static_cast<float>(cols);
            float cell_h = hh / static_cast<float>(std::max(1u, rows));

            glBegin(GL_QUADS);
            for (uint32_t i = 0; i < hcnt; ++i) {
                uint32_t c = i % cols, r = i / cols;
                float cr, cg, cb;
                heatmap_color(static_cast<float>(latest.heatmap[i]) / 255.0f, cr, cg, cb);
                glColor4f(cr, cg, cb, 0.95f);
                float x0 = hx0 + c * cell_w + 0.4f;
                float y0 = hy0 + r * cell_h + 0.4f;
                glVertex2f(x0, y0); glVertex2f(x0 + cell_w - 0.8f, y0);
                glVertex2f(x0 + cell_w - 0.8f, y0 + cell_h - 0.8f); glVertex2f(x0, y0 + cell_h - 0.8f);
            }
            glEnd();

            std::snprintf(buf, sizeof(buf), "P10: %+.0f   P50: %+.0f   P90: %+.0f",
                          latest.p10_return, latest.p50_return, latest.p90_return);
            font_mono.draw(hx0, hy0 + hh + 8.0f, buf, 0.72f, 0.84f, 0.96f);
        }

        SDL_GL_SwapWindow(window);
        return true;
    }
};

CCC_REGISTER_PLUGIN(RlTrainDashboard)
