#include "ccc/plugin_cpp.hpp"
#include "space_train_viz.h"

#include <GL/gl.h>
#include <SDL.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace space_train_viz::v1;

namespace {

// Compact 5x7 uppercase + digit bitmap font (7 rows, low 5 bits = columns left->right)
const uint8_t* glyph_rows(char ch) {
    static const uint8_t kBlank[7] = {0,0,0,0,0,0,0};
    static const uint8_t k0[7] = {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E};
    static const uint8_t k1[7] = {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E};
    static const uint8_t k2[7] = {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F};
    static const uint8_t k3[7] = {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E};
    static const uint8_t k4[7] = {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02};
    static const uint8_t k5[7] = {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E};
    static const uint8_t k6[7] = {0x0E,0x10,0x1E,0x11,0x11,0x11,0x0E};
    static const uint8_t k7[7] = {0x1F,0x01,0x02,0x04,0x08,0x08,0x08};
    static const uint8_t k8[7] = {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E};
    static const uint8_t k9[7] = {0x0E,0x11,0x11,0x0F,0x01,0x01,0x0E};
    static const uint8_t kA[7] = {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11};
    static const uint8_t kB[7] = {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E};
    static const uint8_t kC[7] = {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E};
    static const uint8_t kD[7] = {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C};
    static const uint8_t kE[7] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F};
    static const uint8_t kF[7] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10};
    static const uint8_t kG[7] = {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F};
    static const uint8_t kH[7] = {0x11,0x11,0x11,0x1F,0x11,0x11,0x11};
    static const uint8_t kI[7] = {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E};
    static const uint8_t kJ[7] = {0x07,0x02,0x02,0x02,0x12,0x12,0x0C};
    static const uint8_t kK[7] = {0x11,0x12,0x14,0x18,0x14,0x12,0x11};
    static const uint8_t kL[7] = {0x10,0x10,0x10,0x10,0x10,0x10,0x1F};
    static const uint8_t kM[7] = {0x11,0x1B,0x15,0x15,0x11,0x11,0x11};
    static const uint8_t kN[7] = {0x11,0x19,0x15,0x13,0x11,0x11,0x11};
    static const uint8_t kO[7] = {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E};
    static const uint8_t kP[7] = {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10};
    static const uint8_t kQ[7] = {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D};
    static const uint8_t kR[7] = {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11};
    static const uint8_t kS[7] = {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E};
    static const uint8_t kT[7] = {0x1F,0x04,0x04,0x04,0x04,0x04,0x04};
    static const uint8_t kU[7] = {0x11,0x11,0x11,0x11,0x11,0x11,0x0E};
    static const uint8_t kV[7] = {0x11,0x11,0x11,0x11,0x11,0x0A,0x04};
    static const uint8_t kW[7] = {0x11,0x11,0x11,0x15,0x15,0x1B,0x11};
    static const uint8_t kX[7] = {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11};
    static const uint8_t kY[7] = {0x11,0x11,0x0A,0x04,0x04,0x04,0x04};
    static const uint8_t kZ[7] = {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F};
    static const uint8_t kDot[7]   = {0,0,0,0,0,0x0C,0x0C};
    static const uint8_t kMinus[7] = {0,0,0,0x1F,0,0,0};
    static const uint8_t kPlus[7]  = {0,0x04,0x04,0x1F,0x04,0x04,0};
    static const uint8_t kColon[7] = {0,0x0C,0x0C,0,0x0C,0x0C,0};
    static const uint8_t kSlash[7] = {0x01,0x02,0x02,0x04,0x08,0x08,0x10};
    static const uint8_t kPct[7]   = {0x19,0x1A,0x02,0x04,0x08,0x0B,0x13};
    static const uint8_t kLP[7]    = {0x02,0x04,0x08,0x08,0x08,0x04,0x02};
    static const uint8_t kRP[7]    = {0x08,0x04,0x02,0x02,0x02,0x04,0x08};

    char u = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    switch (u) {
        case '0': return k0; case '1': return k1; case '2': return k2; case '3': return k3; case '4': return k4;
        case '5': return k5; case '6': return k6; case '7': return k7; case '8': return k8; case '9': return k9;
        case 'A': return kA; case 'B': return kB; case 'C': return kC; case 'D': return kD; case 'E': return kE;
        case 'F': return kF; case 'G': return kG; case 'H': return kH; case 'I': return kI; case 'J': return kJ;
        case 'K': return kK; case 'L': return kL; case 'M': return kM; case 'N': return kN; case 'O': return kO;
        case 'P': return kP; case 'Q': return kQ; case 'R': return kR; case 'S': return kS; case 'T': return kT;
        case 'U': return kU; case 'V': return kV; case 'W': return kW; case 'X': return kX; case 'Y': return kY;
        case 'Z': return kZ;
        case '.': return kDot; case '-': return kMinus; case '+': return kPlus;
        case ':': return kColon; case '/': return kSlash; case '%': return kPct;
        case '(': return kLP; case ')': return kRP;
        default:  return kBlank;
    }
}

void draw_text(float x, float y, float px, const char* s, float r, float g, float b, float a = 0.95f) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    float cx = x;
    for (const char* p = s; *p; ++p) {
        const uint8_t* rows = glyph_rows(*p);
        for (int row = 0; row < 7; ++row) {
            uint8_t bits = rows[row];
            for (int col = 0; col < 5; ++col) {
                if (bits & (1u << (4 - col))) {
                    float x0 = cx + col * px;
                    float y0 = y + row * px;
                    glVertex2f(x0, y0);
                    glVertex2f(x0 + px, y0);
                    glVertex2f(x0 + px, y0 + px);
                    glVertex2f(x0, y0 + px);
                }
            }
        }
        cx += 6.0f * px;
    }
    glEnd();
}

void draw_panel(float x, float y, float w, float h) {
    glColor4f(0.06f, 0.09f, 0.14f, 0.95f);
    glBegin(GL_QUADS);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
    glColor4f(0.18f, 0.27f, 0.40f, 0.85f);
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
        g = 0.12f * (1.0f - u) + 0.16f * u;
        b = 0.18f * (1.0f - u) + 0.36f * u;
    } else if (t < 0.65f) {
        float u = (t - 0.25f) / 0.40f;
        r = 0.14f * (1.0f - u) + 0.10f * u;
        g = 0.16f * (1.0f - u) + 0.72f * u;
        b = 0.36f * (1.0f - u) + 0.88f * u;
    } else {
        float u = (t - 0.65f) / 0.35f;
        r = 0.10f * (1.0f - u) + 1.00f * u;
        g = 0.72f * (1.0f - u) + 0.88f * u;
        b = 0.88f * (1.0f - u) + 0.20f * u;
    }
}

struct HistPoint {
    uint32_t iter;
    float mean_r;
    float ema_r;
    float best_r;
    float p10_r;
    float p90_r;
    float win_rate;
    bool  promoted;
};

} // namespace

struct TrainVizGl {
    static constexpr const char* kName = "train_viz_gl";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("train_sink", SPACE_TRAIN_VIZ_V1_CONTRACT_REF)
        );
    }

    SDL_Window* window = nullptr;
    SDL_GLContext gl_ctx = nullptr;
    int width = 1280;
    int height = 720;

    TrainMetricsFrame latest{};
    bool has_data = false;
    float ema_return = 0.0f;
    std::vector<HistPoint> history;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        width  = static_cast<int>(cfg.i64("width", 1280));
        height = static_cast<int>(cfg.i64("height", 720));
        return ctx.provide<ISpaceTrainVizSink>("train_sink", this);
    }

    bool on_thread_start(ccc::Context& ctx) {
        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            ctx.error(SDL_GetError());
            return false;
        }
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        window = SDL_CreateWindow("ccc GPU-RL Live Training Dashboard",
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
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (gl_ctx) SDL_GL_DeleteContext(gl_ctx);
        if (window) SDL_DestroyWindow(window);
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
    }

    bool on_train_metrics(const TrainMetricsFrame& f) {
        if (!has_data) ema_return = f.mean_return;
        else           ema_return = 0.85f * ema_return + 0.15f * f.mean_return;
        latest = f;
        has_data = true;
        history.push_back({
            f.iter, f.mean_return, ema_return, f.best_return,
            f.p10_return, f.p90_return, f.win_rate, f.promoted != 0
        });
        if (history.size() > 600) history.erase(history.begin());
        return true;
    }

    bool tick(ccc::Context&) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) return false;
            if (ev.type == SDL_WINDOWEVENT && ev.window.event == SDL_WINDOWEVENT_RESIZED) {
                width = ev.window.data1;
                height = ev.window.data2;
            }
            if (ev.type == SDL_KEYDOWN && ev.key.keysym.sym == SDLK_ESCAPE) return false;
        }

        glViewport(0, 0, width, height);
        glClearColor(0.03f, 0.045f, 0.08f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(0, width, height, 0, -1, 1);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();

        const float W = static_cast<float>(width);
        const float H = static_cast<float>(height);
        const float pad = 16.0f;
        const float hdr_h = 84.0f;

        // Top KPI Header Cards
        const int n_cards = 5;
        const float cw = (W - pad * (n_cards + 1)) / n_cards;
        for (int i = 0; i < n_cards; ++i) {
            draw_panel(pad + i * (cw + pad), pad, cw, hdr_h);
        }

        char buf[128];
        if (!has_data) {
            draw_text(pad + 16, pad + 32, 2.5f, "WAITING FOR GPU RL METRICS...", 0.6f, 0.8f, 1.0f);
            SDL_GL_SwapWindow(window);
            return true;
        }

        // Card 0: Mode & Iter
        draw_text(pad + 12, pad + 12, 1.8f, latest.mode ? "1V1 DOGFIGHT LEAGUE" : "SOLO ORBITAL ACROBAT", 0.55f, 0.72f, 0.92f);
        std::snprintf(buf, sizeof(buf), "ITER %u", latest.iter);
        draw_text(pad + 12, pad + 42, 3.0f, buf, 0.95f, 0.98f, 1.0f);

        // Card 1: GPU Throughput
        float c1 = pad + 1 * (cw + pad);
        draw_text(c1 + 12, pad + 12, 1.8f, "GPU THROUGHPUT", 0.55f, 0.72f, 0.92f);
        std::snprintf(buf, sizeof(buf), "%.2fM/S", latest.env_steps_per_sec * 1e-6f);
        draw_text(c1 + 12, pad + 38, 2.8f, buf, 0.22f, 0.95f, 0.75f);
        std::snprintf(buf, sizeof(buf), "%.0fMS/ITER", latest.iter_ms);
        draw_text(c1 + 12, pad + 64, 1.6f, buf, 0.65f, 0.75f, 0.85f);

        // Card 2: Parallelism & Total Steps
        float c2 = pad + 2 * (cw + pad);
        draw_text(c2 + 12, pad + 12, 1.8f, "PARALLELISM", 0.55f, 0.72f, 0.92f);
        std::snprintf(buf, sizeof(buf), "%u ENVS", latest.env_count);
        draw_text(c2 + 12, pad + 38, 2.8f, buf, 0.35f, 0.85f, 1.0f);
        std::snprintf(buf, sizeof(buf), "%.1fM TOTAL STEPS", latest.total_env_steps_m);
        draw_text(c2 + 12, pad + 64, 1.6f, buf, 0.65f, 0.75f, 0.85f);

        // Card 3: Mean / Best Return
        float c3 = pad + 3 * (cw + pad);
        draw_text(c3 + 12, pad + 12, 1.8f, "EPISODE RETURN", 0.55f, 0.72f, 0.92f);
        std::snprintf(buf, sizeof(buf), "%+.1f", latest.mean_return);
        draw_text(c3 + 12, pad + 38, 2.8f, buf, 1.0f, 0.86f, 0.22f);
        std::snprintf(buf, sizeof(buf), "BEST %+.0f", latest.best_return);
        draw_text(c3 + 12, pad + 64, 1.6f, buf, 0.40f, 0.95f, 0.55f);

        // Card 4: Win Rate & League
        float c4 = pad + 4 * (cw + pad);
        draw_text(c4 + 12, pad + 12, 1.8f, latest.mode ? "WIN RATE / LEAGUE" : "POSITIVE RATE", 0.55f, 0.72f, 0.92f);
        std::snprintf(buf, sizeof(buf), "%.1f%%", latest.win_rate * 100.0f);
        draw_text(c4 + 12, pad + 38, 2.8f, buf, 0.85f, 0.50f, 1.0f);
        if (latest.mode) {
            std::snprintf(buf, sizeof(buf), "LEAGUE POOL %u/16", latest.league_pool);
            draw_text(c4 + 12, pad + 64, 1.6f, buf, 0.75f, 0.65f, 0.95f);
        } else {
            std::snprintf(buf, sizeof(buf), "HORIZON %u STEPS", latest.horizon_steps);
            draw_text(c4 + 12, pad + 64, 1.6f, buf, 0.65f, 0.75f, 0.85f);
        }

        // Main Split: Left = Curves (58%), Right = Parallelism Heatmap (42%)
        const float body_y = hdr_h + pad * 2.0f;
        const float body_h = H - body_y - pad;
        const float left_w = (W - pad * 3.0f) * 0.58f;
        const float right_x = pad * 2.0f + left_w;
        const float right_w = W - right_x - pad;

        const float ret_h = body_h * 0.58f - pad * 0.5f;
        const float win_y = body_y + ret_h + pad;
        const float win_h = body_h - ret_h - pad;

        draw_panel(pad, body_y, left_w, ret_h);
        draw_panel(pad, win_y, left_w, win_h);
        draw_panel(right_x, body_y, right_w, body_h);

        // ---- Plot 1: Episode Return Curve ----
        draw_text(pad + 14, body_y + 12, 1.8f, "RETURN CURVE (CYAN:MEAN  GOLD:EMA  BAND:P10-P90)", 0.75f, 0.85f, 0.96f);
        if (history.size() >= 2) {
            float px0 = pad + 56.0f, py0 = body_y + 38.0f;
            float pw = left_w - 72.0f, ph = ret_h - 54.0f;
            float ymin = 1e9f, ymax = -1e9f;
            for (const auto& h : history) {
                ymin = std::min(ymin, std::min(h.p10_r, h.mean_r));
                ymax = std::max(ymax, std::max(h.p90_r, h.mean_r));
            }
            float margin = std::max((ymax - ymin) * 0.12f, 20.0f);
            ymin -= margin; ymax += margin;
            auto map_y = [&](float v) { return py0 + ph * (1.0f - (v - ymin) / (ymax - ymin)); };
            auto map_x = [&](size_t i) { return px0 + pw * static_cast<float>(i) / static_cast<float>(history.size() - 1); };

            // Grid lines + labels
            for (int g = 0; g <= 4; ++g) {
                float frac = static_cast<float>(g) / 4.0f;
                float y = py0 + ph * frac;
                float val = ymax - frac * (ymax - ymin);
                glColor4f(0.16f, 0.22f, 0.32f, 0.65f);
                glLineWidth(1.0f);
                glBegin(GL_LINES);
                glVertex2f(px0, y); glVertex2f(px0 + pw, y);
                glEnd();
                std::snprintf(buf, sizeof(buf), "%.0f", val);
                draw_text(pad + 8, y - 5, 1.3f, buf, 0.55f, 0.65f, 0.78f);
            }

            // P10..P90 Shaded Band
            glColor4f(0.20f, 0.70f, 0.95f, 0.16f);
            glBegin(GL_QUAD_STRIP);
            for (size_t i = 0; i < history.size(); ++i) {
                float x = map_x(i);
                glVertex2f(x, map_y(history[i].p90_r));
                glVertex2f(x, map_y(history[i].p10_r));
            }
            glEnd();

            // League promotion markers
            glColor4f(0.75f, 0.35f, 1.0f, 0.45f);
            glLineWidth(1.2f);
            glBegin(GL_LINES);
            for (size_t i = 0; i < history.size(); ++i) {
                if (history[i].promoted) {
                    float x = map_x(i);
                    glVertex2f(x, py0); glVertex2f(x, py0 + ph);
                }
            }
            glEnd();

            // Mean return (cyan)
            glColor4f(0.20f, 0.85f, 1.0f, 0.85f);
            glLineWidth(1.8f);
            glBegin(GL_LINE_STRIP);
            for (size_t i = 0; i < history.size(); ++i) {
                glVertex2f(map_x(i), map_y(history[i].mean_r));
            }
            glEnd();

            // EMA return (gold)
            glColor4f(1.0f, 0.85f, 0.18f, 0.98f);
            glLineWidth(2.8f);
            glBegin(GL_LINE_STRIP);
            for (size_t i = 0; i < history.size(); ++i) {
                glVertex2f(map_x(i), map_y(history[i].ema_r));
            }
            glEnd();
        }

        // ---- Plot 2: Win Rate / Survival Curve ----
        draw_text(pad + 14, win_y + 12, 1.8f, latest.mode ? "1V1 WIN RATE VS LEAGUE + ACE (50% PARITY LINE)" : "POSITIVE RETURN RATE (0% - 100%)", 0.75f, 0.85f, 0.96f);
        if (history.size() >= 2) {
            float px0 = pad + 56.0f, py0 = win_y + 38.0f;
            float pw = left_w - 72.0f, ph = win_h - 52.0f;
            auto map_y = [&](float v) { return py0 + ph * (1.0f - std::clamp(v, 0.0f, 1.0f)); };
            auto map_x = [&](size_t i) { return px0 + pw * static_cast<float>(i) / static_cast<float>(history.size() - 1); };

            for (int g = 0; g <= 2; ++g) {
                float val = 1.0f - 0.5f * g;
                float y = map_y(val);
                glColor4f(g == 1 ? 0.55f : 0.16f, g == 1 ? 0.55f : 0.22f, g == 1 ? 0.35f : 0.32f, 0.75f);
                glLineWidth(g == 1 ? 1.5f : 1.0f);
                glBegin(GL_LINES);
                glVertex2f(px0, y); glVertex2f(px0 + pw, y);
                glEnd();
                std::snprintf(buf, sizeof(buf), "%.0f%%", val * 100.0f);
                draw_text(pad + 10, y - 5, 1.3f, buf, 0.55f, 0.65f, 0.78f);
            }

            glColor4f(0.85f, 0.45f, 1.0f, 0.95f);
            glLineWidth(2.6f);
            glBegin(GL_LINE_STRIP);
            for (size_t i = 0; i < history.size(); ++i) {
                glVertex2f(map_x(i), map_y(history[i].win_rate));
            }
            glEnd();
        }

        // ---- Right Panel: 64x32 GPU Parallelism Heatmap ----
        std::snprintf(buf, sizeof(buf), "PARALLELISM HEATMAP (%u LIVE %s)",
                      latest.heatmap_count, latest.mode ? "MATCHES" : "SHIPS");
        draw_text(right_x + 14, body_y + 12, 1.8f, buf, 0.75f, 0.85f, 0.96f);

        const float hx0 = right_x + 14.0f;
        const float hy0 = body_y + 38.0f;
        const float hw  = right_w - 28.0f;
        const float hh  = body_h - 86.0f;

        uint32_t hcnt = std::min<uint32_t>(latest.heatmap_count, 2048u);
        uint32_t cols = (hcnt <= 1024u) ? 32u : 64u;
        uint32_t rows = (hcnt + cols - 1u) / cols;
        float cell_w = hw / static_cast<float>(cols);
        float cell_h = hh / static_cast<float>(std::max(1u, rows));

        glBegin(GL_QUADS);
        for (uint32_t i = 0; i < hcnt; ++i) {
            uint32_t c = i % cols;
            uint32_t r = i / cols;
            float cr, cg, cb;
            heatmap_color(static_cast<float>(latest.heatmap[i]) / 255.0f, cr, cg, cb);
            glColor4f(cr, cg, cb, 0.95f);
            float x0 = hx0 + c * cell_w + 0.5f;
            float y0 = hy0 + r * cell_h + 0.5f;
            glVertex2f(x0, y0);
            glVertex2f(x0 + cell_w - 1.0f, y0);
            glVertex2f(x0 + cell_w - 1.0f, y0 + cell_h - 1.0f);
            glVertex2f(x0, y0 + cell_h - 1.0f);
        }
        glEnd();

        // Bottom legend + percentiles
        std::snprintf(buf, sizeof(buf), "P10: %+.0f   P50: %+.0f   P90: %+.0f",
                      latest.p10_return, latest.p50_return, latest.p90_return);
        draw_text(hx0, hy0 + hh + 14.0f, 1.6f, buf, 0.72f, 0.84f, 0.95f);

        // Colorbar legend
        float lx = hx0, ly = hy0 + hh + 34.0f, lw = hw;
        glBegin(GL_QUAD_STRIP);
        for (int i = 0; i <= 32; ++i) {
            float u = static_cast<float>(i) / 32.0f;
            float cr, cg, cb;
            heatmap_color(u, cr, cg, cb);
            glColor4f(cr, cg, cb, 0.95f);
            glVertex2f(lx + u * lw, ly);
            glVertex2f(lx + u * lw, ly + 8.0f);
        }
        glEnd();

        SDL_GL_SwapWindow(window);
        return true;
    }
};

CCC_REGISTER_PLUGIN(TrainVizGl)
