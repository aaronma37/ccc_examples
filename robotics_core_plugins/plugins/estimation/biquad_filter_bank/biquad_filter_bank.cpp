#include "ccc/plugin_cpp.hpp"
#include "signal_filter.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

using namespace signal_filter::v1;

namespace {
constexpr uint32_t kChannels = 32, kWindow = 64, kStages = 4;
struct Biquad { float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0; };
struct Channel {
    bool configured = false;
    FilterDesign design{};
    float last = 0, onepole_alpha = 1;
    Biquad stages[kStages]{};
    float history[kWindow]{};
    uint32_t history_count = 0, history_next = 0;
};
bool finite(float v) { return std::isfinite(v); }
}

struct BiquadFilterBank {
    static constexpr const char* kName = "biquad_filter_bank";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("filter_api", SIGNAL_FILTER_V1_CONTRACT_REF));
    }
    Channel channels[kChannels]{};
    bool init(ccc::Context& ctx, ccc::Config&) { return ctx.provide<ISignalFilter>("filter_api", this); }

    bool configure_channel(FilterDesign d) {
        if (d.channel_id >= kChannels || d.kind > 8 || !finite(d.initial_value)) return false;
        if (d.kind == 0) {
            channels[d.channel_id] = Channel{};
            Channel& c = channels[d.channel_id]; c.configured = true; c.design = d; c.last = d.initial_value; return true;
        }
        if (!finite(d.sample_rate_hz) || d.sample_rate_hz <= 0.0f ||
            !finite(d.cutoff_hz) || d.cutoff_hz <= 0.0f || d.cutoff_hz >= 0.5f * d.sample_rate_hz) return false;
        if ((d.kind == 6 || d.kind == 7) && (d.order == 0 || d.order > kWindow)) return false;
        if (d.kind == 8 && (d.order == 0 || d.order > 8)) return false;
        if (d.kind != 6 && d.kind != 7 && d.kind != 8 && d.order > 1) return false;
        if ((d.kind == 4) && d.cutoff_hz <= 0.0f) return false;
        const float q = finite(d.q_factor) && d.q_factor > 0.0f ? d.q_factor : 0.70710678f;
        Channel c{}; c.configured = true; c.design = d; c.last = d.initial_value;
        const float dt = 1.0f / d.sample_rate_hz;
        c.onepole_alpha = 1.0f - std::exp(-6.28318530718f * d.cutoff_hz * dt);
        const uint32_t stages = d.kind == 8 ? (d.order + 1) / 2 : ((d.kind >= 2 && d.kind <= 5) ? 1 : 0);
        for (uint32_t s = 0; s < stages; ++s) {
            const float w = 6.28318530718f * d.cutoff_hz / d.sample_rate_hz;
            const float cs = std::cos(w), sn = std::sin(w), alpha = sn / (2.0f * q);
            Biquad& b = c.stages[s];
            float b0, b1, b2;
            if (d.kind == 3) { b0=(1+cs)*0.5f; b1=-(1+cs); b2=b0; }
            else if (d.kind == 4) { b0=sn*0.5f; b1=0; b2=-b0; }
            else if (d.kind == 5) { b0=1; b1=-2*cs; b2=1; }
            else { b0=(1-cs)*0.5f; b1=1-cs; b2=b0; }
            const float a0 = 1.0f + alpha, a1 = -2.0f * cs, a2 = 1.0f - alpha;
            b.b0=b0/a0; b.b1=b1/a0; b.b2=b2/a0; b.a1=a1/a0; b.a2=a2/a0;
        }
        channels[d.channel_id] = c;
        return true;
    }

    bool reset_channel(uint32_t id, float value) {
        if (id >= kChannels || !channels[id].configured || !finite(value)) return false;
        Channel& c = channels[id];
        c.last = value; c.history_count = c.history_next = 0;
        for (float& x : c.history) x = value;
        for (Biquad& b : c.stages) { b.z1 = value * (1.0f - b.b0); b.z2 = value * (b.b2 - b.a2); }
        return true;
    }

    float biquad(Biquad& b, float x) {
        const float y = b.b0 * x + b.z1;
        b.z1 = b.b1 * x - b.a1 * y + b.z2;
        b.z2 = b.b2 * x - b.a2 * y;
        return y;
    }

    bool step(uint32_t id, float input, float* out) {
        if (id >= kChannels || !channels[id].configured || !out || !finite(input)) return false;
        Channel& c = channels[id]; const uint32_t kind = c.design.kind; float y = input;
        if (kind == 1) y = c.last + c.onepole_alpha * (input - c.last);
        else if (kind >= 2 && kind <= 5) y = biquad(c.stages[0], input);
        else if (kind == 8) {
            const uint32_t stages = (c.design.order + 1) / 2;
            for (uint32_t s = 0; s < stages; ++s) y = biquad(c.stages[s], y);
        } else if (kind == 6 || kind == 7) {
            const uint32_t n = c.design.order;
            c.history[c.history_next] = input;
            c.history_next = (c.history_next + 1) % n;
            if (c.history_count < n) ++c.history_count;
            if (kind == 6) {
                float sum = 0; for (uint32_t i = 0; i < c.history_count; ++i) sum += c.history[i];
                y = sum / static_cast<float>(c.history_count);
            } else {
                float values[kWindow]{};
                for (uint32_t i = 0; i < c.history_count; ++i) values[i] = c.history[i];
                std::sort(values, values + c.history_count);
                y = values[c.history_count / 2];
            }
        }
        if (!finite(y)) return false;
        c.last = y; *out = y; return true;
    }

    uint32_t step_block(uint32_t id, const float* in, size_t in_len, float* out, size_t out_len) {
        if (!in || !out) return 0;
        const size_t count = std::min(in_len, out_len);
        for (size_t i = 0; i < count; ++i) if (!step(id, in[i], &out[i])) return static_cast<uint32_t>(i);
        return static_cast<uint32_t>(count);
    }

    bool get_channel_info(uint32_t id, FilterChannelInfo* out) {
        if (id >= kChannels || !out) return false;
        const Channel& c = channels[id];
        *out = FilterChannelInfo{id, c.configured ? 1u : 0u, c.design.kind, 0.0f, c.last};
        if (!c.configured) out->kind = 0;
        else if (c.design.kind == 6 || c.design.kind == 7) out->group_delay_samples = 0.5f * static_cast<float>(c.design.order - 1);
        else if (c.design.kind == 1) out->group_delay_samples = (1.0f - c.onepole_alpha) / c.onepole_alpha;
        return true;
    }
};

CCC_REGISTER_PLUGIN(BiquadFilterBank)
