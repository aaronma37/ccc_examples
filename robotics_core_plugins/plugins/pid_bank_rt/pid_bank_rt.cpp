#include "ccc/plugin_cpp.hpp"
#include "axis_control.h"
#include "ctrl_c99.h"

#include <cstdint>

using namespace axis_control::v1;

namespace {
constexpr uint32_t kMaxChannels = 32;
} // namespace

// Deterministic, zero-heap multi-channel PIDF controller bank.
// Supports up to 32 independent axes with anti-windup, derivative-on-measurement,
// derivative low-pass filtering, angle wrapping, and slew-rate limiting.
struct PidBankRt {
    static constexpr const char* kName = "pid_bank_rt";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("axis_ctrl_api", AXIS_CONTROL_V1_CONTRACT_REF)
        );
    }

    bool configured[kMaxChannels]{};
    CtrlPidParams params[kMaxChannels]{};
    CtrlPidState states[kMaxChannels]{};

    bool init(ccc::Context& ctx, ccc::Config&) {
        reset_all();
        return ctx.provide<IAxisController>("axis_ctrl_api", this);
    }

    bool configure_channel(AxisGains gains) {
        if (gains.channel_id >= kMaxChannels) return false;
        CtrlPidParams& p = params[gains.channel_id];
        p.kp = gains.kp;
        p.ki = gains.ki;
        p.kd = gains.kd;
        p.kff = gains.kff;
        p.i_clamp = gains.i_clamp;
        p.out_min = gains.out_min;
        p.out_max = gains.out_max;
        p.d_lpf_alpha = gains.d_lpf_alpha;
        p.slew_rate_limit = gains.slew_rate_limit;
        p.angle_wrap = gains.angle_wrap;
        configured[gains.channel_id] = true;
        return true;
    }

    bool reset_channel(uint32_t channel_id) {
        if (channel_id >= kMaxChannels) return false;
        ctrl_pid_reset(&states[channel_id]);
        return true;
    }

    bool reset_all() {
        for (uint32_t i = 0; i < kMaxChannels; ++i) {
            ctrl_pid_reset(&states[i]);
        }
        return true;
    }

    bool step_channel(AxisSetpoint req, AxisOutput* out_res) {
        if (!out_res || req.channel_id >= kMaxChannels || !configured[req.channel_id]) {
            return false;
        }
        CtrlPidResult r = ctrl_pid_step(
            &params[req.channel_id],
            &states[req.channel_id],
            req.target,
            req.ff_term,
            req.measurement,
            req.meas_rate,
            req.use_meas_rate,
            req.dt_s
        );
        out_res->channel_id = req.channel_id;
        out_res->command = r.command;
        out_res->error = r.error;
        out_res->p_term = r.p_term;
        out_res->i_term = r.i_term;
        out_res->d_term = r.d_term;
        out_res->saturated = r.saturated;
        return true;
    }
};

CCC_REGISTER_PLUGIN(PidBankRt)
