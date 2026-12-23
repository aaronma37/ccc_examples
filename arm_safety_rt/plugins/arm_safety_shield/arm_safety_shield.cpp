#include "ccc/plugin_cpp.hpp"
#include "arm_cmd.h"
#include "kinematics_c99.h"

#include <cstdint>

using namespace arm_cmd_stream::v1;

// Deterministic, zero-heap real-time safety shield (200 Hz, allow_heap = false).
// Wraps the stochastic GPU Wave32 RHEA planner with:
//   1. Joint velocity & acceleration slew clamping
//   2. Minimum-clearance emergency braking attenuation
//   3. Deadline watchdog fallback (brakes to zero if GPU frame stalls)
struct ArmSafetyShield {
    static constexpr const char* kName = "arm_safety_shield";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_NONE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("cmd_in", ARM_CMD_STREAM_V1_CONTRACT_REF),
            ccc::uses("safe_cmd_out", ARM_CMD_STREAM_V1_CONTRACT_REF)
        );
    }

    IArmCmdSinkClient safe_out{};
    float dt_s = 0.005f; // 200 Hz
    float max_qd = 2.4f;
    float max_qdd = 14.0f;
    uint32_t watchdog_ticks = 30; // 150 ms @ 200 Hz

    bool has_rx = false;
    uint32_t ticks_since_rx = 0;
    uint32_t out_seq = 0;
    uint32_t watchdog_events = 0;
    ArmCmdBatch latest_in{};
    float prev_qd[64][7]{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        safe_out = ctx.use<IArmCmdSinkClient>("safe_cmd_out");
        dt_s = static_cast<float>(cfg.f64("dt_s", 0.005));
        max_qd = static_cast<float>(cfg.f64("max_qd", 2.4));
        max_qdd = static_cast<float>(cfg.f64("max_qdd", 14.0));
        int64_t wd = cfg.i64("watchdog_ticks", 30);
        watchdog_ticks = (wd > 1) ? static_cast<uint32_t>(wd) : 30u;
        return ctx.provide<IArmCmdSink>("cmd_in", this);
    }

    bool on_cmds(ArmCmdBatch batch) {
        latest_in = batch;
        has_rx = true;
        ticks_since_rx = 0;
        return true;
    }

    void tick(ccc::Context& ctx) {
        if (!has_rx || !safe_out.valid()) return;

        ++ticks_since_rx;
        const bool wd_tripped = (ticks_since_rx > watchdog_ticks);
        if (wd_tripped && ticks_since_rx == watchdog_ticks + 1u) {
            ++watchdog_events;
        }

        ArmCmdBatch out{};
        out.stamp = ctx.now_ns();
        out.seq = ++out_seq;
        const uint32_t n = (latest_in.count <= 64u) ? latest_in.count : 64u;
        out.count = n;

        const float zero_qd[7] = {0, 0, 0, 0, 0, 0, 0};
        for (uint32_t i = 0; i < n; ++i) {
            const ArmCmd& src = latest_in.cmds[i];
            ArmCmd& dst = out.cmds[i];
            dst.agent_id = src.agent_id;
            dst.fitness = src.fitness;
            dst.min_clearance_m = src.min_clearance_m;

            uint8_t clamped = 0;
            if (wd_tripped) {
                kin_clamp_joint_cmd(prev_qd[i], zero_qd, 0.0f, dt_s, max_qd, max_qdd, dst.qd_des, &clamped);
                dst.in_fallback = 1u;
            } else {
                kin_clamp_joint_cmd(prev_qd[i], src.qd_des, src.min_clearance_m, dt_s,
                                    max_qd, max_qdd, dst.qd_des, &clamped);
                dst.in_fallback = clamped ? 1u : src.in_fallback;
            }
            for (int j = 0; j < 7; ++j) prev_qd[i][j] = dst.qd_des[j];
        }

        safe_out.on_cmds(out);
    }
};

CCC_REGISTER_PLUGIN(ArmSafetyShield)
