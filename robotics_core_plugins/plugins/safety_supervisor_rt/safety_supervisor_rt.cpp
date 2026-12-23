#include "ccc/plugin_cpp.hpp"
#include "safety_monitor.h"
#include "diagnostics.h"
#include "se3_c99.h"

#include <cmath>
#include <cstdint>

using namespace safety_monitor::v1;
using namespace diagnostics::v1;

namespace {

constexpr uint32_t kMaxHeartbeats = 32;

constexpr uint32_t kModeInit     = 0;
constexpr uint32_t kModeStandby  = 1;
constexpr uint32_t kModeArmed    = 2;
constexpr uint32_t kModeActive   = 3;
constexpr uint32_t kModeDegraded = 4;
constexpr uint32_t kModeEstop    = 5;

constexpr uint32_t kFaultHeartbeat  = 0x01u;
constexpr uint32_t kFaultGeofence   = 0x02u;
constexpr uint32_t kFaultSpeed      = 0x04u;
constexpr uint32_t kFaultTilt       = 0x08u;
constexpr uint32_t kFaultExtEstop   = 0x10u;
constexpr uint32_t kFaultSubsystem  = 0x20u;

struct HeartbeatEntry {
    bool used = false;
    uint32_t source_id = 0;
    uint32_t timeout_ms = 500;
    uint32_t critical = 1;
    bool seen = false;
    uint32_t subsystem_ok = 1;
    CccTimestampNs last_stamp = 0;
};

} // namespace

// Deterministic, zero-heap real-time Safety Supervisor.
// Tracks per-subsystem heartbeats, workspace/kinematic limits, and a latched E-stop
// state machine. Optionally emits telemetry to ISafetyStatusSink and IDiagnosticsSink.
struct SafetySupervisorRt {
    static constexpr const char* kName = "safety_supervisor_rt";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("safety_api", SAFETY_MONITOR_V1_CONTRACT_REF),
            ccc::uses_optional("status_out", SAFETY_MONITOR_V1_CONTRACT_REF),
            ccc::uses_optional("diag_out", DIAGNOSTICS_V1_CONTRACT_REF)
        );
    }

    ISafetyStatusSinkClient status_out{};
    IDiagnosticsSinkClient diag_out{};

    uint32_t supervisor_source_id = 900;
    HeartbeatEntry hbs[kMaxHeartbeats]{};
    uint32_t hb_count = 0;

    SafetyEnvelope envelope{};
    bool has_envelope = false;

    uint32_t mode = kModeStandby;
    uint32_t fault_mask = 0;
    uint32_t kinematic_faults = 0;
    uint32_t estop_latched = 0;
    uint32_t last_fault_source = 0;
    uint32_t prev_reported_mode = kModeInit;
    uint32_t prev_reported_faults = 0;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        int64_t sid = cfg.i64("source_id", 900);
        supervisor_source_id = (sid >= 0) ? static_cast<uint32_t>(sid) : 900u;
        status_out = ctx.use<ISafetyStatusSinkClient>("status_out");
        diag_out   = ctx.use<IDiagnosticsSinkClient>("diag_out");
        return ctx.provide<ISafetySupervisor>("safety_api", this);
    }

    void emit_diag(CccTimestampNs stamp, uint32_t level, uint32_t code, float val, uint32_t aux) {
        if (!diag_out.valid()) return;
        DiagEvent ev{};
        ev.stamp = stamp;
        ev.source_id = supervisor_source_id;
        ev.level = level;
        ev.code = code;
        ev.metric_id = 1;
        ev.value_f32 = val;
        ev.aux_u32 = aux;
        diag_out.on_event(ev);
    }

    int find_hb(uint32_t source_id) const {
        for (uint32_t i = 0; i < hb_count; ++i) {
            if (hbs[i].used && hbs[i].source_id == source_id) return static_cast<int>(i);
        }
        return -1;
    }

    bool register_heartbeat(HeartbeatSpec spec) {
        int idx = find_hb(spec.source_id);
        if (idx >= 0) {
            hbs[idx].timeout_ms = spec.timeout_ms;
            hbs[idx].critical = spec.critical;
            return true;
        }
        if (hb_count >= kMaxHeartbeats) return false;
        HeartbeatEntry& e = hbs[hb_count++];
        e.used = true;
        e.source_id = spec.source_id;
        e.timeout_ms = (spec.timeout_ms > 0u) ? spec.timeout_ms : 500u;
        e.critical = spec.critical;
        e.seen = false;
        e.subsystem_ok = 1;
        e.last_stamp = 0;
        return true;
    }

    bool kick_heartbeat(uint32_t source_id, CccTimestampNs stamp, uint32_t subsystem_ok) {
        int idx = find_hb(source_id);
        if (idx < 0) return false;
        hbs[idx].seen = true;
        hbs[idx].last_stamp = stamp;
        hbs[idx].subsystem_ok = subsystem_ok;
        if (!subsystem_ok) {
            last_fault_source = source_id;
            if (hbs[idx].critical) {
                estop_latched = 1;
                mode = kModeEstop;
                emit_diag(stamp, 4u, kFaultSubsystem, 0.0f, source_id);
            }
        }
        return true;
    }

    bool set_envelope(SafetyEnvelope env) {
        envelope = env;
        has_envelope = true;
        return true;
    }

    bool check_kinematics(SafetyKinematicSample sample) {
        kinematic_faults = 0;
        if (!has_envelope) return true;

        if (envelope.enforce_bounds) {
            if (sample.pos.x < envelope.min_bounds.x || sample.pos.x > envelope.max_bounds.x ||
                sample.pos.y < envelope.min_bounds.y || sample.pos.y > envelope.max_bounds.y ||
                sample.pos.z < envelope.min_bounds.z || sample.pos.z > envelope.max_bounds.z) {
                kinematic_faults |= kFaultGeofence;
            }
        }

        if (envelope.max_speed_mps > 0.0f) {
            float spd = std::sqrt(sample.vel.x * sample.vel.x +
                                  sample.vel.y * sample.vel.y +
                                  sample.vel.z * sample.vel.z);
            if (spd > envelope.max_speed_mps) {
                kinematic_faults |= kFaultSpeed;
            }
        }

        if (envelope.max_tilt_rad > 0.0f) {
            Se3Quat q = { sample.quat.w, sample.quat.x, sample.quat.y, sample.quat.z };
            float tilt = se3_quat_tilt_rad(q);
            if (tilt > envelope.max_tilt_rad) {
                kinematic_faults |= kFaultTilt;
            }
        }

        if (kinematic_faults != 0u) {
            estop_latched = 1;
            mode = kModeEstop;
            last_fault_source = supervisor_source_id;
            emit_diag(sample.stamp, 3u, kinematic_faults, 0.0f, mode);
            return false;
        }
        return true;
    }

    bool request_mode(uint32_t requested_mode, CccTimestampNs stamp) {
        if (estop_latched && requested_mode != kModeEstop) {
            return false;
        }
        if (requested_mode > kModeEstop) return false;
        mode = requested_mode;
        if (requested_mode == kModeEstop) {
            estop_latched = 1;
        }
        emit_diag(stamp, 1u, 100u + mode, static_cast<float>(mode), fault_mask);
        return true;
    }

    bool trigger_estop(uint32_t source_id, CccTimestampNs stamp) {
        estop_latched = 1;
        mode = kModeEstop;
        fault_mask |= kFaultExtEstop;
        last_fault_source = source_id;
        emit_diag(stamp, 4u, kFaultExtEstop, 1.0f, source_id);
        return true;
    }

    bool clear_estop(CccTimestampNs stamp) {
        // Only clear E-stop if no active kinematic faults remain
        if (kinematic_faults != 0u) return false;
        estop_latched = 0;
        fault_mask &= ~(kFaultExtEstop | kFaultGeofence | kFaultSpeed | kFaultTilt | kFaultHeartbeat | kFaultSubsystem);
        mode = kModeStandby;
        emit_diag(stamp, 1u, 101u, 0.0f, mode);
        return true;
    }

    bool evaluate(CccTimestampNs now_stamp, SafetyStatus* out_status) {
        if (!out_status) return false;

        uint32_t active_hbs = 0;
        uint32_t timed_out = 0;
        uint32_t live_faults = kinematic_faults;
        if (estop_latched && (fault_mask & kFaultExtEstop)) {
            live_faults |= kFaultExtEstop;
        }
        bool critical_trip = false;
        bool noncrit_trip = false;

        for (uint32_t i = 0; i < hb_count; ++i) {
            const HeartbeatEntry& e = hbs[i];
            if (!e.used) continue;
            uint64_t timeout_ns = static_cast<uint64_t>(e.timeout_ms) * 1000000ull;
            bool expired = (!e.seen) || (now_stamp > e.last_stamp && (now_stamp - e.last_stamp) > timeout_ns);
            if (expired) {
                ++timed_out;
                live_faults |= kFaultHeartbeat;
                last_fault_source = e.source_id;
                if (e.critical) critical_trip = true;
                else noncrit_trip = true;
            } else {
                ++active_hbs;
                if (!e.subsystem_ok) {
                    live_faults |= kFaultSubsystem;
                    last_fault_source = e.source_id;
                    if (e.critical) critical_trip = true;
                    else noncrit_trip = true;
                }
            }
        }

        fault_mask = live_faults;
        if (critical_trip || estop_latched) {
            estop_latched = 1;
            mode = kModeEstop;
        } else if (noncrit_trip && (mode == kModeActive || mode == kModeArmed)) {
            mode = kModeDegraded;
        }

        out_status->stamp = now_stamp;
        out_status->mode = mode;
        out_status->fault_mask = fault_mask;
        out_status->estop_latched = estop_latched;
        out_status->active_heartbeats = active_hbs;
        out_status->timed_out_count = timed_out;
        out_status->last_fault_source = last_fault_source;

        if (mode != prev_reported_mode || fault_mask != prev_reported_faults) {
            uint32_t lvl = (mode == kModeEstop) ? 4u : ((mode == kModeDegraded) ? 2u : 1u);
            emit_diag(now_stamp, lvl, 200u + mode, static_cast<float>(timed_out), fault_mask);
            prev_reported_mode = mode;
            prev_reported_faults = fault_mask;
        }

        if (status_out.valid()) {
            status_out.on_safety_status(*out_status);
        }
        return true;
    }
};

CCC_REGISTER_PLUGIN(SafetySupervisorRt)
