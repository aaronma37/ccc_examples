#include "ccc/plugin_cpp.hpp"
#include "state_estimate.h"
#include "safety_monitor.h"
#include "diagnostics.h"

#include <cstdint>
#include <cstdio>

using namespace state_estimate::v1;
using namespace safety_monitor::v1;
using namespace diagnostics::v1;

// Background-thread telemetry receiver verifying cross-thread SPSC async bridges
// (state_estimate_tx/rx, safety_monitor_tx/rx, diagnostics_tx/rx).
struct RoboticsCoreTelemetryCheck {
    static constexpr const char* kName = "robotics_core_telemetry_check";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("state_in",  STATE_ESTIMATE_V1_CONTRACT_REF),
            ccc::provides("safety_in", SAFETY_MONITOR_V1_CONTRACT_REF),
            ccc::uses("diag_query",    DIAGNOSTICS_V1_CONTRACT_REF)
        );
    }

    IDiagnosticsQueryClient diag_query{};
    uint32_t state_rx_count = 0;
    uint32_t safety_rx_count = 0;
    RobotState last_state{};
    SafetyStatus last_safety{};

    bool init(ccc::Context& ctx, ccc::Config&) {
        diag_query = ctx.use<IDiagnosticsQueryClient>("diag_query");
        bool ok = ctx.provide<IStateSink>("state_in", this);
        ok = ok && ctx.provide<ISafetyStatusSink>("safety_in", this);
        return ok && diag_query.valid();
    }

    bool on_state(RobotState s) {
        last_state = s;
        ++state_rx_count;
        return true;
    }

    bool on_safety_status(SafetyStatus s) {
        last_safety = s;
        ++safety_rx_count;
        return true;
    }

    void shutdown(ccc::Context&) {
        DiagSummary sum{};
        diag_query.get_summary(&sum);
        std::printf("[TELEMETRY_BG] Cross-thread async bridge totals: state_rx=%u safety_rx=%u diag_events=%u (warn=%u err=%u fatal=%u sources=%u)\n",
                    state_rx_count, safety_rx_count, sum.total_events,
                    sum.warn_count, sum.error_count, sum.fatal_count, sum.active_sources);
    }
};

CCC_REGISTER_PLUGIN(RoboticsCoreTelemetryCheck)
