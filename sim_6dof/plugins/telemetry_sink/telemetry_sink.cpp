#include "ccc/plugin_cpp.hpp"
#include "sim_telemetry.h"

#include <cstdio>

using namespace sim_telemetry::v1;

// Passive MEM_STATIC_ONLY telemetry logger on background thread.
struct TelemetrySink {
    static constexpr const char* kName = "telemetry_sink";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("sink_api", SIM_TELEMETRY_V1_CONTRACT_REF));
    }

    ccc::Context ctx{nullptr};

    bool init(ccc::Context& c, ccc::Config&) {
        ctx = c;
        return c.provide<ISimTelemetrySink>("sink_api", this);
    }

    bool on_state(StateFrame f) {
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "step=%u pos=(%.2f,%.2f,%.2f) vel=(%.2f,%.2f,%.2f) q=(%.3f,%.3f,%.3f,%.3f)",
                      f.step_idx, f.pos.x, f.pos.y, f.pos.z,
                      f.vel.x, f.vel.y, f.vel.z,
                      f.quat.w, f.quat.x, f.quat.y, f.quat.z);
        ctx.info(buf);
        return true;
    }
};

CCC_REGISTER_PLUGIN(TelemetrySink)
