#include "ccc/plugin_cpp.hpp"
#include "diagnostics.h"

#include <cstdint>
#include <cstdio>

using namespace diagnostics::v1;

namespace {
constexpr uint32_t kMaxSources = 64;
constexpr uint32_t kRingCap    = 256;

struct SourceHealth {
    bool used = false;
    uint32_t source_id = 0;
    uint32_t worst_level = 0;
    uint32_t event_count = 0;
    uint32_t last_code = 0;
    CccTimestampNs last_stamp = 0;
};
} // namespace

// Deterministic, zero-heap Diagnostics Aggregator.
// Receives DiagEvent packets (directly or across threads via diagnostics_tx/rx),
// maintains per-source health & severity counts, and serves IDiagnosticsQuery.
struct DiagAggregator {
    static constexpr const char* kName = "diag_aggregator";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("diag_sink",  DIAGNOSTICS_V1_CONTRACT_REF),
            ccc::provides("diag_query", DIAGNOSTICS_V1_CONTRACT_REF)
        );
    }

    uint32_t log_min_level = 3; // Log ERROR/FATAL by default; set >= 5 to silence

    SourceHealth sources[kMaxSources]{};
    uint32_t source_count = 0;

    DiagEvent ring[kRingCap]{};
    uint32_t ring_head = 0;

    DiagSummary summary{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        int64_t lvl = cfg.i64("log_min_level", 3);
        log_min_level = (lvl >= 0) ? static_cast<uint32_t>(lvl) : 3u;
        bool ok = ctx.provide<IDiagnosticsSink>("diag_sink", this);
        ok = ok && ctx.provide<IDiagnosticsQuery>("diag_query", this);
        return ok;
    }

    int find_or_add_source(uint32_t source_id) {
        for (uint32_t i = 0; i < source_count; ++i) {
            if (sources[i].used && sources[i].source_id == source_id) {
                return static_cast<int>(i);
            }
        }
        if (source_count >= kMaxSources) return -1;
        SourceHealth& s = sources[source_count];
        s.used = true;
        s.source_id = source_id;
        s.worst_level = 0;
        s.event_count = 0;
        return static_cast<int>(source_count++);
    }

    bool on_event(DiagEvent ev) {
        ring[ring_head] = ev;
        ring_head = (ring_head + 1u) % kRingCap;

        summary.stamp = ev.stamp;
        ++summary.total_events;
        if (ev.level == 2u) ++summary.warn_count;
        else if (ev.level == 3u) ++summary.error_count;
        else if (ev.level >= 4u) ++summary.fatal_count;
        if (ev.level > summary.worst_level) summary.worst_level = ev.level;

        int sidx = find_or_add_source(ev.source_id);
        if (sidx >= 0) {
            SourceHealth& s = sources[sidx];
            ++s.event_count;
            s.last_code = ev.code;
            s.last_stamp = ev.stamp;
            if (ev.level > s.worst_level) s.worst_level = ev.level;
        }
        summary.active_sources = source_count;

        if (ev.level >= log_min_level) {
            std::fprintf(stderr, "[DIAG lvl=%u src=%u code=%u metric=%u val=%.3f aux=%u]\n",
                         ev.level, ev.source_id, ev.code, ev.metric_id,
                         static_cast<double>(ev.value_f32), ev.aux_u32);
        }
        return true;
    }

    bool get_summary(DiagSummary* out_summary) {
        if (!out_summary) return false;
        *out_summary = summary;
        return true;
    }

    bool get_source_worst_level(uint32_t source_id, uint32_t* out_level) {
        if (!out_level) return false;
        for (uint32_t i = 0; i < source_count; ++i) {
            if (sources[i].used && sources[i].source_id == source_id) {
                *out_level = sources[i].worst_level;
                return true;
            }
        }
        return false;
    }
};

CCC_REGISTER_PLUGIN(DiagAggregator)
