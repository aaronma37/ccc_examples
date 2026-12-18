#include "ccc/plugin_cpp.hpp"
#include "cluster3d.h"
#include "obstacle_map.h"

#include <cmath>
#include <cstdint>

using namespace obstacle_map::v1;

namespace {
constexpr uint32_t kMaxAgents = 8;
constexpr uint32_t kMaxPts = 160;
constexpr uint32_t kMaxTracks = 32;

struct TrackInternal {
    bool active = false;
    uint32_t track_id = 0;
    uint32_t is_agent = 0;
    uint32_t is_dynamic = 0;
    CccVec3f pos{};
    CccVec3f vel{};
    float radius_m = 0.5f;
    float height_m = 2.0f;
    float confidence = 0.0f;
    uint64_t last_seen_ns = 0;
};

struct AgentMap {
    uint64_t stamp = 0;
    float dt_s = 0.04f;
    CccVec3f sensor_pos{};
    uint32_t pt_count = 0;
    ClusterPoint pts[kMaxPts]{};
    TrackInternal tracks[kMaxTracks]{};
    uint32_t next_track_id = 1;
};
} // namespace

// Reusable MEM_STATIC_ONLY 3D LiDAR clustering & temporal velocity tracker.
// Transforms noisy range hits into a persistent, confidence-weighted ObstacleMap@v1.
struct LidarClusterTracker {
    static constexpr const char* kName = "lidar_cluster_tracker";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("perception_api", OBSTACLE_MAP_V1_CONTRACT_REF));
    }

    float cluster_eps_xy = 1.25f;
    float cluster_eps_z  = 1.60f;
    float assoc_gate_m   = 1.65f;
    float static_tau_s   = 4.5f;
    float dynamic_tau_s  = 1.1f;

    AgentMap maps[kMaxAgents]{};

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        cluster_eps_xy = static_cast<float>(cfg.f64("cluster_eps_xy", 1.25));
        cluster_eps_z  = static_cast<float>(cfg.f64("cluster_eps_z",  1.60));
        assoc_gate_m   = static_cast<float>(cfg.f64("assoc_gate_m",   1.65));
        static_tau_s   = static_cast<float>(cfg.f64("static_tau_s",   4.5));
        dynamic_tau_s  = static_cast<float>(cfg.f64("dynamic_tau_s",  1.1));
        return ctx.provide<IObstaclePerception>("perception_api", this);
    }

    bool begin_scan(uint32_t agent_id, CccTimestampNs stamp, float dt_s) {
        if (agent_id >= kMaxAgents) return false;
        AgentMap& m = maps[agent_id];
        m.stamp = stamp;
        m.dt_s = (dt_s > 1e-4f) ? dt_s : 0.04f;
        m.pt_count = 0;
        return true;
    }

    bool push_ray(RayInput ray) {
        if (ray.agent_id >= kMaxAgents) return false;
        AgentMap& m = maps[ray.agent_id];
        m.sensor_pos = ray.sensor_pos;
        if (!ray.hit || m.pt_count >= kMaxPts) return true;

        ClusterPoint& cp = m.pts[m.pt_count++];
        cp.x = ray.hit_pos.x;
        cp.y = ray.hit_pos.y;
        cp.z = ray.hit_pos.z;
        cp.is_agent   = (ray.hit_kind == 3u) ? 1u : 0u;
        cp.is_dynamic = (ray.hit_kind == 2u) ? 1u : 0u;
        return true;
    }

    bool end_scan(uint32_t agent_id) {
        if (agent_id >= kMaxAgents) return false;
        AgentMap& m = maps[agent_id];
        const float dt = m.dt_s;

        // 1. Predict existing tracks & decay confidence
        bool matched[kMaxTracks]{};
        for (uint32_t t = 0; t < kMaxTracks; ++t) {
            TrackInternal& tr = m.tracks[t];
            if (!tr.active) continue;
            if (tr.is_agent || tr.is_dynamic) {
                tr.pos.x += tr.vel.x * dt;
                tr.pos.y += tr.vel.y * dt;
                tr.pos.z += tr.vel.z * dt;
                tr.confidence *= std::exp(-dt / dynamic_tau_s);
            } else {
                tr.confidence *= std::exp(-dt / static_tau_s);
            }
        }

        // 2. Cluster current LiDAR hits
        ClusterOut clusters[kMaxTracks]{};
        uint32_t n_cl = cluster3d_extract(
            m.pts, m.pt_count,
            m.sensor_pos.x, m.sensor_pos.y, m.sensor_pos.z,
            cluster_eps_xy, cluster_eps_z,
            clusters, kMaxTracks
        );

        // 3. Nearest-neighbor data association + alpha-beta velocity filter
        for (uint32_t c = 0; c < n_cl; ++c) {
            const ClusterOut& cl = clusters[c];
            int best_idx = -1;
            float best_d = assoc_gate_m;

            for (uint32_t t = 0; t < kMaxTracks; ++t) {
                const TrackInternal& tr = m.tracks[t];
                if (!tr.active || matched[t]) continue;
                if (tr.is_agent != cl.is_agent) continue;
                float dx = cl.cx - tr.pos.x;
                float dy = cl.cy - tr.pos.y;
                float dz = (cl.is_agent || cl.is_dynamic) ? (cl.cz - tr.pos.z) : 0.0f;
                float d = std::sqrt(dx*dx + dy*dy + dz*dz);
                if (d < best_d) {
                    best_d = d;
                    best_idx = static_cast<int>(t);
                }
            }

            if (best_idx >= 0) {
                TrackInternal& tr = m.tracks[best_idx];
                matched[best_idx] = true;
                float rx = cl.cx - tr.pos.x;
                float ry = cl.cy - tr.pos.y;
                float rz = cl.cz - tr.pos.z;

                const float alpha = (cl.is_agent || cl.is_dynamic) ? 0.55f : 0.30f;
                const float beta  = (cl.is_agent || cl.is_dynamic) ? 0.35f : 0.0f;

                tr.pos.x += alpha * rx;
                tr.pos.y += alpha * ry;
                tr.pos.z += alpha * rz;
                if (cl.is_agent || cl.is_dynamic) {
                    tr.vel.x = 0.85f * tr.vel.x + (beta / dt) * rx;
                    tr.vel.y = 0.85f * tr.vel.y + (beta / dt) * ry;
                    tr.vel.z = 0.85f * tr.vel.z + (beta / dt) * rz;
                } else {
                    tr.vel = { 0.0f, 0.0f, 0.0f };
                }
                tr.is_dynamic = cl.is_dynamic;
                tr.radius_m = 0.75f * tr.radius_m + 0.25f * cl.radius;
                tr.height_m = 0.75f * tr.height_m + 0.25f * cl.height;
                tr.confidence = std::fmin(1.0f, tr.confidence + 0.45f);
                tr.last_seen_ns = m.stamp;
            } else {
                // Allocate free slot (or replace lowest-confidence track)
                int slot = -1;
                float lowest_conf = 2.0f;
                int lowest_idx = 0;
                for (uint32_t t = 0; t < kMaxTracks; ++t) {
                    if (!m.tracks[t].active) { slot = static_cast<int>(t); break; }
                    if (m.tracks[t].confidence < lowest_conf) {
                        lowest_conf = m.tracks[t].confidence;
                        lowest_idx = static_cast<int>(t);
                    }
                }
                if (slot < 0) slot = lowest_idx;

                TrackInternal& tr = m.tracks[slot];
                tr.active = true;
                tr.track_id = m.next_track_id++;
                tr.is_agent = cl.is_agent;
                tr.is_dynamic = cl.is_dynamic;
                tr.pos = { cl.cx, cl.cy, cl.cz };
                tr.vel = { 0.0f, 0.0f, 0.0f };
                tr.radius_m = cl.radius;
                tr.height_m = cl.height;
                tr.confidence = 0.60f;
                tr.last_seen_ns = m.stamp;
                matched[slot] = true;
            }
        }

        // 4. Prune faded tracks
        for (uint32_t t = 0; t < kMaxTracks; ++t) {
            if (m.tracks[t].active && m.tracks[t].confidence < 0.08f) {
                m.tracks[t].active = false;
            }
        }
        return true;
    }

    bool get_summary(uint32_t agent_id, MapSummary* out_summary) {
        if (!out_summary || agent_id >= kMaxAgents) return false;
        const AgentMap& m = maps[agent_id];
        uint32_t cnt = 0;
        for (uint32_t t = 0; t < kMaxTracks; ++t) {
            if (m.tracks[t].active) ++cnt;
        }
        out_summary->stamp = m.stamp;
        out_summary->agent_id = agent_id;
        out_summary->track_count = cnt;
        return true;
    }

    bool get_track(uint32_t agent_id, uint32_t track_idx, PerceivedTrack* out_track) {
        if (!out_track || agent_id >= kMaxAgents) return false;
        const AgentMap& m = maps[agent_id];
        uint32_t seen = 0;
        for (uint32_t t = 0; t < kMaxTracks; ++t) {
            if (!m.tracks[t].active) continue;
            if (seen == track_idx) {
                const TrackInternal& tr = m.tracks[t];
                out_track->track_id = tr.track_id;
                out_track->is_agent = tr.is_agent;
                out_track->pos = tr.pos;
                out_track->vel = tr.vel;
                out_track->radius_m = tr.radius_m;
                out_track->height_m = tr.height_m;
                out_track->confidence = tr.confidence;
                return true;
            }
            ++seen;
        }
        return false;
    }
};

CCC_REGISTER_PLUGIN(LidarClusterTracker)
