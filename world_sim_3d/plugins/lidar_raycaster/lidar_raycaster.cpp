#include "ccc/plugin_cpp.hpp"
#include "geom3d.h"
#include "range_scan.h"
#include "world_scene.h"

#include <cmath>
#include <cstdint>

using namespace range_scan::v1;
using namespace world_scene::v1;

namespace {
constexpr uint32_t kMaxAgents = 8;
constexpr uint32_t kMaxRays = 128;
constexpr float kPi = 3.14159265358979323846f;
} // namespace

// Reusable MEM_STATIC_ONLY deterministic 3D LiDAR / range-sensor simulator.
// Raycasts a multi-ring 3D fan against all world obstacles AND neighboring agents
// with analytic occlusion, deterministic Gaussian noise, and configurable dropouts.
struct LidarRaycaster {
    static constexpr const char* kName = "lidar_raycaster";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("world", WORLD_SCENE_V1_CONTRACT_REF),
            ccc::provides("scanner_api", RANGE_SCAN_V1_CONTRACT_REF)
        );
    }

    ccc::Context ctx{nullptr};
    IWorldSimClient world;

    uint32_t azimuth_rays = 24;
    uint32_t elev_rings = 3;
    float elev_span_deg = 14.0f;
    float max_range_m = 8.5f;
    float noise_std_m = 0.03f;
    float dropout_prob = 0.02f;
    uint32_t rng_state = 1337u;

    uint32_t cached_count[kMaxAgents]{};
    RaySample cached_rays[kMaxAgents][kMaxRays]{};

    bool init(ccc::Context& c, ccc::Config& cfg) {
        ctx = c;
        world = c.use<IWorldSimClient>("world");
        azimuth_rays = static_cast<uint32_t>(cfg.i64("azimuth_rays", 24));
        elev_rings   = static_cast<uint32_t>(cfg.i64("elev_rings", 3));
        if (azimuth_rays < 4) azimuth_rays = 4;
        if (elev_rings < 1) elev_rings = 1;
        if (azimuth_rays * elev_rings > kMaxRays) {
            azimuth_rays = kMaxRays / elev_rings;
        }
        elev_span_deg = static_cast<float>(cfg.f64("elev_span_deg", 14.0));
        max_range_m   = static_cast<float>(cfg.f64("max_range_m", 8.5));
        noise_std_m   = static_cast<float>(cfg.f64("noise_std_m", 0.03));
        dropout_prob  = static_cast<float>(cfg.f64("dropout_prob", 0.02));
        rng_state     = static_cast<uint32_t>(cfg.i64("seed", 1337));
        return world.valid() && c.provide<IRangeScanner>("scanner_api", this);
    }

    bool scan_agent(uint32_t agent_id, ScanHeader* out_header) {
        if (!out_header || agent_id >= kMaxAgents) return false;

        WorldCounts counts{};
        if (!world.get_counts(&counts) || agent_id >= counts.agent_count) return false;

        AgentState ego{};
        if (!world.get_agent(agent_id, &ego)) return false;

        // Fetch world geometry once per scan
        AgentState others[kMaxAgents]{};
        for (uint32_t i = 0; i < counts.agent_count && i < kMaxAgents; ++i) {
            (void)world.get_agent(i, &others[i]);
        }
        WorldObstacle obs[32]{};
        uint32_t n_obs = counts.obstacle_count < 32 ? counts.obstacle_count : 32;
        for (uint32_t j = 0; j < n_obs; ++j) {
            (void)world.get_obstacle(j, &obs[j]);
        }

        const GeomVec3 orig = { ego.pos.x, ego.pos.y, ego.pos.z };
        uint32_t ridx = 0;

        for (uint32_t ring = 0; ring < elev_rings; ++ring) {
            float elev_deg = 0.0f;
            if (elev_rings > 1) {
                float u = (float)ring / (float)(elev_rings - 1) - 0.5f;
                elev_deg = 2.0f * u * elev_span_deg;
            }
            const float elev = elev_deg * (kPi / 180.0f);
            const float ce = std::cos(elev);
            const float se = std::sin(elev);

            for (uint32_t az = 0; az < azimuth_rays && ridx < kMaxRays; ++az) {
                const float yaw = (2.0f * kPi * (float)az) / (float)azimuth_rays;
                const GeomVec3 dir = { ce * std::cos(yaw), ce * std::sin(yaw), se };

                float best_t = max_range_m + 1.0f;
                uint32_t best_kind = 0;

                // Raycast against static & dynamic obstacles
                for (uint32_t j = 0; j < n_obs; ++j) {
                    const WorldObstacle& o = obs[j];
                    const GeomVec3 oc = { o.pos.x, o.pos.y, o.pos.z };
                    float t = -1.0f;
                    if (o.shape_type == 0) {
                        t = geom3d_ray_cylinder_z(orig, dir, oc, o.half_extents.x, o.half_extents.z, max_range_m);
                    } else if (o.shape_type == 1) {
                        t = geom3d_ray_sphere(orig, dir, oc, o.half_extents.x, max_range_m);
                    } else {
                        GeomVec3 he = { o.half_extents.x, o.half_extents.y, o.half_extents.z };
                        t = geom3d_ray_aabb(orig, dir, oc, he, max_range_m);
                    }
                    if (t > 0.0f && t < best_t) {
                        best_t = t;
                        best_kind = o.is_dynamic ? 2u : 1u;
                    }
                }

                // Raycast against other agents (sphere bounding volume)
                for (uint32_t k = 0; k < counts.agent_count && k < kMaxAgents; ++k) {
                    if (k == agent_id) continue;
                    GeomVec3 ac = { others[k].pos.x, others[k].pos.y, others[k].pos.z };
                    float t = geom3d_ray_sphere(orig, dir, ac, others[k].radius_m * 1.15f, max_range_m);
                    if (t > 0.0f && t < best_t) {
                        best_t = t;
                        best_kind = 3u;
                    }
                }

                // Apply realistic deterministic dropout & Gaussian range noise
                RaySample s{};
                s.dir_world = { dir.x, dir.y, dir.z };
                bool dropped = (geom3d_rng_uniform01(&rng_state) < dropout_prob);
                if (best_kind != 0 && !dropped) {
                    float noisy_t = best_t + noise_std_m * geom3d_rng_gaussian(&rng_state);
                    if (noisy_t < 0.1f) noisy_t = 0.1f;
                    if (noisy_t > max_range_m) noisy_t = max_range_m;
                    s.range_m = noisy_t;
                    s.hit = 1u;
                    s.hit_kind = best_kind;
                    s.hit_pos = {
                        orig.x + dir.x * noisy_t,
                        orig.y + dir.y * noisy_t,
                        orig.z + dir.z * noisy_t
                    };
                } else {
                    s.range_m = max_range_m;
                    s.hit = 0u;
                    s.hit_kind = 0u;
                    s.hit_pos = {
                        orig.x + dir.x * max_range_m,
                        orig.y + dir.y * max_range_m,
                        orig.z + dir.z * max_range_m
                    };
                }
                cached_rays[agent_id][ridx++] = s;
            }
        }

        cached_count[agent_id] = ridx;
        out_header->stamp = ctx.now_ns();
        out_header->agent_id = agent_id;
        out_header->ray_count = ridx;
        out_header->sensor_pos = ego.pos;
        out_header->max_range_m = max_range_m;
        return true;
    }

    bool get_ray(uint32_t agent_id, uint32_t ray_idx, RaySample* out_ray) {
        if (!out_ray || agent_id >= kMaxAgents || ray_idx >= cached_count[agent_id]) return false;
        *out_ray = cached_rays[agent_id][ray_idx];
        return true;
    }
};

CCC_REGISTER_PLUGIN(LidarRaycaster)
