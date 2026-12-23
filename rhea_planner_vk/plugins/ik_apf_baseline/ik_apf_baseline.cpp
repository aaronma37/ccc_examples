#include "ccc/plugin_cpp.hpp"
#include "arm_world_api.h"
#include "vk_context.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace arm_world_api::v1;
using namespace vk_context::v1;

namespace {

constexpr float L0 = 0.24f, L1 = 0.36f, L2 = 0.34f, L3 = 0.22f, L4 = 0.10f;
constexpr float kMaxQd = 2.4f;

struct alignas(16) GpuArmState {
    float q0_3[4];
    float q4_6_yaw[4];
    float qd0_3[4];
    float qd4_6_flags[4];
    float base_pos_r[4];
    float target_pos[4];
    float ee_pos_dist[4];
    float metrics[4];
};

struct alignas(16) GpuObstacle {
    float p0_r[4];
    float p1_kind[4];
};

struct alignas(16) GpuArmCmd {
    float qd_des0_3[4];
    float qd_des4_6_fit[4];
    float clearance_flags[4];
};

struct Vec3 { float x, y, z; };
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float len3(Vec3 a) { return std::sqrt(dot3(a, a) + 1e-12f); }

struct Mat3 { float m[3][3]; };
inline Mat3 mul3(Mat3 a, Mat3 b) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    return r;
}
inline Vec3 mul3v(Mat3 a, Vec3 v) {
    return {
        a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
        a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
        a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z
    };
}
inline Mat3 rot_z(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}
inline Mat3 rot_y(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
}

Vec3 compute_ee(Vec3 base_pos, float yaw, const float q[7]) {
    Vec3 p = {base_pos.x, base_pos.y, base_pos.z + L0};
    Mat3 R = mul3(rot_z(yaw + q[0]), rot_y(q[1]));
    p = p + mul3v(R, {0, 0, L1});
    R = mul3(R, mul3(rot_z(q[2]), rot_y(q[3])));
    p = p + mul3v(R, {0, 0, L2});
    R = mul3(R, mul3(rot_z(q[4]), rot_y(q[5])));
    p = p + mul3v(R, {0, 0, L3});
    R = mul3(R, rot_z(q[6]));
    p = p + mul3v(R, {0, 0, L4});
    return p;
}

Vec3 closest_pt_seg(Vec3 p, Vec3 a, Vec3 b) {
    Vec3 ab = b - a;
    float d2 = dot3(ab, ab);
    if (d2 < 1e-8f) return a;
    float t = std::clamp(dot3(p - a, ab) / d2, 0.0f, 1.0f);
    return a + ab * t;
}

} // namespace

// Drop-in swappable local Jacobian-transpose IK + Artificial Potential Field baseline
// Implements the exact same IArmPlanner interface as rhea_planner_vk.so for Scenario B comparison.
struct IkApfBaseline {
    static constexpr const char* kName = "ik_apf_baseline";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_NONE;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("vk", VK_CONTEXT_V1_CONTRACT_REF),
            ccc::provides("planner_api", ARM_WORLD_API_V1_CONTRACT_REF)
        );
    }

    IVkContextClient vk{};
    std::vector<GpuArmState> arms;
    std::vector<GpuObstacle> obs;
    std::vector<GpuArmCmd> cmds;
    std::vector<ArmRibbonOut> ribbons;

    bool init(ccc::Context& ctx, ccc::Config&) {
        vk = ctx.use<IVkContextClient>("vk");
        obs.resize(16);
        return ctx.provide<IArmPlanner>("planner_api", this);
    }

    bool plan_tick(ArmGpuBuffers bufs, float /*dt_s*/, uint64_t /*tick_seed*/, ArmPlanStats* out_stats, size_t len) {
        if (!vk.valid() || bufs.agent_count == 0) return false;
        const auto t0 = std::chrono::steady_clock::now();

        const uint32_t n = bufs.agent_count;
        arms.resize(n);
        cmds.resize(n);
        ribbons.clear();

        vk.download_words(bufs.arms_ssbo_id, 0,
                          reinterpret_cast<uint32_t*>(arms.data()),
                          (n * sizeof(GpuArmState)) / sizeof(uint32_t));
        vk.download_words(bufs.obstacles_ssbo_id, 0,
                          reinterpret_cast<uint32_t*>(obs.data()),
                          (16 * sizeof(GpuObstacle)) / sizeof(uint32_t));

        for (uint32_t i = 0; i < n; ++i) {
            const auto& a = arms[i];
            float q[7] = {
                a.q0_3[0], a.q0_3[1], a.q0_3[2], a.q0_3[3],
                a.q4_6_yaw[0], a.q4_6_yaw[1], a.q4_6_yaw[2]
            };
            Vec3 base{a.base_pos_r[0], a.base_pos_r[1], a.base_pos_r[2]};
            float yaw = a.q4_6_yaw[3];
            Vec3 target{a.target_pos[0], a.target_pos[1], a.target_pos[2]};
            Vec3 ee = compute_ee(base, yaw, q);

            // Local attractive gradient toward target
            Vec3 err = target - ee;
            float dist = len3(err);
            Vec3 force = err * (3.5f / std::max(dist, 0.15f));

            // Local APF repulsion from workspace obstacles (classic local-minimum trap!)
            float min_clr = 10.0f;
            for (uint32_t o = 0; o < std::min(bufs.obstacle_count, 16u); ++o) {
                Vec3 p0{obs[o].p0_r[0], obs[o].p0_r[1], obs[o].p0_r[2]};
                Vec3 p1{obs[o].p1_kind[0], obs[o].p1_kind[1], obs[o].p1_kind[2]};
                Vec3 cp = closest_pt_seg(ee, p0, p1);
                Vec3 diff = ee - cp;
                float d = len3(diff) - obs[o].p0_r[3] - 0.04f;
                min_clr = std::min(min_clr, d);
                if (d < 0.24f) {
                    float rep = 1.6f * (0.24f - d) / std::max(d + 0.05f, 0.02f);
                    force = force + (diff * (rep / len3(diff)));
                }
            }

            // Finite-difference Jacobian transpose: qd = J^T * force
            float qd[7]{};
            constexpr float eps = 1e-3f;
            for (int j = 0; j < 7; ++j) {
                float qp[7];
                for (int k = 0; k < 7; ++k) qp[k] = q[k];
                qp[j] += eps;
                Vec3 ee_p = compute_ee(base, yaw, qp);
                Vec3 col = (ee_p - ee) * (1.0f / eps);
                qd[j] = std::clamp(dot3(col, force), -kMaxQd, kMaxQd);
            }

            cmds[i].qd_des0_3[0] = qd[0]; cmds[i].qd_des0_3[1] = qd[1];
            cmds[i].qd_des0_3[2] = qd[2]; cmds[i].qd_des0_3[3] = qd[3];
            cmds[i].qd_des4_6_fit[0] = qd[4]; cmds[i].qd_des4_6_fit[1] = qd[5];
            cmds[i].qd_des4_6_fit[2] = qd[6]; cmds[i].qd_des4_6_fit[3] = dist * dist;
            cmds[i].clearance_flags[0] = min_clr;
            cmds[i].clearance_flags[1] = 0.0f;

            if (i < 16u) {
                ArmRibbonOut r{};
                r.agent_id = i;
                r.fitness = dist * dist;
                r.is_elite = 1u;
                float rq[7];
                for (int k = 0; k < 7; ++k) rq[k] = q[k];
                for (int t = 0; t < 16; ++t) {
                    for (int k = 0; k < 7; ++k) rq[k] += qd[k] * 0.05f;
                    Vec3 pe = compute_ee(base, yaw, rq);
                    r.ee_pts[t] = {pe.x, pe.y, pe.z};
                }
                ribbons.push_back(r);
            }
        }

        vk.upload_words(bufs.cmds_ssbo_id, 0,
                        reinterpret_cast<const uint32_t*>(cmds.data()),
                        (n * sizeof(GpuArmCmd)) / sizeof(uint32_t));

        const auto t1 = std::chrono::steady_clock::now();
        const float ms = std::chrono::duration<float, std::milli>(t1 - t0).count();
        if (out_stats && len > 0) {
            out_stats[0] = {1u, ms, 0.0f, 0.0f, 0.0f};
        }
        return true;
    }

    uint32_t readback_cmds(ArmCmdOut* out_cmds, size_t len) {
        const uint32_t n = static_cast<uint32_t>(std::min<size_t>(len, cmds.size()));
        for (uint32_t i = 0; i < n; ++i) {
            out_cmds[i].agent_id = i;
            out_cmds[i].qd_des[0] = cmds[i].qd_des0_3[0];
            out_cmds[i].qd_des[1] = cmds[i].qd_des0_3[1];
            out_cmds[i].qd_des[2] = cmds[i].qd_des0_3[2];
            out_cmds[i].qd_des[3] = cmds[i].qd_des0_3[3];
            out_cmds[i].qd_des[4] = cmds[i].qd_des4_6_fit[0];
            out_cmds[i].qd_des[5] = cmds[i].qd_des4_6_fit[1];
            out_cmds[i].qd_des[6] = cmds[i].qd_des4_6_fit[2];
            out_cmds[i].fitness = cmds[i].qd_des4_6_fit[3];
            out_cmds[i].min_clearance_m = cmds[i].clearance_flags[0];
            out_cmds[i].in_fallback = 0u;
        }
        return n;
    }

    uint32_t readback_ribbons(ArmRibbonOut* out_ribbons, size_t len) {
        const uint32_t n = static_cast<uint32_t>(std::min<size_t>(len, ribbons.size()));
        for (uint32_t i = 0; i < n; ++i) out_ribbons[i] = ribbons[i];
        return n;
    }
};

CCC_REGISTER_PLUGIN(IkApfBaseline)
