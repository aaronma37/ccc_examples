#include "ccc/plugin_cpp.hpp"
#include "ornithopter_sim.h"
#include "orn_aero.h"

#include <cmath>
#include <cstdint>

using namespace ornithopter_sim::v1;

namespace {
inline OrnVec3 to_orn(CccVec3f v) { return {v.x, v.y, v.z}; }
inline CccVec3f from_orn(OrnVec3 v) { return {v.x, v.y, v.z}; }
inline CccQuatf from_orn(OrnQuat q) { return {q.w, q.x, q.y, q.z}; }
} // namespace

struct OrnithopterPlant {
    static constexpr const char* kName = "ornithopter_plant";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("plant_api", ORNITHOPTER_SIM_V1_CONTRACT_REF)
        );
    }

    OrnState state{};
    OrnSensors last_sensors{};
    CccTimestampNs last_stamp = 0;
    uint64_t seed = 0x4F524E4954484F50ULL;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        seed = static_cast<uint64_t>(cfg.i64("seed", 133742));
        float x0 = static_cast<float>(cfg.f64("init_x", -28.0));
        float y0 = static_cast<float>(cfg.f64("init_y", -22.0));
        float z0 = static_cast<float>(cfg.f64("init_z", 8.0));
        float vx0 = static_cast<float>(cfg.f64("init_vx", 8.5));
        float yaw0 = static_cast<float>(cfg.f64("init_yaw", 0.35));
        orn_state_init(&state, {x0, y0, z0}, {vx0 * std::cos(yaw0), vx0 * std::sin(yaw0), 0.0f}, yaw0, seed);
        return ctx.provide<IOrnithopterPlant>("plant_api", this);
    }

    bool reset(CccVec3f init_pos, CccVec3f init_vel, float yaw_rad) {
        orn_state_init(&state, to_orn(init_pos), to_orn(init_vel), yaw_rad, seed);
        last_sensors = OrnSensors{};
        return true;
    }

    bool step(CccTimestampNs stamp, OrnithopterCmd cmd, float dt_s) {
        if (!std::isfinite(dt_s) || dt_s <= 0.0f) return false;
        OrnCmd c{};
        c.flap_freq_hz        = cmd.flap_freq_hz;
        c.flap_amp_rad        = cmd.flap_amp_rad;
        c.wing_pitch_bias_rad = cmd.wing_pitch_bias_rad;
        c.elevator_rad        = cmd.elevator_rad;
        c.rudder_rad          = cmd.rudder_rad;
        c.roll_asym_rad       = cmd.roll_asym_rad;
        c.glide_mode          = cmd.glide_mode;
        orn_step_physics(&state, &c, dt_s, &last_sensors);
        last_stamp = stamp;
        return true;
    }

    bool inject_gust(CccVec3f gust_world, float duration_s) {
        orn_inject_gust(&state, to_orn(gust_world), duration_s);
        return true;
    }

    bool get_state(OrnithopterState* out) {
        if (!out) return false;
        out->stamp           = last_stamp;
        out->pos             = from_orn(state.pos);
        out->quat            = from_orn(state.quat);
        out->vel_world       = from_orn(state.vel_world);
        out->omega_body      = from_orn(state.omega_body);
        out->flap_phase_rad  = state.flap_phase_rad;
        out->left_flap_rad   = state.left_flap_rad;
        out->right_flap_rad  = state.right_flap_rad;
        out->left_outer_rad  = state.left_outer_rad;
        out->right_outer_rad = state.right_outer_rad;
        out->left_twist_rad  = state.left_twist_rad;
        out->right_twist_rad = state.right_twist_rad;
        out->elevator_rad    = state.elevator_rad;
        out->rudder_rad      = state.rudder_rad;
        out->lift_n          = state.lift_n;
        out->thrust_n        = state.thrust_n;
        out->drag_n          = state.drag_n;
        out->airspeed_mps    = state.airspeed_mps;
        out->aoa_rad         = state.aoa_rad;
        out->wind_world      = from_orn(state.wind_world);
        out->power_w         = state.power_w;
        out->on_ground       = state.on_ground;
        return true;
    }

    bool get_sensors(OrnithopterSensors* out) {
        if (!out) return false;
        out->stamp           = last_stamp;
        out->accel_raw_mps2  = from_orn(last_sensors.accel_raw_mps2);
        out->gyro_raw_rps    = from_orn(last_sensors.gyro_raw_rps);
        out->gps_pos         = from_orn(last_sensors.gps_pos);
        out->gps_vel         = from_orn(last_sensors.gps_vel);
        out->gps_quat        = from_orn(last_sensors.gps_quat);
        out->gps_valid       = last_sensors.gps_valid;
        out->gps_pos_std_m   = last_sensors.gps_pos_std_m;
        out->gps_vel_std_mps = last_sensors.gps_vel_std_mps;
        out->gps_rot_std_rad = last_sensors.gps_rot_std_rad;
        return true;
    }
};

CCC_REGISTER_PLUGIN(OrnithopterPlant)
