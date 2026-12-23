#ifndef ORNITHOPTER_AERO_C99_H
#define ORNITHOPTER_AERO_C99_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x, y, z;
} OrnVec3;

typedef struct {
    float w, x, y, z;
} OrnQuat;

typedef struct {
    float flap_freq_hz;
    float flap_amp_rad;
    float wing_pitch_bias_rad;
    float elevator_rad;
    float rudder_rad;
    float roll_asym_rad;
    uint32_t glide_mode;
} OrnCmd;

typedef struct {
    // 6-DOF rigid body state (world frame: +X East, +Y North, +Z Up; body: +X nose, +Y left, +Z up)
    OrnVec3 pos;
    OrnQuat quat;
    OrnVec3 vel_world;
    OrnVec3 omega_body;

    // Actuator states (first-order motor & servo lag + aeroelastic wing twist)
    float flap_phase_rad;
    float flap_freq_act;
    float flap_amp_filt;
    float elev_act;
    float rud_act;
    float roll_asym_act;
    float twist_l_act;
    float twist_r_act;
    float twist_l_dot;
    float twist_r_dot;

    // Wing articulation outputs (for TF + visualizer)
    float left_flap_rad;
    float right_flap_rad;
    float left_outer_rad;
    float right_outer_rad;
    float left_twist_rad;
    float right_twist_rad;
    float elevator_rad;
    float rudder_rad;

    // Last step aerodynamics & kinematics
    OrnVec3 accel_world;
    OrnVec3 wind_world;
    float lift_n;
    float thrust_n;
    float drag_n;
    float airspeed_mps;
    float aoa_rad;
    float power_w;
    uint32_t on_ground;

    // Wind gust state
    OrnVec3 gust_vec;
    float gust_timer_s;

    // Deterministic sensor state (including onboard AHRS gravity LPF)
    uint64_t rng_state;
    OrnVec3 accel_bias;
    OrnVec3 gyro_bias;
    OrnVec3 grav_lpf_body;
    uint32_t tick_count;
} OrnState;

typedef struct {
    OrnVec3 accel_raw_mps2;
    OrnVec3 gyro_raw_rps;
    OrnVec3 gps_pos;
    OrnVec3 gps_vel;
    OrnQuat gps_quat;       // Real AHRS attitude synthesized from noisy mag + LPF accel gravity tilt
    uint32_t gps_valid;
    float gps_pos_std_m;
    float gps_vel_std_mps;
    float gps_rot_std_rad;
} OrnSensors;

void orn_state_init(OrnState* s, OrnVec3 pos, OrnVec3 vel, float yaw_rad, uint64_t seed);
void orn_inject_gust(OrnState* s, OrnVec3 gust_world, float duration_s);
void orn_step_physics(OrnState* s, const OrnCmd* cmd, float dt_s, OrnSensors* out_sensors);

// Utility helpers
OrnVec3 orn_quat_rotate(OrnQuat q, OrnVec3 v);
OrnVec3 orn_quat_rotate_inv(OrnQuat q, OrnVec3 v);
void orn_quat_to_euler(OrnQuat q, float* roll, float* pitch, float* yaw);
OrnQuat orn_quat_from_yaw(float yaw);

#ifdef __cplusplus
}
#endif

#endif // ORNITHOPTER_AERO_C99_H
