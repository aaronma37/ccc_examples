#ifndef ORBITAL_C99_H
#define ORBITAL_C99_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ORB_MAX_BODIES 8
#define ORB_MAX_GATES  16

// Gate flags
#define ORB_GATE_BANK_ALIGNED (1u << 0)
#define ORB_GATE_RETRO_FLIP   (1u << 1)
#define ORB_GATE_MOVING       (1u << 2)

typedef struct OrbVec3 {
    float x, y, z;
} OrbVec3;

typedef struct OrbQuat {
    float x, y, z, w;
} OrbQuat;

typedef struct OrbShipState {
    OrbVec3 pos;
    OrbVec3 vel;
    OrbQuat quat;           // Body -> World rotation (body +X = forward)
    OrbVec3 omega;          // Body-frame angular velocity (rad/s)
    OrbVec3 wheel_h;        // 3-axis reaction wheel momentum (N*m*s)
    float   gimbal[2];      // Actual gimbal pitch/yaw (rad)
    float   throttle_act;   // Actual spooled main throttle [0, 1]
    float   fuel_kg;        // Remaining propellant (kg)
    uint32_t rcs_fault_mask;// 12-bit mask of failed/stuck-off RCS nozzles
    float   thermal;        // Normalized thermal load [0, 1]
    uint32_t next_gate_idx;
    uint32_t gates_cleared;
    float   score;
    uint8_t crashed;
} OrbShipState;

typedef struct OrbCmd {
    float    main_throttle; // [0, 1]
    float    gimbal_des[2]; // [-0.21, +0.21] rad
    OrbVec3  wheel_torque;  // N*m
    uint16_t rcs_bits;      // 12-bit quantized RCS nozzle mask
} OrbCmd;

typedef struct OrbGravityBody {
    OrbVec3 pos;
    OrbVec3 vel;
    float   mu;             // GM (m^3/s^2)
    float   j2;             // Oblateness perturbation
    float   radius;         // Collision radius (m)
    float   orbit_radius;
    float   orbit_omega;
    float   orbit_phase0;
} OrbGravityBody;

typedef struct OrbRingGate {
    OrbVec3  pos;
    OrbQuat  quat;          // Local +Z = gate normal
    float    radius;
    float    req_bank_rad;
    uint32_t gate_flags;
    float    orbit_radius;
    float    orbit_omega;
    float    orbit_phase0;
} OrbRingGate;

typedef struct OrbArena {
    OrbGravityBody bodies[ORB_MAX_BODIES];
    uint32_t       body_count;
    OrbRingGate    gates[ORB_MAX_GATES];
    uint32_t       gate_count;
} OrbArena;

// Update orbiting gravity bodies and moving gates to simulation time t_s
void orbital_update_arena(OrbArena* arena, float t_s);

// Evaluate multi-body + J2 gravitational acceleration (world) and gravity-gradient torque (body)
void orbital_eval_gravity(
    OrbVec3 pos,
    OrbQuat quat,
    OrbVec3 inertia_diag,
    const OrbGravityBody* bodies,
    uint32_t body_count,
    OrbVec3* accel_out,
    OrbVec3* tau_gg_body_out
);

// Step spacecraft state by dt using 4th-order Runge-Kutta + gate crossing + collision checks
void orbital_step_rk4(
    OrbShipState* ship,
    const OrbCmd* cmd,
    OrbArena* arena,
    float t_s,
    float dt
);

// Initialize the default Binary Asteroid Slalom course and starting ship state
void orbital_init_binary_slalom(OrbShipState* ship_out, OrbArena* arena_out);

#ifdef __cplusplus
}
#endif

#endif // ORBITAL_C99_H
