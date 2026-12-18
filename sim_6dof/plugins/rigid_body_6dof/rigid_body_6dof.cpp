#include "ccc/plugin_cpp.hpp"
#include "math6dof.h"
#include "rigid_body.h"

using namespace rigid_body::v1;

// Passive MEM_STATIC_ONLY 6-DOF rigid-body dynamics integrator.
// Uses diagonal principal inertia (Ixx, Iyy, Izz) with Euler gyroscopic coupling:
//   I * omega_dot = torque_body - omega x (I * omega)
// and semi-implicit symplectic Euler integration + quaternion normalization.
struct RigidBody6Dof {
    static constexpr const char* kName = "rigid_body_6dof";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("body_api", RIGID_BODY_V1_CONTRACT_REF));
    }

    float mass_kg = 1.5f;
    float ixx = 0.03f;
    float iyy = 0.03f;
    float izz = 0.05f;
    BodyState state{};
    ccc::Context ctx{nullptr};

    bool init(ccc::Context& c, ccc::Config& cfg) {
        ctx = c;
        mass_kg = static_cast<float>(cfg.f64("mass_kg", 1.5));
        ixx = static_cast<float>(cfg.f64("ixx", 0.03));
        iyy = static_cast<float>(cfg.f64("iyy", 0.03));
        izz = static_cast<float>(cfg.f64("izz", 0.05));

        state.stamp = c.now_ns();
        state.step_idx = 0;
        state.pos = {
            static_cast<float>(cfg.f64("init_x", 0.0)),
            static_cast<float>(cfg.f64("init_y", 0.0)),
            static_cast<float>(cfg.f64("init_z", 10.0)),
        };
        state.vel = {
            static_cast<float>(cfg.f64("init_vx", 2.0)),
            static_cast<float>(cfg.f64("init_vy", 0.0)),
            static_cast<float>(cfg.f64("init_vz", 0.0)),
        };
        state.quat = { 1.0f, 0.0f, 0.0f, 0.0f };
        state.omega = {
            static_cast<float>(cfg.f64("init_wx", 0.0)),
            static_cast<float>(cfg.f64("init_wy", 0.5)),
            static_cast<float>(cfg.f64("init_wz", 0.1)),
        };
        return c.provide<IRigidBody6Dof>("body_api", this);
    }

    bool get_state(BodyState* out_state) {
        if (!out_state) return false;
        *out_state = state;
        return true;
    }

    bool step(StepWrench w) {
        const float dt = w.dt_s;
        if (dt <= 0.0f || mass_kg <= 0.0f) return false;

        // 1. Linear dynamics (world frame)
        const float inv_m = 1.0f / mass_kg;
        state.vel.x += w.force_world.x * inv_m * dt;
        state.vel.y += w.force_world.y * inv_m * dt;
        state.vel.z += w.force_world.z * inv_m * dt;

        state.pos.x += state.vel.x * dt;
        state.pos.y += state.vel.y * dt;
        state.pos.z += state.vel.z * dt;

        // 2. Rotational dynamics (body frame with gyroscopic term)
        const float wx = state.omega.x;
        const float wy = state.omega.y;
        const float wz = state.omega.z;
        const float gx = (izz - iyy) * wy * wz;
        const float gy = (ixx - izz) * wz * wx;
        const float gz = (iyy - ixx) * wx * wy;

        state.omega.x += ((w.torque_body.x - gx) / ixx) * dt;
        state.omega.y += ((w.torque_body.y - gy) / iyy) * dt;
        state.omega.z += ((w.torque_body.z - gz) / izz) * dt;

        // 3. Quaternion kinematics via zero-dep Depth-1 leaf library
        MathQuat q = { state.quat.w, state.quat.x, state.quat.y, state.quat.z };
        MathVec3 om = { state.omega.x, state.omega.y, state.omega.z };
        MathQuat qn = math6dof_quat_integrate(q, om, dt);
        state.quat = { qn.w, qn.x, qn.y, qn.z };

        ++state.step_idx;
        state.stamp = ctx.now_ns();
        return true;
    }
};

CCC_REGISTER_PLUGIN(RigidBody6Dof)
