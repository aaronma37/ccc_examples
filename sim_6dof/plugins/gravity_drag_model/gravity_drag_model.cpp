#include "ccc/plugin_cpp.hpp"
#include "force_model.h"
#include "math6dof.h"

using namespace force_model::v1;

// Passive MEM_STATIC_ONLY force/torque model:
// Gravity (-m*g in world Z) + body-frame thrust rotated into world frame + linear/angular drag.
struct GravityDragModel {
    static constexpr const char* kName = "gravity_drag_model";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("force_api", FORCE_MODEL_V1_CONTRACT_REF));
    }

    float mass_kg = 1.5f;
    float gravity = 9.81f;
    float linear_drag = 0.08f;
    float angular_drag = 0.01f;
    float thrust_z_n = 15.0f; // Body +Z thrust (e.g. hover/climb)

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        mass_kg = static_cast<float>(cfg.f64("mass_kg", 1.5));
        gravity = static_cast<float>(cfg.f64("gravity", 9.81));
        linear_drag = static_cast<float>(cfg.f64("linear_drag", 0.08));
        angular_drag = static_cast<float>(cfg.f64("angular_drag", 0.01));
        thrust_z_n = static_cast<float>(cfg.f64("thrust_z_n", 15.0));
        return ctx.provide<IForceModel>("force_api", this);
    }

    bool compute_wrench(KinematicsSample kin, WrenchOut* out) {
        if (!out) return false;
        MathQuat q = { kin.quat.w, kin.quat.x, kin.quat.y, kin.quat.z };
        MathVec3 thrust_body = { 0.0f, 0.0f, thrust_z_n };
        MathVec3 thrust_world = math6dof_quat_rotate_vec3(q, thrust_body);

        out->force_world = {
            thrust_world.x - linear_drag * kin.vel.x,
            thrust_world.y - linear_drag * kin.vel.y,
            thrust_world.z - mass_kg * gravity - linear_drag * kin.vel.z,
        };
        out->torque_body = {
            -angular_drag * kin.omega.x,
            -angular_drag * kin.omega.y,
            -angular_drag * kin.omega.z,
        };
        return true;
    }
};

CCC_REGISTER_PLUGIN(GravityDragModel)
