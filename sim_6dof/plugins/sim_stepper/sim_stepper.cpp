#include "ccc/plugin_cpp.hpp"
#include "force_model.h"
#include "rigid_body.h"
#include "sim_telemetry.h"

// Periodic orchestrator on `physics_rt`:
//   1. Queries current 6-DOF state from `IRigidBody6Dof`
//   2. Evaluates `IForceModel::compute_wrench`
//   3. Steps `IRigidBody6Dof::step`
//   4. Pushes updated state to `ISimTelemetrySink` (transparently bridged cross-thread)
struct SimStepper {
    static constexpr const char* kName = "sim_stepper";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::uses("body",      RIGID_BODY_V1_CONTRACT_REF),
            ccc::uses("forces",    FORCE_MODEL_V1_CONTRACT_REF),
            ccc::uses("telemetry", SIM_TELEMETRY_V1_CONTRACT_REF)
        );
    }

    rigid_body::v1::IRigidBody6DofClient body;
    force_model::v1::IForceModelClient forces;
    sim_telemetry::v1::ISimTelemetrySinkClient telemetry;
    float dt_s = 0.01f;
    int64_t telemetry_decimate = 1;
    int64_t tick_idx = 0;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        body = ctx.use<rigid_body::v1::IRigidBody6DofClient>("body");
        forces = ctx.use<force_model::v1::IForceModelClient>("forces");
        telemetry = ctx.use<sim_telemetry::v1::ISimTelemetrySinkClient>("telemetry");
        dt_s = static_cast<float>(cfg.f64("dt_s", 0.01));
        telemetry_decimate = cfg.i64("telemetry_decimate", 1);
        return body.valid() && forces.valid() && telemetry.valid();
    }

    void tick(ccc::Context&) {
        rigid_body::v1::BodyState st{};
        if (!body.get_state(&st)) return;

        force_model::v1::KinematicsSample kin{st.stamp, st.pos, st.vel, st.quat, st.omega};
        force_model::v1::WrenchOut wr{};
        if (!forces.compute_wrench(kin, &wr)) return;

        rigid_body::v1::StepWrench sw{wr.force_world, wr.torque_body, dt_s};
        if (!body.step(sw)) return;

        ++tick_idx;
        if (telemetry_decimate <= 1 || (tick_idx % telemetry_decimate) == 0) {
            if (body.get_state(&st)) {
                sim_telemetry::v1::StateFrame frame{
                    st.stamp, st.step_idx, st.pos, st.vel, st.quat, st.omega
                };
                (void)telemetry.on_state(frame);
            }
        }
    }
};

CCC_REGISTER_PLUGIN(SimStepper)
