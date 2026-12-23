#include "ccc/plugin_cpp.hpp"
#include "feedback_control.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace feedback_control::v1;
#define CHECK(c,m) do{if(!(c)){std::fprintf(stderr,"[CONTROL FAIL] %s\n",m);std::abort();}}while(0)

struct ControlSelftest {
    static constexpr const char* kName="control_selftest";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("lqr_a",FEEDBACK_CONTROL_V1_CONTRACT_REF),ccc::uses("lqr_b",FEEDBACK_CONTROL_V1_CONTRACT_REF),ccc::uses("mpc",FEEDBACK_CONTROL_V1_CONTRACT_REF),ccc::uses("ilqr",FEEDBACK_CONTROL_V1_CONTRACT_REF));}
    IFeedbackControllerClient a{},b{},mpc{},ilqr{};bool finished=false;
    bool init(ccc::Context&ctx,ccc::Config&){a=ctx.use<IFeedbackControllerClient>("lqr_a");b=ctx.use<IFeedbackControllerClient>("lqr_b");mpc=ctx.use<IFeedbackControllerClient>("mpc");ilqr=ctx.use<IFeedbackControllerClient>("ilqr");return a.valid()&&b.valid()&&mpc.valid()&&ilqr.valid();}
    void tick(ccc::Context&){if(finished)return;
        const float xr[2]={1,0},ur[1]={0},x[2]={0,0};CHECK(a.set_reference(xr,2,ur,1)&&b.set_reference(xr,2,ur,1)&&mpc.set_reference(xr,2,ur,1)&&ilqr.set_reference(xr,2,ur,1),"set controller references");
        float ua[1]{},ub[1]{},um[1]{},ui[1]{};ControlStatus sa{},sb{},sm{},si{};
        CHECK(a.compute(10000000,x,2,ua,1,&sa)&&b.compute(10000000,x,2,ub,1,&sb),"compute both LQRs");
        CHECK(mpc.compute(10000000,x,2,um,1,&sm)&&ilqr.compute(10000000,x,2,ui,1,&si),"compute MPC and iLQR");
        CHECK(sa.status==0&&sb.status==0&&ua[0]>0&&ua[0]<=2.0f&&std::fabs(ua[0]-ub[0])<1e-6f,"bounded deterministic control action");
        CHECK(sm.status==0&&si.status==0&&std::isfinite(um[0])&&std::isfinite(ui[0])&&std::fabs(um[0])<=2.0f&&std::fabs(ui[0])<=2.0f,"finite horizon controls remain within actuator bounds");
        CHECK(sm.cost < 9.0f, "MPC optimizer reduces the zero-control horizon cost");
        float predicted[2]{};CHECK(a.get_predicted_state(0,predicted,2)==true&&std::fabs(predicted[0]-x[0])<1e-6f,"k=0 prediction is current state");
        std::printf("[CONTROL SELFTEST] LQR/MPC/iLQR u=%.4f/%.4f/%.4f MPC(iter=%u,status=%u,cost=%.7f) tracking_error=%.3f PASSED\n",static_cast<double>(ua[0]),static_cast<double>(um[0]),static_cast<double>(ui[0]),sm.iterations,sm.status,static_cast<double>(sm.cost),static_cast<double>(sa.tracking_error));finished=true;
    }
};
CCC_REGISTER_PLUGIN(ControlSelftest)
