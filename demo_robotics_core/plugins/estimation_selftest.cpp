#include "ccc/plugin_cpp.hpp"
#include "state_filter.h"
#include "state_estimate.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace state_filter::v1;
using namespace state_estimate::v1;
#define CHECK(c,m) do{if(!(c)){std::fprintf(stderr,"[ESTIMATION FAIL] %s\n",m);std::abort();}}while(0)

struct EstimationSelftest {
    static constexpr const char* kName="estimation_selftest";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("ekf_a",STATE_FILTER_V1_CONTRACT_REF),ccc::uses("ekf_b",STATE_FILTER_V1_CONTRACT_REF),ccc::uses("ukf_a",STATE_FILTER_V1_CONTRACT_REF),ccc::uses("ukf_b",STATE_FILTER_V1_CONTRACT_REF),ccc::uses("ins",STATE_ESTIMATE_V1_CONTRACT_REF));}
    IStateFilterClient a{},b{},u_a{},u_b{};IStateEstimatorClient ins{};bool finished=false;
    bool init(ccc::Context& ctx,ccc::Config&){a=ctx.use<IStateFilterClient>("ekf_a");b=ctx.use<IStateFilterClient>("ekf_b");u_a=ctx.use<IStateFilterClient>("ukf_a");u_b=ctx.use<IStateFilterClient>("ukf_b");ins=ctx.use<IStateEstimatorClient>("ins");return a.valid()&&b.valid()&&u_a.valid()&&u_b.valid()&&ins.valid();}
    void tick(ccc::Context&){
        if(finished)return;
        const float x0[2]={0,0},p0[2]={1,1},u[1]={1};
        CHECK(a.reset(0,x0,2,p0,2)&&b.reset(0,x0,2,p0,2),"reset both EKFs");
        CHECK(u_a.reset(0,x0,2,p0,2)&&u_b.reset(0,x0,2,p0,2),"reset both UKFs");
        CHECK(a.predict(100000000,u,1,0.1f)&&b.predict(100000000,u,1,0.1f),"predict both EKFs");
        CHECK(u_a.predict(100000000,u,1,0.1f)&&u_b.predict(100000000,u,1,0.1f),"predict both UKFs");
        const float z[1]={0.02f};UpdateResult ua{},ub{};
        CHECK(a.update(100000000,1,z,1,nullptr,0,&ua)&&b.update(100000000,1,z,1,nullptr,0,&ub),"update both EKFs");
        UpdateResult uua{},uub{};CHECK(u_a.update(100000000,1,z,1,nullptr,0,&uua)&&u_b.update(100000000,1,z,1,nullptr,0,&uub),"update both UKFs");
        CHECK(ua.accepted==1&&ub.accepted==1&&ua.nis>=0,"accepted finite innovation");
        float xa[2]{},xb[2]{},pa[4]{},pb[4]{};
        CHECK(a.get_state(xa,2)==2&&b.get_state(xb,2)==2&&a.get_covariance(pa,4)==4&&b.get_covariance(pb,4)==4,"read both posterior states");
        CHECK(std::fabs(xa[0]-xb[0])<1e-6f&&std::fabs(xa[1]-xb[1])<1e-6f,"same-model EKFs are deterministic and agree");
        CHECK(pa[0]<p0[0]&&pa[3]<p0[1]&&std::fabs(pa[0]-pb[0])<1e-6f,"measurement reduces covariance consistently");
        float xua[2]{},xub[2]{};CHECK(u_a.get_state(xua,2)==2&&u_b.get_state(xub,2)==2&&uua.accepted==1&&uub.accepted==1,"UKF measurements accepted");
        CHECK(std::fabs(xua[0]-xub[0])<1e-6f&&std::fabs(xua[1]-xub[1])<1e-6f,"same-model UKFs are deterministic and agree");
        FilterStatus status{};CHECK(a.get_status(&status)&&status.predict_count==1&&status.update_count==1&&status.healthy==1,"EKF status counters and health");
        RobotState initial{};initial.quat={1,0,0,0};initial.pos_var={0.5f,0.5f,0.5f};initial.rot_var={0.1f,0.1f,0.1f};
        CHECK(ins.reset(initial),"reset 15-state ESKF INS");
        ImuMeasurement imu{};imu.stamp=10000000;imu.accel_mps2={0,0,9.80665f};imu.gyro_rps={0,0,0};imu.valid_flags=3;
        CHECK(ins.predict_imu(imu,0.01f),"ESKF stationary IMU predict");
        PoseMeasurement pose{};pose.stamp=20000000;pose.pos={0.02f,0,0};pose.quat={1,0,0,0};pose.pos_std_m=0.05f;pose.rot_std_rad=0.02f;
        CHECK(ins.update_pose(pose),"ESKF full pose update");RobotState ins_state{};CHECK(ins.get_state(&ins_state)&&std::isfinite(ins_state.pos.x)&&ins_state.pos.x>0,"ESKF injects pose error correction");
        std::printf("[ESTIMATION SELFTEST] EKF=(%.4f, %.4f) UKF=(%.4f, %.4f) Pdiag=(%.4f, %.4f) NIS=%.3f PASSED\n",static_cast<double>(xa[0]),static_cast<double>(xa[1]),static_cast<double>(xua[0]),static_cast<double>(xua[1]),static_cast<double>(pa[0]),static_cast<double>(pa[3]),static_cast<double>(ua.nis));
        finished=true;
    }
};
CCC_REGISTER_PLUGIN(EstimationSelftest)
