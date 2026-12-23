#include "ccc/plugin_cpp.hpp"
#include "path_tracking.h"
#include "trajectory_generation.h"
#include "signal_filter.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace path_tracking::v1;
using namespace trajectory_generation::v1;
using namespace signal_filter::v1;

#define CHECK(c,m) do{if(!(c)){std::fprintf(stderr,"[TRAJ_TRACK FAIL] %s\n",m);std::abort();}}while(0)
bool near(float a,float b,float e=1e-3f){return std::fabs(a-b)<=e;}

struct TrajectoryTrackingSelftest {
    static constexpr const char* kName="trajectory_tracking_selftest";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(
        ccc::uses("pure",PATH_TRACKING_V1_CONTRACT_REF),ccc::uses("stanley",PATH_TRACKING_V1_CONTRACT_REF),
        ccc::uses("cubic",TRAJECTORY_GENERATION_V1_CONTRACT_REF),ccc::uses("minjerk",TRAJECTORY_GENERATION_V1_CONTRACT_REF),
        ccc::uses("filter",SIGNAL_FILTER_V1_CONTRACT_REF));}
    IPathTrackerClient pure{},stanley{};
    ITrajectoryGeneratorClient cubic{},minjerk{};
    ISignalFilterClient filter{};
    bool finished=false;
    bool init(ccc::Context& ctx,ccc::Config&){
        pure=ctx.use<IPathTrackerClient>("pure");stanley=ctx.use<IPathTrackerClient>("stanley");
        cubic=ctx.use<ITrajectoryGeneratorClient>("cubic");minjerk=ctx.use<ITrajectoryGeneratorClient>("minjerk");filter=ctx.use<ISignalFilterClient>("filter");
        return pure.valid()&&stanley.valid()&&cubic.valid()&&minjerk.valid()&&filter.valid();
    }
    void tick(ccc::Context&){
        if(finished)return;
        const TrackPoint path[3]={{{0,0,0},0,2},{{2,0,0},0,2},{{4,0,0},0,0.5f}};
        CHECK(pure.set_path(path,3)&&stanley.set_path(path,3),"set both tracker paths");
        VehicleState state{};state.pos={1,0.5f,0};state.yaw=0;state.speed=1.0f;
        TrackingCommand pp{},st{};
        CHECK(pure.compute(state,0.02f,&pp)&&stanley.compute(state,0.02f,&st),"compute both tracking commands");
        CHECK(pp.algorithm_id==1&&st.algorithm_id==2&&pp.cross_track_error<0&&st.cross_track_error<0,"trackers report signed right-side error");
        CHECK(pp.speed_cmd<=2.0f&&st.speed_cmd<=2.0f&&std::isfinite(pp.curvature_cmd)&&std::isfinite(st.curvature_cmd),"bounded finite tracking commands");

        const float wp[6]={0,0,1,1,2,0};
        TrajRequest req{0,2,3,1.0f,{2.0f,3.0f,0.0f},1,1};
        TrajInfo ci{},mi{};
        CHECK(cubic.plan(req,wp,6,nullptr,0,&ci)&&minjerk.plan(req,wp,6,nullptr,0,&mi),"plan cubic and minimum-jerk trajectories");
        CHECK(ci.algorithm_id==2&&mi.algorithm_id==3&&ci.peak_vel<=2.01f&&mi.peak_vel<=2.01f,"trajectory ids and velocity limits");
        float p[2]{},v[2]{},a[2]{};TrajSampleMeta meta{};
        CHECK(cubic.sample(0,ci.total_duration_s,p,2,v,2,a,2,&meta)&&meta.finished==1&&near(p[0],2)&&near(p[1],0),"cubic final sample clamps to goal");

        CHECK(filter.configure_channel(FilterDesign{0,1,1,100.0f,5.0f,0.707f,0.0f}),"configure low-pass channel");
        float y=0;CHECK(filter.step(0,1.0f,&y)&&y>0&&y<1.0f,"low-pass response starts below step input");
        CHECK(filter.step(0,1.0f,&y)&&y>0,"low-pass response advances");
        std::printf("[TRAJ_TRACK SELFTEST] pure curvature=%.3f Stanley steer=%.3f cubic/minjerk T=%.3f/%.3f lowpass=%.3f PASSED\n",
            static_cast<double>(pp.curvature_cmd),static_cast<double>(st.steer_cmd),static_cast<double>(ci.total_duration_s),static_cast<double>(mi.total_duration_s),static_cast<double>(y));
        finished=true;
    }
};

CCC_REGISTER_PLUGIN(TrajectoryTrackingSelftest)
