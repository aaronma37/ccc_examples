#include "ccc/plugin_cpp.hpp"
#include "path_tracking.h"

#include <cmath>
#include <cstdint>
#include <limits>

using namespace path_tracking::v1;

namespace {
constexpr uint32_t kMaxPath = 256;
constexpr float kPi = 3.14159265358979323846f;
float wrap(float x) { while (x > kPi) x -= 2.0f*kPi; while (x < -kPi) x += 2.0f*kPi; return x; }
bool finite(float x) { return std::isfinite(x); }
}

struct StanleyTracker {
    static constexpr const char* kName = "stanley_tracker";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces() { return ccc::interfaces(ccc::provides("tracker_api", PATH_TRACKING_V1_CONTRACT_REF)); }

    TrackPoint path[kMaxPath]{};
    uint32_t count = 0;
    float gain = 1.0f, soft_speed = 0.25f, wheelbase = 0.5f, goal_tolerance = 0.2f;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        gain=static_cast<float>(cfg.f64("cross_track_gain",1.0));
        soft_speed=static_cast<float>(cfg.f64("soft_speed_mps",0.25));
        wheelbase=static_cast<float>(cfg.f64("wheelbase_m",0.5));
        goal_tolerance=static_cast<float>(cfg.f64("goal_tolerance_m",0.2));
        if(!finite(gain)||gain<0||!finite(soft_speed)||soft_speed<=0||!finite(wheelbase)||wheelbase<=0||!finite(goal_tolerance)||goal_tolerance<0) return false;
        return ctx.provide<IPathTracker>("tracker_api",this);
    }
    bool set_path(const TrackPoint* p,size_t n) {
        if(!p||n<2||n>kMaxPath)return false;
        for(size_t i=0;i<n;++i) if(!finite(p[i].pos.x)||!finite(p[i].pos.y)||!finite(p[i].yaw)||!finite(p[i].speed)||p[i].speed<0)return false;
        for(size_t i=0;i<n;++i)path[i]=p[i];count=static_cast<uint32_t>(n);return true;
    }
    bool clear_path(){count=0;return true;}
    uint32_t get_path_length(){return count;}

    bool compute(VehicleState s,float dt,TrackingCommand* out) {
        if(!out||count<2||!finite(s.pos.x)||!finite(s.pos.y)||!finite(s.yaw)||!finite(s.speed)||!finite(dt)||dt<=0)return false;
        uint32_t nearest=0;float best=std::numeric_limits<float>::infinity();
        for(uint32_t i=0;i<count;++i){const float dx=path[i].pos.x-s.pos.x,dy=path[i].pos.y-s.pos.y,d=dx*dx+dy*dy;if(d<best){best=d;nearest=i;}}
        const TrackPoint& p=path[nearest];
        float path_yaw=p.yaw;
        if(nearest+1<count)path_yaw=std::atan2(path[nearest+1].pos.y-p.pos.y,path[nearest+1].pos.x-p.pos.x);
        else if(nearest>0)path_yaw=std::atan2(p.pos.y-path[nearest-1].pos.y,p.pos.x-path[nearest-1].pos.x);
        const float dx=p.pos.x-s.pos.x,dy=p.pos.y-s.pos.y;
        const float cte=-std::sin(path_yaw)*dx+std::cos(path_yaw)*dy;
        const float heading=wrap(path_yaw-s.yaw);
        const float correction=std::atan2(gain*cte,std::fabs(s.speed)+soft_speed);
        const float steer=wrap(heading+correction);
        const float curvature=std::tan(steer)/wheelbase;
        const float goal_dx=path[count-1].pos.x-s.pos.x,goal_dy=path[count-1].pos.y-s.pos.y;
        const bool finished=goal_dx*goal_dx+goal_dy*goal_dy<=goal_tolerance*goal_tolerance;
        const float speed=finished?0.0f:p.speed;
        *out=TrackingCommand{s.stamp,2,speed,finished?0.0f:curvature,finished?0.0f:speed*curvature,
            finished?0.0f:steer,cte,heading,nearest,p.pos,finished?1u:0u};
        return true;
    }
};

CCC_REGISTER_PLUGIN(StanleyTracker)
