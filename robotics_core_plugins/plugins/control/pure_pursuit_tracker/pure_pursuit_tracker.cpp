#include "ccc/plugin_cpp.hpp"
#include "path_tracking.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

using namespace path_tracking::v1;

namespace {
constexpr uint32_t kMaxPath = 256;
constexpr float kPi = 3.14159265358979323846f;
float wrap(float x) { while (x > kPi) x -= 2.0f*kPi; while (x < -kPi) x += 2.0f*kPi; return x; }
bool finite(float x) { return std::isfinite(x); }
float dist2(float ax, float ay, float bx, float by) { const float x=bx-ax,y=by-ay; return x*x+y*y; }
}

struct PurePursuitTracker {
    static constexpr const char* kName = "pure_pursuit_tracker";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces() { return ccc::interfaces(ccc::provides("tracker_api", PATH_TRACKING_V1_CONTRACT_REF)); }

    TrackPoint path[kMaxPath]{};
    uint32_t count = 0;
    float lookahead = 1.0f, wheelbase = 0.5f, goal_tolerance = 0.2f, min_speed = 0.0f;

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        lookahead=static_cast<float>(cfg.f64("lookahead_m",1.0));
        wheelbase=static_cast<float>(cfg.f64("wheelbase_m",0.5));
        goal_tolerance=static_cast<float>(cfg.f64("goal_tolerance_m",0.2));
        min_speed=static_cast<float>(cfg.f64("min_speed_mps",0.0));
        if (!finite(lookahead)||lookahead<=0||!finite(wheelbase)||wheelbase<=0||!finite(goal_tolerance)||goal_tolerance<0||!finite(min_speed)||min_speed<0) return false;
        return ctx.provide<IPathTracker>("tracker_api",this);
    }

    bool set_path(const TrackPoint* p,size_t n) {
        if (!p||n<2||n>kMaxPath) return false;
        for(size_t i=0;i<n;++i) if(!finite(p[i].pos.x)||!finite(p[i].pos.y)||!finite(p[i].yaw)||!finite(p[i].speed)||p[i].speed<0) return false;
        for(size_t i=0;i<n;++i) path[i]=p[i]; count=static_cast<uint32_t>(n); return true;
    }
    bool clear_path(){count=0;return true;}
    uint32_t get_path_length(){return count;}

    bool compute(VehicleState s,float dt,TrackingCommand* out) {
        if(!out||count<2||!finite(s.pos.x)||!finite(s.pos.y)||!finite(s.yaw)||!finite(s.speed)||!finite(dt)||dt<=0) return false;
        uint32_t nearest=0; float best=std::numeric_limits<float>::infinity();
        for(uint32_t i=0;i<count;++i){float d=dist2(s.pos.x,s.pos.y,path[i].pos.x,path[i].pos.y);if(d<best){best=d;nearest=i;}}
        uint32_t target=nearest;
        while(target+1<count && dist2(s.pos.x,s.pos.y,path[target].pos.x,path[target].pos.y)<lookahead*lookahead) ++target;
        const TrackPoint& p=path[target];
        const float dx=p.pos.x-s.pos.x,dy=p.pos.y-s.pos.y;
        const float c=std::cos(s.yaw),sn=std::sin(s.yaw);
        const float lateral=-sn*dx+c*dy;
        const float ld2=dx*dx+dy*dy;
        const float curvature=ld2>1e-8f ? 2.0f*lateral/ld2 : 0.0f;
        const float speed=p.speed;
        const float goal_d2=dist2(s.pos.x,s.pos.y,path[count-1].pos.x,path[count-1].pos.y);
        const bool finished=goal_d2<=goal_tolerance*goal_tolerance;
        const float path_yaw=target+1<count?std::atan2(path[target+1].pos.y-p.pos.y,path[target+1].pos.x-p.pos.x):p.yaw;
        *out=TrackingCommand{s.stamp,1,finished?0.0f:speed,finished?0.0f:curvature,finished?0.0f:speed*curvature,
            finished?0.0f:std::atan(wheelbase*curvature),lateral,wrap(path_yaw-s.yaw),target,p.pos,finished?1u:0u};
        return true;
    }
};

CCC_REGISTER_PLUGIN(PurePursuitTracker)
