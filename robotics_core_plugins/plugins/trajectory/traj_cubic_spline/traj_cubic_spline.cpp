#include "ccc/plugin_cpp.hpp"
#include "trajectory_generation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

using namespace trajectory_generation::v1;

namespace {
constexpr uint32_t kSlots=4,kMaxDim=16,kMaxWaypoints=64;
struct Slot { bool valid=false; uint32_t dim=0,n=0; float total=0, peak_v=0, peak_a=0; float q[kMaxWaypoints*kMaxDim]{}; float v[kMaxWaypoints*kMaxDim]{}; float t[kMaxWaypoints]{}; };
bool finite(float x){return std::isfinite(x);}
}

struct TrajCubicSpline {
    static constexpr const char* kName="traj_cubic_spline";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::provides("trajectory_api",TRAJECTORY_GENERATION_V1_CONTRACT_REF));}
    Slot slots[kSlots]{};
    bool init(ccc::Context&ctx,ccc::Config&){return ctx.provide<ITrajectoryGenerator>("trajectory_api",this);}

    bool plan(TrajRequest req,const float* wp,size_t wp_len,const float* times,size_t time_len,TrajInfo* out){
        if(!out||req.traj_id>=kSlots||!wp||req.dim==0||req.dim>kMaxDim||req.waypoint_count<2||req.waypoint_count>kMaxWaypoints||!finite(req.nominal_speed))return false;
        const size_t count=static_cast<size_t>(req.dim)*req.waypoint_count;
        if(wp_len<count||(time_len&&(!times||time_len<req.waypoint_count-1)))return false;
        if(!finite(req.limits.max_vel)||!finite(req.limits.max_accel)||!finite(req.limits.max_jerk)||req.limits.max_vel<0||req.limits.max_accel<0)return false;
        Slot s{};s.dim=req.dim;s.n=req.waypoint_count;
        for(size_t i=0;i<count;++i){if(!finite(wp[i]))return false;s.q[i]=wp[i];}
        float duration[kMaxWaypoints]{};
        for(uint32_t seg=0;seg+1<s.n;++seg){
            float d2=0;for(uint32_t j=0;j<s.dim;++j){const float d=s.q[(seg+1)*s.dim+j]-s.q[seg*s.dim+j];d2+=d*d;}
            const float distance=std::sqrt(d2);
            float T=time_len?times[seg]:(req.nominal_speed>0?distance/req.nominal_speed:1.0f);
            if(!finite(T)||T<=0)return false;
            // Rest-to-rest conservative bounds; shared spline tangents are subsequently checked by sampling.
            if(req.limits.max_vel>0)T=std::max(T,1.5f*distance/req.limits.max_vel);
            if(req.limits.max_accel>0)T=std::max(T,std::sqrt(6.0f*distance/req.limits.max_accel));
            if(req.limits.max_jerk>0)T=std::max(T,std::cbrt(12.0f*distance/req.limits.max_jerk));
            duration[seg]=T;s.t[seg+1]=s.t[seg]+T;
        }
        s.total=s.t[s.n-1];
        for(uint32_t i=0;i<s.n;++i)for(uint32_t j=0;j<s.dim;++j){
            float tangent=0;
            if(i==0){const float dt=s.t[1]-s.t[0];tangent=(s.q[s.dim+j]-s.q[j])/dt;if(req.start_vel_zero)tangent=0;}
            else if(i+1==s.n){const float dt=s.t[i]-s.t[i-1];tangent=(s.q[i*s.dim+j]-s.q[(i-1)*s.dim+j])/dt;if(req.end_vel_zero)tangent=0;}
            else {const float d0=s.t[i]-s.t[i-1],d1=s.t[i+1]-s.t[i];const float m0=(s.q[i*s.dim+j]-s.q[(i-1)*s.dim+j])/d0,m1=(s.q[(i+1)*s.dim+j]-s.q[i*s.dim+j])/d1;tangent=(m0*d1+m1*d0)/(d0+d1);}
            s.v[i*s.dim+j]=tangent;
        }
        s.valid=true;
        for(uint32_t seg=0;seg+1<s.n;++seg)for(uint32_t sample=0;sample<=20;++sample){float pos[kMaxDim]{},vel[kMaxDim]{},acc[kMaxDim]{};sample_slot(s,s.t[seg]+duration[seg]*sample/20.0f,seg,pos,vel,acc);for(uint32_t j=0;j<s.dim;++j){s.peak_v=std::max(s.peak_v,std::fabs(vel[j]));s.peak_a=std::max(s.peak_a,std::fabs(acc[j]));}}
        if((req.limits.max_vel>0&&s.peak_v>req.limits.max_vel*1.001f)||(req.limits.max_accel>0&&s.peak_a>req.limits.max_accel*1.001f))return false;
        slots[req.traj_id]=s;*out=TrajInfo{req.traj_id,2,1,s.dim,s.n-1,s.total,s.peak_v,s.peak_a};return true;
    }
    void sample_slot(const Slot& s,float t,uint32_t seg,float* p,float* v,float* a)const{
        const float T=s.t[seg+1]-s.t[seg],u=std::clamp((t-s.t[seg])/T,0.0f,1.0f),u2=u*u,u3=u2*u;
        const float h00=2*u3-3*u2+1,h10=u3-2*u2+u,h01=-2*u3+3*u2,h11=u3-u2;
        const float dh00=(6*u2-6*u)/T,dh10=3*u2-4*u+1,dh01=(-6*u2+6*u)/T,dh11=3*u2-2*u;
        const float d2h00=(12*u-6)/(T*T),d2h10=(6*u-4)/T,d2h01=(-12*u+6)/(T*T),d2h11=(6*u-2)/T;
        for(uint32_t j=0;j<s.dim;++j){const float q0=s.q[seg*s.dim+j],q1=s.q[(seg+1)*s.dim+j],v0=s.v[seg*s.dim+j],v1=s.v[(seg+1)*s.dim+j];p[j]=h00*q0+h10*T*v0+h01*q1+h11*T*v1;v[j]=dh00*q0+dh10*v0+dh01*q1+dh11*v1;a[j]=d2h00*q0+d2h10*v0+d2h01*q1+d2h11*v1;}
    }
    bool get_info(uint32_t id,TrajInfo* out){if(id>=kSlots||!out||!slots[id].valid)return false;const Slot&s=slots[id];*out=TrajInfo{id,2,1,s.dim,s.n-1,s.total,s.peak_v,s.peak_a};return true;}
    bool sample(uint32_t id,float t,float* pos,size_t pos_len,float* vel,size_t vel_len,float* acc,size_t acc_len,TrajSampleMeta* meta){
        if(id>=kSlots||!slots[id].valid||!meta||!finite(t))return false;const Slot&s=slots[id];if((pos&&pos_len<s.dim)||(vel&&vel_len<s.dim)||(acc&&acc_len<s.dim))return false;
        if(t<=0){for(uint32_t j=0;j<s.dim;++j){if(pos)pos[j]=s.q[j];if(vel)vel[j]=0;if(acc)acc[j]=0;}*meta=TrajSampleMeta{0,0,0};return true;}
        if(t>=s.total){for(uint32_t j=0;j<s.dim;++j){if(pos)pos[j]=s.q[(s.n-1)*s.dim+j];if(vel)vel[j]=0;if(acc)acc[j]=0;}*meta=TrajSampleMeta{s.total,s.n-2,1};return true;}
        uint32_t seg=0;while(seg+1<s.n-1&&t>s.t[seg+1])++seg;float p[kMaxDim]{},v[kMaxDim]{},a[kMaxDim]{};sample_slot(s,t,seg,p,v,a);for(uint32_t j=0;j<s.dim;++j){if(pos)pos[j]=p[j];if(vel)vel[j]=v[j];if(acc)acc[j]=a[j];}*meta=TrajSampleMeta{t,seg,0};return true;
    }
};

CCC_REGISTER_PLUGIN(TrajCubicSpline)
