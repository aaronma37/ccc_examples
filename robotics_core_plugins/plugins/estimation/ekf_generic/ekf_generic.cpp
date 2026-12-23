#include "ccc/plugin_cpp.hpp"
#include "state_filter.h"
#include "system_model.h"
#include "linalg_c99.h"

#include <cmath>
#include <cstdint>
#include <cstring>

using namespace state_filter::v1;
using namespace system_model::v1;

namespace { constexpr uint32_t kN=24,kP=12; bool finite(float x){return std::isfinite(x);} }

struct EkfGeneric {
    static constexpr const char* kName="ekf_generic";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("dynamics",SYSTEM_MODEL_V1_CONTRACT_REF),ccc::uses("observation",SYSTEM_MODEL_V1_CONTRACT_REF),ccc::provides("filter_api",STATE_FILTER_V1_CONTRACT_REF));}
    IDynamicsModelClient dynamics{}; IObservationModelClient observation{};
    uint32_t n=0,m=0,angle_mask=0,predict_count=0,update_count=0,reject_count=0;
    float x[kN]{},p[kN*kN]{}; bool initialized=false,healthy=true;
    float gate_scale=1.0f,last_nis=0; CccTimestampNs last_stamp=0;
    bool init(ccc::Context& ctx,ccc::Config& cfg){
        gate_scale=static_cast<float>(cfg.f64("nis_gate_scale",1.0));if(!finite(gate_scale)||gate_scale<0)return false;
        dynamics=ctx.use<IDynamicsModelClient>("dynamics");observation=ctx.use<IObservationModelClient>("observation");
        DynamicsInfo info{};if(!dynamics.valid()||!observation.valid()||!dynamics.get_info(&info)||info.state_dim==0||info.state_dim>kN)return false;
        n=info.state_dim;m=info.control_dim;angle_mask=info.angle_state_mask;
        return ctx.provide<IStateFilter>("filter_api",this);
    }
    bool get_info(FilterInfo* out){if(!out||n==0)return false;*out=FilterInfo{1,n,m,kN,kP};return true;}
    bool reset(CccTimestampNs stamp,const float* x0,size_t x_len,const float* p0,size_t p_len){
        if(!x0||x_len!=n||!p0||!(p_len==n||p_len==n*n))return false;
        for(uint32_t i=0;i<n;++i)if(!finite(x0[i]))return false;
        if(la_cov_from_spec(p,p0,p_len,n)!=0||!la_all_finite(p,n*n))return false;
        for(uint32_t i=0;i<n;++i)if(p[i*n+i]<0)return false;
        std::memcpy(x,x0,n*sizeof(float));la_wrap_mask(x,n,angle_mask);
        initialized=true;healthy=true;last_stamp=stamp;predict_count=update_count=reject_count=0;last_nis=0;return true;
    }
    bool predict(CccTimestampNs stamp,const float* u,size_t u_len,float dt){
        if(!initialized||!healthy||!finite(dt)||dt<=0||u_len!=m||(m&&!u))return false;
        float xn[kN]{},a[kN*kN]{},b[kN*kN]{},q[kN*kN]{},at[kN*kN]{},ap[kN*kN]{},apat[kN*kN]{};
        if(!dynamics.propagate(x,n,u,u_len,dt,xn,n)||!dynamics.linearize(x,n,u,u_len,dt,a,n*n,b,n*m)||!dynamics.process_noise(x,n,u,u_len,dt,q,n*n))return false;
        if(!la_all_finite(xn,n)||!la_all_finite(a,n*n)||!la_all_finite(q,n*n))return false;
        la_matmul(ap,a,p,n,n,n);la_transpose(at,a,n,n);la_matmul(apat,ap,at,n,n,n);
        for(uint32_t i=0;i<n*n;++i)apat[i]+=q[i];la_symmetrize(apat,n);
        if(!la_all_finite(apat,n*n)){healthy=false;return false;}
        std::memcpy(x,xn,n*sizeof(float));la_wrap_mask(x,n,angle_mask);std::memcpy(p,apat,n*n*sizeof(float));
        ++predict_count;last_stamp=stamp;return true;
    }
    bool update(CccTimestampNs stamp,uint32_t sensor,const float* z,size_t z_len,const float* r_spec,size_t r_len,UpdateResult* result){
        if(!initialized||!healthy||!z||!result)return false;
        SensorInfo si{};if(!observation.get_sensor_info(sensor,&si)||si.state_dim!=n||si.meas_dim==0||si.meas_dim>kP)return false;
        const uint32_t pd=si.meas_dim;if(z_len!=pd)return false;
        if(r_len&&!(r_len==pd||r_len==pd*pd))return false;
        float zhat[kP]{},h[kP*kN]{},r[kP*kP]{},y[kP]{},ht[kN*kP]{},hp[kP*kN]{},s[kP*kP]{},sinv[kP*kP]{},pht[kN*kP]{},k[kN*kP]{},kh[kN*kN]{},ident[kN*kN]{},a[kN*kN]{};
        if(!observation.observe(sensor,x,n,zhat,pd)||!observation.linearize(sensor,x,n,h,pd*n))return false;
        if(r_len){if(la_cov_from_spec(r,r_spec,r_len,pd)!=0)return false;}else if(!observation.noise(sensor,x,n,r,pd*pd))return false;
        for(uint32_t i=0;i<pd;++i){if(!finite(z[i])||!finite(zhat[i]))return false;y[i]=z[i]-zhat[i];if(si.angle_meas_mask&(1u<<i))y[i]=la_wrap_pi(y[i]);}
        la_matmul(hp,h,p,pd,n,n);la_transpose(ht,h,pd,n);
        la_matmul(s,hp,ht,pd,n,pd);for(uint32_t i=0;i<pd*pd;++i)s[i]+=r[i];
        if(la_spd_inverse(sinv,s,pd)!=0){healthy=false;return false;}
        const float nis=la_quadform(y,sinv,pd),threshold=gate_scale>0?gate_scale*(static_cast<float>(pd)+2.0f*std::sqrt(2.0f*static_cast<float>(pd))):0.0f;
        *result=UpdateResult{sensor,pd,0,nis,threshold};last_nis=nis;last_stamp=stamp;++update_count;
        if(threshold>0&&nis>threshold){++reject_count;return true;}
        la_matmul(pht,p,ht,n,n,pd);la_matmul(k,pht,sinv,n,pd,pd);la_matmul(kh,k,h,n,pd,n);la_identity(ident,n);
        for(uint32_t i=0;i<n*n;++i)a[i]=ident[i]-kh[i];
        for(uint32_t i=0;i<n;++i)for(uint32_t j=0;j<n;++j){float d=0;for(uint32_t q=0;q<pd;++q)d+=k[i*pd+q]*y[q];x[i]+=d;}
        la_wrap_mask(x,n,angle_mask);
        if(la_joseph_update(p,k,h,r,n,pd)!=0||!la_all_finite(x,n)||!la_all_finite(p,n*n)){healthy=false;return false;}
        la_symmetrize(p,n);result->accepted=1;return true;
    }
    uint32_t get_state(float* out,size_t len){if(!initialized||!out||len<n)return 0;std::memcpy(out,x,n*sizeof(float));return n;}
    uint32_t get_covariance(float* out,size_t len){if(!initialized||!out||len<n*n)return 0;std::memcpy(out,p,n*n*sizeof(float));return n*n;}
    bool get_status(FilterStatus* out){if(!out)return false;*out=FilterStatus{last_stamp,1,n,predict_count,update_count,reject_count,last_nis,initialized?la_trace(p,n):0.0f,healthy?1u:0u};return true;}
};

CCC_REGISTER_PLUGIN(EkfGeneric)
