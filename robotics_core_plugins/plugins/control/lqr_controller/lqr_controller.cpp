#include "ccc/plugin_cpp.hpp"
#include "feedback_control.h"
#include "system_model.h"
#include "linalg_c99.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

using namespace feedback_control::v1;
using namespace system_model::v1;

namespace { constexpr uint32_t kN=24,kM=4;bool finite(float x){return std::isfinite(x);} }

struct LqrController {
    static constexpr const char* kName="lqr_controller";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("dynamics",SYSTEM_MODEL_V1_CONTRACT_REF),ccc::provides("controller_api",FEEDBACK_CONTROL_V1_CONTRACT_REF));}
    IDynamicsModelClient dynamics{};uint32_t n=0,m=0,angle_mask=0,iterations=64;float dt=0.02f;
    float q[kN*kN]{},r[kM*kM]{},qf[kN*kN]{},xr[kN]{},ur[kM]{},last_x[kN]{},last_k[kM*kN]{};
    bool configured=false,has_last=false;
    bool init(ccc::Context&ctx,ccc::Config&cfg){
        dt=static_cast<float>(cfg.f64("dt_s",0.02));iterations=static_cast<uint32_t>(cfg.i64("max_riccati_iters",64));
        dynamics=ctx.use<IDynamicsModelClient>("dynamics");DynamicsInfo info{};
        if(!finite(dt)||dt<=0||iterations==0||iterations>512||!dynamics.valid()||!dynamics.get_info(&info)||!info.state_dim||info.state_dim>kN||info.control_dim>kM)return false;
        n=info.state_dim;m=info.control_dim;angle_mask=info.angle_state_mask;
        for(uint32_t i=0;i<n;++i)q[i*n+i]=qf[i*n+i]=1.0f;
        for(uint32_t i=0;i<m;++i)r[i*m+i]=1.0f;
        configured=true;return ctx.provide<IFeedbackController>("controller_api",this);
    }
    bool get_info(ControllerInfo*out){if(!out)return false;*out=ControllerInfo{1,n,m,1,dt};return true;}
    bool reset(){has_last=false;return true;}
    bool set_cost_weights(const float*qs,size_t qlen,const float*rs,size_t rlen,const float*qfs,size_t qflen){
        if(!qs||!rs||!(qlen==n||qlen==n*n)||!(rlen==m||rlen==m*m)|| (qflen&&!(qflen==n||qflen==n*n)))return false;
        float qtmp[kN*kN]{},rtmp[kM*kM]{},qftmp[kN*kN]{};
        if(la_cov_from_spec(qtmp,qs,qlen,n)||la_cov_from_spec(rtmp,rs,rlen,m))return false;
        if(qflen){if(la_cov_from_spec(qftmp,qfs,qflen,n))return false;}else std::memcpy(qftmp,qtmp,n*n*sizeof(float));
        for(uint32_t i=0;i<n;++i)if(qtmp[i*n+i]<0||qftmp[i*n+i]<0)return false;
        float chol[kM*kM]{};if(la_cholesky(chol,rtmp,m)!=0)return false;
        std::memcpy(q,qtmp,n*n*sizeof(float));std::memcpy(r,rtmp,m*m*sizeof(float));std::memcpy(qf,qftmp,n*n*sizeof(float));return true;
    }
    bool set_reference(const float*x,size_t xl,const float*u,size_t ul){return set_reference_window(0,x,xl,u,ul);}
    bool set_reference_window(uint32_t k,const float*x,size_t xl,const float*u,size_t ul){
        if(k!=0||!x||xl!=n||ul!=m||(m&&!u))return false;
        for(uint32_t i=0;i<n;++i)if(!finite(x[i]))return false;for(uint32_t i=0;i<m;++i)if(!finite(u[i]))return false;
        std::memcpy(xr,x,n*sizeof(float));if(m)std::memcpy(ur,u,m*sizeof(float));la_wrap_mask(xr,n,angle_mask);return true;
    }
    bool compute(CccTimestampNs stamp,const float*x,size_t xl,float*out,size_t ol,ControlStatus*status){
        if(!configured||!x||!out||!status||xl!=n||ol<m)return false;
        float err[kN]{},a[kN*kN]{},b[kN*kM]{},p[kN*kN]{},gain[kM*kN]{};
        for(uint32_t i=0;i<n;++i){if(!finite(x[i]))return false;err[i]=x[i]-xr[i];}
        la_wrap_mask(err,n,angle_mask);
        if(!dynamics.linearize(xr,n,ur,m,dt,a,n*n,b,n*m)){for(uint32_t i=0;i<m;++i)out[i]=ur[i];*status=ControlStatus{stamp,3,0,0,0,la_norm2(err,n)};return true;}
        std::memcpy(p,qf,n*n*sizeof(float));
        const int used=la_dare(p,gain,a,b,q,r,n,m,iterations,1e-4f);
        if(used<=0){for(uint32_t i=0;i<m;++i)out[i]=ur[i];*status=ControlStatus{stamp,4,static_cast<uint32_t>(iterations),0,0,la_norm2(err,n)};return true;}
        uint32_t saturated=0;float umin[kM]{},umax[kM]{};const bool bounded=dynamics.get_control_bounds(umin,m,umax,m);
        float cost=la_quadform(err,p,n);
        for(uint32_t i=0;i<m;++i){float du=0;for(uint32_t j=0;j<n;++j)du-=gain[i*n+j]*err[j];float u=ur[i]+du;
            if(bounded){const float clipped=std::clamp(u,umin[i],umax[i]);if(clipped!=u)saturated=1;u=clipped;}if(!finite(u))return false;out[i]=u;}
        std::memcpy(last_x,x,n*sizeof(float));std::memcpy(last_k,gain,m*n*sizeof(float));has_last=true;
        *status=ControlStatus{stamp,0,static_cast<uint32_t>(used),saturated,cost,la_norm2(err,n)};return true;
    }
    bool get_predicted_state(uint32_t k,float*out,size_t len){if(k!=0||!out||len<n||!has_last)return false;std::memcpy(out,last_x,n*sizeof(float));return true;}
};

CCC_REGISTER_PLUGIN(LqrController)
