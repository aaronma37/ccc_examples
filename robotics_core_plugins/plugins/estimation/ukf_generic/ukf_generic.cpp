#include "ccc/plugin_cpp.hpp"
#include "state_filter.h"
#include "system_model.h"
#include "linalg_c99.h"

#include <cmath>
#include <cstdint>
#include <cstring>

using namespace state_filter::v1;
using namespace system_model::v1;
namespace { constexpr uint32_t kN=24,kP=12,kSigma=2*kN+1;bool finite(float x){return std::isfinite(x);} }

struct UkfGeneric {
    static constexpr const char* kName="ukf_generic";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("dynamics",SYSTEM_MODEL_V1_CONTRACT_REF),ccc::uses("observation",SYSTEM_MODEL_V1_CONTRACT_REF),ccc::provides("filter_api",STATE_FILTER_V1_CONTRACT_REF));}
    IDynamicsModelClient dynamics{};IObservationModelClient observation{};
    uint32_t n=0,m=0,angle_mask=0,predict_count=0,update_count=0,reject_count=0;float x[kN]{},p[kN*kN]{};
    bool initialized=false,healthy=true;float alpha=0.25f,beta=2,kappa=0,gate_scale=1,last_nis=0;CccTimestampNs last_stamp=0;
    bool init(ccc::Context&ctx,ccc::Config&cfg){
        alpha=static_cast<float>(cfg.f64("alpha",0.25));beta=static_cast<float>(cfg.f64("beta",2));kappa=static_cast<float>(cfg.f64("kappa",0));gate_scale=static_cast<float>(cfg.f64("nis_gate_scale",1));
        if(!finite(alpha)||alpha<=0||!finite(beta)||!finite(kappa)||!finite(gate_scale)||gate_scale<0)return false;
        dynamics=ctx.use<IDynamicsModelClient>("dynamics");observation=ctx.use<IObservationModelClient>("observation");DynamicsInfo info{};
        if(!dynamics.valid()||!observation.valid()||!dynamics.get_info(&info)||info.state_dim==0||info.state_dim>kN||info.control_dim>kN)return false;
        n=info.state_dim;m=info.control_dim;angle_mask=info.angle_state_mask;return ctx.provide<IStateFilter>("filter_api",this);
    }
    float scale()const{return alpha*alpha*(static_cast<float>(n)+kappa);}
    float wm(uint32_t i)const{if(i>2*n)return 0.0f;const float c=scale();return i==0?(c-static_cast<float>(n))/c:0.5f/c;}
    float wc(uint32_t i)const{return i>2*n?0.0f:(i==0?wm(0)+(1-alpha*alpha+beta):wm(i));}
    bool sigma_points(const float* mean,const float* cov,float sigma[kSigma][kN])const{
        float l[kN*kN]{};const float c=scale();if(c<=0)return false;
        float scaled[kN*kN]{};for(uint32_t i=0;i<n*n;++i)scaled[i]=cov[i]*c;
        if(la_cholesky(l,scaled,n)!=0)return false;
        std::memcpy(sigma[0],mean,n*sizeof(float));
        for(uint32_t j=0;j<n;++j)for(uint32_t i=0;i<n;++i){sigma[1+j][i]=mean[i]+l[i*n+j];sigma[1+n+j][i]=mean[i]-l[i*n+j];}
        return true;
    }
    void mean_cov(const float sig[kSigma][kN],float* mean,float* cov,const float* additive)const{
        for(uint32_t j=0;j<n;++j){float v=0;for(uint32_t i=0;i<kSigma;++i)v+=wm(i)*sig[i][j];mean[j]=v;}
        la_wrap_mask(mean,n,angle_mask);for(uint32_t i=0;i<n*n;++i)cov[i]=additive?additive[i]:0;
        for(uint32_t s=0;s<kSigma;++s){float d[kN]{};for(uint32_t j=0;j<n;++j)d[j]=sig[s][j]-mean[j];la_wrap_mask(d,n,angle_mask);for(uint32_t r=0;r<n;++r)for(uint32_t c=0;c<n;++c)cov[r*n+c]+=wc(s)*d[r]*d[c];}
        la_symmetrize(cov,n);
    }
    bool get_info(FilterInfo*out){if(!out)return false;*out=FilterInfo{2,n,m,kN,kP};return true;}
    bool reset(CccTimestampNs stamp,const float*x0,size_t xl,const float*p0,size_t pl){if(!x0||xl!=n||!p0||!(pl==n||pl==n*n))return false;for(uint32_t i=0;i<n;++i)if(!finite(x0[i]))return false;if(la_cov_from_spec(p,p0,pl,n)!=0)return false;std::memcpy(x,x0,n*sizeof(float));la_wrap_mask(x,n,angle_mask);initialized=healthy=true;last_stamp=stamp;predict_count=update_count=reject_count=0;last_nis=0;return true;}
    bool predict(CccTimestampNs stamp,const float*u,size_t ul,float dt){if(!initialized||!healthy||!finite(dt)||dt<=0||ul!=m||(m&&!u))return false;float sig[kSigma][kN]{},prop[kSigma][kN]{},q[kN*kN]{},mean[kN]{},pn[kN*kN]{};if(!sigma_points(x,p,sig))return false;
        for(uint32_t i=0;i<kSigma;++i)if(!dynamics.propagate(sig[i],n,u,ul,dt,prop[i],n))return false;
        if(!dynamics.process_noise(x,n,u,ul,dt,q,n*n))return false;mean_cov(prop,mean,pn,q);if(!la_all_finite(mean,n)||!la_all_finite(pn,n*n)){healthy=false;return false;}
        std::memcpy(x,mean,n*sizeof(float));std::memcpy(p,pn,n*n*sizeof(float));++predict_count;last_stamp=stamp;return true;}
    bool update(CccTimestampNs stamp,uint32_t sensor,const float*z,size_t zl,const float*rs,size_t rl,UpdateResult*out){if(!initialized||!healthy||!z||!out)return false;SensorInfo info{};if(!observation.get_sensor_info(sensor,&info)||info.state_dim!=n||!info.meas_dim||info.meas_dim>kP)return false;const uint32_t pd=info.meas_dim;if(zl!=pd||(rl&&!(rl==pd||rl==pd*pd)))return false;
        float sig[kSigma][kN]{},zs[kSigma][kP]{},zm[kP]{},r[kP*kP]{},s[kP*kP]{},sinv[kP*kP]{},pxz[kN*kP]{},y[kP]{},k[kN*kP]{},ks[kN*kP]{},kskt[kN*kN]{};
        if(!sigma_points(x,p,sig))return false;for(uint32_t i=0;i<kSigma;++i)if(!observation.observe(sensor,sig[i],n,zs[i],pd))return false;
        for(uint32_t j=0;j<pd;++j){for(uint32_t i=0;i<kSigma;++i)zm[j]+=wm(i)*zs[i][j];}
        for(uint32_t i=0;i<kSigma;++i){float dx[kN]{},dz[kP]{};for(uint32_t j=0;j<n;++j)dx[j]=sig[i][j]-x[j];la_wrap_mask(dx,n,angle_mask);for(uint32_t j=0;j<pd;++j){dz[j]=zs[i][j]-zm[j];if(info.angle_meas_mask&(1u<<j))dz[j]=la_wrap_pi(dz[j]);}
            for(uint32_t a=0;a<pd;++a)for(uint32_t b=0;b<pd;++b)s[a*pd+b]+=wc(i)*dz[a]*dz[b];
            for(uint32_t a=0;a<n;++a)for(uint32_t b=0;b<pd;++b)pxz[a*pd+b]+=wc(i)*dx[a]*dz[b];}
        if(rl){if(la_cov_from_spec(r,rs,rl,pd)!=0)return false;}else if(!observation.noise(sensor,x,n,r,pd*pd))return false;
        for(uint32_t i=0;i<pd*pd;++i)s[i]+=r[i];for(uint32_t j=0;j<pd;++j){y[j]=z[j]-zm[j];if(info.angle_meas_mask&(1u<<j))y[j]=la_wrap_pi(y[j]);if(!finite(y[j]))return false;}
        if(la_spd_inverse(sinv,s,pd)!=0){healthy=false;return false;}const float nis=la_quadform(y,sinv,pd),threshold=gate_scale>0?gate_scale*(static_cast<float>(pd)+2*std::sqrt(2.0f*static_cast<float>(pd))):0;
        *out=UpdateResult{sensor,pd,0,nis,threshold};last_nis=nis;last_stamp=stamp;++update_count;if(threshold>0&&nis>threshold){++reject_count;return true;}
        la_matmul(k,pxz,sinv,n,pd,pd);for(uint32_t i=0;i<n;++i)for(uint32_t j=0;j<n;++j){float d=0;for(uint32_t a=0;a<pd;++a)d+=k[i*pd+a]*y[a];x[i]+=d;}
        la_wrap_mask(x,n,angle_mask);la_matmul(ks,k,s,n,pd,pd);la_matmul_abt(kskt,ks,k,n,pd,n);for(uint32_t i=0;i<n*n;++i)p[i]-=kskt[i];la_symmetrize(p,n);
        if(!la_all_finite(x,n)||!la_all_finite(p,n*n)){healthy=false;return false;}out->accepted=1;return true;}
    uint32_t get_state(float*out,size_t len){if(!initialized||!out||len<n)return 0;std::memcpy(out,x,n*sizeof(float));return n;}
    uint32_t get_covariance(float*out,size_t len){if(!initialized||!out||len<n*n)return 0;std::memcpy(out,p,n*n*sizeof(float));return n*n;}
    bool get_status(FilterStatus*out){if(!out)return false;*out=FilterStatus{last_stamp,2,n,predict_count,update_count,reject_count,last_nis,initialized?la_trace(p,n):0,healthy?1u:0u};return true;}
};

CCC_REGISTER_PLUGIN(UkfGeneric)
