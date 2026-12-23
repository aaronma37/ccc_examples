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
namespace {constexpr uint32_t kN=24,kM=4,kH=16;bool finite(float x){return std::isfinite(x);}}

struct MpcLinear {
    static constexpr const char* kName="mpc_linear";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("dynamics",SYSTEM_MODEL_V1_CONTRACT_REF),ccc::provides("controller_api",FEEDBACK_CONTROL_V1_CONTRACT_REF));}
    IDynamicsModelClient dynamics{};uint32_t n=0,m=0,horizon=8,angle_mask=0,iterations=32;float dt=0.02f,step=20.0f;
    float q[kN*kN]{},r[kM*kM]{},qf[kN*kN]{};
    float xr[kH+1][kN]{},ur[kH][kM]{},u[kH][kM]{},trial_u[kH][kM]{},grad[kH][kM]{},pred[kH+1][kN]{},trial_pred[kH+1][kN]{};
    float amin[kM]{},amax[kM]{};bool bounded=false,has_last=false;
    bool init(ccc::Context&ctx,ccc::Config&cfg){
        horizon=static_cast<uint32_t>(cfg.i64("horizon_steps",8));iterations=static_cast<uint32_t>(cfg.i64("solver_iterations",32));dt=static_cast<float>(cfg.f64("dt_s",0.02));step=static_cast<float>(cfg.f64("gradient_step",20.0));
        dynamics=ctx.use<IDynamicsModelClient>("dynamics");DynamicsInfo info{};
        if(horizon==0||horizon>kH||iterations==0||iterations>128||!finite(dt)||dt<=0||!finite(step)||step<=0||!dynamics.valid()||!dynamics.get_info(&info)||!info.state_dim||info.state_dim>kN||!info.control_dim||info.control_dim>kM)return false;
        n=info.state_dim;m=info.control_dim;angle_mask=info.angle_state_mask;for(uint32_t i=0;i<n;++i)q[i*n+i]=qf[i*n+i]=1;for(uint32_t i=0;i<m;++i)r[i*m+i]=1;
        bounded=dynamics.get_control_bounds(amin,m,amax,m);return ctx.provide<IFeedbackController>("controller_api",this);
    }
    bool get_info(ControllerInfo*out){if(!out)return false;*out=ControllerInfo{3,n,m,horizon,dt};return true;}
    bool reset(){has_last=false;return true;}
    bool set_cost_weights(const float*qs,size_t ql,const float*rs,size_t rl,const float*qfs,size_t qfl){if(!qs||!rs||!(ql==n||ql==n*n)||!(rl==m||rl==m*m)||(qfl&&!(qfl==n||qfl==n*n)))return false;float qt[kN*kN]{},rt[kM*kM]{},qft[kN*kN]{};if(la_cov_from_spec(qt,qs,ql,n)||la_cov_from_spec(rt,rs,rl,m))return false;if(qfl){if(la_cov_from_spec(qft,qfs,qfl,n))return false;}else std::memcpy(qft,qt,n*n*sizeof(float));for(uint32_t i=0;i<n;++i)if(qt[i*n+i]<0||qft[i*n+i]<0)return false;float chol[kM*kM]{};if(la_cholesky(chol,rt,m))return false;std::memcpy(q,qt,n*n*sizeof(float));std::memcpy(r,rt,m*m*sizeof(float));std::memcpy(qf,qft,n*n*sizeof(float));return true;}
    bool set_reference(const float*x,size_t xl,const float*u0,size_t ul){if(!x||xl!=n||ul!=m||(m&&!u0))return false;for(uint32_t k=0;k<=horizon;++k)std::memcpy(xr[k],x,n*sizeof(float));for(uint32_t k=0;k<horizon;++k)if(m)std::memcpy(ur[k],u0,m*sizeof(float));return true;}
    bool set_reference_window(uint32_t k,const float*x,size_t xl,const float*u0,size_t ul){if(k>horizon||!x||xl!=n||(k<horizon&&(ul!=m||(m&&!u0))))return false;std::memcpy(xr[k],x,n*sizeof(float));if(k<horizon&&m)std::memcpy(ur[k],u0,m*sizeof(float));return true;}
    void rollout(const float*x0,const float controls[kH][kM],float states[kH+1][kN],const float*a,const float*b)const{std::memcpy(states[0],x0,n*sizeof(float));for(uint32_t t=0;t<horizon;++t){float e[kN]{},du[kM]{};for(uint32_t i=0;i<n;++i)e[i]=states[t][i]-xr[t][i];la_wrap_mask(e,n,angle_mask);for(uint32_t i=0;i<m;++i)du[i]=controls[t][i]-ur[t][i];la_matvec(states[t+1],a,e,n,n);float bu[kN]{};la_matvec(bu,b,du,n,m);for(uint32_t i=0;i<n;++i)states[t+1][i]+=bu[i]+xr[t+1][i];la_wrap_mask(states[t+1],n,angle_mask);}}
    float objective(const float states[kH+1][kN],const float controls[kH][kM])const{float c=0;for(uint32_t t=0;t<horizon;++t){float e[kN]{},du[kM]{};for(uint32_t i=0;i<n;++i)e[i]=states[t][i]-xr[t][i];la_wrap_mask(e,n,angle_mask);for(uint32_t i=0;i<m;++i)du[i]=controls[t][i]-ur[t][i];c+=la_quadform(e,q,n)+la_quadform(du,r,m);}float ef[kN]{};for(uint32_t i=0;i<n;++i)ef[i]=states[horizon][i]-xr[horizon][i];la_wrap_mask(ef,n,angle_mask);return c+la_quadform(ef,qf,n);}
    bool compute(CccTimestampNs stamp,const float*x,size_t xl,float*out,size_t ol,ControlStatus*status){
        if(!x||!out||!status||xl!=n||ol<m)return false;float a[kN*kN]{},b[kN*kM]{};
        if(!dynamics.linearize(xr[0],n,ur[0],m,dt,a,n*n,b,n*m)){for(uint32_t i=0;i<m;++i)out[i]=ur[0][i];*status=ControlStatus{stamp,3,0,0,0,0};return true;}
        // Finite-horizon Riccati policy gives a strong feasible warm start; the
        // projected-gradient passes below then enforce and refine actuator bounds.
        float policy[kH][kM*kN]{},pnext[kN*kN]{};std::memcpy(pnext,qf,n*n*sizeof(float));
        for(uint32_t ti=horizon;ti>0;--ti){const uint32_t t=ti-1;float pcur[kN*kN]{};if(la_riccati_step(pcur,policy[t],pnext,a,b,q,r,n,m)!=0)return false;std::memcpy(pnext,pcur,n*n*sizeof(float));}
        float e[kN]{};for(uint32_t i=0;i<n;++i)e[i]=x[i]-xr[0][i];la_wrap_mask(e,n,angle_mask);
        for(uint32_t t=0;t<horizon;++t){float du[kM]{},ae[kN]{},bdu[kN]{};for(uint32_t i=0;i<m;++i){du[i]=0;for(uint32_t j=0;j<n;++j)du[i]-=policy[t][i*n+j]*e[j];float action=ur[t][i]+du[i];if(bounded)action=std::clamp(action,amin[i],amax[i]);du[i]=action-ur[t][i];u[t][i]=action;}la_matvec(ae,a,e,n,n);la_matvec(bdu,b,du,n,m);for(uint32_t i=0;i<n;++i)e[i]=ae[i]+bdu[i];la_wrap_mask(e,n,angle_mask);}
        uint32_t saturated=0,used=0;bool converged=false;float local_step=step,cost=0;
        for(uint32_t it=0;it<iterations;++it){rollout(x,u,pred,a,b);const float old_cost=objective(pred,u);float lambda[kN]{};float ef[kN]{};for(uint32_t i=0;i<n;++i)ef[i]=pred[horizon][i]-xr[horizon][i];la_wrap_mask(ef,n,angle_mask);la_matvec(lambda,qf,ef,n,n);for(uint32_t i=0;i<n;++i)lambda[i]*=2;
            for(uint32_t ti=horizon;ti>0;--ti){const uint32_t t=ti-1;float e[kN]{},du[kM]{},ql[kN]{},atlam[kN]{},btlam[kM]{};for(uint32_t i=0;i<n;++i)e[i]=pred[t][i]-xr[t][i];la_wrap_mask(e,n,angle_mask);la_matvec(ql,q,e,n,n);for(uint32_t i=0;i<n;++i)ql[i]*=2;
                for(uint32_t i=0;i<m;++i){du[i]=u[t][i]-ur[t][i];for(uint32_t j=0;j<n;++j)btlam[i]+=b[j*m+i]*lambda[j];}
                for(uint32_t i=0;i<n;++i)for(uint32_t j=0;j<n;++j)atlam[i]+=a[j*n+i]*lambda[j];
                float rdu[kM]{};la_matvec(rdu,r,du,m,m);for(uint32_t i=0;i<m;++i)grad[t][i]=2*rdu[i]+btlam[i];for(uint32_t i=0;i<n;++i)lambda[i]=ql[i]+atlam[i];}
            bool accepted=false;float max_delta=0;float accepted_cost=old_cost;
            for(uint32_t ls=0;ls<12;++ls){float delta2=0;for(uint32_t t=0;t<horizon;++t)for(uint32_t i=0;i<m;++i){float v=u[t][i]-local_step*grad[t][i];if(bounded)v=std::clamp(v,amin[i],amax[i]);trial_u[t][i]=v;const float d=v-u[t][i];delta2+=d*d;}
                rollout(x,trial_u,trial_pred,a,b);const float candidate_cost=objective(trial_pred,trial_u);
                if(finite(candidate_cost)&&candidate_cost<=old_cost+1e-6f){accepted=true;accepted_cost=candidate_cost;max_delta=std::sqrt(delta2);break;}local_step*=0.5f;}
            used=it+1;if(!accepted){converged=true;cost=old_cost;break;}
            std::memcpy(u,trial_u,sizeof(u));std::memcpy(pred,trial_pred,sizeof(pred));cost=accepted_cost;
            local_step=std::min(step,local_step*1.5f);
            if(max_delta<1e-4f){converged=true;break;}
        }
        rollout(x,u,pred,a,b);cost=objective(pred,u);for(uint32_t i=0;i<m;++i){out[i]=u[0][i];if(bounded&&(out[i]<=amin[i]+1e-6f||out[i]>=amax[i]-1e-6f))saturated=1;}has_last=true;float e0[kN]{};for(uint32_t i=0;i<n;++i)e0[i]=x[i]-xr[0][i];la_wrap_mask(e0,n,angle_mask);
        *status=ControlStatus{stamp,converged?0u:2u,used,saturated,cost,la_norm2(e0,n)};return true;
    }
    bool get_predicted_state(uint32_t k,float*out,size_t len){if(!has_last||k>horizon||!out||len<n)return false;std::memcpy(out,pred[k],n*sizeof(float));return true;}
};

CCC_REGISTER_PLUGIN(MpcLinear)
