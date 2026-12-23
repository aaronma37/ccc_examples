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
namespace { constexpr uint32_t kN=16,kM=4,kH=12; bool finite(float x){return std::isfinite(x);} }

// Gauss-Newton iLQR: nonlinear model rollouts, local Jacobians, regularized
// backward gains/feedforward steps, and a deterministic fixed line search.
struct IlqrController {
    static constexpr const char* kName="ilqr_controller";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("dynamics",SYSTEM_MODEL_V1_CONTRACT_REF),ccc::provides("controller_api",FEEDBACK_CONTROL_V1_CONTRACT_REF));}

    IDynamicsModelClient dynamics{};
    uint32_t n=0,m=0,horizon=6,angle_mask=0,max_iter=4;
    float dt=0.02f,regularization=1e-4f;
    float q[kN*kN]{},r[kM*kM]{},qf[kN*kN]{};
    float xr[kH+1][kN]{},ur[kH][kM]{},u[kH][kM]{},trial_u[kH][kM]{};
    float nominal_x[kH+1][kN]{},trial_x[kH+1][kN]{},a[kH][kN*kN]{},b[kH][kN*kM]{};
    float feedforward[kH][kM]{},feedback[kH][kM*kN]{};
    float umin[kM]{},umax[kM]{};
    bool bounded=false,has_last=false;

    bool init(ccc::Context&ctx,ccc::Config&cfg){
        horizon=static_cast<uint32_t>(cfg.i64("horizon_steps",6));max_iter=static_cast<uint32_t>(cfg.i64("solver_iterations",4));
        dt=static_cast<float>(cfg.f64("dt_s",0.02));regularization=static_cast<float>(cfg.f64("regularization",1e-4));
        dynamics=ctx.use<IDynamicsModelClient>("dynamics");DynamicsInfo info{};
        if(!horizon||horizon>kH||!max_iter||max_iter>16||!finite(dt)||dt<=0||!finite(regularization)||regularization<=0||!dynamics.valid()||!dynamics.get_info(&info)||!info.state_dim||info.state_dim>kN||!info.control_dim||info.control_dim>kM)return false;
        n=info.state_dim;m=info.control_dim;angle_mask=info.angle_state_mask;
        for(uint32_t i=0;i<n;++i)q[i*n+i]=qf[i*n+i]=1.0f;for(uint32_t i=0;i<m;++i)r[i*m+i]=1.0f;
        bounded=dynamics.get_control_bounds(umin,m,umax,m);return ctx.provide<IFeedbackController>("controller_api",this);
    }
    bool get_info(ControllerInfo*out){if(!out)return false;*out=ControllerInfo{4,n,m,horizon,dt};return true;}
    bool reset(){has_last=false;return true;}

    bool set_cost_weights(const float*qs,size_t ql,const float*rs,size_t rl,const float*qfs,size_t qfl){
        if(!qs||!rs||!(ql==n||ql==n*n)||!(rl==m||rl==m*m)||(qfl&&!(qfl==n||qfl==n*n)))return false;
        float qt[kN*kN]{},rt[kM*kM]{},qft[kN*kN]{};
        if(la_cov_from_spec(qt,qs,ql,n)||la_cov_from_spec(rt,rs,rl,m))return false;
        if(qfl){if(la_cov_from_spec(qft,qfs,qfl,n))return false;}else std::memcpy(qft,qt,n*n*sizeof(float));
        for(uint32_t i=0;i<n;++i)if(qt[i*n+i]<0||qft[i*n+i]<0)return false;
        float chol[kM*kM]{};if(la_cholesky(chol,rt,m))return false;
        std::memcpy(q,qt,n*n*sizeof(float));std::memcpy(r,rt,m*m*sizeof(float));std::memcpy(qf,qft,n*n*sizeof(float));return true;
    }
    bool set_reference(const float*xr0,size_t xl,const float*u0,size_t ul){
        if(!xr0||xl!=n||ul!=m||(m&&!u0))return false;for(uint32_t k=0;k<=horizon;++k)std::memcpy(xr[k],xr0,n*sizeof(float));for(uint32_t k=0;k<horizon;++k)if(m)std::memcpy(ur[k],u0,m*sizeof(float));return true;
    }
    bool set_reference_window(uint32_t k,const float*xr0,size_t xl,const float*u0,size_t ul){
        if(k>horizon||!xr0||xl!=n||(k<horizon&&(ul!=m||(m&&!u0))))return false;for(uint32_t i=0;i<n;++i)if(!finite(xr0[i]))return false;std::memcpy(xr[k],xr0,n*sizeof(float));if(k<horizon&&m)std::memcpy(ur[k],u0,m*sizeof(float));return true;
    }
    bool rollout(const float*x0,float controls[kH][kM],float states[kH+1][kN]){
        std::memcpy(states[0],x0,n*sizeof(float));
        for(uint32_t t=0;t<horizon;++t)if(!dynamics.propagate(states[t],n,controls[t],m,dt,states[t+1],n))return false;
        return true;
    }
    float cost(const float states[kH+1][kN],const float controls[kH][kM])const{
        float value=0;
        for(uint32_t t=0;t<horizon;++t){float ex[kN]{},eu[kM]{};for(uint32_t i=0;i<n;++i)ex[i]=states[t][i]-xr[t][i];la_wrap_mask(ex,n,angle_mask);for(uint32_t i=0;i<m;++i)eu[i]=controls[t][i]-ur[t][i];value+=la_quadform(ex,q,n)+la_quadform(eu,r,m);}
        float ef[kN]{};for(uint32_t i=0;i<n;++i)ef[i]=states[horizon][i]-xr[horizon][i];la_wrap_mask(ef,n,angle_mask);return value+la_quadform(ef,qf,n);
    }
    bool backward_pass(float&feed_norm){
        float vx[kN]{},vxx[kN*kN]{};feed_norm=0;
        for(uint32_t i=0;i<n;++i)for(uint32_t j=0;j<n;++j)vxx[i*n+j]=2.0f*qf[i*n+j];
        for(uint32_t i=0;i<n;++i)for(uint32_t j=0;j<n;++j)vx[i]+=2.0f*qf[i*n+j]*(nominal_x[horizon][j]-xr[horizon][j]);
        for(int32_t tt=static_cast<int32_t>(horizon)-1;tt>=0;--tt){const uint32_t t=static_cast<uint32_t>(tt);
            float ex[kN]{},eu[kM]{},lx[kN]{},lu[kM]{},atvx[kN]{},btvx[kM]{},qxx[kN*kN]{},quu[kM*kM]{},qux[kM*kN]{};
            for(uint32_t i=0;i<n;++i)ex[i]=nominal_x[t][i]-xr[t][i];la_wrap_mask(ex,n,angle_mask);for(uint32_t i=0;i<m;++i)eu[i]=u[t][i]-ur[t][i];
            la_matvec(lx,q,ex,n,n);la_matvec(lu,r,eu,m,m);for(uint32_t i=0;i<n;++i)lx[i]*=2;for(uint32_t i=0;i<m;++i)lu[i]*=2;
            float at[kN*kN]{},vxa[kN*kN]{},atvxxa[kN*kN]{},vxb[kN*kM]{};
            la_transpose(at,a[t],n,n);la_matvec(atvx,at,vx,n,n);for(uint32_t i=0;i<m;++i)for(uint32_t j=0;j<n;++j)btvx[i]+=b[t][j*m+i]*vx[j];
            la_matmul(vxa,vxx,a[t],n,n,n);la_matmul(atvxxa,at,vxa,n,n,n);
            for(uint32_t i=0;i<n*n;++i)qxx[i]=2.0f*q[i]+atvxxa[i];
            la_matmul(vxb,vxx,b[t],n,n,m);la_matmul_atb(quu,b[t],vxb,n,m,m);la_matmul_atb(qux,b[t],vxa,n,m,n);
            for(uint32_t i=0;i<m;++i){for(uint32_t j=0;j<m;++j)quu[i*m+j]+=2.0f*r[i*m+j];quu[i*m+i]+=regularization;}
            float rhs[kM*(kN+1)]{};for(uint32_t i=0;i<m;++i){rhs[i*(n+1)]=-lu[i]-btvx[i];for(uint32_t j=0;j<n;++j)rhs[i*(n+1)+j+1]=-qux[i*n+j];}
            if(la_solve(quu,m,rhs,n+1)!=0)return false;
            for(uint32_t i=0;i<m;++i){feedforward[t][i]=rhs[i*(n+1)];feed_norm+=feedforward[t][i]*feedforward[t][i];for(uint32_t j=0;j<n;++j)feedback[t][i*n+j]=rhs[i*(n+1)+j+1];}
            float vx_new[kN]{},vxx_new[kN*kN]{};
            for(uint32_t i=0;i<n;++i)vx_new[i]=lx[i]+atvx[i];
            // Vx = Qx + Qux^T k; Vxx = Qxx + Qux^T K, then symmetrize.
            for(uint32_t i=0;i<n;++i)for(uint32_t uidx=0;uidx<m;++uidx)vx_new[i]+=qux[uidx*n+i]*feedforward[t][uidx];
            for(uint32_t i=0;i<n;++i)for(uint32_t j=0;j<n;++j){vxx_new[i*n+j]=qxx[i*n+j];for(uint32_t uidx=0;uidx<m;++uidx)vxx_new[i*n+j]+=qux[uidx*n+i]*feedback[t][uidx*n+j];}
            la_symmetrize(vxx_new,n);std::memcpy(vx,vx_new,n*sizeof(float));std::memcpy(vxx,vxx_new,n*n*sizeof(float));
        }
        feed_norm=std::sqrt(feed_norm);return true;
    }
    bool compute(CccTimestampNs stamp,const float*x,size_t xl,float*out,size_t ol,ControlStatus*status){
        if(!x||!out||!status||xl!=n||ol<m)return false;for(uint32_t t=0;t<horizon;++t)for(uint32_t i=0;i<m;++i)u[t][i]=ur[t][i];
        if(!rollout(x,u,nominal_x)){for(uint32_t i=0;i<m;++i)out[i]=ur[0][i];*status=ControlStatus{stamp,3,0,0,0,0};return true;}
        float current=cost(nominal_x,u),feed_norm=0;uint32_t used=0,saturated=0;bool converged=false;
        for(uint32_t iter=0;iter<max_iter;++iter){
            for(uint32_t t=0;t<horizon;++t)if(!dynamics.linearize(nominal_x[t],n,u[t],m,dt,a[t],n*n,b[t],n*m)){for(uint32_t i=0;i<m;++i)out[i]=ur[0][i];*status=ControlStatus{stamp,3,iter,0,current,0};return true;}
            if(!backward_pass(feed_norm)){regularization*=10.0f;if(regularization>1e6f){for(uint32_t i=0;i<m;++i)out[i]=ur[0][i];*status=ControlStatus{stamp,4,iter,0,current,0};return true;}continue;}
            bool accepted=false;float alpha=1.0f,new_cost=current;
            for(uint32_t ls=0;ls<8;++ls){
                std::memcpy(trial_x[0],x,n*sizeof(float));
                for(uint32_t t=0;t<horizon;++t){float dx[kN]{};for(uint32_t i=0;i<n;++i)dx[i]=trial_x[t][i]-nominal_x[t][i];la_wrap_mask(dx,n,angle_mask);
                    for(uint32_t i=0;i<m;++i){float candidate=u[t][i]+alpha*feedforward[t][i];for(uint32_t j=0;j<n;++j)candidate+=feedback[t][i*n+j]*dx[j];if(bounded)candidate=std::clamp(candidate,umin[i],umax[i]);trial_u[t][i]=candidate;}
                    if(!dynamics.propagate(trial_x[t],n,trial_u[t],m,dt,trial_x[t+1],n))return false;}
                new_cost=cost(trial_x,trial_u);
                if(finite(new_cost)&&new_cost<=current+1e-6f){accepted=true;break;}alpha*=0.5f;
            }
            used=iter+1;if(!accepted){if(feed_norm<1e-3f)converged=true;break;}
            const float improvement=current-new_cost;current=new_cost;std::memcpy(u,trial_u,sizeof(u));std::memcpy(nominal_x,trial_x,sizeof(nominal_x));
            if(feed_norm<1e-3f||improvement<1e-5f){converged=true;break;}
            regularization=std::max(1e-7f,regularization*0.5f);
        }
        if(!rollout(x,u,nominal_x))return false;for(uint32_t i=0;i<m;++i){out[i]=u[0][i];if(bounded&&(out[i]<=umin[i]+1e-6f||out[i]>=umax[i]-1e-6f))saturated=1;}
        float e0[kN]{};for(uint32_t i=0;i<n;++i)e0[i]=x[i]-xr[0][i];la_wrap_mask(e0,n,angle_mask);*status=ControlStatus{stamp,converged?0u:2u,used,saturated,cost(nominal_x,u),la_norm2(e0,n)};has_last=true;return true;
    }
    bool get_predicted_state(uint32_t k,float*out,size_t len){if(!has_last||k>horizon||!out||len<n)return false;std::memcpy(out,nominal_x[k],n*sizeof(float));return true;}
};

CCC_REGISTER_PLUGIN(IlqrController)
