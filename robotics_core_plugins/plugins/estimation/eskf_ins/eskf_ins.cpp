#include "ccc/plugin_cpp.hpp"
#include "state_estimate.h"
#include "se3_c99.h"
#include "linalg_c99.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

using namespace state_estimate::v1;
namespace {
constexpr uint32_t kErrDim=15,kMaxMeas=9;
inline Se3Vec3 to_se3(CccVec3f v){return {v.x,v.y,v.z};}
inline CccVec3f from_se3(Se3Vec3 v){return {v.x,v.y,v.z};}
inline Se3Quat to_se3(CccQuatf q){return {q.w,q.x,q.y,q.z};}
inline CccQuatf from_se3(Se3Quat q){return {q.w,q.x,q.y,q.z};}
inline bool finite(float x){return std::isfinite(x);}
inline float positive_var(float x,float fallback){return finite(x)&&x>1e-8f?x:fallback;}
}

// 15-state error-state INS. The nominal state carries pose, velocity, and biases;
// the covariance tracks [position, velocity, attitude error, gyro bias, accel bias].
struct EskfIns {
    static constexpr const char* kName="eskf_ins";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::provides("estimator_api",STATE_ESTIMATE_V1_CONTRACT_REF),ccc::uses_optional("state_out",STATE_ESTIMATE_V1_CONTRACT_REF));}
    IStateSinkClient state_out{};
    RobotState state{};Se3Vec3 accel_bias{};float cov[kErrDim*kErrDim]{};
    float gravity=9.80665f,accel_noise=0.16f,gyro_noise=0.006f,gyro_bias_rw=1e-5f,accel_bias_rw=1e-4f;
    uint32_t update_count=0;bool initialized=true;
    bool init(ccc::Context&ctx,ccc::Config&cfg){
        gravity=static_cast<float>(cfg.f64("gravity_mps2",9.80665));accel_noise=static_cast<float>(cfg.f64("accel_noise_var",0.16));gyro_noise=static_cast<float>(cfg.f64("gyro_noise_var",0.006));
        gyro_bias_rw=static_cast<float>(cfg.f64("gyro_bias_rw_var",1e-5));accel_bias_rw=static_cast<float>(cfg.f64("accel_bias_rw_var",1e-4));state_out=ctx.use<IStateSinkClient>("state_out");
        if(!finite(gravity)||gravity<=0||!finite(accel_noise)||accel_noise<0||!finite(gyro_noise)||gyro_noise<0||!finite(gyro_bias_rw)||gyro_bias_rw<0||!finite(accel_bias_rw)||accel_bias_rw<0)return false;
        state=RobotState{};state.quat={1,0,0,0};state.pos_var={1,1,1};state.rot_var={0.25f,0.25f,0.25f};
        for(uint32_t i=0;i<kErrDim;++i)cov[i*kErrDim+i]=(i<3?1.0f:(i<6?0.25f:(i<9?0.25f:(i<12?0.01f:0.1f))));
        return ctx.provide<IStateEstimator>("estimator_api",this);
    }
    void refresh_variances(){state.pos_var={cov[0],cov[16],cov[32]};state.rot_var={cov[6*kErrDim+6],cov[7*kErrDim+7],cov[8*kErrDim+8]};const float tr=state.pos_var.x+state.pos_var.y+state.pos_var.z;state.confidence=1.0f/(1.0f+std::max(0.0f,tr));state.converged=(update_count>=3&&tr<0.5f)?1u:0u;}
    bool reset(RobotState initial){
        if(!finite(initial.pos.x)||!finite(initial.pos.y)||!finite(initial.pos.z)||!finite(initial.vel_world.x)||!finite(initial.vel_world.y)||!finite(initial.vel_world.z))return false;
        state=initial;state.quat=from_se3(se3_quat_normalize(to_se3(initial.quat)));accel_bias={0,0,0};std::memset(cov,0,sizeof(cov));
        const float pv[3]={positive_var(initial.pos_var.x,0.1f),positive_var(initial.pos_var.y,0.1f),positive_var(initial.pos_var.z,0.1f)};
        const float rv[3]={positive_var(initial.rot_var.x,0.05f),positive_var(initial.rot_var.y,0.05f),positive_var(initial.rot_var.z,0.05f)};
        for(uint32_t i=0;i<3;++i){cov[i*kErrDim+i]=pv[i];cov[(i+3)*kErrDim+i+3]=0.25f;cov[(i+6)*kErrDim+i+6]=rv[i];cov[(i+9)*kErrDim+i+9]=0.01f;cov[(i+12)*kErrDim+i+12]=0.1f;}
        update_count=0;initialized=true;refresh_variances();return true;
    }
    bool predict_imu(ImuMeasurement imu,float dt){
        if(!initialized||!finite(dt)||dt<=1e-6f||dt>1.0f)return false;
        Se3Quat q=se3_quat_normalize(to_se3(state.quat));Se3Vec3 p=to_se3(state.pos),v=to_se3(state.vel_world);
        Se3Vec3 bg=to_se3(state.gyro_bias),ba=accel_bias,omega={0,0,0},specific={0,0,0};
        if(imu.valid_flags&2u){omega=se3_vec3_sub(to_se3(imu.gyro_rps),bg);q=se3_quat_integrate_body(q,omega,dt);state.omega_body=from_se3(omega);}
        Se3Vec3 aw={0,0,0};if(imu.valid_flags&1u){specific=se3_vec3_sub(to_se3(imu.accel_mps2),ba);aw=se3_quat_rotate(q,specific);aw.z-=gravity;}
        p=se3_vec3_add(p,se3_vec3_add(se3_vec3_scale(v,dt),se3_vec3_scale(aw,0.5f*dt*dt)));v=se3_vec3_add(v,se3_vec3_scale(aw,dt));
        state.stamp=imu.stamp;state.pos=from_se3(p);state.vel_world=from_se3(v);state.quat=from_se3(q);
        float rot[3][3]{};for(uint32_t j=0;j<3;++j){Se3Vec3 e={0,0,0};if(j==0)e.x=1;else if(j==1)e.y=1;else e.z=1;Se3Vec3 re=se3_quat_rotate(q,e);rot[0][j]=re.x;rot[1][j]=re.y;rot[2][j]=re.z;}
        float f[kErrDim*kErrDim]{};la_identity(f,kErrDim);for(uint32_t i=0;i<3;++i)f[i*kErrDim+i+3]=dt;
        const float sx[3][3]={{0,-specific.z,specific.y},{specific.z,0,-specific.x},{-specific.y,specific.x,0}};
        for(uint32_t i=0;i<3;++i)for(uint32_t j=0;j<3;++j){float rs=0;for(uint32_t z=0;z<3;++z)rs+=rot[i][z]*sx[z][j];f[(i+3)*kErrDim+j+6]=-rs*dt;f[(i+3)*kErrDim+j+12]=-rot[i][j]*dt;f[i*kErrDim+j+6]=-0.5f*rs*dt*dt;f[i*kErrDim+j+12]=-0.5f*rot[i][j]*dt*dt;}
        for(uint32_t i=0;i<3;++i)f[(i+6)*kErrDim+i+9]=-dt;
        float fp[kErrDim*kErrDim]{},ft[kErrDim*kErrDim]{},pn[kErrDim*kErrDim]{};la_matmul(fp,f,cov,kErrDim,kErrDim,kErrDim);la_transpose(ft,f,kErrDim,kErrDim);la_matmul(pn,fp,ft,kErrDim,kErrDim,kErrDim);
        for(uint32_t i=0;i<3;++i){pn[i*kErrDim+i]+=accel_noise*dt*dt*dt*dt*0.25f+1e-6f*dt;pn[(i+3)*kErrDim+i+3]+=accel_noise*dt*dt+1e-5f*dt;pn[(i+6)*kErrDim+i+6]+=gyro_noise*dt*dt+1e-6f*dt;pn[(i+9)*kErrDim+i+9]+=gyro_bias_rw*dt;pn[(i+12)*kErrDim+i+12]+=accel_bias_rw*dt;}
        if(!la_all_finite(pn,kErrDim*kErrDim))return false;std::memcpy(cov,pn,sizeof(cov));la_symmetrize(cov,kErrDim);refresh_variances();if(state_out.valid())state_out.on_state(state);return true;
    }
    bool update_pose(PoseMeasurement meas){
        if(!initialized||!finite(meas.pos.x)||!finite(meas.pos.y)||!finite(meas.pos.z)||!finite(meas.rot_std_rad)||!finite(meas.pos_std_m))return false;
        const uint32_t md=meas.has_vel?9u:6u;float innovation[kMaxMeas]{},h[kMaxMeas*kErrDim]{},r[kMaxMeas*kMaxMeas]{},s[kMaxMeas*kMaxMeas]{},sinv[kMaxMeas*kMaxMeas]{},pht[kErrDim*kMaxMeas]{},k[kErrDim*kMaxMeas]{};
        const Se3Vec3 ep=se3_vec3_sub(to_se3(meas.pos),to_se3(state.pos));innovation[0]=ep.x;innovation[1]=ep.y;innovation[2]=ep.z;
        Se3Quat qe=se3_quat_normalize(to_se3(state.quat)),qm=se3_quat_normalize(to_se3(meas.quat));const Se3Vec3 er=se3_quat_error_body(qe,qm);innovation[3]=er.x;innovation[4]=er.y;innovation[5]=er.z;
        const float rp=positive_var(meas.pos_std_m*meas.pos_std_m,1e-4f),rr=positive_var(meas.rot_std_rad*meas.rot_std_rad,1e-4f);
        for(uint32_t i=0;i<3;++i){h[i*kErrDim+i]=1;h[(i+3)*kErrDim+i+6]=1;r[i*md+i]=rp;r[(i+3)*md+i+3]=rr;}
        if(meas.has_vel){if(!finite(meas.vel.x)||!finite(meas.vel.y)||!finite(meas.vel.z)||!finite(meas.vel_std_mps))return false;const Se3Vec3 ev=se3_vec3_sub(to_se3(meas.vel),to_se3(state.vel_world));innovation[6]=ev.x;innovation[7]=ev.y;innovation[8]=ev.z;const float rv=positive_var(meas.vel_std_mps*meas.vel_std_mps,1e-3f);for(uint32_t i=0;i<3;++i){h[(i+6)*kErrDim+i+3]=1;r[(i+6)*md+i+6]=rv;}}
        float hp[kMaxMeas*kErrDim]{};la_matmul(hp,h,cov,md,kErrDim,kErrDim);float ht[kErrDim*kMaxMeas]{};la_transpose(ht,h,md,kErrDim);la_matmul(s,hp,ht,md,kErrDim,md);for(uint32_t i=0;i<md*md;++i)s[i]+=r[i];
        if(la_spd_inverse(sinv,s,md)!=0)return false;la_matmul(pht,cov,ht,kErrDim,kErrDim,md);la_matmul(k,pht,sinv,kErrDim,md,md);
        float dx[kErrDim]{};la_matvec(dx,k,innovation,kErrDim,md);
        state.pos=from_se3(se3_vec3_add(to_se3(state.pos),{dx[0],dx[1],dx[2]}));state.vel_world=from_se3(se3_vec3_add(to_se3(state.vel_world),{dx[3],dx[4],dx[5]}));
        state.quat=from_se3(se3_quat_integrate_body(qe,{dx[6],dx[7],dx[8]},1.0f));state.gyro_bias=from_se3(se3_vec3_add(to_se3(state.gyro_bias),{dx[9],dx[10],dx[11]}));accel_bias=se3_vec3_add(accel_bias,{dx[12],dx[13],dx[14]});
        if(la_joseph_update(cov,k,h,r,kErrDim,md)!=0||!la_all_finite(cov,kErrDim*kErrDim))return false;la_symmetrize(cov,kErrDim);
        state.stamp=meas.stamp;++update_count;refresh_variances();if(state_out.valid())state_out.on_state(state);return true;
    }
    bool get_state(RobotState*out){if(!out)return false;*out=state;return true;}
};

CCC_REGISTER_PLUGIN(EskfIns)
