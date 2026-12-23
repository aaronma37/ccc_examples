#include "ccc/plugin_cpp.hpp"
#include "system_model.h"

#include <cmath>
#include <cstdint>

using namespace system_model::v1;

struct ObservationModels {
    static constexpr const char* kName="observation_models";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::provides("observation_api",SYSTEM_MODEL_V1_CONTRACT_REF));}
    uint32_t n=4,p=2,offset=0,angle_mask=0,sensor_id=1;
    float noise_var=0.0025f;
    bool init(ccc::Context& ctx,ccc::Config& cfg){
        n=static_cast<uint32_t>(cfg.i64("state_dim",4));p=static_cast<uint32_t>(cfg.i64("meas_dim",2));offset=static_cast<uint32_t>(cfg.i64("state_offset",0));
        sensor_id=static_cast<uint32_t>(cfg.i64("sensor_id",1));angle_mask=static_cast<uint32_t>(cfg.i64("angle_meas_mask",0));
        noise_var=static_cast<float>(cfg.f64("noise_var",0.0025));
        if(n==0||n>24||p==0||p>n||offset+p>n||!std::isfinite(noise_var)||noise_var<0)return false;
        return ctx.provide<IObservationModel>("observation_api",this);
    }
    uint32_t get_sensor_count(){return 1;}
    bool get_sensor_info(uint32_t id,SensorInfo* out){if(!out||id!=sensor_id)return false;*out=SensorInfo{sensor_id,p,n,angle_mask,1};return true;}
    bool observe(uint32_t id,const float* x,size_t x_len,float* z,size_t z_len){
        if(id!=sensor_id||!x||!z||x_len<n||z_len<p)return false;
        for(uint32_t i=0;i<p;++i){if(!std::isfinite(x[offset+i]))return false;z[i]=x[offset+i];}return true;
    }
    bool linearize(uint32_t id,const float*,size_t x_len,float* h,size_t h_len){
        if(id!=sensor_id||!h||x_len<n||h_len<p*n)return false;
        for(uint32_t i=0;i<p*n;++i)h[i]=0.0f;
        for(uint32_t i=0;i<p;++i)h[i*n+offset+i]=1.0f;return true;
    }
    bool noise(uint32_t id,const float*,size_t x_len,float* r,size_t r_len){
        if(id!=sensor_id||!r||x_len<n||r_len<p*p)return false;
        for(uint32_t i=0;i<p*p;++i)r[i]=0.0f;
        for(uint32_t i=0;i<p;++i)r[i*p+i]=noise_var;return true;
    }
};

CCC_REGISTER_PLUGIN(ObservationModels)
