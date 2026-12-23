#include "ccc/plugin_cpp.hpp"
#include "config_space.h"
#include "path_planning.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

using namespace config_space::v1;
using namespace path_planning::v1;

namespace { constexpr uint32_t kDim=3,kMaxNodes=2048,kMaxPath=kMaxNodes+2;
struct Node{float q[kDim]{};float cost=0;int32_t parent=-1;};
bool finite(float x){return std::isfinite(x);}
}

struct PlannerRrtStar {
    static constexpr const char* kName="planner_rrt_star";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("cspace",CONFIG_SPACE_V1_CONTRACT_REF),ccc::provides("planner_api",PATH_PLANNING_V1_CONTRACT_REF));}
    IConfigSpaceClient cspace{};uint32_t dim=0,max_nodes=1024;float lower[kDim]{},upper[kDim]{},step_size=0.5f,goal_bias=0.12f;
    Node nodes[kMaxNodes]{};float path[kMaxPath*kDim]{};uint32_t path_count=0;bool path_valid=false;uint64_t rng=1;
    bool init(ccc::Context& ctx,ccc::Config& cfg){
        step_size=static_cast<float>(cfg.f64("step_size",0.5));goal_bias=static_cast<float>(cfg.f64("goal_bias",0.12));const int64_t cap=cfg.i64("max_nodes",1024);
        if(!finite(step_size)||step_size<=0||!finite(goal_bias)||goal_bias<0||goal_bias>1||cap<2||cap>kMaxNodes)return false;max_nodes=static_cast<uint32_t>(cap);
        cspace=ctx.use<IConfigSpaceClient>("cspace");CSpaceInfo info{};if(!cspace.valid()||!cspace.get_info(&info)||info.dim==0||info.dim>kDim||!cspace.get_bounds(lower,kDim,upper,kDim))return false;dim=info.dim;
        return ctx.provide<IPathPlanner>("planner_api",this);
    }
    uint64_t random(){uint64_t x=rng;x^=x>>12;x^=x<<25;x^=x>>27;rng=x;return x*2685821657736338717ULL;}
    float uniform(){return static_cast<float>((random()>>40)&0xffffffu)/16777216.0f;}
    float distance(const float*a,const float*b){return cspace.distance(a,dim,b,dim);}
    bool is_ancestor(uint32_t possible,uint32_t node)const{for(int32_t p=static_cast<int32_t>(node);p>=0;p=nodes[p].parent)if(static_cast<uint32_t>(p)==possible)return true;return false;}
    void propagate_costs(uint32_t root,uint32_t count){uint32_t stack[kMaxNodes],top=0;stack[top++]=root;while(top){const uint32_t parent=stack[--top];for(uint32_t i=1;i<count;++i)if(nodes[i].parent==static_cast<int32_t>(parent)){nodes[i].cost=nodes[parent].cost+distance(nodes[parent].q,nodes[i].q);if(top<kMaxNodes)stack[top++]=i;}}}
    bool get_info(PlannerInfo*out){if(!out)return false;*out=PlannerInfo{12,dim,kMaxPath,max_nodes,1,0,0};return true;}
    bool plan(const float*start,size_t sl,const float*goal,size_t gl,PlanRequest req,PlanResult*out){
        if(!out)return false;*out=PlanResult{req.request_id,5,0,0,0,0};path_valid=false;path_count=0;
        if(!start||!goal||sl!=dim||gl!=dim)return true;
        if(!cspace.is_state_valid(start,dim)){out->status=2;return true;}if(!cspace.is_state_valid(goal,dim)){out->status=3;return true;}
        if(cspace.is_motion_valid(start,dim,goal,dim)){for(uint32_t j=0;j<dim;++j){path[j]=start[j];path[dim+j]=goal[j];}path_count=2;path_valid=true;*out=PlanResult{req.request_id,0,2,distance(start,goal),1,2};return true;}
        uint32_t limit=req.max_iterations?std::min(req.max_iterations,max_nodes-1):max_nodes-1;
        rng=req.seed?req.seed:0x9e3779b97f4a7c15ULL;nodes[0]=Node{};for(uint32_t j=0;j<dim;++j)nodes[0].q[j]=start[j];nodes[0].cost=0;nodes[0].parent=-1;
        uint32_t count=1,goal_parent=UINT32_MAX;float goal_cost=INFINITY;
        float sample[kDim]{},candidate[kDim]{};
        for(uint32_t it=0;it<limit;++it){
            if(uniform()<goal_bias){for(uint32_t j=0;j<dim;++j)sample[j]=goal[j];}
            else for(uint32_t j=0;j<dim;++j)sample[j]=lower[j]+uniform()*(upper[j]-lower[j]);
            uint32_t nearest=0;float near_d=INFINITY;
            for(uint32_t i=0;i<count;++i){float d=distance(nodes[i].q,sample);if(d<near_d){near_d=d;nearest=i;}}
            if(near_d<=1e-6f)continue;const float scale=near_d>step_size?step_size/near_d:1.0f;
            for(uint32_t j=0;j<dim;++j)candidate[j]=nodes[nearest].q[j]+scale*(sample[j]-nodes[nearest].q[j]);
            if(!cspace.is_state_valid(candidate,dim)||!cspace.is_motion_valid(nodes[nearest].q,dim,candidate,dim))continue;
            const float radius=std::min(step_size*2.0f,step_size*std::pow(std::log(static_cast<float>(count)+1.0f)/(static_cast<float>(count)+1.0f),1.0f/static_cast<float>(dim))*3.0f);
            uint32_t parent=nearest;float best=nodes[nearest].cost+distance(nodes[nearest].q,candidate);
            for(uint32_t i=0;i<count;++i){float d=distance(nodes[i].q,candidate);if(d<=radius&&nodes[i].cost+d<best&&cspace.is_motion_valid(nodes[i].q,dim,candidate,dim)){parent=i;best=nodes[i].cost+d;}}
            if(count>=max_nodes)break;const uint32_t added=count++;for(uint32_t j=0;j<dim;++j)nodes[added].q[j]=candidate[j];nodes[added].parent=static_cast<int32_t>(parent);nodes[added].cost=best;
            bool rewired_any=false;
            for(uint32_t i=1;i<added;++i){if(is_ancestor(i,added))continue;const float d=distance(nodes[i].q,candidate);const float rewired=best+d;if(d<=radius&&rewired+1e-6f<nodes[i].cost&&cspace.is_motion_valid(candidate,dim,nodes[i].q,dim)){nodes[i].parent=static_cast<int32_t>(added);nodes[i].cost=rewired;rewired_any=true;}}
            if(rewired_any)propagate_costs(added,count);
            const float gd=distance(candidate,goal);if(gd<=step_size*1.5f&&cspace.is_motion_valid(candidate,dim,goal,dim)&&best+gd<goal_cost){goal_parent=added;goal_cost=best+gd;}
            out->iterations=it+1;out->nodes=count;
        }
        if(goal_parent==UINT32_MAX){out->status=1;return true;}
        uint32_t reverse[kMaxNodes],nr=0;for(int32_t i=static_cast<int32_t>(goal_parent);i>=0&&nr<kMaxNodes;i=nodes[i].parent)reverse[nr++]=static_cast<uint32_t>(i);
        if(nr==0||nr+1>kMaxPath){out->status=6;return true;}
        path_count=0;for(uint32_t r=nr;r>0;--r){const Node&node=nodes[reverse[r-1]];for(uint32_t j=0;j<dim;++j)path[path_count*dim+j]=node.q[j];++path_count;}
        for(uint32_t j=0;j<dim;++j)path[path_count*dim+j]=goal[j];++path_count;
        path_valid=true;out->status=0;out->waypoint_count=path_count;out->path_cost=nodes[goal_parent].cost+distance(nodes[goal_parent].q,goal);return true;
    }
    uint32_t get_waypoint_count(){return path_valid?path_count:0;}
    uint32_t get_path(float*out,size_t len){if(!out||!path_valid||dim==0)return 0;const uint32_t n=std::min(path_count,static_cast<uint32_t>(len/dim));for(uint32_t i=0;i<n*dim;++i)out[i]=path[i];return n;}
    bool invalidate(){path_valid=false;path_count=0;return true;}
};

CCC_REGISTER_PLUGIN(PlannerRrtStar)
