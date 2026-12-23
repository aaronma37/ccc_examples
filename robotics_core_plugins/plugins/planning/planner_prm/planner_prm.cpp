#include "ccc/plugin_cpp.hpp"
#include "config_space.h"
#include "path_planning.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

using namespace config_space::v1;
using namespace path_planning::v1;

namespace {
constexpr uint32_t kDim=3,kMaxNodes=512,kNeighbors=16,kMaxPath=kMaxNodes;
struct Node{float q[kDim]{};uint32_t neighbor[kNeighbors]{};float edge[kNeighbors]{};uint32_t degree=0;};
bool finite(float x){return std::isfinite(x);}
}

struct PlannerPrm {
    static constexpr const char* kName="planner_prm";
    static constexpr CccMemoryTier kTier=CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism=CCC_DET_DETERMINISTIC;
    static constexpr auto interfaces(){return ccc::interfaces(ccc::uses("cspace",CONFIG_SPACE_V1_CONTRACT_REF),ccc::provides("planner_api",PATH_PLANNING_V1_CONTRACT_REF));}
    IConfigSpaceClient cspace{};uint32_t dim=0,max_nodes=256,k_connect=10;float lower[kDim]{},upper[kDim]{};
    Node nodes[kMaxNodes]{};float path[kMaxPath*kDim]{};uint32_t path_count=0;bool path_valid=false;
    float dist[kMaxNodes]{};int32_t parent[kMaxNodes]{};uint8_t state[kMaxNodes]{};
    bool init(ccc::Context&ctx,ccc::Config&cfg){const int64_t cap=cfg.i64("max_nodes",256),kn=cfg.i64("neighbors",10);if(cap<2||cap>kMaxNodes||kn<1||kn>=kNeighbors)return false;max_nodes=static_cast<uint32_t>(cap);k_connect=static_cast<uint32_t>(kn);cspace=ctx.use<IConfigSpaceClient>("cspace");CSpaceInfo info{};if(!cspace.valid()||!cspace.get_info(&info)||info.dim==0||info.dim>kDim||!cspace.get_bounds(lower,kDim,upper,kDim))return false;dim=info.dim;return ctx.provide<IPathPlanner>("planner_api",this);}
    uint32_t get_info(PlannerInfo*out){if(!out)return false;*out=PlannerInfo{20,dim,kMaxPath,max_nodes,0,0,0};return true;}
    float metric(const float*a,const float*b){return cspace.distance(a,dim,b,dim);}
    bool connect(uint32_t a,uint32_t b){if(a==b||nodes[a].degree>=kNeighbors||nodes[b].degree>=kNeighbors||!cspace.is_motion_valid(nodes[a].q,dim,nodes[b].q,dim))return false;const float w=metric(nodes[a].q,nodes[b].q);const uint32_t ia=nodes[a].degree++,ib=nodes[b].degree++;nodes[a].neighbor[ia]=b;nodes[a].edge[ia]=w;nodes[b].neighbor[ib]=a;nodes[b].edge[ib]=w;return true;}
    bool plan(const float*start,size_t sl,const float*goal,size_t gl,PlanRequest req,PlanResult*out){
        if(!out)return false;*out=PlanResult{req.request_id,5,0,0,0,0};path_valid=false;path_count=0;
        if(!start||!goal||sl!=dim||gl!=dim)return true;
        if(!cspace.is_state_valid(start,dim)){out->status=2;return true;}if(!cspace.is_state_valid(goal,dim)){out->status=3;return true;}
        for(uint32_t i=0;i<max_nodes;++i)nodes[i]=Node{};
        for(uint32_t j=0;j<dim;++j){nodes[0].q[j]=start[j];nodes[1].q[j]=goal[j];}
        if(cspace.is_motion_valid(start,dim,goal,dim)){connect(0,1);}
        uint64_t rng=req.seed?req.seed:0xd1b54a32d192ed03ULL;auto next_random=[&rng](){rng^=rng>>12;rng^=rng<<25;rng^=rng>>27;return rng*2685821657736338717ULL;};
        const uint32_t sample_budget=req.max_iterations?std::min(req.max_iterations,max_nodes-2):max_nodes-2;uint32_t count=2;
        uint32_t nearest[kNeighbors]{};float nearest_d[kNeighbors]{};float q[kDim]{};
        for(uint32_t it=0;it<sample_budget;++it){
            for(uint32_t j=0;j<dim;++j){const float u=static_cast<float>((next_random()>>40)&0xffffffu)/16777216.0f;q[j]=lower[j]+u*(upper[j]-lower[j]);}
            if(!cspace.is_state_valid(q,dim))continue;
            for(uint32_t j=0;j<k_connect;++j){nearest[j]=UINT32_MAX;nearest_d[j]=INFINITY;}
            for(uint32_t i=0;i<count;++i){const float d=metric(nodes[i].q,q);for(uint32_t j=0;j<k_connect;++j)if(d<nearest_d[j]){for(uint32_t z=k_connect-1;z>j;--z){nearest_d[z]=nearest_d[z-1];nearest[z]=nearest[z-1];}nearest_d[j]=d;nearest[j]=i;break;}}
            if(count>=max_nodes)break;const uint32_t id=count++;for(uint32_t j=0;j<dim;++j)nodes[id].q[j]=q[j];
            for(uint32_t j=0;j<k_connect;++j)if(nearest[j]!=UINT32_MAX)connect(id,nearest[j]);
            out->iterations=it+1;out->nodes=count;
        }
        for(uint32_t i=0;i<max_nodes;++i){dist[i]=INFINITY;parent[i]=-1;state[i]=0;}dist[0]=0;
        bool found=false;
        for(uint32_t it=0;it<count;++it){int32_t best=-1;float cost=INFINITY;for(uint32_t i=0;i<count;++i)if(!state[i]&&dist[i]<cost){cost=dist[i];best=static_cast<int32_t>(i);}if(best<0)break;const uint32_t u=static_cast<uint32_t>(best);state[u]=1;if(u==1){found=true;break;}for(uint32_t j=0;j<nodes[u].degree;++j){const uint32_t v=nodes[u].neighbor[j];const float nd=dist[u]+nodes[u].edge[j];if(nd<dist[v]){dist[v]=nd;parent[v]=static_cast<int32_t>(u);}}}
        if(!found){out->status=1;out->nodes=count;return true;}
        uint32_t rev[kMaxNodes],nr=0;for(int32_t u=1;u>=0&&nr<kMaxNodes;u=parent[u]){rev[nr++]=static_cast<uint32_t>(u);if(u==0)break;}if(nr<2||rev[nr-1]!=0){out->status=6;return true;}
        path_count=0;for(uint32_t r=nr;r>0;--r){const Node&node=nodes[rev[r-1]];for(uint32_t j=0;j<dim;++j)path[path_count*dim+j]=node.q[j];++path_count;}
        path_valid=true;out->status=0;out->waypoint_count=path_count;out->path_cost=dist[1];out->nodes=count;return true;
    }
    uint32_t get_waypoint_count(){return path_valid?path_count:0;}
    uint32_t get_path(float*out,size_t len){if(!out||!path_valid)return 0;const uint32_t count=std::min(path_count,static_cast<uint32_t>(len/dim));for(uint32_t i=0;i<count*dim;++i)out[i]=path[i];return count;}
    bool invalidate(){path_valid=false;path_count=0;return true;}
};

CCC_REGISTER_PLUGIN(PlannerPrm)
