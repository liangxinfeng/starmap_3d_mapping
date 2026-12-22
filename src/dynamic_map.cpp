// Per-scan, reversible visibility for the metric static map. Never mutate a
// scan, the pose graph, a navigation grid or the archived map.
#include <algorithm>
#include <cmath>
#include <vector>
#include <cstdint>
#include <unordered_map>
#include <limits>

namespace {
constexpr int W=720, H=W/2, S=W+2;
constexpr float radians=6.2831853071795864769f/W;
struct Ray {float range=0, u=0, v=0;};
struct State {
    int64_t first=0,last=0;
    uint8_t n=0;
    bool retired=false;
};
struct Key {
    int x,y,z;
    bool operator==(const Key& b)const{return x==b.x && y==b.y && z==b.z;}
};
struct Hash {
    size_t operator()(const Key& k)const{
        return uint32_t(k.x)*73856093u ^ uint32_t(k.y)*19349663u ^ uint32_t(k.z)*83492791u;
    }
};
struct Hist {State state;float x,y,z;};
Key key(const float* p){
    return {int(std::floor(p[0]*20)),int(std::floor(p[1]*20)),int(std::floor(p[2]*20))};
}
bool valid(const float* p){
    return std::abs(p[0])<20000 && std::abs(p[1])<20000 && std::abs(p[2])<20000;
}
int pixel(float x,float y,float z,float &u,float &v){
    u=std::atan2(y,x)/radians+W*.5f;
    v=std::atan2(z,std::sqrt(x*x+y*y))/radians+H*.5f;
    return (std::clamp(int(v),0,H-1)+1)*S+std::clamp(int(u),0,W-1)+1;
}
struct Evidence {
    std::vector<Ray> depth=std::vector<Ray>((H+2)*S);
    std::vector<State> states;
    std::vector<float> old;
    int64_t prev=0;
    void bind(const float* map,int n){
        // Array order and map size change between snapshots. Carry evidence
        // only for almost coincident old points. No trail of retired keys.
        std::unordered_map<Key,Hist,Hash> carry;
        for(size_t i=0;i<states.size();++i)if(states[i].n||states[i].retired){
            auto p=old.data()+3*i;
            if(valid(p))carry.emplace(key(p),Hist{states[i],p[0],p[1],p[2]});
        }
        states.assign(n,State{});
        old.assign(map,map+3*n);
        if(!carry.empty())for(int i=0;i<n;++i){
            auto p=map+3*i;
            if(!valid(p))continue;
            auto it=carry.find(key(p));
            if(it==carry.end())continue;
            const auto &v=it->second;
            float dx=v.x-p[0],dy=v.y-p[1],dz=v.z-p[2];
            if(dx*dx+dy*dy+dz*dz<.0009f)states[i]=v.state;
        }
    }
    void draw(const float* points,int n,const float* o){
        std::fill(depth.begin(),depth.end(),Ray{});
        for(int j=0;j<n;++j){
            const float *p=points+3*j;
            float x=p[0]-o[0],y=p[1]-o[1],z=p[2]-o[2],d2=x*x+y*y+z*z;
            if(!(d2>.04f && d2<=1600.f))continue;
            float u,v;
            auto &cell=depth[pixel(x,y,z,u,v)];
            auto dist=std::sqrt(d2);
            if(!cell.range||dist<cell.range)cell={dist,u,v};
        }
        for(int i=1;i<=H;++i){
            depth[i*S]=depth[i*S+W];depth[i*S].u-=W;
            depth[i*S+W+1]=depth[i*S+1];depth[i*S+W+1].u+=W;
        }
    }
    // 1 matching surface; 0 unobserved/occluded; -1 direct, corroborated passage.
    int observe(float x,float y,float z,float r,bool low) const{
        float u,v;
        int cell=pixel(x,y,z,u,v);
        const float tol=.063f+.009f*r;
        const float beyond=r+.24f+.016f*r;
        bool blocked=false;
        int deep=0;
        float nearest=10;
        for(int j=-S;j<=S;j+=S)for(int i=-1;i<=1;++i){
            const Ray &ray=depth[cell+i+j];
            if(!ray.range)continue;
            if(std::abs(ray.range-r)<=tol)return 1;
            if(ray.range< beyond){blocked=true;continue;}
            float a=ray.u-u,b=ray.v-v;
            nearest=std::min(nearest,a*a+b*b);
            ++deep;
        }
        // A gap in a wall, a nearer occluder or an unilluminated beam cannot
        // contribute. Require an actual, very close beam plus lateral support.
        if(blocked || deep<(low?3:2))return 0;
        float max_deg=std::min(low?.62f:.82f,(low?.024f:.038f)/(r*radians));
        return nearest<=max_deg*max_deg?-1:0;
    }
    void update(const float* cloud,int m,const float* scan,int n,const float* o,
                int64_t t,bool changed,const uint8_t *plan,float x0,float y0,
                uint8_t* keep){
        if(t<prev){states.clear();old.clear();prev=0;changed=true;}
        if(changed || m!=int(states.size()))bind(cloud,m);
        bool fresh=prev==0||t-prev>=120000000;
        if(fresh){draw(scan,n,o);prev=t;}
        for(int i=0;i<m;++i){
            auto &s=states[i];
            keep[i]=!s.retired;
            if(!fresh)continue;
            const float *p=cloud+3*i;
            const float x=p[0]-o[0],y=p[1]-o[1],z=p[2]-o[2];
            if(!(std::abs(x)<12 && std::abs(y)<12 && z>-.5f && z<2.65f))continue;
            float d2=x*x+y*y+z*z;
            if(!(d2>=.16f && d2<=144))continue;
            bool low=z<.095f;
            int obs=observe(x,y,z,std::sqrt(d2),low);
            if(obs>0){s=State{};keep[i]=1;continue;}
            if(s.retired)continue;
            if(obs==0 || z<-.12f){
                if(s.n && t-s.last>460000000)s=State{};
                continue;
            }
            // 10 cm xy agreement may shorten confirmation by a single scan.
            // It cannot supply a pass or vote against a 3-D surface.
            int a=int(std::floor((p[0]-x0)*10)),b=int(std::floor((p[1]-y0)*10));
            bool corroborated=plan&&a>=0&&b>=0&&a<305&&b<305&&plan[b*305+a];
            if(!s.n || t-s.last>460000000){s=State{};s.first=t;}
            s.last=t;if(s.n<250)++s.n;
            int min_count=(low?7:6)-(corroborated?1:0);
            if(s.n>=min_count && t-s.first>=(low?950000000:770000000)){
                s.retired=true;keep[i]=0;
            }
        }
    }
};
}
extern "C" void *atlas_change_new(){try{return new Evidence();}catch(...){return nullptr;}}
extern "C" void atlas_change_free(void* ctx){delete static_cast<Evidence*>(ctx);}
extern "C" int atlas_change_update(void *ctx,const float* cloud,int m,const float* scan,int n,
    const float* origin,int64_t stamp,int changed,const uint8_t* plan,float x0,float y0,uint8_t *keep){
    if(!ctx||!keep||!cloud||!origin||!scan||m<0||m>220000||n<0||n>160000||stamp<=0||
       !valid(origin)||!std::isfinite(x0)||!std::isfinite(y0))return -1;
    try{
        static_cast<Evidence*>(ctx)->update(cloud,m,scan,n,origin,stamp,changed,plan,x0,y0,keep);
        return 0;
    }catch(...){return -2;}
}
