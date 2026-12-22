// Non-destructive display/export masks. Each scan can vote at most once per candidate.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {
struct P {float x,y,z;};
inline P sub(P a,P b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline float dot(P a,P b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline float d2(P a,P b){auto v=sub(a,b);return dot(v,v);}
inline int cell(float x){return static_cast<int>(std::floor(x*5.f));}
inline uint32_t hash3(int x,int y,int z){
    return (uint32_t(x)*73856093u)^(uint32_t(y)*19349663u)^(uint32_t(z)*83492791u);
}
inline bool valid(P a){return std::abs(a.x)<1e5f && std::abs(a.y)<1e5f && std::abs(a.z)<1e5f;}
inline size_t capacity(size_t n){size_t m=1024;while(m<n)m*=2;return m;}
struct Grid {
    std::vector<int> head,next;
    const P *points;
    uint32_t mask;
    Grid(const P *p,int n):head(capacity(size_t(n)*2),-1),next(n),points(p),mask(head.size()-1) {
        for(int i=0;i<n;++i) {
            auto a=p[i]; if(!valid(a))continue;
            int &slot=head[hash3(cell(a.x),cell(a.y),cell(a.z))&mask];
            next[i]=slot; slot=i;
        }
    }
    int neighbour(int i,float r,const uint8_t *allowed=nullptr) const {
        P a=points[i];const float rr=r*r;
        const int own=head[hash3(cell(a.x),cell(a.y),cell(a.z))&mask];
        for(int j=own;j>=0;j=next[j])
            if(i!=j && (!allowed || allowed[j]) && d2(a,points[j])<=rr)return j;
        for(int z=cell(a.z-r);z<=cell(a.z+r);++z)
          for(int y=cell(a.y-r);y<=cell(a.y+r);++y)
            for(int x=cell(a.x-r);x<=cell(a.x+r);++x)
              for(int j=head[hash3(x,y,z)&mask];j>=0;j=next[j])
                if(i!=j && (!allowed || allowed[j]) && d2(a,points[j])<=rr)return j;
        return -1;
    }
    bool thin_line(int i) const {
        // A sparsely sampled wire/pole may have no close neighbours. Keep
        // aligned points on both sides, and endpoints with a regular continuation.
        P a=points[i];constexpr float r=.57f;
        P u{},v{};float uu=1.f,vv=1.f;
        for(int z=cell(a.z-r);z<=cell(a.z+r);++z)
          for(int y=cell(a.y-r);y<=cell(a.y+r);++y)
            for(int x=cell(a.x-r);x<=cell(a.x+r);++x)
              for(int j=head[hash3(x,y,z)&mask];j>=0;j=next[j]){
                P b=points[j],q=sub(b,a);float d=dot(q,q);
                if(i==j || d>r*r || d>=vv || cell(b.x)!=x || cell(b.y)!=y || cell(b.z)!=z)continue;
                if(d<uu){v=u;vv=uu;u=q;uu=d;}else{v=q;vv=d;}
              }
        // Only the two nearest neighbours: searching arbitrary pairs on a wall
        // can create a spurious "line" nearly anywhere in front of the wall.
        if(vv>r*r || uu<.01f)return false;
        const float uv=dot(u,v);
        if(uv<0 && vv<2.56f*uu && uv*uv>.985f*uu*vv)return true;
        if(uv>0 && vv>3.4f*uu && vv<4.7f*uu && uv*uv>.998f*uu*vv)return true;
        return false;
    }
};
}

extern "C" int atlas_sparse(const P *p,int n,float r,uint8_t *mask) noexcept {
    if(n<=0)return 0;
    try {
        Grid grid(p,n);
        for(int i=0;i<n;++i){
            if(!valid(p[i]))return -1;
            // Most successive returns on the same surface pass this fast path.
            if((i && d2(p[i],p[i-1])<=r*r) || (i+1<n && d2(p[i],p[i+1])<=r*r) ||
                    grid.neighbour(i,r)>=0)mask[i]=0;
            else mask[i]=grid.thin_line(i)?2:1;
        }
        return 0;
    } catch(...){return -2;}
}

// Repair holes made by the display budget only. Add a measured neighbour
// from the full clean map, never generate geometry or modify saved points.
extern "C" int atlas_support(const P *p,int n,const uint8_t *keep,uint8_t *show) noexcept {
    try {
        Grid grid(p,n);
        int budget=210000;
        for(int i=0;i<n;++i)budget-=show[i]!=0;
        for(int i=0;i<n && budget>0;++i){
            if(!show[i] || grid.neighbour(i,.20f,show)>=0)continue;
            int j=grid.neighbour(i,.20f,keep);
            if(j>=0){show[j]=1;--budget;}
        }
        return 0;
    } catch(...){return -1;}
}

namespace {
struct Link { int id, next; };
struct Votes {
    std::vector<int> head;
    std::vector<Link> entries;
    std::vector<P> targets;
    std::vector<int> last;
    std::vector<uint8_t> votes;
    uint32_t mask;
    int serial=0;
    explicit Votes(const P *pts,int n):head(capacity(size_t(n)*28),-1),targets(pts,pts+n),
            last(n,-1),votes(n,0),mask(head.size()-1) {
        // Expand the small candidate list once. Incoming returns then need one lookup.
        constexpr float r=.09f;
        entries.reserve(size_t(n)*9);
        for(int i=0;i<n;++i){
            P a=pts[i];
            for(int z=cell(a.z-r);z<=cell(a.z+r);++z)
              for(int y=cell(a.y-r);y<=cell(a.y+r);++y)
                for(int x=cell(a.x-r);x<=cell(a.x+r);++x){
                    int &h=head[hash3(x,y,z)&mask];
                    entries.push_back({i,h});h=static_cast<int>(entries.size()-1);
                }
        }
    }
    void add(P a) {
        if(!valid(a))return;
        for(int j=head[hash3(cell(a.x),cell(a.y),cell(a.z))&mask];j>=0;j=entries[j].next) {
            int k=entries[j].id;
            if(votes[k]<2 && last[k]!=serial && d2(targets[k],a)<=.09f*.09f){
                last[k]=serial; ++votes[k];
            }
        }
    }
};
}
extern "C" void *atlas_newvotes(const P *targets,int n) noexcept {
    try{return new Votes(targets,n);}catch(...){return nullptr;}
}
extern "C" void atlas_vote(Votes *v,const float *p,int n,int stride,const float *t) noexcept {
    ++v->serial;
    if(!t){for(int i=0;i<n;++i,p+=stride)v->add({p[0],p[1],p[2]});return;}
    for(int i=0;i<n;++i,p+=stride){
        float x=p[0],y=p[1],z=p[2];
        v->add({x*t[0]+y*t[1]+z*t[2]+t[3],
                x*t[4]+y*t[5]+z*t[6]+t[7],
                x*t[8]+y*t[9]+z*t[10]+t[11]});
    }
}
extern "C" void atlas_finish(Votes *v,uint8_t *out) noexcept {
    std::copy(v->votes.begin(),v->votes.end(),out);delete v;
}

