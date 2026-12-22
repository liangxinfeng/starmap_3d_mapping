// Supplementary direct 3-D line-of-sight evidence for the 10 cm display.
// One vote per scan, a separate low-height flag, and a hard angular stop.
#include <cmath>
#include <algorithm>
#include <array>
#include <cstdint>
namespace {
constexpr int W=305,N=4096;
struct Beam {float dx=0,dy=0,h=0,range=0;};
struct Sector { Beam far, low, upper, shallow; float stop=16,reach=0; };
}
extern "C" int atlas_beam(const float* points,int n,float sx,float sy,float sz,
                          float eye,float left,float bottom,std::uint8_t* votes,
                          std::uint32_t* geometry) {
    if(!geometry || !votes || !points || n<0 || n>2000000 || !(eye>.06f && eye<.36f))return -1;
    std::array<Sector,N> sectors{};
    for(int i=0;i<n;i++){
        const float *p=points+3*i;
        float x=p[0]-sx,y=p[1]-sy,h=p[2]-sz+eye;
        float d=x*x+y*y;
        if(!(d>=.09f && d<=225.f && h>=-.045f && h<=1.9f))continue;
        if(h>=.065f){
            const int ix=int(std::floor((p[0]-left)*10));
            const int iy=int(std::floor((p[1]-bottom)*10));
            if(ix>=0 && ix<W && iy>=0 && iy<W){
                const int idx=iy*W+ix;
                votes[idx]|=(h<=.45f?16:64);
                // Packed local geometry, independent of scan decimation. The
                // anchor follows the lowest return, not the pixel centre.
                auto prev=geometry[idx];
                const unsigned z=unsigned(h*100+.5f);
                const unsigned lo=(prev>>8)&255u,hi=(prev>>16)&255u;
                unsigned band=(h>.15f)+(h>.27f)+(h>.45f)+(h>.70f)+(h>1.f)+(h>1.35f)+(h>1.65f);
                unsigned anchor=prev&255u;
                if(!lo || z<=lo) {
                    unsigned u=std::clamp(int(((p[0]-left)*10-ix)*16),0,15);
                    unsigned v=std::clamp(int(((p[1]-bottom)*10-iy)*16),0,15);
                    anchor=u+(v<<4);
                }
                geometry[idx]=anchor|((lo?std::min(z,lo):z)<<8)|(std::max(hi,z)<<16)
                             |(prev&0xff000000u)|(1u<<(24+band));
            }
        }
        const int k=int((std::atan2(y,x)+3.141592654f)*(N/6.283185307f))&(N-1);
        auto &bin=sectors[k];
        float r=std::sqrt(d);
        if(h>=.065f && h<=.45f)bin.stop=std::min(bin.stop,r);
        const Beam b={x/r,y/r,h,r};
        const float reach=h>.45f?r*(.45f-eye)/(h-eye):r;
        if(reach>bin.reach){bin.shallow=b;bin.reach=reach;}
        if(h<=.45f && bin.low.range<r)bin.low=b;
        if(h<=.85f && bin.far.range<r)bin.far=b;
        if(h>.85f && bin.upper.range<r)bin.upper=b;
    }
    const float x0=(sx-left)*10,y0=(sy-bottom)*10;
    if(!(x0>150 && x0<154 && y0>150 && y0<154))return -2;
    for(const auto &bin:sectors){
        auto trace=[&](const Beam& b){
            const float end=10*std::min(bin.stop,b.range)-1.0f;
            if(end<=2)return;
            // Sample every half cell, then test perpendicular distance to
            // the exact cell centre, rather than expanding the ray.
            for(float u=2.5f;u<end;u+=.5f){
                int x=int(x0+u*b.dx),y=int(y0+u*b.dy);
                if(x<0||y<0||x>=W||y>=W)break;
                float vx=x+.5f-x0, vy=y+.5f-y0;
                float along=vx*b.dx+vy*b.dy;
                if(along<2 || along>=end || std::abs(vx*b.dy-vy*b.dx)>.40f)continue;
                float z=eye+(b.h-eye)*along/(10*b.range);
                if(z>=.04f && z<=.85f)votes[y*W+x]|=z<=.45f?9:1;
                // A valid negative observation must cross the previous
                // obstacle, not just its 10 cm column or free air under it.
                const int idx=y*W+x;
                if(along>=end-1.5f || z<.055f || (votes[idx]&112))continue;
                const auto g=geometry[idx];
                if(!g){
                    if(z<=.36f && std::abs(vx*b.dy-vy*b.dx)<=.24f)votes[idx]|=32;
                    continue;
                }
                const float dx=vx+((g&15)-7.5f)/16;
                const float dy=vy+(((g>>4)&15)-7.5f)/16;
                const float t=dx*b.dx+dy*b.dy;
                if(t>=end-1.5f || std::abs(dx*b.dy-dy*b.dx)>.20f)continue;
                const float h=eye+(b.h-eye)*t/(10*b.range);
                const float lo=((g>>8)&255)*.01f,hi=((g>>16)&255)*.01f;
                // A single low return has no reliable depth estimate. For
                // vertically resolved targets require an actual intersection.
                bool slab=h>=lo-.045f && h<=hi+.045f;
                if(hi-lo<.035f && hi<=.36f && h>=.055f && h<=.28f && (hi<=.28f || h>=lo-.075f))slab=true;
                if(slab && h>=.055f && (h<=.36f || lo>.36f))votes[idx]|=32;
            }
        };
        trace(bin.far);
        if(bin.shallow.range!=bin.far.range && bin.shallow.range!=bin.low.range &&
           bin.shallow.range!=bin.upper.range) trace(bin.shallow);
        // An upward ray is useful only on its measured lower prefix.
        if(bin.upper.range)trace(bin.upper);
        if(bin.low.range && bin.low.range!=bin.far.range)trace(bin.low);
    }
    return 0;
}

// Use the closest observed floor per square metre. The 305x305 lookup
// also handles negative indices and cropped cloud boundaries.
extern "C" int atlas_surface(const float* points,int n,int left,int bottom,
                             const float* floor,std::uint8_t* mask) {
    if(!points || !floor || !mask || n<0 || n>2000000)return -1;
    for(int i=0;i<n;i++){
        const float* p=points+3*i;
        if(!(std::abs(p[0])<20000 && std::abs(p[1])<20000))continue;
        int x=int(std::floor(p[0]*10))-left, y=int(std::floor(p[1]*10))-bottom;
        if(unsigned(x)>=W || unsigned(y)>=W)continue;
        const int idx=y*W+x;
        float h=p[2]-floor[idx];
        if(!(h>=.065f && h<=1.9f))continue;
        unsigned band=(h>.15f)+(h>.27f)+(h>.45f)+(h>.70f)+(h>1.f)+(h>1.35f)+(h>1.65f);
        mask[idx]|=1u<<band;
    }
    return 0;
}
