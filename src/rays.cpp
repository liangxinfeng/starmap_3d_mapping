// Each cell gets at most one vote of each type per scan. No extrapolation through a hit.
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <array>
#include <climits>

extern "C" int integrate(uint16_t *hits,uint16_t *clear,uint32_t *seen,int w,int h,
    float x0,float y0,float res,const float *xyz,int n,float sx,float sy,float ground,
    uint32_t epoch,float max_range,float min_z,float max_z) {
    if (w<1||h<1||int64_t(w)*h>INT_MAX||res<=0||!epoch||epoch>INT_MAX) return -1;
    const int ox=int(std::floor((sx-x0)/res)),oy=int(std::floor((sy-y0)/res));
    if(ox<0||oy<0||ox>=w||oy>=h) return -1;
    constexpr int bins=2048;
    struct Beam {float hit=1e9f,floor=0; int x=0,y=0;};
    std::array<Beam,bins> rays{};
    const auto vote=[](uint16_t &c){if(c<65535)++c;};
    int count=0;
    for(int i=0;i<n;i++) {
        const float *p=xyz+3*i;
        float dx=p[0]-sx,dy=p[1]-sy,z=p[2]-ground,r=dx*dx+dy*dy;
        if(!(r>=.30f*.30f && r<=max_range*max_range && z>=-.05f && z<=max_z))continue;
        bool obstacle=z>=min_z;
        if(!obstacle && (z>.045f || r>100.f))continue;
        int x=int(std::floor((p[0]-x0)/res)),y=int(std::floor((p[1]-y0)/res));
        if(x<0||x>=w||y<0||y>=h)continue;
        int k=int((std::atan2(dy,dx)+3.141592654f)*(bins/6.283185307f))&(bins-1);
        auto &b=rays[k];
        if(obstacle) {
            int j=y*w+x;
            if(seen[j]!=epoch) {vote(hits[j]); seen[j]=epoch;++count;}
            if(r<b.hit){b.hit=r;b.x=x;b.y=y;}
        }else if(r>b.floor && b.hit>1e8f){b.floor=r;b.x=x;b.y=y;}
    }
    for(const auto &b:rays) {
        bool hit=b.hit<1e8f;
        if(!hit&&!b.floor)continue;
        int x=ox,y=oy,dx=std::abs(b.x-x),dy=-std::abs(b.y-y),ix=x<b.x?1:-1,iy=y<b.y?1:-1;
        int err=dx+dy;
        while(true) {
            bool end=(x==b.x&&y==b.y);
            if(end && hit)break;
            int j=y*w+x;
            if((seen[j]&0x7fffffff)!=epoch) {vote(clear[j]);seen[j]=epoch|0x80000000u;}
            if(end)break;
            int e=2*err;
            if(e>=dy){err+=dy;x+=ix;}
            if(e<=dx){err+=dx;y+=iy;}
        }
    }
    return count;
}
