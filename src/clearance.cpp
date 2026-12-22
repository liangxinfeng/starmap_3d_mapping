// Additional line-of-sight evidence for the offline export only.
// Keep the original hit voter authoritative. Each view counts once per scale.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <climits>
namespace {
constexpr int N=4096;
struct Return {float d2=0, x=0, y=0;};
struct Beam {Return floor, low, middle;};
}
extern "C" int observe(const float* pts,int n,float sx,float sy,float eye,float ground,
                       float x0,float y0,float res,int w,int h,const uint8_t* support,
                       const uint32_t* raw,uint32_t epoch,
                       uint32_t* seen,uint8_t* clear,uint32_t* wide_seen,uint8_t* wide) {
    if (w<1 || h<1 || int64_t(w)*h>INT_MAX || !(res>0) || epoch==0 || n<0) return -1;
    const double u=(double(sx)-x0)/res,v=(double(sy)-y0)/res;
    if(!(u>=0 && u<w && v>=0 && v<h))return -1;
    std::array<Beam,N> beams{};
    for(int i=0;i<n;i++){
        const auto* p=pts+3*i;
        float x=p[0]-sx,y=p[1]-sy,z=p[2]-ground;
        float r=x*x+y*y;
        if(!(r>=.09f && r<=324 && z>=-.045f && z<=.85f))continue;
        int k=int((std::atan2(y,x)+3.141592654f)*(N/6.283185307f))&(N-1);
        auto& b=beams[k];
        if(z<=.045f) {
            if(r<=100 && r>b.floor.d2)b.floor={r,x,y};
        } else if(z>=.065f && z<=.42f) {
            if(!b.low.d2 || r<b.low.d2)b.low={r,x,y};
        } else if(z>.42f){
            // An elevated ray only supports the prefix actually inside the lower band.
            const float fraction=std::clamp((.32f-eye)/(z-eye),0.f,1.f);
            const float r2=r*fraction*fraction;
            if(r2>b.middle.d2)b.middle={r2,x*fraction,y*fraction};
        }
    }
    int votes=0;
    for(const auto& b:beams){
        // First low obstacle clips even a farther ground return in the same bearing.
        const Return ray=b.low.d2?b.low:(b.floor.d2?b.floor:b.middle);
        if(ray.d2<=0)continue;
        const double dx=ray.x/res,dy=ray.y/res,len=std::hypot(dx,dy);
        if(len<1)continue;
        // DDA traverses the physical beam from its sub-cell origin. Do not allow
        // a corner graze or a traversal ending on an obstacle to clear the cell.
        int x=int(u),y=int(v);
        int ix=dx<0?-1:1,iy=dy<0?-1:1;
        double stepx=dx?1/std::abs(dx):1e20,stepy=dy?1/std::abs(dy):1e20;
        double crossx=dx?(dx>0?x+1-u:u-x)*stepx:1e20;
        double crossy=dy?(dy>0?y+1-v:v-y)*stepy:1e20;
        const double end=b.low.d2?std::max(0.,1.-.55/len):1.;
        double enter=0;
        while(x>=0&&y>=0&&x<w&&y<h&&enter<end){
            int j=y*w+x;
            if(support[j] || raw[j]==epoch)break;
            double leave=std::min({crossx,crossy,end});
            if((leave-enter)*len>=.32 && seen[j]!=epoch){
                seen[j]=epoch;
                if(clear[j]<255)++clear[j];
                const int k=(y/2)*((w+1)/2)+x/2;
                if(wide_seen[k]!=epoch){
                    wide_seen[k]=epoch;
                    if(wide[k]<255)++wide[k];
                }
                ++votes;
            }
            if(leave>=end)break;
            if(crossx==crossy){
                int xx=x+ix,yy=y+iy;
                if(xx<0||yy<0||xx>=w||yy>=h)break;
                if(support[y*w+xx]||support[yy*w+x]||raw[y*w+xx]==epoch||raw[yy*w+x]==epoch)break;
                x=xx;y=yy;crossx+=stepx;crossy+=stepy;
            }else if(crossx<crossy){x+=ix;crossx+=stepx;}
            else {y+=iy;crossy+=stepy;}
            enter=leave;
        }
    }
    return votes;
}
extern "C" int shadow_veto(const uint8_t* wall,uint8_t* candidates,int w,int h,
                           const int32_t* poses,int n,int radius) {
    if(w<1 || h<1 || int64_t(w)*h>INT_MAX || radius<1 || n<0)return -1;
    for(int i=0;i<n;++i)
        if(poses[2*i]<0 || poses[2*i]>=w || poses[2*i+1]<0 || poses[2*i+1]>=h)return -1;
    for(int j=0;j<w*h;++j){
        if(!candidates[j])continue;
        const int x=j%w,y=j/w;
        int count=0;
        for(int i=0;i<n && count<2;++i){
            int tx=poses[2*i],ty=poses[2*i+1];
            int dx=std::abs(tx-x),dy=std::abs(ty-y);
            if(int64_t(dx)*dx+int64_t(dy)*dy>int64_t(radius)*radius)continue;
            int ix=tx>x?1:-1,iy=ty>y?1:-1;
            int a=x,b=y;
            bool visible=true;
            // Conservative traversal between cell centres, including corner ties.
            for(int k=0,l=0;k<dx || l<dy;){
                int64_t test=(1LL+2*k)*dy-(1LL+2*l)*dx;
                if(test==0 && (wall[b*w+a+ix] || wall[(b+iy)*w+a])){visible=false;break;}
                if(test<=0){a+=ix;++k;}
                if(test>=0){b+=iy;++l;}
                if(wall[b*w+a]){visible=false;break;}
            }
            if(visible)++count;
        }
        if(count<2)candidates[j]=0;
    }
    return 0;
}
