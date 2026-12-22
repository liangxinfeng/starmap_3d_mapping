// CPU point projection for NoMachine / X11. Optimized for a contiguous XYZ array.
// The output owns the pixels. No Python or GUI objects are touched while the GIL is released.
#include <cstdint>
#include <cstddef>
#include <cmath>

extern "C" void atlas_project(const float* xyz, std::size_t n, const float* matrix,
                           float ox, float oy, float zmax, const std::uint32_t* rgb,
                           std::uint32_t* pixels, int w, int h, int size) noexcept {
    if(w<3 || h<3) return;
    const float a=matrix[0],b=matrix[1],c=matrix[2],d=matrix[3],e=matrix[4],f=matrix[5];
    const float limit_x=float(w-size+1),limit_y=float(h-size+1);
    for(std::size_t i=0;i<n;++i,xyz+=3) {
        float x=xyz[0],y=xyz[1],z=xyz[2];
        if(!(z<zmax)) continue;
        float u=x*a+y*b+z*c+ox;
        float v=x*d+y*e+z*f+oy;
        if(!(u>=0 && v>=0 && u<limit_x && v<limit_y))continue;
        auto *p=pixels+std::size_t(v)*w+std::size_t(u);
        const auto col=rgb[i];
        *p=col;
        if(size>=2){p[1]=p[w]=p[w+1]=col;}
        if(size==3){p[2]=p[2*w]=p[2*w+1]=p[2*w+2]=p[w+2]=col;}
    }
}

