#pragma once
// Occupancy evidence belongs to the map, never to the live obstacle/odometry feed.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace rpgo_static {
struct Point { float x,y,z,i; };
struct Key {
  int x,y,z;
  bool operator==(const Key&) const = default;
};
struct Hash {
  size_t operator()(Key k) const {
    return uint32_t(k.x)*73856093u ^ uint32_t(k.y)*19349663u ^ uint32_t(k.z)*83492791u;
  }
};

// A depth image on six cube faces avoids the polar singularity of a spinning
// lidar. A missing return (or a closer occluder) is never free-space evidence.
class View {
  static constexpr int N=128,S=N+2;
  std::vector<float> depth;
  Point origin;
  std::array<int,28> low{};
  struct Spread{double x=0,y=0,xx=0,xy=0,yy=0;};
  std::array<Spread,28> span{};
  float ground=-1000000.f;
  int project(float x,float y,float z) const {
    float ax=std::abs(x),ay=std::abs(y),az=std::abs(z),u,v,m;
    int face;
    if(ax>=ay&&ax>=az){face=x<0;u=y;v=z;m=ax;}
    else if(ay>=az){face=2+(y<0);u=x;v=z;m=ay;}
    else{face=4+(z<0);u=x;v=y;m=az;}
    if(m<.01f)return -1;
    float k=(N*.5f)/m;
    int a=std::clamp(int(u*k+N*.5f),0,N-1);
    int b=std::clamp(int(v*k+N*.5f),0,N-1);
    return (face*S+b+1)*S+a+1;
  }
public:
  explicit View(Point o):depth(6*S*S,0.f),origin(o){}
  void put(Point p){
    float x=p.x-origin.x,y=p.y-origin.y,z=p.z-origin.z;
    int k=project(x,y,z);
    if(k<0)return;
    float r=std::sqrt(x*x+y*y+z*z);
    if(z<-.065f && z>-.335f && r<6.f){
      int bin=int((-z-.06f)*100.f);
      ++low[bin];auto& s=span[bin];
      s.x+=x;s.y+=y;s.xx+=x*x;s.yy+=y*y;s.xy+=x*y;
    }
    if(!depth[k]||depth[k]>r)depth[k]=r;
  }
  void fitGround(){
    // Estimate the local level support band below the 352 scanner. Shallow
    // rays over this band are ambiguous, especially as the robot pitches.
    int total=0;for(int n:low)total+=n;
    int best=std::max(65,total/3);
    for(int i=1;i<27;++i){
      int n=low[i-1]+low[i]+low[i+1];
      if(n<=best)continue;
      // Reject a horizontal row of laser hits on a vertical wall: ground
      // support must have a measurable span on BOTH horizontal axes.
      Spread s;
      for(int j=i-1;j<=i+1;++j){
        s.x+=span[j].x;s.y+=span[j].y;s.xx+=span[j].xx;
        s.yy+=span[j].yy;s.xy+=span[j].xy;
      }
      double xx=s.xx/n-s.x*s.x/n/n,yy=s.yy/n-s.y*s.y/n/n,xy=s.xy/n-s.x*s.y/n/n;
      if(xx*yy-xy*xy<.01*(xx+yy)+1.e-6)continue;
      best=n;ground=origin.z-(.065f+.01f*i);
    }
  }
  // +1 is surface support, -1 is observed passage, 0 is unknown/occluded.
  int evidence(Point p) const {
    float x=p.x-origin.x,y=p.y-origin.y,z=p.z-origin.z;
    float d2=x*x+y*y+z*z;
    if(d2<.09f||d2>196.f)return 0;
    int k=project(x,y,z);
    if(k<0)return 0;
    float d=std::sqrt(d2),tol=.085f+.008f*d,margin=.24f+.016f*d;
    float center=depth[k];
    if(center>0&&std::abs(center-d)<tol)return 1;
    if(center>0&&center<d-tol)return 0;
    int longer=0;
    for(int dy=-S;dy<=S;dy+=S)
      for(int dx=-1;dx<=1;++dx){
        float r=depth[k+dy+dx];
        if(!r)continue;
        if(std::abs(r-d)<=tol)return 1;
        if(r<d+margin)return 0;
        ++longer;
      }
    if(std::abs(ground-p.z)<.065f && std::abs(z)<.27f*d)return 0;
    if(center>d+margin && longer>=2)return -2;
    if(center>d+margin || (d<7.f && longer>=3))return -1;
    return 0;
  }
};
struct Cell {
  Point pt{};
  uint32_t n=0,last=0,hits=0,free=0,clear=0,streak=0,direct=0;
  void observe(){
    ++hits; ++streak; clear=direct=0;
    if(streak>=3)free=0;
  }
  void pass(int state){++free;++clear;direct+=(state==-2);streak=0;}
  bool visible(bool preview)const{
    // A persistent return is retired only after several independent clear
    // views. A transient return may also be contradicted by prior views.
    if(hits>=5)return direct<std::clamp(hits/2,5u,48u);
    if(clear>=3)return false;
    if(free>=2 && hits<=2)return false;
    if(free>=3 && free>=hits && streak<3)return false;
    if(preview && hits==1 && free)return false;
    return true;
  }
};
class Volume {
  std::unordered_map<Key,uint32_t,Hash> index;
  std::vector<Cell> cells;
  std::deque<View> recent;
  float inv;
  uint32_t frame=0;
public:
  explicit Volume(double voxel):inv(float(1./voxel)){
    if(!std::isfinite(inv)||voxel<.01||voxel>1.)throw std::invalid_argument("bad fusion voxel");
    index.reserve(60000);cells.reserve(60000);
  }
  size_t size()const{return cells.size();}
  void append(const Point* points,size_t n,Point origin){
    if(!std::isfinite(origin.x+origin.y+origin.z))throw std::invalid_argument("bad sensor position");
    View view(origin);
    ++frame;
    const size_t old=cells.size();
    for(size_t i=0;i<n;++i){
      auto p=points[i];
      if(!(std::abs(p.x)<100000 && std::abs(p.y)<100000 && std::abs(p.z)<100000))continue;
      if(!std::isfinite(p.i))p.i=0;
      view.put(p);
      Key key{int(std::floor(p.x*inv)),int(std::floor(p.y*inv)),int(std::floor(p.z*inv))};
      auto [it,fresh]=index.try_emplace(key,uint32_t(cells.size()));
      if(fresh)cells.emplace_back();
      auto& c=cells[it->second];
      float a=1.f/float(++c.n);
      c.pt.x+=(p.x-c.pt.x)*a;c.pt.y+=(p.y-c.pt.y)*a;
      c.pt.z+=(p.z-c.pt.z)*a;c.pt.i+=(p.i-c.pt.i)*a;
      c.last=frame;
    }
    view.fitGround();
    for(size_t j=0;j<cells.size();++j){
      auto& c=cells[j];
      // Newly occupied locations can be identified even at the very last
      // frame of the run. Each independent scan casts at most one vote.
      if(j>=old){
        for(auto& prev:recent){
          int state=prev.evidence(c.pt);
          if(state<0)c.pass(state);
          if(state>0)c.observe();
        }
      }
      if(c.last==frame){c.observe();continue;}
      int state=view.evidence(c.pt);
      if(state>0)c.observe();
      if(state<0)c.pass(state);
    }
    recent.emplace_back(std::move(view));if(recent.size()>6)recent.pop_front();
  }
  template<class Write>size_t emit(bool preview,Write write) const {
    size_t n=0;
    for(const auto& c:cells)if(c.visible(preview)){write(c.pt);++n;}
    return n;
  }
};
} // namespace rpgo_static

