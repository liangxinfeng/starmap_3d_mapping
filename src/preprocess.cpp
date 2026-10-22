// AIRY absolute seconds -> FAST-LIO scan-relative milliseconds.
// Reject XYZ-only clouds instead of inventing per-point timing.
#include "preprocess.h"
#include <algorithm>
#include <cstring>
#include <cmath>
#include <stdexcept>
void Preprocess::process(const sensor_msgs::msg::PointCloud2::UniquePtr& msg,PointCloudXYZI::Ptr& out) {
 const std::vector<std::string> names={"x","y","z","intensity","ring","timestamp"};
 const std::vector<uint8_t> types={7,7,7,7,4,8};
 const std::vector<uint32_t> offsets={0,4,8,12,16,20};
 if(msg->is_bigendian||msg->point_step!=28||msg->height!=1||msg->data.size()!=msg->width*28u)
   throw std::runtime_error("Invalid AIRY point layout");
 for(size_t i=0;i<names.size();++i) {
   auto f=std::find_if(msg->fields.begin(),msg->fields.end(),[&](const auto& v){return v.name==names[i];});
   if(f==msg->fields.end()||f->datatype!=types[i]||f->offset!=offsets[i]||f->count!=1)
     throw std::runtime_error("AIRY requires XYZ, intensity, ring and FLOAT64 timestamp");
 }
 const double start=msg->header.stamp.sec+msg->header.stamp.nanosec*1e-9;
 out->clear();out->reserve(msg->width/std::max(1,point_filter_num)+1);
 for(size_t i=0;i<msg->width;i+=std::max(1,point_filter_num)) {
   const auto* b=msg->data.data()+i*28;PointType p{};double t;uint16_t ring;
   std::memcpy(&p.x,b,4);std::memcpy(&p.y,b+4,4);std::memcpy(&p.z,b+8,4);
   std::memcpy(&p.intensity,b+12,4);std::memcpy(&ring,b+16,2);std::memcpy(&t,b+20,8);
   if(!std::isfinite(t)||!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||ring>=N_SCANS) continue;
   double relative=t-start;
   if(relative < -1e-6 || relative>.15) throw std::runtime_error("AIRY timestamp is outside scan");
   if(p.x*p.x+p.y*p.y+p.z*p.z<blind*blind) continue;
   p.curvature=std::max(0.,relative)*1000.;out->push_back(p);
 }
 std::sort(out->begin(),out->end(),[](const PointType& a,const PointType& b){return a.curvature<b.curvature;});
}
