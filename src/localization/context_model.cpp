#include "core.hpp"
#include "distribution_octree.hpp"
#include "Scancontext.h"
struct Model {
 std::unique_ptr<DistributionOctree> tree;SCManager context;
 std::vector<Eigen::MatrixXd> descriptors;std::vector<Mat> poses;bool ready=false;
 Model(float range):tree(new DistributionOctree(range,.5f,6)){}
 Eigen::MatrixXd descriptor(const Cloud::Ptr& c){pcl::PointCloud<SCPointType> scan;scan.reserve(c->size());for(auto&p:*c){SCPointType q;q.x=p.x;q.y=p.y;q.z=p.z;q.intensity=0;scan.push_back(q);}return context.makeScancontext(scan);}
 void add(const Cloud::Ptr& c,const Mat& t){if(ready)throw std::runtime_error("Index already finalized");descriptors.push_back(descriptor(c));poses.push_back(t);Cloud::Ptr global(new Cloud);pcl::transformPointCloud(*c,*global,t);tree->OctreeDistributionAddPointCloud(global);}
 void finish(){if(poses.empty())throw std::runtime_error("Empty keyframe map");tree->OctreeDistributionExtraction();ready=true;}
 std::vector<Candidate> candidates(const Cloud::Ptr& c){
  if(!ready)throw std::runtime_error("Index is not ready");auto query=descriptor(c);
  std::vector<Eigen::MatrixXd> rotated;rotated.reserve(60);
  for(int shift=0;shift<60;shift++)rotated.push_back(circshift(query,shift));
  std::vector<Candidate> ranked;
  for(size_t i=0;i<descriptors.size();i++){
   // Shift query into the reference descriptor: angle is query->keyframe yaw.
   // Global relocalization has no heading prior. The upstream sector-key
   // shortcut searches only a small window and can discard the correct yaw
   // when visibility changes. Evaluate the same SC cosine metric at all 60
   // sectors; this is bounded (800 keyframes) and runs only during retrieval.
   std::pair<double,int> match{1.,0};
   for(int shift=0;shift<60;shift++){double d=context.distDirectSC(descriptors[i],rotated[shift]);if(d<match.first)match={d,shift};}
   if(!std::isfinite(match.first)||match.first>.35)continue;
   Mat yaw=Mat::Identity();yaw.block<3,3>(0,0)=Eigen::AngleAxisf(match.second*float(2*M_PI/60),Eigen::Vector3f::UnitZ()).toRotationMatrix();ranked.push_back({poses[i]*yaw,float(1-match.first)});
  }
  sort_unique(ranked,20);
  for(auto& v:ranked){Cloud::Ptr global(new Cloud);pcl::transformPointCloud(*c,*global,v.pose);v.score=float(tree->QueryOccupancys(global,tree->GetOctreeDepth()+1))/std::max(size_t(1),c->size());}
  return ranked;
 }
};
#include "api.inc"
