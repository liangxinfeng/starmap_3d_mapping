#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#define API extern "C" __attribute__((visibility("default")))
using Cloud=pcl::PointCloud<pcl::PointXYZ>;
using Mat=Eigen::Matrix4f;
using RowMat=Eigen::Matrix<float,4,4,Eigen::RowMajor>;
static thread_local std::string last_error;
static Cloud::Ptr cloud_from(const float* xyz,int n,float leaf=.25f) {
 if(!xyz||n<0||n>1500000)throw std::runtime_error("Invalid point buffer size");
 Cloud::Ptr c(new Cloud),out(new Cloud);c->reserve(n);
 for(int i=0;i<n;i++)if(std::isfinite(xyz[3*i])&&std::isfinite(xyz[3*i+1])&&std::isfinite(xyz[3*i+2]))c->push_back({xyz[3*i],xyz[3*i+1],xyz[3*i+2]});
 if(leaf<=0)return c;
 pcl::VoxelGrid<pcl::PointXYZ> f;f.setLeafSize(leaf,leaf,leaf);f.setInputCloud(c);f.filter(*out);return out;
}
static Mat read_pose(const float* p){Mat t=Eigen::Map<const RowMat>(p);if(!t.allFinite()||std::abs(t.block<3,3>(0,0).determinant()-1)> .01f)throw std::runtime_error("Invalid rigid pose");return t;}
static void write_pose(float* p,const Mat& t){Eigen::Map<RowMat> out(p);out=t;}
static Eigen::Matrix3f hat(Eigen::Vector3f q){Eigen::Matrix3f r;r<<0,-q.z(),q.y(),q.z(),0,-q.x(),-q.y(),q.x(),0;return r;}
static float rotation_distance(const Mat&a,const Mat&b){return Eigen::AngleAxisf(a.block<3,3>(0,0).transpose()*b.block<3,3>(0,0)).angle();}
static float translation_distance(const Mat&a,const Mat&b){return (a.block<3,1>(0,3)-b.block<3,1>(0,3)).norm();}
struct Candidate{Mat pose;float score;};
static void sort_unique(std::vector<Candidate>& c,int limit) {
 std::stable_sort(c.begin(),c.end(),[](const auto&a,const auto&b){return a.score>b.score;});
 std::vector<Candidate> out;
 for(auto& a:c){bool near=false;for(auto& b:out)if(translation_distance(a.pose,b.pose)<.4f&&rotation_distance(a.pose,b.pose)<.08727f){near=true;break;}
  if(!near)out.push_back(a);if(int(out.size())>=limit)break;}
 c.swap(out);
}
// combination_slam's octree NDT objective/Jacobian, with finite and rank checks,
// reset constraint counts each iteration, and bounded Gauss-Newton steps.
template<class Tree> bool ndt(Tree& tree,const Cloud::Ptr& c,Mat& t,float* metrics) {
 using M6=Eigen::Matrix<double,6,6>;using V6=Eigen::Matrix<double,6,1>;
 int depth=tree.GetOctreeDepth()-1,count=0;double error=0;bool converged=false;
 for(int it=0;it<25;it++) {
  M6 H=M6::Zero();V6 b=V6::Zero();count=0;error=0;
  Eigen::Matrix3f R=t.block<3,3>(0,0);Eigen::Vector3f tr=t.block<3,1>(0,3);
  for(const auto&p:*c) {
   Eigen::Vector3f q(p.x,p.y,p.z),qs=R*q+tr,mean;Eigen::Matrix3f cov;
   if(!tree.QueryDistribution(qs,depth,mean,cov)||!cov.allFinite())continue;
   Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);auto values=es.eigenvalues();
   if(es.info()!=Eigen::Success||values[2]<1e-8f)continue;
   values=values.cwiseMax(std::max(values[2]*1e-3f,1e-5f));
   Eigen::Matrix3d info=(es.eigenvectors()*values.cwiseInverse().asDiagonal()*es.eigenvectors().transpose()).cast<double>();
   Eigen::Vector3d e=(qs-mean).cast<double>();double residual=e.dot(info*e);
   if(!std::isfinite(residual)||residual>20.)continue;
   Eigen::Matrix<double,3,6> J;J.leftCols<3>()=(-R*hat(q)).cast<double>();J.rightCols<3>().setIdentity();
   H.noalias()+=J.transpose()*info*J;b.noalias()-=J.transpose()*info*e;error+=residual;count++;
  }
  metrics[0]=float(count);metrics[1]=float(error/std::max(count,1));metrics[2]=float(it+1);
  if(count<30)return false;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> position_information(H.bottomRightCorner<3,3>());
  if(position_information.info()!=Eigen::Success||position_information.eigenvalues()[0]<.002*position_information.eigenvalues()[2])return false;
  // Scale columns before checking observability: translation and rotation have different units.
  V6 scale=H.diagonal().cwiseMax(1e-12).cwiseSqrt().cwiseInverse();M6 normalized=scale.asDiagonal()*H*scale.asDiagonal();
  Eigen::SelfAdjointEigenSolver<M6> es(normalized);
  if(es.info()!=Eigen::Success||es.eigenvalues()[0]<1e-5)return false;
  V6 dx=H.ldlt().solve(b);if(!dx.allFinite())return false;
  double step=std::max({1.,dx.head<3>().norm()/.15,dx.tail<3>().norm()/.3});dx/=step;
  Eigen::Vector3f rot=dx.head<3>().cast<float>();float theta=rot.norm();
  if(theta>1e-9f)t.block<3,3>(0,0)=R*Eigen::AngleAxisf(theta,rot/theta).toRotationMatrix();
  t.block<3,1>(0,3)+=dx.tail<3>().cast<float>();
  if(dx.norm()<.01){converged=true;break;}
 }
 metrics[3]=converged?1.f:0.f;return converged&&t.allFinite();
}
API const char* af_error(){return last_error.c_str();}
