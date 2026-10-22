#include "core.hpp"
#include "plane_octree.hpp"
struct PlaneSelectRule {int max_number,min_area;float min_angle,max_angle;};
#include "plane_selection.inc"
using Planes=std::vector<std::shared_ptr<OctreePlane>>;
static std::unique_ptr<PlaneOctree> make_tree(float range,float resolution=.5f){return std::make_unique<PlaneOctree>(range,resolution,6,.05f,.4f,8.f,.18f);}
static void canonical(Planes& planes){
 planes.erase(std::remove_if(planes.begin(),planes.end(),[](auto&p){return !p->plane_normal.allFinite()||p->plane_normal.norm()<.5f||!p->plane_center.allFinite()||!p->plane_data;}),planes.end());
 for(auto&p:planes){p->plane_normal.normalize();if(std::abs(p->plane_normal.z())>.92f&&p->plane_normal.z()<0)p->plane_normal=-p->plane_normal;}
}
static Planes extract(const Cloud::Ptr& c,float range){auto scan=make_tree(range,.75f);scan->OctreePlaneAddPointCloud(c);Planes p;scan->OctreePlaneExtraction(p,true);canonical(p);return p;}
static bool triplet(const std::shared_ptr<OctreePlane> m[3],const std::shared_ptr<OctreePlane> s[3],Mat& t) {
 Eigen::Matrix3f A,B;Eigen::Vector3f offsets;
 for(int i=0;i<3;i++){A.row(i)=m[i]->plane_normal.transpose();B.row(i)=s[i]->plane_normal.transpose();}
 if(std::abs(A.determinant())<.15f||std::abs(B.determinant())<.15f)return false;
 // SVD avoids the original zero cross product when floor normals already agree.
 Eigen::JacobiSVD<Eigen::Matrix3f> svd(A.transpose()*B,Eigen::ComputeFullU|Eigen::ComputeFullV);Eigen::Matrix3f fix=Eigen::Matrix3f::Identity();fix(2,2)=(svd.matrixU()*svd.matrixV().transpose()).determinant();
 Eigen::Matrix3f R=svd.matrixU()*fix*svd.matrixV().transpose();
 for(int i=0;i<3;i++){if((R*s[i]->plane_normal-m[i]->plane_normal).norm()>.09f)return false;offsets[i]=m[i]->plane_normal.dot(m[i]->plane_center-R*s[i]->plane_center);}
 t=Mat::Identity();t.block<3,3>(0,0)=R;t.block<3,1>(0,3)=A.colPivHouseholderQr().solve(offsets);return t.allFinite();
}
struct Model {
 std::unique_ptr<PlaneOctree> tree,fusion;Planes planes,selected;std::vector<std::vector<int>> groups;float range;bool ready=false;
 Model(float r):tree(make_tree(r)),fusion(make_tree(r)),range(r){}
 void add(const Cloud::Ptr& c,const Mat& t){
  if(ready)throw std::runtime_error("Index already finalized");Cloud::Ptr global(new Cloud);pcl::transformPointCloud(*c,*global,t);tree->OctreePlaneAddPointCloud(global);
  auto local=extract(c,range);Eigen::Matrix3f R=t.block<3,3>(0,0);Eigen::Vector3f tr=t.block<3,1>(0,3);
  for(auto&p:local){p->plane_normal=R*p->plane_normal;p->plane_center=R*p->plane_center+tr;
   for(auto d:{p->plane_data,p->patch_data})if(d)for(auto&q:d->octree_point_cloud){Eigen::Vector3f v=R*Eigen::Vector3f(q.x,q.y,q.z)+tr;q={v.x(),v.y(),v.z()};}}
  fusion->OctreePlaneAddPlanes(local);
 }
 void finish(){tree->OctreeDistributionExtraction();fusion->OctreePlaneExtraction(planes,false);fusion->GetOctreePlaneArea(planes);canonical(planes);
  std::vector<PlaneSelectRule> rules{{3,6,0,10},{48,3,80,100}};SelectMapPlane(planes,selected,groups,rules);fusion.reset();ready=true;
 }
 std::vector<Candidate> candidates(const Cloud::Ptr& cloud){
  if(!ready)throw std::runtime_error("Index is not ready");auto scan=extract(cloud,range);Planes use;std::vector<std::vector<int>> sg;
  std::vector<PlaneSelectRule> rules{{1,2,0,10},{8,2,80,100}};SelectScanPlane(scan,use,sg,rules);
  std::vector<Candidate> hypotheses;if(sg[0].empty()||sg[1].size()<2||groups[0].empty()||groups[1].size()<2)return hypotheses;
  auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);size_t examined=0;
  for(int a:sg[0])for(int b:sg[1])for(int c:sg[1])if(c!=b){
   float sa=CalculatePlaneAngel(use[b]->plane_normal,use[c]->plane_normal);if(sa<45||sa>135)continue;
   for(int x:groups[0])for(int y:groups[1])for(int z:groups[1])if(z!=y){
    if((++examined%2048)==0&&std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Plane search time limit; reduce map extent or supply a manual seed");
    if(std::abs(sa-CalculatePlaneAngel(selected[y]->plane_normal,selected[z]->plane_normal))>4)continue;
    std::shared_ptr<OctreePlane> m[3]={selected[x],selected[y],selected[z]},s[3]={use[a],use[b],use[c]};Mat t;
    if(!triplet(m,s,t)||t.block<3,1>(0,3).cwiseAbs().maxCoeff()>range)continue;
    // Translation+rotation clustering. Keep a real hypothesis instead of averaging wrapped Euler angles.
    bool duplicate=false;for(auto&h:hypotheses)if(translation_distance(t,h.pose)<.4f&&rotation_distance(t,h.pose)<.08727f){duplicate=true;break;}
    if(duplicate)continue;
    float score=0;for(auto& p:use){Eigen::Vector3f n=t.block<3,3>(0,0)*p->plane_normal,center=t.block<3,3>(0,0)*p->plane_center+t.block<3,1>(0,3);float best=0;
     for(auto&q:selected){float angle=CalculatePlaneAngel(n,q->plane_normal),dist=std::max(CalculatePlaneDistance(center,q->plane_center,q->plane_normal),CalculatePlaneDistance(q->plane_center,center,n));best=std::max(best,float(std::min(p->plane_area,q->plane_area))*std::exp(-.5f*(angle*.2f+dist*.8f)));}score+=best;}
    hypotheses.push_back({t,score});if(hypotheses.size()>4096)throw std::runtime_error("Too many ambiguous plane hypotheses; provide manual seed");
   }
  }
  sort_unique(hypotheses,48);
  for(auto& h:hypotheses){Cloud::Ptr global(new Cloud);pcl::transformPointCloud(*cloud,*global,h.pose);h.score=float(tree->QueryOccupancys(global,tree->GetOctreeDepth()+1))/std::max(size_t(1),cloud->size());}
  return hypotheses;
 }
};
#include "api.inc"
API int af_plane_counts(void* h,const float* xyz,int n,int* out){try{auto&m=*static_cast<Model*>(h);auto scan=extract(cloud_from(xyz,n,.18f),m.range);Planes use;std::vector<std::vector<int>> sg;std::vector<PlaneSelectRule> rules{{1,2,0,10},{8,2,80,100}};SelectScanPlane(scan,use,sg,rules);out[0]=m.planes.size();out[1]=m.groups[0].size();out[2]=m.groups[1].size();out[3]=scan.size();out[4]=sg[0].size();out[5]=sg[1].size();return 1;}catch(const std::exception&e){last_error=e.what();return -1;}}
// Display labels use the same plane-octree extraction/fusion, not normal classes.
// Return original input point membership and (center, normal, patch area) for each plane.
API int af_segment(const float* xyz,int n,int* labels,float* geometry,int capacity) {try {
 if(n<0||n>150000||capacity<1||capacity>4096)throw std::runtime_error("Segmentation limits exceeded");
 std::fill(labels,labels+n,-1);auto c=cloud_from(xyz,n,0);if(c->size()!=size_t(n))throw std::runtime_error("Non-finite segmentation input");if(n<30)return 0;
 float extent=4;for(auto&p:*c)extent=std::max({extent,std::abs(p.x)+2,std::abs(p.y)+2,std::abs(p.z)+2});if(extent>2048)throw std::runtime_error("Display extent exceeds 2048 m");
 auto planes=extract(c,extent);std::stable_sort(planes.begin(),planes.end(),[](auto&a,auto&b){return a->plane_area>b->plane_area;});
 pcl::KdTreeFLANN<pcl::PointXYZ> kd;kd.setInputCloud(c);std::vector<int> ids(1);std::vector<float>d(1);int count=0;
 for(auto&p:planes){if(p->plane_area<2||count>=capacity)continue;
  for(int k=0;k<3;k++){geometry[7*count+k]=p->plane_center[k];geometry[7*count+3+k]=p->plane_normal[k];}geometry[7*count+6]=p->plane_area*.5625f;
  for(auto&q:p->plane_data->octree_point_cloud){if(kd.nearestKSearch(pcl::PointXYZ(q.x,q.y,q.z),1,ids,d)>0&&d[0]<.00001f)labels[ids[0]]=count;}
  count++;
 }return count;
 }catch(const std::exception&e){last_error=e.what();return -1;}}
