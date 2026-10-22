// Common C ABI: each handle owns a map, never shares localization state.
API void* af_create(float range){try {last_error.clear();if(!std::isfinite(range)||range<4||range>2048)throw std::runtime_error("Map extent unsupported (4..2048 m)");return new Model(range);}catch(const std::exception&e){last_error=e.what();return nullptr;}}
API void af_destroy(void* h){delete static_cast<Model*>(h);}
API int af_add(void* h,const float* xyz,int n,const float* pose){try {static_cast<Model*>(h)->add(cloud_from(xyz,n,.18f),read_pose(pose));return 1;}catch(const std::exception&e){last_error=e.what();return -1;}}
API int af_finish(void* h){try {static_cast<Model*>(h)->finish();return 1;}catch(const std::exception&e){last_error=e.what();return -1;}}
API int af_candidates(void* h,const float* xyz,int n,float* poses,float* scores,int capacity){try {
 if(capacity<1||capacity>64)throw std::runtime_error("Invalid candidate capacity");
 auto c=static_cast<Model*>(h)->candidates(cloud_from(xyz,n,.18f));sort_unique(c,capacity);
 for(size_t i=0;i<c.size();i++){write_pose(poses+16*i,c[i].pose);scores[i]=c[i].score;}return int(c.size());
 }catch(const std::exception&e){last_error=e.what();return -1;}}
API int af_track(void* h,const float* xyz,int n,const float* seed,float* output,float* metrics){try {
 Mat t=read_pose(seed);std::fill(metrics,metrics+4,0.f);bool good=ndt(*static_cast<Model*>(h)->tree,cloud_from(xyz,n,.25f),t,metrics);write_pose(output,t);return good?1:0;
 }catch(const std::exception&e){last_error=e.what();return -1;}}
