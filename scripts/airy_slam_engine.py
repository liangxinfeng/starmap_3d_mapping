"""Single-worker SLAM backend: keyframes, gated loop closures, relocalization."""
import time,json
from pathlib import Path
import numpy as np
from airy_slam_math import inverse,transform,pose,distance,voxel,level_frame,descriptor,compare_descriptor,register,optimize_graph
from airy_localization import NativeIndex,ALGORITHMS
from airy_slam_store import save_bundle,load_bundle,map_cloud,atomic_json
from airy_map_clean import clean_keyframe

class SlamEngine:
    def __init__(self,directory,calibration=None,algorithm="context_localization",save_directory=None):
        if algorithm not in ALGORITHMS:raise ValueError("未知定位算法")
        self.algorithm=algorithm;self.native=None
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        # Working keyframes are recoverable cache; only explicit save publishes a map.
        self.save_directory=Path(save_directory) if save_directory is not None else self.directory
        self.frames=[];self.poses=[];self.edges=[];self.mode='mapping';self.calibration=calibration or {}
        self.status=dict(algorithm=self.algorithm,mode='mapping',state='等待关键帧',keyframes=0,loops=0,locked=False)
        self.loop_enabled=True;self.last_loop=-100;self.traveled=0.;self.distances=[]
        self.correction=None;self.pending=None;self.confirmations=0;self.failures=0
        self.last_pose=None;self.last_stamp=0.;self.last_attempt=0.;self.loaded_path=None;self.revision=0;self.last_saved=None
        self.final_preview=None;self.final_preview_revision=-1

    def clear_localization(self):
        self.correction=None;self.pending=None;self.confirmations=0;self.failures=0;self.last_pose=None
        self.status.update(locked=False,state='搜索地图位置')

    def load(self,path):
        frames,poses,edges,data,path=load_bundle(path)
        native=NativeIndex(self.algorithm,frames,poses)
        if self.native:self.native.close()
        self.native=native
        self.frames,self.poses,self.edges=frames,poses,edges;self.loaded_path=path;self.mode='localization'
        self.status=dict(algorithm=self.algorithm,mode=self.mode,state='搜索地图位置',keyframes=len(frames),loops=sum(e['kind']=='loop' for e in edges),locked=False,map=str(path))
        self.clear_localization();self.revision+=1

    def sample(self,stamp,imu_pose,imu_points):
        heading,points,level=level_frame(imu_pose,imu_points);points=voxel(points,.18,10000)
        if len(points)<150: self.status['state']='有效点不足';return
        if self.mode=='mapping':self.add_frame(stamp,heading,points,level)
        else:self.localize(stamp,heading,points,level)

    def add_frame(self,stamp,raw,points,level):
        if self.frames:
            delta,angle=distance(self.frames[-1]['raw'],raw)
            if delta<.5 and angle<np.deg2rad(15):return
            if stamp-self.frames[-1]['stamp']<.4:return
        else:delta=0.
        if len(self.frames)>=800:self.status['state']='达到800关键帧上限，请保存并分段建图';return
        points,quality=clean_keyframe(points);self.status.update(quality)
        self.traveled+=delta;self.distances.append(self.traveled)
        frame=dict(points=points,raw=raw.copy(),level=level.copy(),descriptor=descriptor(points),stamp=stamp)
        i=len(self.frames);self.frames.append(frame)
        optimized=raw.copy() if not i else self.poses[-1]@inverse(self.frames[-2]['raw'])@raw
        self.poses.append(optimized)
        if i:self.edges.append(dict(i=i-1,j=i,measurement=inverse(self.frames[-2]['raw'])@raw,sigma_t=.08,sigma_r=.04,kind='odometry'))
        self.status.update(keyframes=len(self.frames),state='建图中 · 回环监测' if self.loop_enabled else '建图中 · 回环关闭')
        # Persist each immutable keyframe even before the explicit complete-map save.
        working=self.directory/'keyframes_work';working.mkdir(exist_ok=True)
        np.savez_compressed(working/('%06d.npz'%i),**frame)
        self.revision+=1
        if self.loop_enabled and i-self.last_loop>=8:self.try_loop(i)
        atomic_json(self.directory/'session_graph.json',dict(poses=[p.tolist() for p in self.poses],edges=[dict(e,measurement=e['measurement'].tolist()) for e in self.edges]))

    def candidates(self,query,indices,limit=5):
        # Ring signatures shortlist candidates before yaw-searching descriptors.
        q=descriptor(query);qr=q.mean(axis=1)
        shortlist=sorted(indices,key=lambda i:np.linalg.norm(self.frames[i]['descriptor'].mean(axis=1)-qr))[:20]
        scored=[(*compare_descriptor(self.frames[i]['descriptor'],q),i) for i in shortlist]
        return sorted(scored)[:limit]

    def try_loop(self,current):
        frame=self.frames[current]
        candidates=[i for i in range(current-14) if frame['stamp']-self.frames[i]['stamp']>30 and self.traveled-self.distances[i]>5 and np.linalg.norm(self.poses[current][:3,3]-self.poses[i][:3,3])<12]
        if not candidates:return
        matches=[]
        for score,yaw,i in self.candidates(frame['points'],candidates,3):
            if score>.28:continue
            guess=inverse(self.poses[i])@self.poses[current]
            # Odometry gives translation; descriptor gives a second yaw hypothesis.
            hypotheses=[guess,pose(*guess[:3,3],yaw)]
            results=[register(frame['points'],self.frames[i]['points'],g,1.5) for g in hypotheses]
            good=[(t,q) for t,q in results if q['ok']]
            if not good:continue
            t,q=min(good,key=lambda v:v[1]['rmse'])
            shift,turn=distance(guess,t)
            if shift>2.5 or turn>np.deg2rad(35):continue
            matches.append((q['rmse'],i,t,q))
        if not matches:self.status['loop_detail']='候选回环未通过几何验证';return
        matches.sort(key=lambda m:m[0]);_,i,t,q=matches[0]
        if len(matches)>1 and matches[1][0]<q['rmse']*1.2+.015 and distance(self.poses[i],self.poses[matches[1][1]])[0]>2:
            self.status['loop_detail']='回环位置存在歧义，未采用';return
        edge=dict(i=i,j=current,measurement=t,sigma_t=.06,sigma_r=.03,kind='loop')
        optimized,report=optimize_graph(self.poses,self.edges+[edge])
        residual=distance(t,inverse(optimized[i])@optimized[current])
        if not report['accepted'] or residual[0]>.25 or residual[1]>.12:self.status['loop_detail']='回环图优化未通过残差检查';return
        for e in self.edges:
            if e['kind']=='odometry':
                delta,angle=distance(e['measurement'],inverse(optimized[e['i']])@optimized[e['j']])
                if delta>.35 or angle>.18:self.status['loop_detail']='回环导致局部轨迹异常，未采用';return
        self.poses=optimized;self.edges.append(edge);self.last_loop=current
        self.status.update(loops=sum(e['kind']=='loop' for e in self.edges),loop_detail='回环 %d ↔ %d，残差 %.3fm'%(i,current,q['rmse']),graph=report)
        self.revision+=1

    def localize(self,stamp,raw,points,level):
        if not self.frames or self.native is None:return
        candidate=None;quality=None
        if self.correction is not None:
            predicted=self.correction@raw
            t,q=self.native.track(points,predicted)
            shift,turn=distance(predicted,t)
            if not q['ok'] or shift>.5 or turn>np.deg2rad(15):
                self.failures+=1;self.status.update(locked=False,state='NDT匹配未通过，停止输出有效定位',quality=q)
                self.last_pose=None
                if self.failures>=3:self.clear_localization()
                return
            candidate=t@inverse(raw);quality=q;self.failures=0
            if self.status.get('locked'):
                self.correction=candidate;self.last_pose=t@level;self.last_stamp=stamp
                self.status.update(state='三维定位已锁定 · 八叉树NDT跟踪',quality=q,pose=self.last_pose.tolist(),stamp=stamp)
                return
        else:
            if stamp-self.last_attempt<1.:return
            self.last_attempt=stamp;matches=[]
            for seed,score in self.native.candidates(points)[:8]:
                t,q=self.native.track(points,seed)
                shift,turn=distance(seed,t)
                if q['ok'] and shift<2. and turn<np.deg2rad(25):matches.append((q['rmse'],t,q,score))
            if not matches:
                self.pending=None;self.confirmations=0;self.last_pose=None
                self.status.update(locked=False,state='未找到可靠位置，可换个视角或手动提供初值');return
            matches.sort(key=lambda m:m[0]);_,t,quality,score=matches[0]
            if any(m[0]<quality['rmse']*1.2+.015 and m[2]['overlap']>quality['overlap']-.08 and (distance(t,m[1])[0]>.75 or distance(t,m[1])[1]>np.deg2rad(25)) for m in matches[1:]):
                self.pending=None;self.confirmations=0;self.last_pose=None
                self.status.update(locked=False,state='存在多个相似位置，暂不接受定位');return
            candidate=t@inverse(raw);quality['retrieval_occupancy']=score
        if self.pending is not None and distance(self.pending,candidate)[0]<.35 and distance(self.pending,candidate)[1]<np.deg2rad(8):self.confirmations+=1
        else:self.confirmations=1
        self.pending=candidate;self.status.update(locked=False,state='候选位置连续验证 %d/2'%self.confirmations,quality=quality)
        if self.confirmations>=2:
            self.correction=candidate;self.last_pose=t@level;self.last_stamp=stamp
            self.status.update(locked=True,state='三维定位已锁定 · 八叉树NDT跟踪',pose=self.last_pose.tolist(),stamp=stamp)


    def manual_seed(self,x,y,z,yaw,raw):
        if self.mode!='localization':raise ValueError('请先加载已有地图')
        t=pose(float(x),float(y),float(z),float(yaw))
        if not np.isfinite(t).all():raise ValueError('初值无效')
        # Only a search seed: must pass normal NDT checks before reporting lock.
        self.clear_localization();self.correction=t@inverse(raw);self.status['state']='手动初值已设置，等待点云验证'

    def save(self):
        if self.mode!='mapping':raise ValueError('定位模式不会改写已加载地图')
        final={}
        self.last_saved=save_bundle(self.save_directory,self.frames,self.poses,self.edges,self.calibration,self.status,final_result=final)
        self.status['final_denoise']=final['report'];self.revision+=1
        self.final_preview=final['cloud'];self.final_preview_revision=self.revision
        self.status['saved_map']=str(self.last_saved);return str(self.last_saved)

    def cloud(self):
        if self.final_preview is not None and self.final_preview_revision==self.revision:return voxel(self.final_preview,.12,150000)
        return map_cloud(self.frames,self.poses)
