"""Fixed empty-posture, per-link volume filter; no scan/feedback time join.

Boxes follow measured calibration posture. Current FK guards their validity;
reported speed spikes alone never discard a scan. No whole-robot hull.
"""
import hashlib,time,threading
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse.csgraph import connected_components
from airy_self_filter import BodyModel
from airy_slam_math import transform,inverse

def corners(lo,hi):
    return np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])

def make_part(name,kind,t,lo,hi,padding):
    ref=corners(lo,hi);world=transform(corners(lo-padding,hi+padding),t)
    return dict(name=name,kind=kind,t=t,inv=inverse(t),lo=lo-padding,hi=hi+padding,
                world_lo=world.min(0),world_hi=world.max(0),corners=ref,reference=transform(ref,t))

def volume_mask(points,parts):
    mask=np.zeros(len(points),bool);counts={'mesh':0,'gripper':0}
    if not len(points) or not parts:return mask,counts
    lo=np.min([p['world_lo'] for p in parts],axis=0);hi=np.max([p['world_hi'] for p in parts],axis=0)
    ids=np.flatnonzero(np.all((points>=lo)&(points<=hi),axis=1))
    subset=points[ids];inside=np.zeros(len(ids),bool)
    for p in parts:
        cand=np.flatnonzero((~inside)&np.all((subset>=p['world_lo'])&(subset<=p['world_hi']),axis=1))
        if not len(cand):continue
        local=transform(subset[cand],p['inv'])
        hit=cand[np.all((local>=p['lo'])&(local<=p['hi']),axis=1)]
        inside[hit]=True;counts[p['kind']]+=len(hit)
    mask[ids[inside]]=True
    return mask,counts

class VolumeSelfFilter:
    def __init__(self,urdf,profile,calibration):
        self.lock=threading.RLock();self.model=BodyModel(urdf)
        self.model.load_profile(profile,hashlib.sha256(Path(calibration).read_bytes()).hexdigest())
        if self.model.profile is None:raise ValueError(self.model.profile_error)
        with np.load(profile,allow_pickle=False) as a:
            if not bool(a['authorised_empty_clear_grippers']):raise ValueError('模板未确认空手净空条件')
        self.reference_q=self.model.profile['q'];cache={'Link_Zero_Point':np.eye(4)}
        self.parts=[]
        for name,(_,lo,hi) in self.model.shapes.items():
            t=self.model.pose(name,self.reference_q,cache)
            self.parts.append(make_part(name,'mesh',t,lo,hi,.025))
        # A wrist capture also includes nearby forearm/torso. Subtract known
        # link volumes before grouping the remaining measured hand surfaces.
        self.cluster_counts={}
        for name,tree in self.model.profile_trees.items():
            t=self.model.pose(name,self.reference_q,cache);local=tree.data
            known,_=volume_mask(transform(local,t),self.parts)
            residual=local[~known]
            if len(residual)<20:raise ValueError('夹爪独立表面不足，不能建立体积裁剪')
            kd=cKDTree(residual);graph=kd.sparse_distance_matrix(kd,.025,output_type='coo_matrix')
            _,labels=connected_components(graph,directed=False);count=0
            for label in np.unique(labels):
                cluster=residual[labels==label]
                if len(cluster)<15:continue
                lo=cluster.min(0);hi=cluster.max(0)
                if np.max(hi-lo)>.22 or np.linalg.norm(np.median(cluster,axis=0))>.35:
                    raise ValueError('夹爪候选块过大，需检查模板而非扩大裁剪')
                self.parts.append(make_part(name,'gripper',t,lo,hi,.025));count+=1
            if count<2:raise ValueError('夹爪分块不足')
            self.cluster_counts[name]=count
        self.last_body=np.empty((0,3));self.last_mask=np.empty(0,bool)
        self.stats=dict(mesh=0,gripper=0,shadow=0,filter_ms=0.,posture_shift_mm=0.,filter_mode='volumes',volume_parts=len(self.parts))

    def feedback(self,data,source_time=None):
        with self.lock:return self.model.feedback(data,source_time=source_time)

    def posture(self):
        with self.lock:
            m=self.model
            # SDK instantaneous speeds are noisy during chassis motion.
            # Communication, valid positions, freshness and actual geometric
            # displacement remain mandatory.
            if m.error and m.error!='请保持双臂及腰腿静止':raise ValueError(m.error)
            if m.q is None or time.monotonic()-m.last>.5:raise ValueError('关节位置反馈已中断')
            q=m.q.copy();g=m.gripper_q.copy()
        if set(q)!=set(self.reference_q):raise ValueError('关节集合不完整')
        if any(abs(g.get(n,float('inf'))-v)>3 for n,v in self.model.profile['gripper'].items()):
            raise ValueError('夹爪开口改变，固定裁剪已失效')
        cache={'Link_Zero_Point':np.eye(4)};shift=0.;worst=''
        for p in self.parts:
            t=self.model.pose(p['name'],q,cache)
            d=float(np.max(np.linalg.norm(transform(p['corners'],t)-p['reference'],axis=1)))
            if d>shift:shift=d;worst=p['name']
        # 25 mm padding covers at most 15 mm displacement plus 10 mm
        # measurement tolerance. Significant actual arm movement is rejected.
        if shift>.015:raise ValueError('身体实际偏离裁剪姿态 %.0f mm（%s），请恢复固定姿态'%(shift*1000,worst))
        return shift

    def mask(self,body,start,end,sensor_origin):
        begin=time.perf_counter();shift=self.posture()
        p=np.asarray(body)
        if p.ndim!=2 or p.shape[1]!=3 or not np.isfinite(p).all():raise ValueError('自体过滤输入无效')
        mask,counts=volume_mask(p,self.parts)
        self.last_body=p;self.last_mask=mask
        self.stats=dict(**counts,shadow=0,filter_ms=(time.perf_counter()-begin)*1000,
                        posture_shift_mm=shift*1000,filter_mode='volumes',volume_parts=len(self.parts))
        return mask
