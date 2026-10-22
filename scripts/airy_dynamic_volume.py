"""Per-link volumes at bounded scan-time joint poses.

DDS publication timestamps avoid callback-queue delay. This is software time
correspondence, not hardware-synchronized encoder acquisition. Unknown finger
opening is not inferred from the manufacturer's scalar value.
"""
import time
import numpy as np
from airy_volume_filter import VolumeSelfFilter, volume_mask
from airy_slam_math import transform, inverse


def interpolate(states, stamp, max_gap=.06):
    """Strict interpolation, no extrapolation or silent use of latest pose."""
    if len(states)<2:raise ValueError('等待覆盖扫描时刻的关节反馈')
    times=np.asarray([s[0] for s in states])
    if not np.isfinite(times).all() or np.any(np.diff(times)<=0):
        raise ValueError('关节接收时间不连续')
    i=int(np.searchsorted(times,stamp,side='right'))
    if i==0 or i>=len(states):raise ValueError('扫描时刻不在关节反馈覆盖范围内')
    a,qa=states[i-1];b,qb=states[i]
    if b-a>max_gap:raise ValueError('扫描对应的关节反馈存在时间缺口')
    if set(qa)!=set(qb):raise ValueError('关节集合改变')
    ratio=(stamp-a)/(b-a)
    q={n:qa[n]+(qb[n]-qa[n])*ratio for n in qa}
    if not np.isfinite(list(q.values())).all():raise ValueError('关节位置无效')
    return q


def pose_parts(parts,model,q):
    """Move each local volume; never union it with previous base-frame poses."""
    cache={'Link_Zero_Point':np.eye(4)};out=[]
    for part in parts:
        t=model.pose(part['name'],q,cache)
        lo,hi=part['lo'],part['hi']
        corners=np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])
        world=transform(corners,t)
        out.append(dict(part,t=t,inv=inverse(t),world_lo=world.min(0),world_hi=world.max(0)))
    return out


class DynamicVolumeFilter(VolumeSelfFilter):
    # Software timing allowance, with a separate geometric error budget.
    time_uncertainty=.020
    bin_seconds=.010
    max_timing_displacement=.010

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.bound_names=list(self.reference_q);self.motion_bounds=np.zeros((len(self.parts),len(self.bound_names)))
        for i,part in enumerate(self.parts):
            # Triangle inequality gives a pose-independent lever-arm bound.
            # Each revolute joint moves this part by at most r*abs(delta_angle).
            extent=np.maximum(np.abs(part['lo']),np.abs(part['hi']))
            reach=float(np.linalg.norm(extent));link=part['name']
            while link in self.model.joints:
                joint=self.model.joints[link]
                if joint['kind']!='fixed':self.motion_bounds[i,self.bound_names.index(joint['name'])]=reach
                reach+=float(np.linalg.norm(joint['origin'][:3,3]));link=joint['parent']

    def snapshot(self):
        with self.lock:
            m=self.model
            if m.error and m.error!='请保持双臂及腰腿静止':raise ValueError(m.error)
            if m.q is None or time.monotonic()-m.last>.2:raise ValueError('关节位置反馈已中断')
            if not getattr(m,'source_timeline',False):raise ValueError('缺少关节消息发送时间')
            if set(m.q)!=set(self.reference_q):raise ValueError('关节集合不完整')
            # Wrist motion is representable; unknown DM finger motion is not.
            if any(abs(m.gripper_q.get(n,float('inf'))-v)>3 for n,v in m.profile['gripper'].items()):
                raise ValueError('DM夹爪开口超出已标定范围')
            return list(m.timed_states)

    def timed_mask(self,body,timestamps,states=None):
        begin=time.perf_counter();body=np.asarray(body);times=np.asarray(timestamps)
        if body.ndim!=2 or body.shape[1]!=3 or times.shape!=(len(body),) or not np.isfinite(body).all() or not np.isfinite(times).all():
            raise ValueError('逐点坐标或时间无效')
        states=self.snapshot() if states is None else states
        result=np.zeros(len(body),bool);counts={'mesh':0,'gripper':0};max_shift=0.
        def sample(ids):
            lo=float(times[ids].min());hi=float(times[ids].max());mid=(lo+hi)/2
            q=interpolate(states,mid);parts=pose_parts(self.parts,self.model,q);shift_max=0.
            lo-=self.time_uncertainty;hi+=self.time_uncertainty
            samples=[(lo,interpolate(states,lo))]+[(s,q) for s,q in states if lo<s<hi]+[(hi,interpolate(states,hi))]
            if any(b[0]-a[0]>.06 for a,b in zip(samples,samples[1:])):
                raise ValueError('扫描对应的关节反馈存在时间缺口')
            # Include intermediate poses: endpoint-only tests miss out-and-back
            # motion during one scan and can incorrectly reuse a static volume.
            if hasattr(self,'motion_bounds'):
                delta=np.max(np.abs(np.array([[sample_q[n]-q[n] for n in self.bound_names] for _,sample_q in samples])),axis=0)
                shift_max=float(np.max(self.motion_bounds@np.deg2rad(delta)))
            else:
                # Simple synthetic translation models used by unit tests.
                for _,sample_q in samples:
                    edge=pose_parts(self.parts,self.model,sample_q)
                    for center,other in zip(parts,edge):
                        c=center['corners']
                        shift=float(np.max(np.linalg.norm(transform(c,center['t'])-transform(c,other['t']),axis=1)))
                        shift_max=max(shift_max,shift)
            return parts,shift_max
        if len(body):
            # Avoid ten repeated FK passes while still/slow. A single pose is
            # usable only after bounding the whole scan's geometric error.
            all_ids=np.arange(len(body));parts,shift=sample(all_ids)
            if shift<=self.max_timing_displacement:
                batches=[(all_ids,parts,shift)]
            else:
                bins=np.floor((times-times.min())/self.bin_seconds).astype(int)
                batches=[]
                for b in np.unique(bins):
                    ids=np.flatnonzero(bins==b);part,delta=sample(ids);batches.append((ids,part,delta))
            for ids,parts,shift in batches:
                max_shift=max(max_shift,shift)
                if shift>self.max_timing_displacement:
                    raise ValueError('扫描与关节时间不确定性产生超过10毫米的轮廓误差')
                hit,n=volume_mask(body[ids],parts);result[ids]=hit
                for key in counts:counts[key]+=n[key]
        self.last_body=body;self.last_mask=result
        self.stats=dict(**counts,shadow=0,filter_ms=(time.perf_counter()-begin)*1000,
            posture_shift_mm=max_shift*1000,filter_mode='dynamic_link_volumes',volume_parts=len(self.parts))
        return result
