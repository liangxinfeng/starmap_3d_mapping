"""S3 mapping self surfaces. Adapted from the verified 345 body model.
No collision-padding volume is used to erase environment points.
"""

import math,time,hashlib,threading

import xml.etree.ElementTree as ET

from collections import deque

from pathlib import Path

import numpy as np

from scipy.spatial import cKDTree

from scipy.spatial.transform import Rotation

from airy_slam_math import transform,inverse

GROUPS = {
    'leg_waist_joint_state': ['Joint_Ankle','Joint_Knee','Joint_Waist_Pitch','Joint_Waist_Yaw'],
    'neck_joint_state': ['Joint_Neck_Roll','Joint_Neck_Pitch','Joint_Neck_Yaw'],
    **{s.lower()+'_arm_joint_state': ['Joint_'+s+'_'+j for j in
        ['Shoulder_Inner','Shoulder_Outer','UpperArm','Elbow','Forearm','Wrist_Upper','Wrist_Lower']]
        for s in ('Left','Right')}}

def origin(e):
    t=np.eye(4)
    if e is not None:
        t[:3,3]=np.fromstring(e.get('xyz','0 0 0'),sep=' ')
        t[:3,:3]=Rotation.from_euler('xyz',np.fromstring(e.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return t

def triangles(path):
    data=Path(path).read_bytes()
    if len(data)>=84:
        n=int.from_bytes(data[80:84],'little')
        if 84+50*n==len(data):
            dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attr','<u2')])
            return np.frombuffer(data,dtype=dtype,count=n,offset=84)['v'].astype(float)
    vertices=[list(map(float,l.split()[1:])) for l in data.decode().splitlines() if l.strip().startswith('vertex ')]
    return np.array(vertices).reshape(-1,3,3)

class BodyModel:
    def __init__(self,urdf,tolerance=.012):
        if not 0<tolerance<=.015:raise ValueError('自体过滤容差必须在0～15毫米')
        self.tolerance=tolerance;self.joints={};self.shapes={};self.grippers={}
        self.q=None;self.history=deque(maxlen=120);self.last=-1e9;self.producer=None;self.producer_rx=None;self.error='等待关节反馈'
        path=Path(urdf);self.model_hash=hashlib.sha256(path.read_bytes()).hexdigest();root=ET.parse(path).getroot()
        for j in root.findall('joint'):
            self.joints[j.find('child').get('link')]=dict(name=j.get('name'),kind=j.get('type'),
                parent=j.find('parent').get('link'),origin=origin(j.find('origin')),
                axis=np.fromstring(j.find('axis').get('xyz','1 0 0') if j.find('axis') is not None else '1 0 0',sep=' '))
        rng=np.random.default_rng(345)
        for link in root.findall('link'):
            name=link.get('name')
            # The rigid wrist adaptor is known; DM moving fingers are not calibrated.
            unknown='_Gripper' in name and not name.endswith('Wrist_Lower_to_Gripper')
            for c in link.findall('collision'):
                mesh=c.find('geometry/mesh')
                if mesh is None:raise ValueError('不支持的碰撞几何：'+name)
                filename=mesh.get('filename')
                if filename.startswith('package://'):raise ValueError('模型需要可解析的本机网格路径')
                tri=triangles(path.parent/filename)
                tri*=np.fromstring(mesh.get('scale','1 1 1'),sep=' ')
                vertices=transform(tri.reshape(-1,3),origin(c.find('origin'))).reshape(-1,3,3)
                if unknown:
                    # Sum of joint-origin lengths + maximum mesh radius bounds all
                    # finger configurations, without inventing a motor-angle mapping.
                    current=name;reach=float(np.max(np.linalg.norm(vertices.reshape(-1,3),axis=1)))
                    while current in self.joints and not current.endswith('Wrist_Lower_to_Gripper'):
                        j=self.joints[current];reach+=np.linalg.norm(j['origin'][:3,3]);current=j['parent']
                    if not current.endswith('Wrist_Lower_to_Gripper'):raise ValueError('夹爪链不完整')
                    self.grippers[current]=max(self.grippers.get(current,0),reach+.03)
                    continue
                # Dense samples on actual triangle surfaces, not an enclosing box
                # or convex hull: open spaces beside/between arms are preserved.
                areas=np.linalg.norm(np.cross(vertices[:,1]-vertices[:,0],vertices[:,2]-vertices[:,0]),axis=1)/2
                if not np.isfinite(areas).all() or areas.sum()<=0:raise ValueError('模型网格无效')
                count=min(500000,max(1000,int(areas.sum()/0.0025**2)))
                chosen=vertices[rng.choice(len(vertices),count,p=areas/areas.sum())]
                u=np.sqrt(rng.random((count,1)));v=rng.random((count,1))
                surface=(1-u)*chosen[:,0]+u*(1-v)*chosen[:,1]+u*v*chosen[:,2]
                verts=vertices.reshape(-1,3)
                self.shapes[name]=(cKDTree(surface),verts.min(axis=0),verts.max(axis=0))
        if len(self.shapes)<15 or len(self.grippers)!=2:raise ValueError('S3机身模型不完整')
        self.transforms={};self.radius=.48;self.top=1.85;self.filtered=0
        self.profile=None;self.profile_trees={};self.gripper_q={}
        self.radii=np.zeros(26);self.profile_error='夹爪自体模板尚未标定'
        self.timed_states=deque(maxlen=300)
        self.primitives=np.empty((0,7));self.primitive_names=[]

    def feedback(self,data,now=None,source_time=None):
        now=time.monotonic() if now is None else now
        try:
            timed_stamp=time.time() if source_time is None else float(source_time)
            if not math.isfinite(timed_stamp):raise ValueError('关节发送时间无效')
            if source_time is not None and not -.02<=time.time()-timed_stamp<=.1:
                raise ValueError('关节发送时间过期或时钟不一致')
            if source_time is not None and self.timed_states and timed_stamp<=self.timed_states[-1][0]:
                raise ValueError('关节发送时间未推进')
            q={};speed=[]
            stamp=float(data['timestamp'])
            if not math.isfinite(stamp):raise ValueError('关节时间无效')
            if self.producer is not None:
                delta=stamp-self.producer
                if delta<=0:raise ValueError('关节反馈时间未推进')
                # SDK timestamp has its own clock offset; validate progression
                # against receipt time, not absolute wall-clock age.
                if abs(delta-(now-self.producer_rx))>.2:raise ValueError('关节时间发生跳变')
            for group,names in GROUPS.items():
                g=data[group];values=g['position'];lost=g['communication_lost'];vel=g['speed']
                if len(values)!=len(names) or len(lost)!=len(names) or len(vel)!=len(names):raise ValueError('关节反馈不完整')
                if any(lost):raise ValueError('机械臂/腰腿关节通信中断')
                for name,value in zip(names,values):
                    value=float(value)
                    if not math.isfinite(value) or abs(value)>360:raise ValueError('关节角度无效')
                    q[name]=value
                speed.extend(vel)
            gripper_q={}
            for side in ('left','right'):
                g=data[side+'_gripper_state']
                if len(g['position'])!=1 or len(g['communication_lost'])!=1 or any(g['communication_lost']):raise ValueError('夹爪通信异常')
                value=float(g['position'][0])
                if not math.isfinite(value):raise ValueError('夹爪反馈无效')
                gripper_q[side]=value
            if not np.isfinite(speed).all():raise ValueError('关节速度无效')
            self.producer=stamp;self.producer_rx=now;self.last=now;self.q=q
            self.gripper_q=gripper_q
            self.timed_states.append((timed_stamp,q.copy()));self.source_timeline=source_time is not None
            self.history.append((now,q));self.error='' if max(abs(float(v)) for v in speed)<3. else '请保持双臂及腰腿静止'
        except (KeyError,TypeError,ValueError) as e:
            self.error=str(e);self.last=-1e9;self.history.clear();self.timed_states.clear()
            # Resynchronise once, but require a fresh stationary window afterwards.
            self.producer=None
        return not self.error

    def health(self,now=None):
        now=time.monotonic() if now is None else now
        if self.error:return False,self.error
        if now-self.last>.2:return False,'关节反馈过期'
        recent=[(t,q) for t,q in self.history if now-t<.7]
        if not recent or now-recent[0][0]<.45:return False,'等待双臂及腰腿停稳'
        vals=np.array([[q[n] for n in GROUPS['leg_waist_joint_state']+GROUPS['left_arm_joint_state']+GROUPS['right_arm_joint_state']+GROUPS['neck_joint_state']] for _,q in recent])
        if np.max(np.ptp(vals,axis=0))>.5:return False,'双臂或腰腿姿态正在变化'
        return True,'双臂模型有效'

    def pose(self,link,q,cache):
        if link in cache:return cache[link]
        if link=='Link_Zero_Point':return np.eye(4)
        j=self.joints[link];t=self.pose(j['parent'],q,cache)@j['origin']
        if j['kind']!='fixed':
            if j['name'] not in q:raise ValueError('缺少关节：'+j['name'])
            axis=j['axis']/np.linalg.norm(j['axis']);m=np.eye(4)
            m[:3,:3]=Rotation.from_rotvec(axis*math.radians(q[j['name']])).as_matrix();t=t@m
        cache[link]=t;return t

    def at_scan(self,stamp):
        """Interpolate bounded receipt-clock samples. The vendor JSON stamp has
        an unverified absolute offset, so stationary posture remains mandatory.
        This is not a claim of hardware/PTP or per-point deskew synchronisation.
        """
        states=list(self.timed_states)
        if not states or stamp<states[0][0]-.03 or stamp>states[-1][0]+.03:raise ValueError('扫描时刻缺少匹配的关节反馈')
        for (a,qa),(b,qb) in zip(states,states[1:]):
            if a<=stamp<=b:
                if b-a>.06:raise ValueError('关节时间轴有缺口')
                t=(stamp-a)/max(1e-9,b-a)
                return {n:qa[n]+(qb[n]-qa[n])*t for n in qa}
        return (states[0] if stamp<states[0][0] else states[-1])[1].copy()

    def load_profile(self,path,calibration_hash):
        self.profile=None;self.profile_trees={}
        try:
            with np.load(path,allow_pickle=False) as f:
                if str(f['model_hash'])!=self.model_hash or str(f['calibration_hash'])!=calibration_hash:raise ValueError('模型或雷达外参已变化')
                names=f['joint_names'].tolist();values=f['joint_values'].tolist()
                self.profile=dict(q=dict(zip(names,values)),gripper=dict(zip(('left','right'),f['gripper_values'].tolist())))
                for side in ('Left','Right'):
                    points=f[side]
                    if points.ndim!=2 or points.shape[1]!=3 or not 20<=len(points)<=30000 or not np.isfinite(points).all():raise ValueError('夹爪模板点云无效')
                    self.profile_trees['Link_'+side+'_Wrist_Lower_to_Gripper']=cKDTree(points)
            self.profile_error=''
        except (OSError,ValueError,KeyError) as e:
            self.profile=None;self.profile_trees={};self.profile_error='夹爪模板不可用：'+str(e)

    def profile_health(self):
        if self.profile is None:return False,self.profile_error
        if self.q is None:return False,'等待关节反馈'
        if set(self.profile['q'])!=set(self.q):return False,'模板关节集合不一致'
        changed=[(n,abs(self.q[n]-v)) for n,v in self.profile['q'].items() if abs(self.q[n]-v)>.75]
        if changed:
            name,delta=max(changed,key=lambda item:item[1])
            return False,'自体模板姿态不匹配：%s 偏差 %.1f°；请恢复标定姿态或重新采集模板'%(name,delta)
        if any(abs(self.gripper_q.get(n,float('inf'))-v)>3 for n,v in self.profile['gripper'].items()):return False,'夹爪开口已改变，请重新标定自体模板'
        return True,'前伸空手姿态模板有效'


class MappingSelfFilter:
    """Stationary-arm, timestamp-checked surface filter before FAST-LIO.

    The chassis may drive. Arms/waist/gripper must retain the verified empty
    calibration posture: receipt timestamps do not justify moving-arm deskew.
    A failed check drops the entire scan, never silently bypasses filtering.
    """
    def __init__(self,urdf,profile,calibration):
        self.lock=threading.RLock()
        self.model=BodyModel(urdf)
        self.model.load_profile(profile,hashlib.sha256(Path(calibration).read_bytes()).hexdigest())
        if self.model.profile is None:raise ValueError(self.model.profile_error)
        self.cached_q=None;self.parts=[];self.gripper_parts=[];self.shadow_tree=None
        self.last_removed=np.empty((0,3));self.last_body=np.empty((0,3));self.last_mask=np.zeros(0,dtype=bool)
        self.stats=dict(mesh=0,gripper=0,shadow=0,filter_ms=0.)

    def feedback(self,data):
        with self.lock:return self.model.feedback(data)

    def _part(self,name,tree,low,high,cache,tolerance):
        t=cache[name]
        corners=np.array([[x,y,z] for x in (low[0],high[0]) for y in (low[1],high[1]) for z in (low[2],high[2])])
        bounds=transform(corners,t)
        return (tree,inverse(t),bounds.min(axis=0)-tolerance,bounds.max(axis=0)+tolerance,tolerance)

    def _update(self,q,sensor_origin):
        # Recompute for every actual sampled change; no stale fixed base mask.
        if q==self.cached_q:return
        cache={'Link_Zero_Point':np.eye(4)}
        # pose() receives the sampled q, not the latest callback state.
        for name in self.model.shapes:self.model.pose(name,q,cache)
        for name in self.model.profile_trees:self.model.pose(name,q,cache)
        self.parts=[self._part(name,tree,lo,hi,cache,.012) for name,(tree,lo,hi) in self.model.shapes.items()]
        self.gripper_parts=[self._part(name,tree,tree.data.min(axis=0),tree.data.max(axis=0),cache,.020)
                            for name,tree in self.model.profile_trees.items()]
        surface=np.concatenate([transform(tree.data,cache[name]) for name,tree in self.model.profile_trees.items()])
        vectors=surface-np.asarray(sensor_origin);ranges=np.linalg.norm(vectors,axis=1)
        self.shadow_vectors=vectors[ranges>.05]
        self.shadow_tree=cKDTree(self.shadow_vectors/np.linalg.norm(self.shadow_vectors,axis=1)[:,None])
        self.shadow_chord=2*math.sin(.5*math.asin(min(1.,.006/np.linalg.norm(self.shadow_vectors,axis=1).min())))*1.001
        self.cached_q=q.copy()

    @staticmethod
    def _surface(points,mask,parts):
        count=0
        if not parts:return count
        # Exact link tests remain unchanged; this broad phase only excludes
        # points outside the union's enclosing bounds from expensive work.
        bounds_low=np.min([p[2] for p in parts],axis=0);bounds_high=np.max([p[3] for p in parts],axis=0)
        candidates=np.flatnonzero((~mask)&np.all(points>=bounds_low,axis=1)&np.all(points<=bounds_high,axis=1))
        subset=points[candidates];removed=np.zeros(len(candidates),dtype=bool)
        for tree,t,low,high,tolerance in parts:
            ids=np.flatnonzero((~removed)&np.all(subset>=low,axis=1)&np.all(subset<=high,axis=1))
            if not len(ids):continue
            distance,_=tree.query(transform(subset[ids],t),distance_upper_bound=tolerance,workers=1)
            chosen=ids[np.isfinite(distance)];removed[chosen]=True;count+=len(chosen)
        mask[candidates[removed]]=True
        return count

    def mask(self,body,start,end,sensor_origin):
        begin=time.perf_counter()
        with self.lock:
            ok,why=self.model.health()
            if not ok:raise ValueError(why)
            ok,why=self.model.profile_health()
            if not ok:raise ValueError(why)
            qa=self.model.at_scan(start);qb=self.model.at_scan(end)
        if max(abs(qa[n]-qb[n]) for n in qa)>.15:
            raise ValueError('扫描期间双臂或腰腿变化，暂停送入建图')
        for q in (qa,qb):
            if any(abs(q[n]-self.model.profile['q'][n])>.75 for n in q):
                raise ValueError('扫描姿态与空手模板不匹配')
        q={n:(qa[n]+qb[n])/2 for n in qa}
        self._update(q,sensor_origin)
        points=np.asarray(body)
        if points.ndim!=2 or points.shape[1]!=3 or not np.isfinite(points).all():raise ValueError('自体过滤输入点云无效')
        mask=np.zeros(len(points),dtype=bool)
        mesh=self._surface(points,mask,self.parts)
        gripper=self._surface(points,mask,self.gripper_parts)
        vectors=points-np.asarray(sensor_origin);ranges=np.linalg.norm(vectors,axis=1)
        ids=np.flatnonzero((~mask)&(ranges>.1));shadow=0
        if len(ids) and len(self.shadow_vectors)>=3:
            rays=vectors[ids]/ranges[ids,None]
            _,idx=self.shadow_tree.query(rays,k=3,distance_upper_bound=self.shadow_chord,workers=1)
            possible=(idx<self.shadow_tree.n).all(axis=1)
            ids=ids[possible];rays=rays[possible];idx=idx[possible]
            ahead=np.einsum('nkj,nj->nk',self.shadow_vectors[idx],rays)
            perp=np.linalg.norm(self.shadow_vectors[idx]-ahead[:,:,None]*rays[:,None,:],axis=2)
            hidden=((perp<.006)&(ahead>.05)&(ahead<ranges[ids,None]-.02)).sum(axis=1)>=3
            mask[ids[hidden]]=True;shadow=int(hidden.sum())
        self.last_body=points;self.last_mask=mask;self.last_removed=points[mask]
        self.stats=dict(mesh=mesh,gripper=gripper,shadow=shadow,filter_ms=(time.perf_counter()-begin)*1000)
        return mask
