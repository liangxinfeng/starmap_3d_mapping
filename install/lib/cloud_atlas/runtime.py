"""Process supervision and read-only RViz-style visualization feed."""
import os, sys, json, subprocess, signal, time, threading, datetime, math, re, struct
from typing import NamedTuple
from pathlib import Path
import numpy as np
import denoise
import dynamic_map
from atlas_fusion.archive import link_new
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry,Path as RosPath
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Trigger

ROOT=Path(os.environ['LIO_HOME'])
APP=Path(os.environ['ATLAS_PACKAGE'])
INST=APP/'overlay'
LIB=APP/'install/lib/cloud_atlas'
CONF=Path(os.environ['ATLAS_CONFIG'])
LOGDIR=Path(os.environ['ATLAS_LOGS'])
STATEDIR=Path(os.environ['ATLAS_STATE'])
ICON=APP/'install/share/cloud_atlas/assets/cloud_atlas.svg'
RPGO=INST/'rpgo'
EMPTY=np.empty((0,3),np.float32)
FORWARD=np.array([-.00179254,-.90393478,-.42766657],np.float32)
PREVIEW_R=np.array([[.90631,0,-.42262],[0,1,0],[.42262,0,.90631]],np.float32)
class Scan(NamedTuple):
    cloud:np.ndarray
    pos:np.ndarray
    axis:np.ndarray
    stamp:int
    received:float
    original:object=None
BLANK=Scan(EMPTY,np.zeros(3,np.float32),np.array([1.,0,0],np.float32),0,0.)
def stamp(m):return m.header.stamp.sec*1000000000 + m.header.stamp.nanosec
def rotation(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    return np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],
                     [2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],
                     [2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]],np.float32)
def vec(p):return np.array([p.x,p.y,p.z],np.float32)
def extract(m,limit):
    n=m.width*m.height
    if not n:return EMPTY
    offsets={f.name:f.offset for f in m.fields}
    a=np.ndarray((n,3),np.float32,m.data,offset=offsets['x'],strides=(m.point_step,4))
    a=a[::max(1,math.ceil(n/limit))]
    a=np.ascontiguousarray(a)
    if np.isfinite(a).all():return a
    return a[np.isfinite(a).all(axis=1)]
def pcd_count(file):
    try:
        with file.open('rb') as f:
            head=f.read(512).split(b'DATA binary\n')[0]
            n=int(re.search(rb'POINTS\s+(\d+)',head)[1])
            return n if file.stat().st_size==len(head)+12+16*n else 0
    except Exception:return 0
def launch(args,log):
    # Ask Linux to signal this child if the UI is killed, even on an RDP disconnect.
    wrapper='import ctypes,os,signal,sys; ctypes.CDLL(None).prctl(1,signal.SIGINT,0,0,0); os.execv(sys.argv[1],sys.argv[1:])'
    with log.open('ab') as f:
        return subprocess.Popen([sys.executable,'-c',wrapper,*map(str,args)],stdin=subprocess.DEVNULL,
            stdout=f,stderr=subprocess.STDOUT,start_new_session=True,cwd=log.parent)
def end_process(p):
    if p and p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:p.wait(timeout=90)
        except subprocess.TimeoutExpired:
            p.terminate()
            try:p.wait(timeout=12)
            except subprocess.TimeoutExpired:p.kill();p.wait()
    return p.returncode if p else 0

class Feed:
    def __init__(self):
        self.status={};self.last=0;self.error='';self.quit=False
        self.live=EMPTY;self.active=False;self.reader=None;self.jobs=[];self.view=None
        self.refiner=None
        self.notify=lambda:None
        self.preview_scan=BLANK
        self.preview_filter=denoise.Live()
        self.map_lock=threading.Lock()
        import yaml
        calib=yaml.safe_load((CONF/'airy.yaml').read_text())['/**']['ros__parameters']['lio.extrinsic.lidar_imu']
        self.sensor_offset=np.asarray(calib[:3],np.float32)
        if self.sensor_offset.shape!=(3,) or not np.isfinite(self.sensor_offset).all():
            raise ValueError('无效的雷达安装位置')
        self.visibility=dynamic_map.Worker(self.deliver_visibility)
        self.map_worker=denoise.MapWorker(self.deliver_map)
        self.reset()
        rclpy.init(args=[])
        self.node=rclpy.create_node('cloud_atlas_display')
        self.client=self.node.create_client(Trigger,'/lio_slam/save_optimized_map')
        sub=self.node.create_subscription
        # Drop superseded display frames only. SLAM and archive subscriptions are unchanged.
        latest=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        sub(String,'/cloud_atlas_airy/status',self.sensor_status,1)
        sub(PointCloud2,'/cloud_atlas_airy/points',self.preview,latest)
        sub(PointCloud2,'/lio/cloud_world_dense',self.frame,latest)
        sub(PointCloud2,'/lio_slam/map',self.map,1)
        sub(PointCloud2,'/lio_slam/map_raw',self.unfiltered_map,1)
        sub(RosPath,'/lio_slam/path',self.path,1)
        sub(Odometry,'/lio/odom',self.pose,QoSProfile(depth=3,reliability=ReliabilityPolicy.BEST_EFFORT))
        sub(TFMessage,'/tf',self.transforms,latest)
        self.worker=threading.Thread(target=self.spin,daemon=True)
        self.worker.start()
        self.open_reader()
    def open_reader(self):
        self.opened=time.monotonic()
        self.reader=launch([sys.executable,'-u',LIB/'bridge.py'],LOGDIR/'airy.log')
    def reset(self):
        with self.map_lock:
            self.epoch=object();self.raw_opt=EMPTY;self.map_stats=None;self.saved_stats=None
            self.dynamic_target=EMPTY;self.dynamic_snapshot=None;self.revision=object()
        self.live_filter=denoise.Live();self.filter_error=False
        self.scan=BLANK;self.grid_input=None;self.poses={};self.clouds={}
        self.opt=self.world=self.trail=EMPTY;self.nmap=0;self.odom=0;self.frames=0
        self.tf=(np.eye(3,dtype=np.float32),np.zeros(3,np.float32))
        self.visibility_tf=self.tf
        self.vehicle=(np.zeros(3,np.float32),np.array([1,0,0],np.float32))
        self.pose_time=0;self.start_time=0;self.dist=0;self.bounds=[]
    def spin(self):
        try:
            while not self.quit and rclpy.ok():rclpy.spin_once(self.node,timeout_sec=.1)
        except Exception as e:
            if not self.quit:self.error=str(e)
    def sensor_status(self,m):self.status=json.loads(m.data);self.last=time.monotonic()
    def process(self,points,ns,preview=False):
        try:
            cleaned,info=(self.preview_filter if preview else self.live_filter).apply(points,ns)
            return cleaned
        except Exception as error:
            if not self.filter_error:print('SCAN FILTER fallback',repr(error),flush=True)
            self.filter_error=True
            return points
    def preview(self,m):
        if self.active:return
        p=extract(m,72000)
        if not len(p):return
        # bridge.py orders points by host_point_epoch_s and stores it at byte 20.
        ns=round(struct.unpack_from('<d',m.data,(m.width-1)*m.point_step+20)[0]*1e9)
        self.live=p@PREVIEW_R
        self.preview_scan=Scan(self.process(self.live,ns,True),BLANK.pos,BLANK.axis,ns,time.monotonic(),self.live)
        self.notify()
    def frame(self,m):
        if self.active:
            ns=stamp(m)
            if ns<=self.scan.stamp:return
            self.clouds[ns]=m
            self.pair(ns)
    def pair(self,ns):
        # SuperLIO uses the identical state timestamp for dense points and odometry.
        # Both callbacks run on one ROS executor. Publish one immutable reference to Qt.
        for q in (self.poses,self.clouds):
            while len(q)>4:q.pop(next(iter(q)))
        if ns not in self.clouds or ns not in self.poses or ns<=self.scan.stamp:return
        m=self.clouds.pop(ns);pos,axis,rot=self.poses.pop(ns)
        xyz=extract(m,72000)
        # Send the original world frame before the display's map transform.
        w=self.refiner
        if w is not None:
            T=np.eye(4);T[:3,3]=pos;T[:3,:3]=rot
            try:w.offer(ns,T,m)
            except Exception as e:
                w.fault=True
                print('FUSION input failed',repr(e),flush=True)
        if not len(xyz):return
        R,t=self.tf
        p=R@pos+t;forward=R@axis
        self.world=np.ascontiguousarray(xyz@R.T+t)
        self.vehicle=(p,forward)
        self.scan=Scan(self.process(self.world,ns),p,forward,ns,time.monotonic(),self.world)
        self.grid_input=(self.scan,pos,axis,R,t)
        # Bind the full-resolution, unfiltered paired observation and actual
        # optical centre to this exact map transform, off the ROS callback.
        self.visibility.offer((self.epoch,self.revision),self.dynamic_target,self.world,
                              p+R@(rot@self.sensor_offset),ns)
        self.notify()
    def map(self,m):
        if self.active:
            # Evaluate geometry before limiting the number of points for display.
            # A decimated view must not turn genuine neighbours into isolated points.
            gen=(self.epoch,self.revision)
            points=extract(m,max(1,m.width*m.height))
            if len(points):
                self.nmap=m.width*m.height
                self.map_worker.submit((gen,points,tuple(self.live_filter.frames)))
    def unfiltered_map(self,m):
        if not self.active:return
        gen=self.epoch
        original=extract(m,210000)
        with self.map_lock:
            if not self.active or self.epoch is not gen or not len(original):return
            self.raw_opt=original
        self.notify()
    def deliver_map(self,gen,filtered,raw,stats):
        with self.map_lock:
            if gen!=(self.epoch,self.revision) or not self.active:return
            self.dynamic_target=filtered;self.map_stats=stats
            # Pair refreshed geometry with its own visibility before swapping
            # in a new map. Do not flash retired points on every keyframe.
            if self.dynamic_snapshot is None or not len(filtered):
                self.opt=filtered;self.dynamic_snapshot=None
            if not len(self.raw_opt):self.raw_opt=raw
            if stats is None:self.filter_error=True
        self.notify()
    def deliver_visibility(self,gen,snap):
        with self.map_lock:
            if (not self.active or gen!=(self.epoch,self.revision)
                or snap.cloud is not self.dynamic_target):return
            self.dynamic_snapshot=snap;self.opt=snap.cloud
        self.notify()
    def path(self,m):
        if self.active:
            p=np.array([vec(a.pose.position) for a in m.poses],dtype=np.float32).reshape(-1,3)
            self.trail=p;self.frames=len(p)
            self.dist=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
            self.notify()
    def transforms(self,m):
        if self.active:
            for t in m.transforms:
                if t.header.frame_id=='map' and t.child_frame_id=='world':
                    self.tf=(rotation(t.transform.rotation),vec(t.transform.translation))
                    if dynamic_map.shifted(self.visibility_tf,self.tf):
                        with self.map_lock:
                            self.visibility_tf=self.tf
                            self.dynamic_snapshot=None;self.dynamic_target=EMPTY;self.revision=object()
    def pose(self,m):
        if not self.active:return
        ns=stamp(m)
        if ns<=self.scan.stamp:return
        p=vec(m.pose.pose.position)
        rot=rotation(m.pose.pose.orientation);axis=rot@FORWARD
        if not (np.isfinite(p).all() and np.isfinite(axis).all()):self.error='位姿数值异常';return
        self.pose_time=time.monotonic();self.odom+=1
        self.poses[ns]=(p,axis,rot)
        if len(self.bounds)<1200:self.bounds.append(self.tf[0]@p+self.tf[1])
        self.pair(ns)
    def begin(self):
        if self.jobs:raise RuntimeError('正在结束上一任务')
        self.folder=ROOT/'maps'/datetime.datetime.now().strftime('cloud_atlas_%Y%m%d_%H%M%S_%f')
        self.folder.mkdir()
        self.native=self.folder/'original'
        self.native.mkdir(mode=0o700)
        self.file=self.native/'map.pcd'
        self.reset()
        try:
            from atlas_fusion.worker import FilterWorker
            self.refiner=FilterWorker(self.native,CONF/'airy.yaml')
            self.refiner.start()
        except Exception as e:
            print('FUSION start failed',repr(e),flush=True)
            if self.refiner:self.refiner.close()
            self.refiner=None
        self.active=True;self.start_time=time.monotonic()
        args=[RPGO/'lib/rpgo/rpgo_backend_node','--ros-args']
        for path in [RPGO/'share/rpgo/config/backend/indoor.yaml',RPGO/'share/rpgo/config/registration/indoor.yaml',CONF/'backend.yaml']:
            args+=['--params-file',path]
        args+=['-p','save_map_path:='+str(self.file),'-p','session_dir:='+str(self.native/'session'),'-p','save_map_on_shutdown:=true']
        self.jobs.append(launch(args,LOGDIR/(self.folder.name+'_rpgo.log')))
        self.jobs.append(launch([INST/'super_lio_slam/lib/super_lio_slam/super_lio_node','--ros-args',
                                 '--params-file',CONF/'airy.yaml'],LOGDIR/(self.folder.name+'_superlio.log')))
    def finish(self):
        w=self.refiner
        try:
            codes=[end_process(p) for p in reversed(self.jobs)]
            self.jobs.clear()
            with self.map_lock:
                self.active=False;self.epoch=object()
            self.refiner=None
            if w:w.seal()
            if not any(codes) and pcd_count(self.file):
                try:self.save_final(w)
                except Exception as e:print('SAVE failed, native files retained',repr(e),flush=True)
            return codes
        finally:
            self.refiner=None
            if w:w.close()
    def save_final(self,w):
        static=self.native/'map_static.pcd'
        if not pcd_count(static) or static.stat().st_mtime_ns<self.file.stat().st_mtime_ns:
            raise RuntimeError('本次静态地图未生成，原始地图完整保留')
        native=self.native/'map_clean.pcd'
        info,clean,_=denoise.export(static,dest=native)
        raw=denoise.sample(denoise.read_pcd(self.file)[1])
        info.update(original=pcd_count(self.file))
        target=self.folder/'map_clean.pcd'
        extra={}
        try:
            if w is None:raise RuntimeError('no worker')
            from atlas_fusion.archive import publish
            extra.update(w.status())
            arc=w.finalize(extra)
            if not pcd_count(arc/'map_clean.pcd'):raise ValueError('invalid result')
            refined=denoise.sample(denoise.read_pcd(arc/'map_clean.pcd')[1])
            extra['verified']=publish(arc,self.native)
            clean=refined
            self.file=target
            info.update(kept=pcd_count(target),archived=True)
        except Exception as e:
            extra['fallback']=repr(e)[-240:]
            if not target.exists():link_new(native,target)
        info['fusion']=extra
        print('CLOUD_ATLAS_SAVE',extra,flush=True)
        self.opt=clean;self.raw_opt=raw;self.map_stats=info;self.saved_stats=info
    def close(self):
        self.notify=lambda:None
        if self.jobs:self.finish()
        self.quit=True
        self.worker.join(2)
        self.map_worker.close()
        self.visibility.close()
        end_process(self.reader)
        self.node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
