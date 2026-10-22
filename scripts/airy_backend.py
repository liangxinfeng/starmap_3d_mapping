#!/usr/bin/python3
"""ROS2 adapter. Heavy registration runs in one worker, never in the Qt UI."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import json,time,threading,queue,uuid,fcntl
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import PoseStamped,TransformStamped
from std_msgs.msg import String,Header
from tf2_ros import TransformBroadcaster
from starmap_3d_mapping.srv import BackendCommand
from airy_slam_engine import SlamEngine
from airy_slam_math import inverse,level_frame
from ament_index_python.packages import get_package_share_directory

def stamp_seconds(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def matrix_from_pose(p):
    t=np.eye(4);q=p.orientation
    t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();t[:3,3]=[p.position.x,p.position.y,p.position.z];return t
def fill_pose(p,t):
    p.position.x,p.position.y,p.position.z=map(float,t[:3,3]);q=Rotation.from_matrix(t[:3,:3]).as_quat()
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,q)

class Backend(Node):
    def __init__(self):
        super().__init__('airy_graph_backend')
        self.declare_parameter('output_dir',str(Path.home()/'.cache/airy_fast_lio_mapping'/uuid.uuid4().hex))
        self.declare_parameter('save_dir',str(Path.home()/'ros2_ws/maps/airy_3d'))
        self.declare_parameter('localization_algorithm','context_localization')
        self.declare_parameter('mode','mapping');self.declare_parameter('map_path','');self.declare_parameter('loop_enabled',True)
        self.lock=(Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))/'airy_backend345.lock').open('w');fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        share=Path(get_package_share_directory('starmap_3d_mapping'))
        calibration=json.loads((share/'config/factory_calibration_345.json').read_text())
        self.engine=SlamEngine(self.get_parameter('output_dir').value,calibration,self.get_parameter('localization_algorithm').value,save_directory=self.get_parameter('save_dir').value)
        self.engine.loop_enabled=self.get_parameter('loop_enabled').value
        mode=self.get_parameter('mode').value
        if mode=='localization':self.engine.load(self.get_parameter('map_path').value)
        elif mode!='mapping':raise ValueError('mode must be mapping or localization')
        self.status_pub=self.create_publisher(String,'/airy_fast_lio/backend_status',1)
        self.map_pub=self.create_publisher(PointCloud2,'/airy_fast_lio/optimized_map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pose_pub=self.create_publisher(PoseStamped,'/airy_fast_lio/global_pose',1)
        self.path_pub=self.create_publisher(RosPath,'/airy_fast_lio/optimized_path',1)
        self.tf=TransformBroadcaster(self)
        self.odoms={};self.clouds={};self.last_input=0.;self.latest=None;self.latest_lock=threading.Lock()
        self.commands=queue.Queue(maxsize=4);self.closing=threading.Event();self.state_lock=threading.Lock()
        self.snapshot=dict(self.engine.status);self.busy='';self.job_result={};self.last_raw=None;self.last_level=None
        self.create_subscription(Odometry,'/airy_fast_lio/Odometry',self.odom,10)
        self.create_subscription(PointCloud2,'/airy_fast_lio/cloud_registered_body',self.cloud,2)
        self.create_service(BackendCommand,'/airy_fast_lio/backend_command',self.command)
        self.create_timer(.25,self.report)
        self.worker=threading.Thread(target=self.run,name='airy-map-worker',daemon=True);self.worker.start()

    def odom(self,m):
        if m.header.frame_id!='airy_map' or m.child_frame_id!='airy_imu':return
        key=round(stamp_seconds(m)*1e6);self.odoms[key]=m
        while len(self.odoms)>20:self.odoms.pop(next(iter(self.odoms)))
        self.pair(key)
    def cloud(self,m):
        if m.header.frame_id!='airy_imu':return
        key=round(stamp_seconds(m)*1e6);self.clouds[key]=m
        while len(self.clouds)>3:self.clouds.pop(next(iter(self.clouds)))
        self.pair(key)
    def pair(self,key):
        if key not in self.odoms or key not in self.clouds:return
        cloud=self.clouds.pop(key);odom=self.odoms.pop(key);stamp=stamp_seconds(cloud)
        if stamp-self.last_input<.2 or not -.05<time.time()-stamp<.8:return
        self.last_input=stamp
        with self.latest_lock:self.latest=(stamp,odom,cloud)
    def command(self,req,res):
        try:
            if req.command not in ('save','load','relocalize','seed','loop'):raise ValueError('未知操作')
            payload=json.loads(req.payload or '{}')
            if not isinstance(payload,dict):raise ValueError('参数必须为对象')
            job=uuid.uuid4().hex[:10];self.commands.put_nowait((job,req.command,payload))
            res.accepted=True;res.job_id=job;res.message='操作已排队，完成结果见状态'
        except Exception as e:res.accepted=False;res.message=str(e)
        return res
    def operate(self,command,payload):
        if command=='save':return self.engine.save()
        if command=='load':self.engine.load(payload['path']);return '地图已加载，开始搜索位置'
        if command=='relocalize':
            if self.engine.mode!='localization':raise ValueError('请先使用已有地图定位模式')
            self.engine.clear_localization();return '已清除旧匹配，重新搜索位置'
        if command=='seed':
            if self.last_raw is None:raise ValueError('等待实时雷达里程计')
            self.engine.manual_seed(payload['x'],payload['y'],payload['z'],payload['yaw'],self.last_raw);return '初值已设置，几何验证通过后才显示定位成功'
        if command=='loop':self.engine.loop_enabled=bool(payload['enabled']);return '回环已开启' if self.engine.loop_enabled else '回环已关闭'
    def report(self):
        with self.state_lock:d=dict(self.snapshot,busy=self.busy,last_job=self.job_result)
        if d.get('locked') and time.time()-d.get('stamp',0)>1.5:d.update(locked=False,state='定位输出已过期，等待新匹配')
        d['input_age']=max(0.,time.time()-self.last_input) if self.last_input else None
        self.status_pub.publish(String(data=json.dumps(d,ensure_ascii=False,allow_nan=False)))
    def publish_map(self):
        cloud=self.engine.cloud();header=Header();header.frame_id='airy_global';header.stamp=self.get_clock().now().to_msg()
        self.map_pub.publish(point_cloud2.create_cloud_xyz32(header,cloud))
        path=RosPath();path.header=header
        for t in self.engine.poses:
            p=PoseStamped();p.header=header;fill_pose(p.pose,t);path.poses.append(p)
        self.path_pub.publish(path)
    def publish_pose(self,stamp,imu):
        e=self.engine
        if e.mode=='mapping' and e.frames:
            correction=e.poses[-1]@inverse(e.frames[-1]['raw']);global_imu=correction@imu
        elif e.status.get('locked') and time.time()-e.last_stamp<1.5:
            correction=e.correction;global_imu=e.last_pose
        else:return
        p=PoseStamped();p.header.frame_id='airy_global';ns=round(stamp*1e9);p.header.stamp.sec=ns//10**9;p.header.stamp.nanosec=ns%10**9
        fill_pose(p.pose,global_imu);self.pose_pub.publish(p)
        t=TransformStamped();t.header=p.header;t.child_frame_id='airy_map'
        t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,correction[:3,3])
        q=Rotation.from_matrix(correction[:3,:3]).as_quat();t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,q)
        self.tf.sendTransform(t)
    def run(self):
        revision=-1;published=0.
        while not self.closing.is_set():
            try:
                try:job,command,payload=self.commands.get_nowait()
                except queue.Empty:job=None
                if job:
                    self.busy='最终去噪并保存' if command=='save' else command
                    try:message=self.operate(command,payload);self.job_result=dict(id=job,success=True,message=message)
                    except Exception as e:self.job_result=dict(id=job,success=False,message=str(e))
                    self.busy=''
                with self.latest_lock:sample=self.latest;self.latest=None
                if sample:
                    stamp,odom,cloud=sample
                    if time.time()-stamp<1.:
                        a=point_cloud2.read_points(cloud,field_names=('x','y','z'),skip_nans=True)
                        points=np.column_stack([a['x'],a['y'],a['z']]);imu=matrix_from_pose(odom.pose.pose)
                        self.last_raw,_,self.last_level=level_frame(imu,points[:1])
                        self.busy='匹配/优化';self.engine.sample(stamp,imu,points);self.busy=''
                        if time.time()-stamp<1.5:self.publish_pose(stamp,imu)
                if self.engine.revision!=revision and time.monotonic()-published>2.:
                    self.publish_map();revision=self.engine.revision;published=time.monotonic()
                with self.state_lock:self.snapshot=dict(self.engine.status)
            except Exception as e:
                self.busy='';self.engine.status.update(locked=False,state='后端异常：'+str(e));self.engine.clear_localization() if self.engine.mode=='localization' else None
                with self.state_lock:self.snapshot=dict(self.engine.status,state='后端异常：'+str(e))
                self.get_logger().error(str(e))
            self.closing.wait(.02)
    def close(self):self.closing.set();self.worker.join(timeout=8);self.destroy_node()

def main():
    rclpy.init();node=None
    try:node=Backend();rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if node:node.close()
        rclpy.try_shutdown()
if __name__=='__main__':main()
