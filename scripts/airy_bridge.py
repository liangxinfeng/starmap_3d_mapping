#!/usr/bin/python3
"""Read existing manufacturer SHM without taking over the driver's UDP socket."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import json,time,math,fcntl
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2,PointField,Imu
from std_msgs.msg import String
from airy_data import prepare_cloud,WIRE_DTYPE
from airy_volume_filter import VolumeSelfFilter
from airy_dynamic_volume import DynamicVolumeFilter
from airy_fixed_sector import FixedSectorFilter
from airy_scan_queue import TimedScanQueue
from sensor_msgs_py import point_cloud2
from ament_index_python.packages import get_package_share_directory

class AiryBridge(Node):
    def __init__(self):
        super().__init__('airy_bridge')
        self.lock=(Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))/'airy_mapping_345.lock').open('w')
        try:fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError('AIRY三维建图已经在运行')
        self.declare_parameter('sdk_root','/home/ubuntu/miniconda3/envs/robot_env/lib/python3.12/site-packages')
        self.declare_parameter('self_profile',str(Path.home()/'.config/airy_fast_lio_mapping/empty_gripper_profile.npz'))
        self.declare_parameter('diagnostic_only',False)
        self.declare_parameter('dynamic_self_filter',False)
        self.declare_parameter('fixed_sector_filter',True)
        self.fixed_sector=bool(self.get_parameter('fixed_sector_filter').value)
        self.dynamic_self_filter=bool(self.get_parameter('dynamic_self_filter').value) and not self.fixed_sector
        self.diagnostic_only=bool(self.get_parameter('diagnostic_only').value)
        root=Path(self.get_parameter('sdk_root').value)
        import sys
        sys.path.append(str(root))
        from autolife_robot_sdk.utils import SHM3DLidarFrameConsumer
        cfg=json.loads((root/'autolife_robot_sdk/descriptions/autolife_s1/configs/robot_v3_1.json').read_text())['robot_v3_1']
        self.consumer=SHM3DLidarFrameConsumer(cfg['mod_lidar_']['mod_lidar_3d_mid']['settings']['shm'],name='airy_fast_lio')
        geom=json.loads((root/'autolife_robot_gv/configs/robot_v3_1.json').read_text())['STATIC_TFS']['mod_lidar_3d_mid']
        r,p,y=map(float,[geom['roll'],geom['pitch'],geom['yaw']])
        cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
        self.rotation=np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
        self.translation=np.array([geom['x'],geom['y'],geom['z']])
        if not np.allclose([*self.translation,r,p,y],[.2634,0.,.2,0.,.436332,0.],atol=1e-5):
            raise RuntimeError('AIRY外参与345自体标定不一致，禁止使用旧模板')
        calibration=Path(get_package_share_directory('starmap_3d_mapping'))/'config/factory_calibration_345.json'
        urdf=root/'autolife_robot_sdk/descriptions/autolife_s1/urdfs/robot_v3_1.urdf'
        self.self_filter=FixedSectorFilter(calibration.parent/'fixed_sector_345.json') if self.fixed_sector else (DynamicVolumeFilter if self.dynamic_self_filter else VolumeSelfFilter)(urdf,self.get_parameter('self_profile').value,calibration)
        self.feedback_group=MutuallyExclusiveCallbackGroup()
        if not self.fixed_sector:self.create_subscription(String,'/topic_arm_whole_body_and_gripper_current_joints_status_0_345',self.joints,qos_profile_sensor_data,callback_group=self.feedback_group)
        # Diagnostics cannot publish into a mapping stream.
        self.pub=self.create_publisher(PointCloud2,'filtered_diagnostic' if self.diagnostic_only else 'points',qos_profile_sensor_data)
        self.preview=self.create_publisher(PointCloud2,'self_filter_preview',qos_profile_sensor_data)
        self.status=self.create_publisher(String,'sensor_status',10)
        self.create_subscription(Imu,'/topic_gv_imu_mid_3d_lidar_0_345',self.imu,qos_profile_sensor_data,callback_group=self.feedback_group)
        self.last_frame=0.;self.last_imu=0.;self.imu_stamp=0.;self.started=time.monotonic()
        self.imu_count=0;self.cloud_count=0;self.last_report=time.monotonic();self.last_good=0.
        self.detail='等待原始点云与内置IMU';self.points=0;self.masked=0;self.duration=0.;self.latency=0.
        self.blocked=0;self.last_preview=0.;self.filter_ok=False
        self.scan_queue=TimedScanQueue()
        self.create_timer(.005,self.poll);self.create_timer(1.,self.report)

    def joints(self,m,info):
        try:self.self_filter.feedback(json.loads(m.data),source_time=float(info['source_timestamp'])/1e9)
        except (ValueError,TypeError,KeyError):
            with self.self_filter.lock:
                self.self_filter.model.error='关节反馈格式错误';self.self_filter.model.last=-1e9

    def imu(self,m):
        values=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z,m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z]
        if m.header.frame_id!='mid_imu_link' or not np.isfinite(values).all():raise RuntimeError('AIRY IMU frame/数值异常')
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if self.imu_stamp and stamp<=self.imu_stamp:raise RuntimeError('IMU时间倒退，需重新开始')
        self.imu_stamp=stamp;self.last_imu=time.monotonic();self.imu_count+=1

    def poll(self):
        f=self.consumer.get_latest_frame(copy_data=True)
        if not self.last_imu:return
        if time.monotonic()-self.last_imu>.5:raise RuntimeError('内置IMU已中断')
        imu_at_receipt=self.imu_stamp
        if self.dynamic_self_filter:
            if f and f['timestamp']!=self.last_frame:
                if self.last_frame and f['timestamp']<self.last_frame:raise RuntimeError('点云时间倒退，需重新开始')
                self.last_frame=f['timestamp'];times=f['points']['timestamp']
                self.scan_queue.push(f,float(np.nanmax(times)),imu_at_receipt)
            with self.self_filter.lock:
                history=self.self_filter.model.timed_states
                latest=history[-1][0] if history else None
            ready=self.scan_queue.pop_ready(latest,time.time())
            if ready is None:return
            f,imu_at_receipt=ready
        else:
            if not f or f['timestamp']==self.last_frame:return
            if self.last_frame and f['timestamp']<self.last_frame:raise RuntimeError('点云时间倒退，需重新开始')
            self.last_frame=f['timestamp']
        try:
            callback=dict(timed_self_filter=self.self_filter.timed_mask) if self.dynamic_self_filter else dict(self_filter=lambda a,start,end:self.self_filter.mask(a,start,end,self.translation))
            wire,start,end,masked=prepare_cloud(f['points'],time.time(),self.rotation,self.translation,**callback)
        except ValueError as e:
            self.filter_ok=False;self.blocked+=1;self.detail='自体过滤未就绪，整帧未送入建图：'+str(e)
            return
        if abs(end-imu_at_receipt)>.25:raise RuntimeError('雷达与IMU时间差超过250ms')
        if time.time()-end>.5:
            self.filter_ok=False;self.blocked+=1;self.detail='自体过滤计算超时，整帧未送入建图';return
        m=PointCloud2();stamp_ns=round(start*1e9);m.header.stamp.sec=stamp_ns//1000000000;m.header.stamp.nanosec=stamp_ns%1000000000
        m.header.frame_id='airy_lidar';m.height=1;m.width=len(wire);m.point_step=28;m.row_step=28*len(wire);m.is_dense=True
        m.fields=[PointField(name=n,offset=WIRE_DTYPE.fields[n][1],datatype=t,count=1) for n,t in zip(WIRE_DTYPE.names,[7,7,7,7,4,8])]
        m.data=wire.tobytes();self.pub.publish(m)
        self.filter_ok=True
        if self.preview.get_subscription_count() and time.monotonic()-self.last_preview>.4:
            # Base-frame inspection only, separate from the global saved map.
            body=self.self_filter.last_body;mask=self.self_filter.last_mask
            chunks=[]
            for label,ids in [(0,np.flatnonzero((~mask)&(np.linalg.norm(body[:,:2],axis=1)<3.))),
                              (1,np.flatnonzero(mask))]:
                ids=ids[::max(1,math.ceil(len(ids)/5000))]
                if len(ids):chunks.append(np.column_stack([body[ids],np.full(len(ids),label)]))
            if chunks:
                header=type(m.header)();header.stamp=m.header.stamp;header.frame_id='airy_self_base'
                fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(('x','y','z','removed'))]
                self.preview.publish(point_cloud2.create_cloud(header,fields,np.concatenate(chunks).astype(np.float32)))
            self.last_preview=time.monotonic()
        self.cloud_count+=1;self.points=len(wire);self.masked=masked;self.duration=end-start;self.latency=time.time()-end;self.last_good=time.monotonic()
        self.detail='固定扇形裁剪有效 · 不依赖关节或夹爪模板' if self.fixed_sector else ('动态连杆裁剪有效 · 扫描内轮廓变化 %.1f mm' if self.dynamic_self_filter else '分部位体积裁剪有效 · 保持空手固定姿态 · 实际姿态偏移 %.1f mm')%self.self_filter.stats['posture_shift_mm']

    def report(self):
        now=time.monotonic();dt=now-self.last_report
        healthy=self.filter_ok and now-self.last_good<.5 and now-self.last_imu<.5
        detail=self.detail
        if self.filter_ok and not healthy:detail='传感器数据中断，暂停建图输入'
        payload=dict(healthy=healthy,detail=detail,cloud_hz=self.cloud_count/dt,imu_hz=self.imu_count/dt,points=self.points,masked=self.masked,scan_ms=self.duration*1000,delay_ms=self.latency*1000,
            self_filter_ok=self.filter_ok,last_valid_scan_age=now-self.last_good,queue_dropped=self.scan_queue.dropped,blocked_scans=self.blocked,self_filter_model_hash='' if self.fixed_sector else self.self_filter.model.model_hash,
            self_filter_source_time='base_fixed_sector' if self.fixed_sector else ('dds_source' if self.dynamic_self_filter else 'fixed_posture'),**self.self_filter.stats)
        self.status.publish(String(data=json.dumps(payload,ensure_ascii=False)))
        self.last_report=now;self.cloud_count=0;self.imu_count=0
        # One rejected frame never reaches FAST-LIO, but should not tear down
        # the entire session. Persistent loss does end it; stale input is never
        # replayed when feedback returns.
        if now-self.started>10 and now-self.last_good>2.:raise RuntimeError(payload['detail'])

def main():
    rclpy.init();node=None;executor=None
    try:
        node=AiryBridge();executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node);executor.spin()
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if executor:executor.shutdown()
        if node is not None:node.consumer.close();node.destroy_node()
        rclpy.try_shutdown()
if __name__=='__main__':main()
