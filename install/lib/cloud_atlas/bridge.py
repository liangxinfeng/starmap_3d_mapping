#!/usr/bin/python3
"""Read the 352 Airy channels in the manufacturer's SHM; no socket or device control."""
import array, json, math, time, struct, sys, signal
from collections import deque
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as sensor
from std_msgs.msg import String
from sensor_msgs.msg import Imu, PointCloud2, PointField
from autolife_robot_sdk.shm.transport_rs import Reader
from autolife_robot_sdk.shm._transport_types import WouldBlockError

LAYOUT=np.dtype(dict(names=['x','y','z','intensity','ring','timestamp'],
    formats=['<f4']*4+['<u2','<f8'], offsets=[0,4,8,12,16,20],itemsize=28))
FIELDS=[PointField(name=k,offset=LAYOUT.fields[k][1],datatype=t,count=1)
        for k,t in zip(LAYOUT.names,[7,7,7,7,4,8])]
def stamp(m,ns):
    m.header.stamp.sec,m.header.stamp.nanosec=divmod(int(ns),10**9)

def open_reader(name):
    deadline=time.monotonic()+2.
    while True:
        try:return Reader.open('/alshm_'+name)
        except WouldBlockError:
            if time.monotonic()>=deadline:raise
            time.sleep(.012)

class Channel:
    def __init__(self,imu):
        name='imu_lidar_3d_mid' if imu else 'lidar_3d_mid'
        self.r=open_reader(name)
        self.ident=None
        d=json.loads(self.r.descriptor)
        if d['schema_major']!=2 or d['coordinate_frame']['name']!=name or d['schema_name']!=('autolife.imu' if imu else 'autolife.lidar'):
            raise ValueError('传感器通道版本不匹配')
        fields={f['field_id']:(f['name'],f['unit'],f['scalar_type'],f['shape']) for f in d['fields'] if f['sensor_id']==0}
        expected={2:('acceleration','m/s^2',10,[3]),3:('angular_velocity','deg/s',10,[3])} if imu else {
            2:('xyz','m',9,[3]),3:('intensity','unknown',5,[]),4:('ring','1',5,[]),5:('host_point_epoch_s','s',10,[])}
        if not all(fields.get(k)==v for k,v in expected.items()):raise ValueError('传感器单位或字段异常')
        self.imu=imu
    def read(self):
        try:res=self.r.read(mode='sequential' if self.imu and self.ident else 'latest',timeout=0)
        except WouldBlockError:return None
        f=res.frame
        if f is None:return None
        key=(f.source_id,f.generation,f.stream_epoch)
        if self.ident and key!=self.ident:raise RuntimeError('传感器已重启，请重新建图')
        if f.meta.clock_suspect or f.meta.discontinuity:
            if not self.ident:return None
            raise ValueError('传感器时钟异常')
        self.ident=key
        return f

def parse_imu(f,offset):
    b={a.field_id:a for a in f.blocks if a.sensor_id==0}
    if f.meta.sample_count!=1 or any(b[i].byte_length!=24 or not f.payload[b[i|32768].offset] for i in (2,3)):
        raise ValueError('IMU 数据无效')
    ns=int(f.meta.capture_monotonic_ns)+offset
    a=struct.unpack_from('<ddd',f.payload,b[2].offset)
    g=struct.unpack_from('<ddd',f.payload,b[3].offset)
    if not all(math.isfinite(v) for v in a+g) or max(map(abs,g))>2000:raise ValueError('IMU 读数异常')
    w=tuple(math.radians(v) for v in g)
    m=Imu()
    stamp(m,ns)
    m.header.frame_id='cloud_atlas_airy_imu'
    m.orientation_covariance[0]=-1.
    m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=w
    m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=a
    return m,ns,a,w

def parse_scan(f):
    b={a.field_id:a for a in f.blocks if a.sensor_id==0}
    n=f.meta.sample_count
    if not 500<=n<=150000:raise ValueError('点数异常')
    ok=np.ones(n,bool)
    data=[]
    for fid,fmt,dim in [(2,'<f4',3),(3,'<u4',1),(4,'<u4',1),(5,'<f8',1)]:
        field=b[fid];mark=b[fid|32768]
        if field.byte_length!=n*dim*np.dtype(fmt).itemsize or mark.byte_length!=n:raise ValueError('点云布局变化')
        ok &= np.frombuffer(f.payload,'u1',n,mark.offset)==1
        data.append(np.frombuffer(f.payload,fmt,n*dim,field.offset))
    xyz,intensity,ring,t=data
    xyz=xyz.reshape(n,3)
    ok &= (ring<96)&(intensity<=255)&np.isfinite(t)&np.isfinite(xyz).all(axis=1)
    # Mount measured in chassis frame: +25 deg pitch; reject near-body returns.
    x,y,z=xyz.T
    bx=.906308*x+.422618*z+.2617
    bz=-.422618*x+.906308*z+.1735
    r2=x*x+y*y+z*z
    ok &= (r2>.30**2)&(r2<40**2)&~(((bx+.08)**2+y*y<.72**2)&(bz>.18)&(bz<2.05))
    idx=np.flatnonzero(ok)
    if len(idx)<500:raise ValueError('有效点不足')
    idx=idx[np.argsort(t[idx],kind='stable')]
    start,end=t[idx[0]],t[idx[-1]]
    if not .055<=end-start<=.155 or not -.05<time.time()-end<.45:raise ValueError('点云时钟异常')
    wire=np.zeros(len(idx),dtype=LAYOUT)
    for k,v in zip(LAYOUT.names,[x,y,z,intensity,ring,t]):wire[k]=v[idx]
    m=PointCloud2()
    stamp(m,round(start*1e9))
    m.header.frame_id='cloud_atlas_airy';m.height=1;m.width=len(idx)
    m.point_step=28;m.row_step=m.width*28;m.is_dense=True;m.fields=FIELDS
    m.data=array.array('B',wire.tobytes())
    return m,start,end

def run():
    rclpy.init()
    node=rclpy.create_node('cloud_atlas_airy_reader')
    lidar,imu=Channel(False),Channel(True)
    ip=node.create_publisher(Imu,'/cloud_atlas_airy/imu',sensor)
    lp=node.create_publisher(PointCloud2,'/cloud_atlas_airy/points',sensor)
    sp=node.create_publisher(String,'/cloud_atlas_airy/status',5)
    start=last=time.monotonic();offset=time.time_ns()-time.monotonic_ns()
    nimu=nscan=points=0;prev=0;scanend=0;quiet=deque(maxlen=450)
    delay=0;gaps=0;good=0;ok=False;recent=0
    try:
        while rclpy.ok():
            for _ in range(32):
                f=imu.read()
                if f is None:break
                m,ns,a,w=parse_imu(f,offset)
                if ns<=prev or abs(time.time_ns()-ns)>300000000:raise RuntimeError('IMU 时钟中断')
                if prev and ns-prev>50000000:raise RuntimeError('IMU 采样中断')
                if prev and ns-prev>9000000:gaps+=1
                prev=ns;nimu+=1;ip.publish(m)
                if math.hypot(*w)<.03 and 9.2<math.hypot(*a)<10.4:quiet.append((ns,a))
                else:quiet.clear()
            f=lidar.read() if prev else None
            if f:
                cloud,begin,end=parse_scan(f)
                if end<=scanend or abs(end-prev/1e9)>.20:raise RuntimeError('雷达与惯导时间不匹配')
                scanend=end;points=cloud.width;nscan+=1;delay=(time.time()-end)*1e3
                lp.publish(cloud)
            now=time.monotonic()
            if not scanend and now-start>8:
                raise RuntimeError('未收到时间戳有效的雷达与惯导数据')
            if scanend and now-start>2 and (time.time()-scanend>.75 or time.time()-prev/1e9>.3):
                raise RuntimeError('传感器数据中断')
            if now-last>=.5:
                dt=now-last
                ok=len(quiet)>300 and quiet[-1][0]-quiet[0][0]>1.6e9 and np.std([v for _,v in quiet],axis=0).max()<.13
                info=dict(imu=round(nimu/dt,1),hz=round(nscan/dt,1),pts=points,delay=round(delay,1),gaps=gaps,still=bool(ok),end=scanend)
                sp.publish(String(data=json.dumps(info)))
                last=now;nscan=nimu=0
            time.sleep(.001)
    finally:
        imu.r.close();lidar.r.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':
    try:run()
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass

