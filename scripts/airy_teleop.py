#!/usr/bin/python3
"""Separate process watchdog: UI stalls cannot keep refreshing motion."""
import os,json,time,fcntl
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from control_center_chassis_guard.chassis_control_lease import ChassisControlLease
from airy_drive import MotionGate,valid_chassis_odom

class Teleop(Node):
    def __init__(self):
        super().__init__('airy_keyboard_watchdog')
        self.declare_parameter('session','');self.declare_parameter('parent_pid',0)
        session=self.get_parameter('session').value
        if not session:raise RuntimeError('UI session required')
        self.parent=self.get_parameter('parent_pid').value
        self.lock=(Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))/'airy_keyboard345.lock').open('w')
        fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        domain=os.environ.get('ROS_DOMAIN_ID','0')
        topic=f'/topic_gv_target_cmd_vel_{domain}_345'
        self.pub=self.create_publisher(Twist,topic,QoSProfile(depth=1))
        self.status=self.create_publisher(String,'/airy_fast_lio/drive_status',1)
        lease=ChassisControlLease(domain_id=domain,robot_id='345',logger=self.get_logger())
        self.gate=MotionGate(lease,self.publish_velocity,session,time.monotonic)
        self.create_subscription(String,'/airy_fast_lio/drive_intent',self.intent,QoSProfile(depth=1))
        self.create_subscription(Odometry,'/topic_gv_wheel_odom_0_345',self.odom,qos_profile_sensor_data)
        self.create_timer(1.0/self.gate.ramp.update_hz,self.tick);self.create_timer(.2,self.report)
        self.get_logger().info('键盘平滑参数（复用控制中心）: '+json.dumps(self.gate.ramp.config.as_dict()))
    def publish_velocity(self,values):
        if not self.context.ok():return
        m=Twist();m.linear.x,m.linear.y,m.angular.z=values;self.pub.publish(m)
    def intent(self,m):
        try:d=json.loads(m.data)
        except ValueError:return
        if isinstance(d,dict):self.gate.receive(d)
    def odom(self,m):
        # Manual driving depends on chassis feedback, not LiDAR mapping.
        if valid_chassis_odom(m,time.time()):self.gate.last_odom=time.monotonic()
    def tick(self):
        if self.parent:
            try:os.kill(self.parent,0)
            except ProcessLookupError:self.gate.close();rclpy.try_shutdown();return
        self.gate.tick()
    def report(self):
        now=time.monotonic();g=self.gate
        # Acknowledgement requires receipt of a disabled intent AND fresh odometry.
        ready=not g.enabled and not g.blocked and 0<=now-g.last_input<.3 and 0<=now-g.last_odom<.6
        self.status.publish(String(data=json.dumps(dict(session=g.session,seq=g.seq,stamp=now,ready=ready,blocked=g.blocked,reason=g.reason,held=g.lease.held))))
    def close(self):self.gate.close();self.destroy_node()
def main():
    rclpy.init();node=None
    try:node=Teleop();rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if node:node.close()
        rclpy.try_shutdown()
if __name__=='__main__':main()
