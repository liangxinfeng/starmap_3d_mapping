from device import HW
#!/usr/bin/python3
"""352 local keyboard watchdog. Private socket from the GUI, leased direct chassis output."""
import json,math,os,signal,socket,sys,time
from pathlib import Path
from collections import deque
import redis
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR, QoSProfile
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool,String,UInt8
from action_msgs.msg import GoalStatusArray,GoalStatus
from rclpy.action import ActionClient
from nav2_msgs.action import UndockRobot
from rclpy.qos import DurabilityPolicy,ReliabilityPolicy
from control_center_chassis_guard.velocity_ramp import VelocityRamp
from control_center_chassis_guard.chassis_control_lease import ChassisControlLease

ZERO=(0.,0.,0.)
MAX_LINEAR=.30
MAX_ANGULAR=.60
INPUT='/manual_cmd_vel'
OUTPUT=HW['output']
WHEELS=HW['wheels']
BATTERY=HW['battery']
GUARD='/control_center/motion_guard_status'
VR='/teleop_v6/status'
SUFFIX='0_'+HW['robot_id']
SAFETY='/control_v3_safety_'+SUFFIX
NAME='cloud_atlas_keyboard_guard'
# Calibrated native angular command scale for this installation. Checked at release.
YAW=.735
JOBS=('/gv_dock','/gv_undock','/navigate_to_pose','/navigate_through_poses',
      '/dock_robot','/undock_robot','/autolife/interaction/dock','/follow_path')
KEYS=(HW['nav_key'],HW['owner_key'])
# is_navigating is the vendor yield flag. The expiring owner token is the
# exclusive lease. Never acquire from an active, ambiguous or foreign state.
# Use one Redis server deadline for both keys. Two relative PTTL reads (or
# two separate PX writes) may fall either side of a millisecond boundary.
SET_PAIR="""local now=redis.call('TIME')
local deadline=tonumber(now[1])*1000+math.floor(tonumber(now[2])/1000)+tonumber(ARGV[2])
local at=string.format('%.0f',deadline)
redis.call('SET',KEYS[2],ARGV[1],'PXAT',at)
redis.call('SET',KEYS[1],'true','PXAT',at)
"""
CLAIM="""local nav=redis.call('GET',KEYS[1])
if redis.call('EXISTS',KEYS[2])~=0 then return -2 end
if nav and (nav~='false' or redis.call('PTTL',KEYS[1])~=-1) then return -4 end
"""+SET_PAIR+"""
if redis.call('GET',KEYS[1])~='true' or redis.call('GET',KEYS[2])~=ARGV[1] then return -5 end
return 1
"""
# Tokens MUST still exist, be ours, and carry a live short TTL. Plain true
# from another navigator, mismatched TTLs and missing markers fail closed.
CHECK_OWNER="""local who=redis.call('GET',KEYS[2])
if not who then return -1 end
if who~=ARGV[1] then return -2 end
local ttl=redis.call('PTTL',KEYS[2])
if ttl<=0 or ttl>tonumber(ARGV[2]) then return -3 end
local nav=redis.call('GET',KEYS[1])
local nt=redis.call('PEXPIRETIME',KEYS[1])
local idle=nav=='false' and nt==-1
if not idle then
    if nav=='true' and nt==-1 then return -4 end
    if nav~='true' or nt<=0 then return -5 end
    if nt~=redis.call('PEXPIRETIME',KEYS[2]) then return -7 end
end
"""
# A stop checks ownership but can never renew or reassert the yield flag.
STOP_CHECK=CHECK_OWNER+"return 1"
RELEASE=CHECK_OWNER+"""
if not idle then redis.call('SET',KEYS[1],'false') end
redis.call('DEL',KEYS[2])
return 1
"""
REFRESH=CHECK_OWNER+"""
if idle then
    if ARGV[3]=='brake' then return 3 end
    if ARGV[3]~='drive' then return -6 end
end
"""+SET_PAIR+"""
if idle then return 2 end
return 1
"""

class Ownership(ChassisControlLease):
    """Synchronous, bounded lease. Renew only from an interlocked drive tick."""
    ERRORS={-1:'底盘控制权已过期',-2:'其他控制端持有底盘',-3:'底盘租约时限异常',
            -4:'导航正在使用底盘',-5:'导航标志异常',-6:'导航标志频繁变化',-7:'底盘租约到期时间不一致'}
    def __init__(self,client):
        super().__init__(domain_id='0',robot_id=HW['robot_id'],redis_client=client,
                         lease_ttl_sec=.5,acquire_timeout_sec=0.)
        if (self._vendor_key,self._owner_key)!=KEYS:
            raise RuntimeError('底盘控制权标识不匹配')
        self.restores=0
        self.last_restore=-math.inf
        self.brake_only=False
    def available(self):
        mode,owner=self._client.mget(KEYS)
        return owner is None and mode in (None,b'false')
    def run_gate(self,script,*extra):
        return int(self._run_script(script,KEYS,(self._token,self._ttl_ms,*extra)))
    def acquire(self,timeout_sec=0.):
        # Acquire and verify in a single transaction. No retry or background renew.
        if self.held:return False
        result=self.run_gate(CLAIM)
        if result!=1:
            self._record_error(self.ERRORS.get(result,'底盘控制权申请失败'))
            return False
        with self._state_lock:
            self._held=True;self._last_error=None
        return True
    def can_stop(self):
        return self.held and self.run_gate(STOP_CHECK)==1
    def release(self):
        if not self.held:return True
        try:return self.run_gate(RELEASE)==1
        finally:
            with self._state_lock:self._held=False
    def permit(self,*,driving=True):
        self.brake_only=False
        if not self.held:return driving and self.acquire()
        mode='brake' if not driving else (
            'drive' if time.monotonic()-self.last_restore>=.60 else 'conflict')
        result=self.run_gate(REFRESH,mode)
        if result==1:return True
        if result==2:
            self.last_restore=time.monotonic();self.restores+=1
            if self.restores==1 or self.restores%30==0:
                print(time.strftime('%F %T'),'原厂空闲标志同步 · 归属未变',self.restores,flush=True)
            return True
        if result==3:
            self.brake_only=True;return False
        if result==-6:
            # Repeated writes outside the idle cadence: brake, do not compete.
            self._record_error(self.ERRORS[result])
        else:self._lose_lease(self.ERRORS.get(result,'底盘控制权核验失败'))
        return False

import threading
from navigation_velocity import NavigationVelocity,vector
from control_center_chassis_guard.chassis_readiness import ChassisReadiness

class Drive(NavigationVelocity):
    def __init__(self,owner,send,clock=time.monotonic):
        self.owner=owner;self.send=send;self.clock=clock
        self.ramp=self._velocity_ramp=VelocityRamp(clock=clock)
        self._velocity_lock=threading.Lock()
        self.chassis_readiness=ChassisReadiness(None,enabled=False)
        self.request=ZERO;self.measured=ZERO
        self.seq=0;self.stamp=0;self.armed=0;self.used=0
        self.command=ZERO;self.last_tick=clock();self.reason='等待底盘'
        self.measured_at=None
        self.no_response=None;self.limits=(.15,.25)
        self.coasting=False;self.brake_from=ZERO;self.release_sample=None;self.standby_fault=''
    def just_braked(self,now,speed):
        """Classify an already rejected start for the UI. Never grant a lease."""
        if self.release_sample is None:return False
        at,measured,command=self.release_sample
        if not 0<=now-at<=.45:return False
        v=math.hypot(*speed[:2]);w=abs(speed[2])
        if v>min(.16,math.hypot(*measured[:2])+.015) or w>min(.30,abs(measured[2])+.025):
            return False
        # The observed wheel motion must agree with the previous direction
        # both at the end of the ramp and now. Reject reversals and cross-drift.
        for prev in (command,measured):
            if v>.02 and speed[0]*prev[0]+speed[1]*prev[1]<=.8*v*math.hypot(*prev[:2]):return False
            if w>.04 and speed[2]*prev[2]<=0:return False
        return True
    def halt(self,why,*,coasting=False):
        active=bool(self.armed)
        self.coasting=bool(active and coasting)
        self.reason=why;self.armed=0
        self.stop_motion()
        if active:print(time.strftime('%F %T'),'控制已解除',why,'松键减速后' if self.coasting else '',flush=True)
    def stop_motion(self,*,brake=None):
        # A vendor idle hand-back or a neutral speed change interrupts the
        # normal ramp before the idle callback can record a controlled stop.
        # Preserve evidence for the UI only, never the lease or a direction.
        direction=self.brake_from if any(self.brake_from) else self.command
        self.brake_from=ZERO;self.release_sample=None
        self.command=self.request=ZERO
        self.ramp.reset();self.no_response=None
        if self.owner.held:
            confirmed=released=False
            try:
                if self.owner.can_stop():
                    self.send(ZERO)
                    confirmed=True
            except redis.RedisError:
                # Expiry releases the control-center token if the local store is lost.
                self.send(ZERO)
            finally:
                try:released=self.owner.release()
                except redis.RedisError:pass
            if brake is not None and self.armed and confirmed and released and any(direction):
                at,measured=brake
                if at is not None and 0<=self.clock()-at<.18 and all(map(math.isfinite,measured)):
                    self.release_sample=(at,measured,direction)
    def receive(self,data,ready):
        now=self.clock()
        if not isinstance(data,(tuple,list)) or len(data)!=6:
            self.halt('控制数据格式错误');return
        seq,at,arm,keys,linear,angular=data
        if any(type(x) not in (int,float) or not math.isfinite(x) for x in (at,linear,angular)):
            self.halt('控制数据无效');return
        if (type(seq)!=int or seq<=self.seq or type(arm)!=int or arm<0 or
            not .05<=linear<=MAX_LINEAR or not .10<=angular<=MAX_ANGULAR or
            not 0<=now-at<.18 or not isinstance(keys,str) or any(k not in 'WSADQE' for k in keys)):
            self.halt('输入已过期');return
        self.seq=seq;self.stamp=at
        if arm==0:
            if self.armed:self.halt('键盘已关闭')
            return
        if arm!=self.armed:
            if arm<=self.used:return
            self.used=arm
            if self.armed or keys or not ready:
                self.halt('底盘未就绪，请重试');return
            self.armed=arm;self.reason='已接通';self.coasting=False;self.standby_fault=''
        if self.limits!=(linear,angular) and not self.ramp.idle:
            if keys:
                self.halt('调速时请松开按键');return
            self.stop_motion(brake=(self.measured_at,self.measured))
        self.limits=linear,angular
        self.request=vector(keys,linear,angular)
    def tick(self,fault,measured):
        now=self.clock();delay=now-self.last_tick;self.last_tick=now
        if not self.armed:return
        if fault:return self.halt(fault)
        if delay>.18 or now-self.stamp>.22:return self.halt('控制心跳中断')
        if self.ramp.idle and not self.owner.held and not any(self.request):
            if math.hypot(*measured[:2])<=.008 and abs(measured[2])<=.008:
                self.release_sample=None
            return
        if not self.owner.held and (math.hypot(*measured[:2])>.045 or abs(measured[2])>.08):
            coasting=self.just_braked(now,measured)
            age=None if self.release_sample is None else round(now-self.release_sample[0],3)
            print(time.strftime('%F %T'),'轮速未归零','距制动秒',age,'线速',round(math.hypot(*measured[:2]),3),
                  '角速',round(abs(measured[2]),3),'制动匹配',coasting,flush=True)
            return self.halt('底盘仍在移动',coasting=coasting)
        try:
            if not self.owner.permit(driving=any(self.request)):
                if self.owner.brake_only:
                    self.stop_motion(brake=(now,measured));return
                return self.halt(self.owner.last_error or '底盘控制权核验失败')
            if self.clock()-now>.07 or self.clock()-self.stamp>.22:return self.halt('控制响应超时')
            self.measured=measured;self.measured_at=now
            if any(self.request):
                self.release_sample=None;self.brake_from=ZERO
            elif any(self.ramp.target):
                self.brake_from=self.command
            if self.request!=self.ramp.target:
                self.set_velocity(*self.request)
            else:
                self.tick_velocity()
            if self.ramp.idle:
                if self.armed and not self.owner.held and any(self.brake_from):
                    self.release_sample=(now,measured,self.brake_from)
                    self.brake_from=ZERO
                self.ramp.reset();self.no_response=None
        except redis.RedisError:self.halt('控制权服务异常')

    def _publish_velocity_values(self,v):
        measured=self.measured;now=self.clock()
        # The shared ramp treats sub-epsilon residue as idle. Hand back a
        # literal zero, never a floating-point motion request at lease release.
        if self.ramp.idle:v=ZERO
        scale=max(1.,math.hypot(*v[:2])/self.limits[0])
        self.command=v[0]/scale,v[1]/scale,v[2]
        if max(map(abs,self.command))>.04 and max(map(abs,measured))<.008:
            if self.no_response is None:self.no_response=now
            if now-self.no_response>1.:return self.halt('未检测到轮速响应')
        else:self.no_response=None
        self.send(self.command)

def validate_binding():
    if (HW['robot_id']!='352' or HW['host']!=socket.gethostname() or
        os.environ.get('ROBOT_ID')!='352' or os.environ.get('ROS_DOMAIN_ID')!='0' or
        os.environ.get('CYCLONEDDS_URI')!=HW['dds'] or
        (OUTPUT,WHEELS,BATTERY)!=tuple('/topic_gv_'+k+'_'+SUFFIX for k in ('target_cmd_vel','wheel_odom','battery'))):
        raise RuntimeError('底盘接口与本机不匹配')
    cfg=json.loads(Path(HW['deployment']).read_text())
    if (cfg.get('robot_id')!=HW['robot_id'] or cfg.get('hardware_release') is not True or cfg.get('calibration_verified') is not True
        or not (cfg.get('filter_verified') is True or cfg.get('operator_filter_acceptance') is True)):
        raise RuntimeError('352 未开放底盘')

def lease():
    return Ownership(redis.Redis(host='127.0.0.1',port=6379,db=0,socket_timeout=.035,socket_connect_timeout=.035))

class Departure:
    """Only a fresh W can start an attempt. Never resume on a held key."""
    HOLD=.65
    RELEASE=.12
    def __init__(self,client):
        self.client=client
        self.phase='idle';self.since=0.;self.mode=0
        self.goal=self.handle=self.result=self.cancel_request=None
        self.reason='';self.uncertain=False
        self.keys='';self.neutral=None;self.cancel_at=0.;self.retry=False
    def log(self,event,*detail):
        print(time.strftime('%F %T'),'离桩',event,'阶段',self.phase,'方向键',self.keys or '无',*detail,flush=True)
    def busy(self):
        return self.phase in ('pending','moving','cancelling')
    def cancel(self,why,*,retry=False):
        if not self.busy():return
        if self.phase!='cancelling':
            self.reason=why;self.retry=retry;self.cancel_at=time.monotonic()
            self.phase='cancelling';self.log('请求取消',why)
        if self.handle is not None and self.cancel_request is None:
            try:self.cancel_request=self.handle.cancel_goal_async()
            except Exception:
                self.uncertain=True
                self.log('取消接口异常')
    def poll(self,now):
        if not self.busy():return
        try:
            if self.handle is None and self.goal.done():
                handle=self.goal.result()
                if not handle.accepted:
                    self.phase='failed';self.reason='原厂拒绝离桩';self.log(self.reason);return
                self.handle=handle
                self.result=handle.get_result_async()
                self.log('原厂已接受')
                if self.phase=='cancelling':self.cancel(self.reason)
                else:self.phase='moving'
            if self.result is not None and self.result.done():
                done=self.result.result()
                code=done.result.error_code
                self.log('原厂结果','状态',done.status,'成功',done.result.success,'错误码',code)
                if self.phase=='moving' and done.status==GoalStatus.STATUS_SUCCEEDED and done.result.success and code==0:
                    self.phase='settle';self.reason=''
                elif (self.phase=='cancelling' and done.status==GoalStatus.STATUS_CANCELED
                      and self.retry and code==0 and not self.uncertain):
                    # A cancel service acknowledgement alone cannot release the interlock.
                    self.phase='blocked';self.neutral=None;self.reason='离桩已取消'
                else:
                    self.phase='failed'
                    self.reason='离桩未完成 · 状态 %s / 码 %s'%(done.status,code)
                return
            if self.phase=='cancelling':
                if now-self.cancel_at>2. and not self.uncertain:
                    self.uncertain=True;self.log('未确认取消，请检查急停')
            elif now-self.since>14. or (self.handle is None and now-self.since>2.):
                self.cancel('离桩超时，请检查底盘')
        except Exception:
            self.uncertain=True;self.cancel('离桩状态异常')
    def input(self,arm,keys,now):
        if self.mode!=arm:
            if self.busy() or self.uncertain:return
            self.mode=arm;self.phase='idle';self.reason='';self.keys='';self.neutral=None
        prev=self.keys;self.keys=keys
        if keys:self.neutral=None
        elif self.neutral is None:self.neutral=now
        if self.phase in ('blocked','cancelling','settle','failed'):return
        if keys and keys!='W':
            self.log('方向冲突')
            if self.busy():self.cancel('方向键冲突',retry=True)
            else:self.phase='blocked';self.reason='方向键冲突'
        elif self.busy() and not keys:
            self.cancel('已松开 W',retry=True)
        elif self.phase=='idle' and keys=='W' and not prev:
            self.phase='hold';self.since=now;self.log('开始计时')
        elif self.phase=='hold' and not keys:
            self.phase='idle';self.log('计时中止')
    def released(self,now):
        return not self.keys and self.neutral is not None and now-self.neutral>=self.RELEASE
    def begin(self,now):
        self.since=now;self.phase='pending';self.reason='';self.retry=False
        self.result=self.handle=self.cancel_request=None
        goal=UndockRobot.Goal()
        goal.max_undocking_time=12.0
        try:
            self.goal=self.client.send_goal_async(goal)
            self.log('已请求原厂离桩')
        except Exception:
            self.uncertain=True;self.phase='failed';self.reason='离桩接口异常'
    def hint(self,now):
        if self.phase=='hold':
            return '按住 W 离桩 · %d%%'%max(0,min(99,int(100*(now-self.since)/self.HOLD)))
        if self.phase=='blocked':
            return self.reason+(' · 请松开方向键' if self.keys else ' · 等待停稳')
        return {'idle':'按住 W 离桩','pending':'已请求离桩，松键取消',
                'moving':'离桩中，松开 W 取消','settle':'离桩完成 · 松键等停稳',
                'failed':'离桩失败','cancelling':'正在取消 · 松键等回执'}[self.phase]

class Watch(Node):
    def __init__(self,conn,owner,*,observe=False):
        super().__init__(NAME if not observe else NAME+'_check',enable_rosout=False,start_parameter_services=False)
        self.sock=conn;self.observe=observe;self.pub=None
        if not observe:
            self.sock.setblocking(False)
            self.pub=self.create_publisher(Twist,OUTPUT,QoSProfile(depth=1))
        self.last_feedback=self.last_power=self.last_check=self.last_report=0.
        self.last_motion=time.monotonic();self.feedback_ns=0
        self.manual_until=self.nav_until=self.external_until=self.charge_until=0.
        self.operator_until=self.vr_until=0.
        self.safety_latch=False;self.vr_latch=False;self.safety_seen=0
        self.power_block=True;self.power_reason='等待电池状态'
        self.route=False;self.available=False;self.exit=False;self.error='正在检查底盘'
        self.speed=ZERO;self.active_jobs=set();self.own_gid=None;self.notice='';self.previous=''
        self.echoes=deque(maxlen=12)
        self.gate=Drive(owner,self.send)
        self.gate.chassis_readiness=ChassisReadiness(self,enabled=os.environ.get('ROS_DOMAIN_ID')=='0')
        self.dock=Departure(ActionClient(self,UndockRobot,'/gv_undock'))
        self.dock_ready=False;self.docked=False;self.dock_gids=set();self.dock_only=False
        self.charge_samples=0;self.last_arm=0;self.charge_started=0.
        self.create_subscription(Odometry,WHEELS,self.odom,SENSOR)
        self.create_subscription(BatteryState,BATTERY,self.battery,SENSOR)
        self.create_subscription(UInt8,SAFETY,self.safety,SENSOR)
        self.create_subscription(String,GUARD,self.guard,SENSOR)
        self.create_subscription(String,VR,self.vr,SENSOR)
        self.create_subscription(Bool,'/manual_cmd_vel_active',self.manual,SENSOR)
        self.create_subscription(Twist,INPUT,self.manual_cmd,SENSOR)
        self.create_subscription(Twist,'/nav_cmd_vel',self.nav,SENSOR)
        self.create_subscription(Twist,OUTPUT,self.target,SENSOR)
        action_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        def listen(topic):
            def callback(msg):self.action(topic,msg)
            self.create_subscription(GoalStatusArray,topic+'/_action/status',callback,action_qos)
        for topic in JOBS:listen(topic)
        self.periodic=None if observe else self.create_timer(.02,self.step)

    def send(self,v):
        if self.observe:raise RuntimeError('只读检查禁止输出')
        if v!=ZERO:
            if self.power_block or self.dock_only or self.dock.busy() or not self.gate.owner.held or not self.gate.armed or self.fault(time.monotonic()):
                self.gate.halt('底盘条件已变化');return
            if not all(map(math.isfinite,v)) or math.hypot(*v[:2])>MAX_LINEAR+1e-8 or abs(v[2])>MAX_ANGULAR:
                raise ValueError('速度越界')
        msg=Twist()
        msg.linear.x,msg.linear.y=v[:2];msg.angular.z=v[2]*YAW
        start=time.time_ns()
        self.pub.publish(msg)
        if v!=ZERO:
            self.echoes.append((start,time.time_ns(),(msg.linear.x,msg.linear.y,msg.angular.z)))
    def target(self,msg,info):
        # Ignore our own echo, never treat a different controller's nonzero as permission.
        if any((msg.linear.x,msg.linear.y,msg.angular.z)):
            gid=info.get('publisher_gid') if isinstance(info,dict) else getattr(info,'publisher_gid',None)
            if gid is not None:
                if bytes(gid)==self.own_gid:return
                if self.dock.busy() and bytes(gid) in self.dock_gids:return
            else:
                # Jazzy/Cyclone may expose only DDS source time. Match one echo
                # exactly inside its publish call, never an arbitrary grace period.
                stamp=info.get('source_timestamp',0) if isinstance(info,dict) else 0
                cmd=(msg.linear.x,msg.linear.y,msg.angular.z)
                for entry in self.echoes:
                    a,b,v=entry
                    if a<=stamp<=b and cmd==v:
                        self.echoes.remove(entry);return
                # During a confirmed native action our Twist path is locked out.
                if self.dock.busy() and self.dock_ready and self.dock_only:return
            self.external_until=time.monotonic()+2.
    def action(self,topic,msg):
        if any(x.status not in (4,5,6) for x in msg.status_list):
            self.active_jobs.add(topic)
        else:self.active_jobs.discard(topic)
    def safety(self,msg):
        self.safety_seen+=1
        # Never reset any safety system. An asserted event stops and disarms the keys.
        self.safety_latch=bool(msg.data)
        if self.safety_latch:
            self.dock.cancel('原厂安全信号，已请求取消离桩')
            self.operator_until=time.monotonic()+2.
            if self.gate.armed:self.gate.halt('原厂安全信号，已停车')
    def battery(self,m):
        now=time.monotonic()
        contact=bool(math.isfinite(m.current) and (
            (m.power_supply_status==BatteryState.POWER_SUPPLY_STATUS_CHARGING and m.current>=0.) or
            (m.power_supply_status==BatteryState.POWER_SUPPLY_STATUS_FULL and m.current>.3)))
        if not contact or now-self.last_power>2.8:self.charge_samples=0
        self.charge_samples=self.charge_samples+1 if contact else 0
        self.docked=self.charge_samples>=2
        self.last_power=now
        if m.power_supply_status in (BatteryState.POWER_SUPPLY_STATUS_CHARGING,BatteryState.POWER_SUPPLY_STATUS_FULL) or m.current>.3:
            self.charge_until=self.last_power+8.
            self.power_reason='充电或满充，禁止驾驶'
        elif not math.isfinite(m.current) or m.power_supply_status not in (BatteryState.POWER_SUPPLY_STATUS_DISCHARGING,BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING):
            self.power_reason='电池状态异常'
        else:self.power_reason=''
        self.power_block=bool(self.power_reason)
    def guard(self,m):
        self.operator_until=time.monotonic()+2.
    def vr(self,m):
        self.vr_until=time.monotonic()+2.
        try:d=json.loads(m.data)
        except (TypeError,ValueError):d={}
        self.vr_latch=not isinstance(d,dict) or d.get('emergency_stop_latched') is not False
    def manual_cmd(self,m):
        if any((m.linear.x,m.linear.y,m.angular.z)):self.manual_until=time.monotonic()+1.
    def odom(self,m):
        ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        t=m.twist.twist
        v=t.linear.x,t.linear.y,t.angular.z
        if (m.header.frame_id!='odom' or m.child_frame_id!='base_link' or ns<=self.feedback_ns
            or not -.05<(time.time_ns()-ns)/1e9<.20 or not all(math.isfinite(i) for i in v)):
            self.last_feedback=0;return
        self.feedback_ns=ns;self.speed=v;self.last_feedback=time.monotonic()
        if math.hypot(*v[:2])>.008 or abs(v[2])>.008:self.last_motion=self.last_feedback
    def manual(self,m):
        if m.data:self.manual_until=time.monotonic()+.6
    def nav(self,m):
        if any([m.linear.x,m.linear.y,m.angular.z]):self.nav_until=time.monotonic()+.65

    def graph(self):
        def pubs(topic):return self.get_publishers_info_by_topic(topic)
        def only(topic,name):
            entries=pubs(topic)
            return len(entries)==1 and entries[0].node_name==name
        outs=self.get_subscriptions_info_by_topic(OUTPUT)
        if sum(e.node_name=='base_drive_controller' for e in outs)!=1 or not only(WHEELS,'base_drive_controller'):
            return '底盘驱动或轮速源异常'
        if not only(BATTERY,'node_gv_sensor_service_'+SUFFIX):return '电池来源异常'
        if not pubs(SAFETY):return '等待原厂安全接口'
        if any(pubs(k) for k in (INPUT,GUARD,VR,'/manual_cmd_vel_active','/nav_cmd_vel')):
            return '遥操或导航在线，禁止同时驾驶'
        sources=pubs(OUTPUT)
        self.dock_gids={bytes(e.endpoint_gid) for e in sources if e.node_name=='gv_dock_'+SUFFIX}
        self.dock_ready=bool(len(self.dock_gids)==1 and only('/gv_undock/_action/status','gv_dock_'+SUFFIX)
                             and self.dock.client.server_is_ready())
        mine=[e for e in sources if e.node_name==NAME]
        if len(mine)!=int(not self.observe):return '驾驶端冲突或尚未就绪'
        self.own_gid=bytes(mine[0].endpoint_gid) if mine else None
        allowed={NAME,'node_arm_vr_control_service_'+SUFFIX,'gv_dock_'+SUFFIX}
        if any(e.node_name not in allowed for e in sources):return '其他底盘输出端在线'
        if not any(e.node_name=='node_arm_vr_control_service_'+SUFFIX for e in sources):
            return '等待原厂控制服务'
        if not self.observe and self.pub.get_subscription_count()<2:return '等待底盘订阅'
        return ''
    def check(self,now):
        if now-self.last_check<.10:return
        self.last_check=now
        self.error=self.graph()
        self.route=not self.error
        if not self.gate.owner.held:
            try:self.available=self.gate.owner.available()
            except redis.RedisError:self.available=False;self.error='控制权服务异常'
    def fault(self,now):
        if self.safety_latch or self.vr_latch:return '安全锁定，请检查急停'
        state,error=self.gate.chassis_readiness.description()
        if error:return state
        if now-self.last_power>2.8:return '等待电池状态'
        d=self.dock
        if d.uncertain:return '离桩状态异常，请检查急停'
        if d.busy() and not self.gate.armed:return '等待原厂离桩结果'
        if self.dock_only and not self.dock_ready:return '等待原厂离桩服务'
        if self.power_block:
            if not (self.docked and self.dock_ready):return self.power_reason
            if self.gate.armed and not self.dock_only:return '检测到充电，已解除'
        if not self.power_block and now<self.charge_until and not self.dock_only:return '等待充电保护解除'
        if now-self.last_feedback>.20:return '轮速反馈中断'
        other=self.active_jobs-({'/gv_undock'} if d.busy() or d.phase=='settle' else set())
        if other or now<self.nav_until:return '导航或回充任务进行中'
        if now<max(self.vr_until,self.manual_until,self.operator_until):return '其他控制端或安全保护'
        if now<self.external_until:return '其他底盘指令冲突'
        if self.error:return self.error
        if not self.route or now-self.last_check>.25:return '底盘状态过期'
        if not self.gate.owner.held and not d.busy():
            if not self.available:return '底盘控制权已占用'
            if not self.gate.armed and now-self.last_motion<2.:return '等待底盘停稳'
        return ''
    def receive(self,data,ok,now):
        g=self.gate;d=self.dock
        # Only a standby restart carries a seventh field, the retired arm.
        # It must be a neutral handshake, never motion or a dock request.
        if isinstance(data,list) and len(data)==7:
            retired=data[6];data=data[:6]
            if (type(retired)!=int or retired<=0 or type(data[2])!=int or data[2]<=retired
                    or data[3]!='' or g.armed):
                g.halt('待机握手无效');return
            valid=(retired==g.used and (g.coasting or g.reason=='键盘已关闭') and not g.standby_fault
                   and not (self.power_block or self.dock_only or d.busy() or d.uncertain))
            if not valid:
                # Reject and consume the new arm so a following key packet is inert.
                g.receive(data,False);return
        if not isinstance(data,list) or len(data)!=6:
            g.halt('控制输入异常');return
        if not g.armed and data[2]:
            if d.busy() or d.uncertain:ok=False
            if ok and not data[3]:self.dock_only=self.power_block
        if self.dock_only:
            keys=data[3]
            if not isinstance(keys,str) or len(keys)!=len(set(keys)) or any(k not in 'WSADQE' for k in keys):
                g.halt('控制输入异常');return
            # The raw drive path always receives a neutral input while docked.
            g.receive([*data[:3],'',*data[4:]],ok)
            if g.armed:d.input(g.armed,keys,now)
        else:g.receive(data,ok)
    def advance(self,now,fault):
        g=self.gate;d=self.dock
        if not self.dock_only and not d.busy():
            g.tick(fault,self.speed);return
        if g.armed:g.tick(fault,self.speed)
        if not g.armed or fault:
            d.cancel(fault or '已请求取消离桩')
        d.poll(now)
        if not g.armed:
            if not d.busy():
                self.dock_only=False
                if d.phase=='settle':d.phase='idle'
            return
        if d.uncertain:g.halt('离桩状态异常，请检查急停');return
        if d.phase=='failed':g.halt(d.reason);self.dock_only=False;return
        if d.phase in ('blocked','settle'):
            if d.phase=='blocked' and not self.power_block:
                g.halt('离桩中止，充电状态变化');self.dock_only=False;return
            if not d.released(now) or now-self.last_motion<2. or self.active_jobs or not self.available:return
            if d.phase=='blocked':
                if not self.docked or not self.dock_ready:return
                d.phase='idle';d.reason='';d.log('可重新按 W')
            elif not self.power_block and now>=self.charge_until:
                self.dock_only=False;d.phase='idle';g.reason='已接通'
                d.log('保护解除，可重新按键')
            return
        if d.phase in ('idle','hold'):
            if not self.docked or not self.available or now-self.last_motion<2. or not self.dock_ready or self.active_jobs:
                g.halt('离桩条件变化，请重新启用');self.dock_only=False;return
            if d.phase=='hold' and now-d.since>=d.HOLD:
                try:available=g.owner.available()
                except redis.RedisError:available=False
                if not available or self.graph() or not self.dock_ready or self.fault(time.monotonic()) or time.monotonic()-g.stamp>.18:
                    g.halt('底盘忙，取消离桩');self.dock_only=False;return
                d.begin(now)
    def step(self):
        now=time.monotonic()
        if now-self.last_feedback>.20:self.last_motion=now
        self.check(now)
        fault=self.fault(now)
        g=self.gate

        for i in range(32):
            try:data=self.sock.recv(1024)
            except BlockingIOError:break
            except ConnectionError:data=b''
            if not data:
                self.dock.cancel('控制窗口关闭')
                g.halt('控制窗口关闭');self.exit=True;return
            try:self.receive(json.loads(data),not fault,now)
            except (TypeError,ValueError,OverflowError):
                self.dock.cancel('控制输入异常')
                g.halt('控制输入异常');return
        self.advance(now,fault)
        # The safety loop is faster than UI status reports. Remember even
        # a one-cycle trip until a new, explicit arm, including in-flight keys.
        if not g.armed and g.used and (g.coasting or g.reason=='键盘已关闭') and not g.standby_fault:
            if fault and fault!='等待底盘停稳':g.standby_fault=fault
            elif self.power_block or self.dock_only:g.standby_fault='充电状态已变化'
        event=(g.reason,self.dock.phase,g.armed,g.standby_fault)
        if self.previous!=event or now-self.last_report>=.065:
            self.previous=event;self.last_report=now
            fault=self.fault(time.monotonic())
            state=dict(t=now,ready=not fault,reason=fault or g.reason,arm=g.armed,used=g.used,
                       dock=bool(self.dock_only or (self.docked and self.dock_ready)),
                       dock_hint=self.dock.hint(now) if self.dock_only else '按住 W 离桩',
                       dock_phase=self.dock.phase if self.dock_only else '',
                       speed=self.speed,cmd=g.command,held=g.owner.held,yaw_factor=YAW,
                       route=self.route,coasting=g.coasting,standby_fault=g.standby_fault,
                       stop_reason=g.reason if not g.armed and g.used else '')
            try:self.sock.send(json.dumps(state).encode())
            except BlockingIOError:
                self.dock.cancel('界面未响应')
                g.halt('界面未响应')
            except ConnectionError:g.halt('控制窗口关闭');self.exit=True
    def close(self):
        try:
            if self.periodic:self.periodic.cancel()
            self.gate.halt('控制已关闭')
            self.dock.cancel('界面已关闭')
            until=time.monotonic()+1.1
            while self.dock.busy() and rclpy.ok() and time.monotonic()<until:
                rclpy.spin_once(self,timeout_sec=.025)
                self.dock.poll(time.monotonic())
        finally:
            if self.sock:self.sock.close()
            self.destroy_node()

def supervise(conn,owner):
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    n=Watch(conn,owner)
    def stop(*args):n.exit=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    try:
        while not n.exit:rclpy.spin_once(n,timeout_sec=.035)
    finally:n.close();rclpy.shutdown()

if __name__=='__main__':
    if os.getenv('ATLAS_LIVE')!='1' or len(sys.argv)!=2:sys.exit('非正式控制入口')
    validate_binding()
    sock=socket.socket(fileno=int(sys.argv[1]))
    if sock.family!=socket.AF_UNIX or sock.type!=socket.SOCK_SEQPACKET:sys.exit('无效控制通道')
    supervise(sock,lease())
