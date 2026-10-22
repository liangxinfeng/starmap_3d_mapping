import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from airy_drive import MotionGate
from control_center_chassis_guard import VelocityRamp,ManualKeyFilter

class FakeLease:
    def __init__(self,**kwargs):self.held=False;self.allow=True;self.last_error='occupied';self.acquisitions=0
    def acquire(self,**kwargs):self.held=self.allow;self.acquisitions+=1;return self.held
    def release(self):self.held=False
    def shutdown(self):self.release()
class DriveTests(unittest.TestCase):
    def setUp(self):
        self.now=100.;self.outputs=[];self.lease=FakeLease();self.gate=MotionGate(self.lease,self.outputs.append,'test',lambda:self.now)
        self.gate.last_odom=self.now;self.seq=0
    def send(self,x=.15,y=0.,yaw=0.,enabled=True,**extra):
        self.seq+=1;d=dict(session='test',seq=self.seq,stamp=self.now,enabled=enabled,x=x,y=y,yaw=yaw);d.update(extra);self.gate.receive(d)
    def tick(self,dt=.04):self.now+=dt;self.gate.tick()
    def test_no_command_no_output(self):self.tick();self.assertEqual(self.outputs,[])
    def test_ramp_and_release_zero(self):
        self.send();self.tick();self.assertGreater(self.outputs[-1][0],0);self.assertLess(self.outputs[-1][0],.15)
        for _ in range(10):self.send();self.tick(.02)
        previous=self.outputs[-1][0];self.send(x=0.);self.tick(.02)
        self.assertGreater(self.outputs[-1][0],0);self.assertLess(self.outputs[-1][0],previous);self.assertTrue(self.lease.held)
        for _ in range(15):self.send(x=0.);self.gate.last_odom=self.now;self.tick(.02)
        self.assertEqual(self.outputs[-1],(0,0,0));self.assertFalse(self.lease.held)
    def test_same_curve_as_control_center(self):
        reference=VelocityRamp(clock=lambda:self.now)
        for target in [(.15,0,.25),(0,0,0),(-.15,.1,-.25),(0,0,0)]:
            reference.set_target(*target)
            for _ in range(30):
                self.send(x=target[0],y=target[1],yaw=target[2]);self.gate.last_odom=self.now;self.tick(.02)
                expected=reference.step()
                for actual,value in zip(self.gate.current,expected):self.assertAlmostEqual(actual,value,places=9)
                if reference.idle:reference.reset()
    def test_repress_during_deceleration_keeps_ownership(self):
        for _ in range(12):self.send();self.tick(.02)
        self.send(x=0);self.tick(.02);previous=self.gate.current[0]
        self.send();self.tick(.02)
        self.assertGreater(self.gate.current[0],previous);self.assertEqual(self.lease.acquisitions,1)
    def test_remote_repeat_release_press_does_not_stop(self):
        keys=ManualKeyFilter(clock=lambda:self.now);keys.press('w')
        for _ in range(10):
            keys.release('w');self.now+=.005;keys.press('w');keys.expire()
            self.send(x=.15 if keys.is_pressed('w') else 0);self.tick(.02)
        self.assertTrue(all(v[0]>0 for v in self.outputs));self.assertEqual(self.lease.acquisitions,1)
        keys.release('w');self.now+=.031;keys.expire();self.assertFalse(keys.is_pressed('w'))
    def test_heartbeat_stall_stops_and_latches(self):
        self.send();self.tick();self.tick(.31);self.assertEqual(self.outputs[-1],(0,0,0));self.assertTrue(self.gate.blocked)
        count=len(self.outputs);self.send();self.tick();self.assertEqual(len(self.outputs),count)
        self.send(enabled=False);self.gate.last_odom=self.now;self.send();self.tick();self.assertGreater(self.outputs[-1][0],0)
    def test_odom_stale_blocks(self):
        self.gate.last_odom=self.now-1;self.send();self.tick();self.assertTrue(self.gate.blocked);self.assertEqual(self.outputs,[])
    def test_competing_owner_never_gets_zero(self):
        self.lease.allow=False;self.send();self.tick();self.assertEqual(self.outputs,[]);self.assertTrue(self.gate.blocked)
    def test_lost_lease_no_publish_into_new_owner(self):
        self.send();self.tick();count=len(self.outputs);self.lease.held=False;self.tick();self.assertEqual(len(self.outputs),count);self.assertTrue(self.gate.blocked)
    def test_stale_queue_rejected(self):
        self.send(stamp=self.now-.4);self.tick();self.assertEqual(self.outputs,[]);self.assertTrue(self.gate.blocked)
    def test_wrong_session_ignored(self):self.send(session='other');self.tick();self.assertEqual(self.outputs,[])
    def test_invalid_speed_or_nan(self):
        for x in [1.,float('nan')]:
            self.send(x=x);self.tick();self.assertEqual(self.outputs,[])
    def test_disable_and_close_stop(self):
        self.send(yaw=.25);self.tick();self.send(enabled=False);self.assertEqual(self.outputs[-1],(0,0,0));self.assertFalse(self.lease.held)
        self.gate.close();self.assertFalse(self.lease.held)
if __name__=='__main__':unittest.main()
