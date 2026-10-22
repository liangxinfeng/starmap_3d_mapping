import unittest,sys,time,threading
from pathlib import Path
import numpy as np
from types import SimpleNamespace as Obj
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from airy_volume_filter import VolumeSelfFilter,make_part,volume_mask
from airy_map_clean import clean_keyframe
from airy_self_filter import BodyModel
from airy_drive import valid_chassis_odom

class StableFilterTests(unittest.TestCase):
    def test_filled_body_not_only_surface_and_ground_gap_preserved(self):
        parts=[make_part('left','mesh',np.eye(4),np.array([.1,.2,.8]),np.array([.6,.3,1.]),.025),
               make_part('right','gripper',np.eye(4),np.array([.1,-.3,.8]),np.array([.6,-.2,1.]),.025)]
        p=np.array([[.3,.25,.9],[.3,-.25,.9],[.3,0,.9],[.3,.34,.9],[.3,.25,0],[.3,.25,2.]])
        mask,counts=volume_mask(p,parts)
        np.testing.assert_array_equal(mask,[1,1,0,0,0,0]);self.assertEqual(counts,dict(mesh=1,gripper=1))

    def filter_fixture(self):
        f=VolumeSelfFilter.__new__(VolumeSelfFilter);f.lock=threading.RLock()
        b=BodyModel.__new__(BodyModel);b.error='请保持双臂及腰腿静止';b.q={'arm':.1};b.last=time.monotonic()
        b.gripper_q={'left':180.,'right':180.};b.profile={'gripper':dict(b.gripper_q)}
        b.joints={'arm_link':dict(name='arm',kind='revolute',parent='Link_Zero_Point',origin=np.eye(4),axis=np.array([0,0,1]))}
        f.model=b;f.reference_q={'arm':0.}
        f.parts=[make_part('arm_link','mesh',np.eye(4),np.array([.1,0,0]),np.array([.6,.1,.1]),.025)]
        return f
    def test_velocity_spike_with_stable_actual_pose_does_not_drop(self):
        f=self.filter_fixture()
        for _ in range(20):
            mask=f.mask(np.array([[.3,.05,.05],[1,0,0]]),1,1.1,[0,0,0])
            np.testing.assert_array_equal(mask,[1,0])
    def test_real_arm_displacement_and_missing_feedback_still_reject(self):
        f=self.filter_fixture();f.model.q['arm']=10.
        with self.assertRaisesRegex(ValueError,'实际偏离'):f.posture()
        f.model.q['arm']=0.;f.model.last=time.monotonic()-1.
        with self.assertRaisesRegex(ValueError,'中断'):f.posture()
    def test_gripper_opening_change_rejects(self):
        f=self.filter_fixture();f.model.gripper_q['left']=170.
        with self.assertRaisesRegex(ValueError,'开口'):f.posture()
    def test_denoise_preserves_ground_wall_and_thin_pole(self):
        x,y=np.meshgrid(np.arange(-1,1,.15),np.arange(-1,1,.15))
        floor=np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
        wall=floor.copy();wall[:,[0,2]]=wall[:,[2,0]];wall[:,0]=3.
        pole=np.column_stack([np.full(16,2.),np.zeros(16),np.arange(16)*.1])
        noise=np.array([[8,4,3],[9,-4,3],[12,2,5]])
        p=np.concatenate([floor,wall,pole,noise]);out,info=clean_keyframe(p)
        np.testing.assert_array_equal(out,p[:-3]);self.assertEqual(info['noise_removed'],3)
    def test_sparse_scene_is_not_overcleaned(self):
        p=np.arange(600).reshape(-1,3).astype(float)
        out,info=clean_keyframe(p);np.testing.assert_array_equal(out,p);self.assertEqual(info['noise_removed'],0)
    def test_native_odom_rejects_stale_wrong_frame_and_nan(self):
        m=Obj(header=Obj(stamp=Obj(sec=100,nanosec=0),frame_id='odom'),child_frame_id='base_link',
              pose=Obj(pose=Obj(position=Obj(x=0.,y=0.,z=0.))),
              twist=Obj(twist=Obj(linear=Obj(x=0.,y=0.),angular=Obj(z=0.))))
        self.assertTrue(valid_chassis_odom(m,100.1));self.assertFalse(valid_chassis_odom(m,101.))
        m.header.frame_id='airy_map';self.assertFalse(valid_chassis_odom(m,100.1))
        m.header.frame_id='odom';m.twist.twist.linear.x=float('nan');self.assertFalse(valid_chassis_odom(m,100.1))

if __name__=='__main__':unittest.main()
