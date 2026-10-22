import sys,unittest,threading
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from airy_data import prepare_cloud,WIRE_DTYPE
from airy_self_filter import MappingSelfFilter

class Model:
    bad=False;moving=False;profile={'q':{'arm':0.}}
    def health(self):return (not self.bad,'关节反馈过期')
    def profile_health(self):return True,''
    def at_scan(self,t):return {'arm':.2 if self.moving and t>1000.05 else 0.}

class MappingFilterTests(unittest.TestCase):
    def setUp(self):
        self.f=MappingSelfFilter.__new__(MappingSelfFilter)
        self.f.model=Model();self.f.lock=threading.RLock();self.f._update=lambda q,s:None
        # One verified mesh point, and one measured gripper point.
        self.f.parts=[(cKDTree([[.5,0,1]]),np.eye(4),np.array([.488,-.012,.988]),np.array([.512,.012,1.012]),.012)]
        self.f.gripper_parts=[(cKDTree([[.8,.2,1.1]]),np.eye(4),np.array([.78,.18,1.08]),np.array([.82,.22,1.12]),.020)]
        self.f.shadow_vectors=np.empty((0,3))
    def test_remove_verified_self_keep_nearby_obstacle_and_high_wall(self):
        p=np.array([[.5,0,1],[.8,.2,1.1],[.54,0,1],[.84,.2,1.1],[0,0,3],[1.5,0,0]])
        np.testing.assert_array_equal(self.f.mask(p,1000,1000.1,[0,0,0]),[True,True,False,False,False,False])
    def test_stale_feedback_rejects_entire_scan(self):
        self.f.model.bad=True
        with self.assertRaisesRegex(ValueError,'反馈过期'):self.f.mask(np.array([[2,0,0]]),1000,1000.1,[0,0,0])
    def test_moving_arm_rejects_scan_instead_of_using_stale_shape(self):
        self.f.model.moving=True
        with self.assertRaisesRegex(ValueError,'扫描期间'):self.f.mask(np.array([[2,0,0]]),1000,1000.1,[0,0,0])
    def test_filter_preserves_wire_times_ring_and_reflectivity(self):
        p=np.zeros(1000,dtype=WIRE_DTYPE)
        p['x']=2.;p['timestamp']=1000+np.linspace(0,.1,1000);p['ring']=np.arange(1000)%96;p['intensity']=np.arange(1000)%255
        p['x'][:100]=.5;p['z'][:100]=1
        f=lambda b,s,e:self.f.mask(b,s,e,[0,0,0])
        wire,start,end,removed=prepare_cloud(p[::-1],1000.12,np.eye(3),np.zeros(3),self_filter=f)
        self.assertEqual(removed,100);self.assertEqual(len(wire),900)
        self.assertEqual(start,1000);self.assertEqual(end,1000.1)
        for name in WIRE_DTYPE.names:np.testing.assert_array_equal(wire[name],p[name][100:])
    def test_filter_failure_has_no_box_fallback(self):
        p=np.zeros(1000,dtype=WIRE_DTYPE);p['x']=2;p['timestamp']=1000+np.linspace(0,.1,1000)
        self.f.model.bad=True
        with self.assertRaisesRegex(ValueError,'反馈过期'):
            prepare_cloud(p,1000.12,np.eye(3),np.zeros(3),self_filter=lambda b,s,e:self.f.mask(b,s,e,[0,0,0]))
    def test_model_transform_rotates_with_joint(self):
        from airy_self_filter import BodyModel
        b=BodyModel.__new__(BodyModel);b.joints={'hand':dict(name='joint',kind='revolute',parent='Link_Zero_Point',origin=np.eye(4),axis=np.array([0,0,1]))}
        t=b.pose('hand',{'joint':90},{})
        np.testing.assert_allclose(t[:3,:3]@np.array([1,0,0]),[0,1,0],atol=1e-10)
    def test_shadow_requires_three_supports_and_keeps_adjacent_obstacle(self):
        self.f.parts=[];self.f.gripper_parts=[]
        v=np.array([[.5,-.001,0],[.5,0,.001],[.5,.001,0]])
        self.f.shadow_vectors=v;self.f.shadow_tree=cKDTree(v/np.linalg.norm(v,axis=1)[:,None])
        self.f.shadow_chord=.0121
        points=np.array([[1,0,0],[1,.03,0],[.4,0,0]])
        np.testing.assert_array_equal(self.f.mask(points,1000,1000.1,[0,0,0]),[True,False,False])
    def test_profile_mismatch_identifies_joint_and_never_accepts_old_pose(self):
        from airy_self_filter import BodyModel
        b=BodyModel.__new__(BodyModel);b.q={'Joint_Right_Wrist_Lower':21.}
        b.profile={'q':{'Joint_Right_Wrist_Lower':0.},'gripper':{'left':180.,'right':180.}}
        b.gripper_q={'left':180.,'right':180.}
        ok,reason=b.profile_health()
        self.assertFalse(ok);self.assertIn('Joint_Right_Wrist_Lower',reason);self.assertIn('21.0',reason)
        b.q['Joint_Right_Wrist_Lower']=0.
        self.assertTrue(b.profile_health()[0])
        b.gripper_q['right']=170.
        self.assertFalse(b.profile_health()[0])
if __name__=='__main__':unittest.main()
