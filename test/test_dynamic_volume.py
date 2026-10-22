import unittest
import numpy as np
from airy_dynamic_volume import interpolate,pose_parts,DynamicVolumeFilter
from airy_volume_filter import make_part,volume_mask

class Model:
    def pose(self,name,q,cache):
        t=np.eye(4)
        if name=='arm':t[0,3]=q['x']
        return t

class Tests(unittest.TestCase):
    def make_filter(self):
        f=DynamicVolumeFilter.__new__(DynamicVolumeFilter);f.model=Model()
        f.parts=[make_part('arm','mesh',np.eye(4),np.array([-.02]*3),np.array([.02]*3),.025)]
        return f
    def test_interpolation_no_extrapolation(self):
        s=[(0.,{'x':0.}),(0.04,{'x':1.})]
        self.assertAlmostEqual(interpolate(s,.02)['x'],.5)
        for t in (-.001,.041):
            with self.assertRaises(ValueError):interpolate(s,t)
    def test_gap_and_invalid_feedback_rejected(self):
        for states in ([(0,{'x':0}),(.1,{'x':1})],[(0,{'x':0}),(.04,{'x':float('nan')})],[(0,{'x':0}),(0,{'x':1})]):
            with self.assertRaises(ValueError):interpolate(states,.02)
    def test_volume_follows_link_and_releases_old_space(self):
        f=self.make_filter();p=np.array([[0,0,0],[.3,0,0],[-.1448,-.1666,.8581]])
        self.assertEqual(volume_mask(p,pose_parts(f.parts,f.model,{'x':0}))[0].tolist(),[True,False,False])
        self.assertEqual(volume_mask(p,pose_parts(f.parts,f.model,{'x':.3}))[0].tolist(),[False,True,False])
        self.assertEqual(volume_mask(p,pose_parts(f.parts,f.model,{'x':0}))[0].tolist(),[True,False,False])
    def test_each_point_uses_its_own_scan_time(self):
        f=self.make_filter();states=[(t,{'x':t*.1}) for t in np.arange(0,1.1,.01)]
        times=np.array([.1,.8]);p=np.array([[.01,0,0],[.08,0,0]])
        self.assertTrue(f.timed_mask(p,times,states).all())
        self.assertFalse(f.timed_mask(np.array([[-.1448,-.1666,.8581]]),np.array([.5]),states)[0])
    def test_uncertain_fast_geometry_is_rejected(self):
        f=self.make_filter();states=[(t,{'x':t}) for t in np.arange(0,1.1,.01)]
        with self.assertRaisesRegex(ValueError,'10毫米'):f.timed_mask(np.array([[.5,0,0]]),np.array([.5]),states)
    def test_invalid_point_time_shape(self):
        with self.assertRaises(ValueError):self.make_filter().timed_mask(np.zeros((2,3)),np.zeros(1),[])
    def test_short_out_and_back_is_not_treated_as_static(self):
        f=self.make_filter();states=[(float(t),{'x':.1 if .12<=t<=.13 else 0.}) for t in np.arange(0,.31,.005)]
        with self.assertRaisesRegex(ValueError,'10毫米'):
            f.timed_mask(np.array([[0,0,0],[.1,0,0],[0,0,0]]),np.array([.1,.125,.2]),states)

if __name__=='__main__':unittest.main()
