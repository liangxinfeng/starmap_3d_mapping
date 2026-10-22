import unittest
import numpy as np
from airy_fixed_sector import FixedSectorFilter

CONFIG=dict(origin_x=-.08,origin_y=0.,radius=.65,half_angle_deg=100.,z_min=.35,z_max=1.9)
class FixedSectorTests(unittest.TestCase):
    def setUp(self):self.f=FixedSectorFilter(CONFIG)
    def test_recorded_echoes_inside_and_known_table_outside(self):
        points=[[.05,-.18,1.55],[.34,-.30,1.1],[-.025,.16,.849],[.32,.213,.969],[-.04,0.,.95],[-.1448,-.1666,.8581],[-.19,-.5,.77]]
        self.assertEqual(self.f.mask(points).tolist(),[True]*5+[False,False])
    def test_low_obstacle_and_ground_preserved(self):
        self.assertEqual(self.f.mask([[.3,0,0],[.3,0,.349],[.3,0,.351]]).tolist(),[False,False,True])
    def test_chassis_interior_only_below_sector(self):
        self.assertEqual(self.f.mask([[.121,.068,.315],[.143,-.065,.305],[.3,0,.315],[0,.25,.315],[0,0,0]]).tolist(),[True,True,False,False,False])
    def test_boundaries(self):
        a=np.radians(100);xy=np.array([-.08,0])+np.array([np.cos(a),np.sin(a)])*.65
        self.assertTrue(self.f.mask([[*xy,.35],[.57,0,1.9]]).all())
        self.assertFalse(self.f.mask([[.5701,0,1],[.3,0,1.9001],[-.081,0,1]]).any())
    def test_is_fixed_no_state_or_timestamp_dependence(self):
        p=np.array([[.3,0,1],[0,0,.2],[-.15,-.17,.86]])
        original=self.f.mask(p).copy()
        for t in [-1e9,0,1e9]:np.testing.assert_array_equal(self.f.mask(p,t,t+1,[999,999,999]),original)
    def test_digest_and_drawing_match_geometry(self):
        self.assertEqual(self.f.digest,FixedSectorFilter(dict(reversed(list(CONFIG.items())))).digest)
        for line in self.f.wireframe():self.assertTrue(self.f.mask(line).all())
    def test_invalid_inputs_fail(self):
        for p in [[1,2,3],[[np.nan,0,0]],[[1,2]]]:
            with self.assertRaises(ValueError):self.f.mask(p)
        self.assertEqual(self.f.mask(np.empty((0,3))).size,0)
        for key,value in [('radius',2),('z_min',0),('half_angle_deg',180),('origin_x',-1),('z_max',np.inf)]:
            with self.assertRaises(ValueError):FixedSectorFilter(dict(CONFIG,**{key:value}))
    def test_does_not_claim_semantic_obstacle_recognition(self):
        self.assertTrue(self.f.mask([[.4,0,1]])[0])

if __name__=='__main__':unittest.main()
