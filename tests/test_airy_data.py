import sys,json,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from airy_data import prepare_cloud,WIRE_DTYPE

class AiryDataTests(unittest.TestCase):
    def setUp(self):
        self.points=np.zeros(1000,dtype=WIRE_DTYPE)
        self.points['x']=2.;self.points['z']=3.
        self.points['timestamp']=1000.+np.linspace(0,.1,1000)
        self.points['ring']=np.arange(1000)%96
    def prepare(self,p=None,now=1000.12):
        return prepare_cloud(self.points if p is None else p,now,np.eye(3),np.zeros(3),np.array([-.4,-.42,-.1]),np.array([.22,.42,1.75]))
    def test_unordered_absolute_seconds_preserved(self):
        a,start,end,_=self.prepare(self.points[::-1]);self.assertAlmostEqual(start,1000.);self.assertAlmostEqual(end,1000.1)
        np.testing.assert_array_equal(a['timestamp'],self.points['timestamp']);self.assertEqual(a.dtype.itemsize,28)
    def test_xyz_only_rejected(self):
        with self.assertRaisesRegex(ValueError,'逐点时间'):self.prepare(np.zeros(1000,dtype=[('x','f4'),('y','f4'),('z','f4')]))
    def test_stale_rejected(self):
        with self.assertRaisesRegex(ValueError,'过期'):self.prepare(now=1001.)
    def test_bad_time_unit_rejected(self):
        self.points['timestamp']*=1000
        with self.assertRaisesRegex(ValueError,'跨度'):self.prepare()
    def test_self_mask_preserves_high_environment(self):
        self.points['x'][:100]=0;self.points['z'][:100]=1
        a,_,_,count=self.prepare();self.assertEqual(count,100);self.assertEqual(len(a),900);self.assertTrue((a['z']==3).all())
    def test_nonfinite_and_bad_ring_removed(self):
        self.points['x'][50]=np.nan;self.points['ring'][70]=96
        a,*_=self.prepare();self.assertEqual(len(a),998)
    def test_factory_inverse_is_rigid_transform(self):
        cal=json.loads((Path(__file__).resolve().parents[1]/'config/factory_calibration_345.json').read_text())
        r=np.array(cal['extrinsic_R']).reshape(3,3);t=np.array(cal['extrinsic_T']);orig=np.array(cal['t_imu_in_lidar'])
        np.testing.assert_allclose(r@r.T,np.eye(3),atol=1e-10);self.assertAlmostEqual(np.linalg.det(r),1.)
        np.testing.assert_allclose(r@orig+t,np.zeros(3),atol=1e-10)
        g=r.T@np.array([.08,4.18,-9.0]);self.assertGreater(g[2],8.5);self.assertLess(g[0],-4.)
if __name__=='__main__':unittest.main()
