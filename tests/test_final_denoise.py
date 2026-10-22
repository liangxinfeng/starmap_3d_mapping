import unittest,sys,tempfile,json
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from airy_map_clean import final_map_mask
from airy_slam_math import descriptor,transform,pose
from airy_slam_store import prepare_final_map,save_bundle,load_bundle

def frames():
    x,y=np.meshgrid(np.arange(-1.,1.,.12),np.arange(-1.,1.,.12))
    ground=np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
    pole=np.column_stack([np.full(14,2.),np.zeros(14),np.arange(14)*.1])
    wall=ground.copy();wall[:,[0,2]]=wall[:,[2,0]];wall[:,0]=3.
    noise=np.array([[8.,5,3],[10.,-5.,3],[12.,7.,2.]])
    points=np.concatenate([ground,pole,wall,noise]).astype(np.float32)
    f=dict(points=points,raw=np.eye(4),level=np.eye(4),descriptor=descriptor(points),stamp=1.)
    return [f],[np.eye(4)],points

class FinalDenoiseTests(unittest.TestCase):
    def test_final_removes_isolated_preserves_floor_wall_and_thin_structure(self):
        fs,ps,p=frames();out,cloud,q=prepare_final_map(fs,ps)
        np.testing.assert_array_equal(out[0]['points'],p[:-3])
        self.assertEqual(q['removed'],3);self.assertEqual(q['removed_keyframe_samples'],3)
        np.testing.assert_array_equal(fs[0]['points'],p)
    def test_final_uses_nearest_observation_not_map_origin(self):
        fs,ps,p=frames();shift=pose(1000,2000,300)
        mask,a=final_map_mask(p,ps);moved,b=final_map_mask(transform(p,shift),[shift])
        np.testing.assert_array_equal(mask,moved)
    def test_sparse_map_is_not_erased(self):
        p=np.arange(600).reshape(-1,3).astype(float)
        mask,q=final_map_mask(p,[np.eye(4)])
        self.assertTrue(mask.all());self.assertFalse(q['applied'])
    def test_thin_structure_endpoints_survive_but_isolated_pair_is_removed(self):
        fs,ps,p=frames()
        rod=np.column_stack([np.full(8,4.),np.full(8,-2.),np.arange(8)*.2])
        pair=np.array([[7.,8.,4.],[7.1,8.,4.]])
        cloud=np.concatenate([p[:-3],rod,pair])
        mask,q=final_map_mask(cloud,ps)
        self.assertTrue(mask[:-2].all());self.assertFalse(mask[-2:].any())
    def test_save_pcd_keyframes_descriptor_and_counts_agree(self):
        fs,ps,p=frames()
        with tempfile.TemporaryDirectory() as directory:
            path=save_bundle(directory,fs,ps,[],{},{});loaded,poses,edges,meta,_=load_bundle(path)
            np.testing.assert_array_equal(loaded[0]['points'],p[:-3])
            np.testing.assert_allclose(loaded[0]['descriptor'],descriptor(p[:-3]))
            report=meta['details']['final_denoise'];self.assertEqual(report['removed'],3)
            data=(Path(path).parent/'optimized.pcd').read_bytes().split(b'DATA binary\n')[1]
            self.assertEqual(len(data)//12,meta['point_count']);self.assertEqual(meta['point_count'],report['after'])
    def test_small_keyframe_remains_loadable(self):
        fs,ps,p=frames()
        extra=np.arange(240).reshape(-1,3).astype(np.float32)+100
        small=dict(fs[0],points=extra,descriptor=descriptor(extra))
        cleaned,cloud,q=prepare_final_map([fs[0],small],[np.eye(4),np.eye(4)])
        self.assertGreaterEqual(len(cleaned[1]['points']),80)

if __name__=='__main__':unittest.main()
