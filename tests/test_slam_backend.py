import json,sys,tempfile,unittest,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from airy_slam_math import pose,inverse,transform,register,descriptor,compare_descriptor,distance,optimize_graph,level_frame
from airy_slam_engine import SlamEngine
from airy_slam_store import save_bundle,load_bundle,map_cloud

def scene(seed=4):
    r=np.random.default_rng(seed);cloud=[]
    for x in [-4,6]:cloud.append(np.column_stack([np.full(1400,x),r.uniform(-5,5,1400),r.uniform(-.5,3,1400)]))
    for y in [-5,5]:cloud.append(np.column_stack([r.uniform(-4,6,1400),np.full(1400,y),r.uniform(-.5,3,1400)]))
    cloud.append(np.column_stack([r.uniform(-4,6,1800),r.uniform(-5,5,1800),np.full(1800,-.5)]))
    for center in [[2,1,.4],[-2,-1,.7],[1,-3,1.]]:cloud.append(r.normal(center,[.35,.2,.3],(700,3)))
    return np.concatenate(cloud)

class MathTests(unittest.TestCase):
    def test_registration_recovers_pose(self):
        world=scene();truth=pose(.6,-.4,.1,.45);query=transform(world,inverse(truth))
        fitted,q=register(query,world,pose(.3,-.1,0,.35))
        self.assertTrue(q['ok'],q);self.assertLess(distance(fitted,truth)[0],.04);self.assertLess(distance(fitted,truth)[1],.02)
    def test_lone_plane_rejected(self):
        r=np.random.default_rng(1);cloud=np.column_stack([r.uniform(-5,5,2000),r.uniform(-5,5,2000),np.zeros(2000)])
        _,q=register(cloud,cloud);self.assertFalse(q['ok']);self.assertLess(q['condition'],.001)
    def test_no_overlap_rejected(self):
        _,q=register(scene()+50,scene());self.assertFalse(q['ok'])
    def test_descriptor_yaw_direction(self):
        p=scene();yaw=np.pi/3;q=transform(p,inverse(pose(yaw=yaw)))
        score,angle=compare_descriptor(descriptor(p),descriptor(q));self.assertLess(score,.03);self.assertAlmostEqual(angle,yaw,places=5)
    def test_levelled_points_preserve_world(self):
        from scipy.spatial.transform import Rotation
        imu=pose(1,2,3);imu[:3,:3]=Rotation.from_euler('xyz',[.4,-.3,.8]).as_matrix()
        heading,points,level=level_frame(imu,scene());np.testing.assert_allclose(transform(points,heading),transform(scene(),imu),atol=1e-6)
        np.testing.assert_allclose(heading@level,imu,atol=1e-8)
    def test_graph_closes_drifting_loop(self):
        points=[(0,0),(2,0),(2,2),(0,2),(0,0)]
        raw=[pose(x+.15*i,y) for i,(x,y) in enumerate(points)]
        edges=[dict(i=i-1,j=i,measurement=inverse(raw[i-1])@raw[i],sigma_t=.1,sigma_r=.05,kind='odometry') for i in range(1,5)]
        edges.append(dict(i=0,j=4,measurement=np.eye(4),sigma_t=.03,sigma_r=.03,kind='loop'))
        optimized,report=optimize_graph(raw,edges)
        self.assertTrue(report['accepted']);self.assertLess(np.linalg.norm(optimized[-1][:3,3]),.08)
        np.testing.assert_allclose(optimized[0],raw[0]);self.assertLess(report['after'],report['before'])

class EngineTests(unittest.TestCase):
    def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.engine=SlamEngine(self.root/'mapping')
    def tearDown(self):self.tmp.cleanup()
    def save_scene(self):
        self.engine.sample(100.,np.eye(4),scene());return self.engine.save()
    def test_keyframes_skip_stationary_and_bundle_roundtrip(self):
        path=self.save_scene();self.engine.sample(101.,np.eye(4),scene())
        self.assertEqual(len(self.engine.frames),1)
        frames,poses,edges,data,p=load_bundle(path)
        self.assertEqual(data['frame'],'airy_global');self.assertGreater(data['point_count'],1000)
        self.assertEqual(len(frames),1);np.testing.assert_allclose(poses[0],np.eye(4))
        second=self.engine.save();self.assertNotEqual(second,path);self.assertTrue(Path(path).exists())
    def test_corruption_and_traversal_rejected(self):
        path=Path(self.save_scene());data=json.loads(path.read_text());frame=path.parent/data['keyframes'][0]['file'];frame.write_bytes(b'bad')
        with self.assertRaises(ValueError):load_bundle(path)
        data['keyframes'][0]['file']='../../escape.npz';path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):load_bundle(path)
    def test_global_relocation_then_tracking(self):
        path=self.save_scene();e=SlamEngine(self.root/'localization');e.load(path)
        truth=pose(.4,-.3,0,np.pi/3);points=transform(scene(),inverse(truth))
        e.sample(200.,np.eye(4),points);self.assertFalse(e.status['locked'])
        e.sample(202.,np.eye(4),points);self.assertTrue(e.status['locked'],e.status)
        self.assertLess(distance(e.last_pose,truth)[0],.08)
        # Move in the new odometry frame and verify global tracking.
        relative=pose(.15,0,0,.02);new_truth=truth@relative
        e.sample(203.,relative,transform(scene(),inverse(new_truth)))
        self.assertTrue(e.status['locked'],e.status);self.assertLess(distance(e.last_pose,new_truth)[0],.08)
        e.sample(204.,relative,scene()+80);self.assertFalse(e.status['locked'])
    def test_manual_seed_requires_geometry(self):
        path=self.save_scene();e=SlamEngine(self.root/'manual');e.load(path)
        e.manual_seed(.4,-.3,0,.2,np.eye(4));self.assertFalse(e.status['locked'])
        e.sample(200.,np.eye(4),transform(scene(),inverse(pose(.4,-.3,0,.2))))
        self.assertFalse(e.status['locked'],e.status)
        e.sample(201.,np.eye(4),transform(scene(),inverse(pose(.4,-.3,0,.2))))
        self.assertTrue(e.status['locked'],e.status)
        e.clear_localization();self.assertFalse(e.status['locked'])
    def test_ambiguous_places_rejected(self):
        self.save_scene();e=self.engine
        e.frames.append(dict(e.frames[0]));e.poses.append(pose(20,0));path=e.save()
        local=SlamEngine(self.root/'ambiguous');local.load(path)
        local.sample(200.,np.eye(4),scene());local.sample(202.,np.eye(4),scene())
        self.assertFalse(local.status['locked']);self.assertIn('相似',local.status['state'])
    def test_manual_recovery_after_failed_auto_search(self):
        path=self.save_scene();e=SlamEngine(self.root/'recovery');e.load(path)
        e.sample(200.,np.eye(4),scene()+80);self.assertFalse(e.status['locked'])
        truth=pose(.2,-.2,0,.3);e.manual_seed(.2,-.2,0,.3,np.eye(4))
        e.sample(202.,np.eye(4),transform(scene(),inverse(truth)))
        self.assertFalse(e.status['locked'],e.status)
        e.sample(203.,np.eye(4),transform(scene(),inverse(truth)))
        self.assertTrue(e.status['locked'],e.status)
    def test_actual_loop_pipeline(self):
        world=scene();positions=[]
        for a,b in [((0,0),(3,0)),((3,0),(3,3)),((3,3),(0,3)),((0,3),(0,0))]:
            positions.extend([(a[0]+(b[0]-a[0])*s,a[1]+(b[1]-a[1])*s) for s in np.linspace(0,1,5,endpoint=False)])
        positions.append((0,0))
        for i,(x,y) in enumerate(positions):
            true=pose(x,y);raw=pose(x+i*.025,y)
            self.engine.sample(100+i*3,raw,transform(world,inverse(true)))
        self.assertGreaterEqual(self.engine.status['loops'],1,self.engine.status)
        self.assertLess(np.linalg.norm(self.engine.poses[-1][:3,3]),.25)
        self.assertTrue((self.root/'mapping/session_graph.json').exists())

if __name__=='__main__':unittest.main()
