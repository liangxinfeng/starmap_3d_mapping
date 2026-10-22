import unittest
import numpy as np
from airy_scan_queue import TimedScanQueue
from airy_data import prepare_cloud,WIRE_DTYPE

class Tests(unittest.TestCase):
    def test_wait_for_feedback_then_release_once(self):
        q=TimedScanQueue();q.push('frame',1.,.99)
        self.assertIsNone(q.pop_ready(1.01,1.04))
        self.assertEqual(q.pop_ready(1.02,1.05),('frame',.99))
        self.assertIsNone(q.pop_ready(1.03,1.06))
    def test_expired_and_overflow_frames_are_not_replayed(self):
        q=TimedScanQueue();q.push('old',1.,1.)
        self.assertIsNone(q.pop_ready(2.,2.));self.assertEqual(q.dropped,1)
        for i in range(6):q.push(i,2.+i*.01,2.)
        self.assertEqual(len(q.frames),4);self.assertEqual(q.dropped,3)
    def test_point_timestamps_pass_unchanged_to_filter(self):
        a=np.zeros(200,dtype=WIRE_DTYPE);a['x']=2;a['timestamp']=np.linspace(10,10.1,200)[::-1]
        seen=[]
        def filt(points,times):seen.append(times.copy());return np.zeros(len(points),bool)
        wire,start,end,removed=prepare_cloud(a,10.15,np.eye(3),np.zeros(3),timed_self_filter=filt)
        np.testing.assert_array_equal(seen[0],a['timestamp']);self.assertTrue(np.all(np.diff(wire['timestamp'])>=0))
        self.assertEqual(removed,0)
    def test_ambiguous_callbacks_are_rejected(self):
        a=np.zeros(200,dtype=WIRE_DTYPE);a['x']=2;a['timestamp']=np.linspace(10,10.1,200)
        with self.assertRaises(ValueError):prepare_cloud(a,10.15,np.eye(3),np.zeros(3),self_filter=lambda *x:None,timed_self_filter=lambda *x:None)

if __name__=='__main__':unittest.main()
