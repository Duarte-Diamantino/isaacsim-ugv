import unittest
import numpy as np
from point_memory import PointMemory,voxel_indices


class MemoryTest(unittest.TestCase):
    def test_latest_and_expiry(self):
        m=PointMemory()
        m.update(np.array([[0.,0.,0.],[1.,0.,0.]]),0.)
        result=m.update(np.array([[.001,0.,0.]]),1.)
        self.assertEqual(len(result),2)
        self.assertTrue(any(p[0]==.001 for p in result))
        self.assertEqual(len(m.update(np.empty((0,3)),4.5)),1)
        self.assertEqual(len(m.update(np.empty((0,3)),6.)),0)

    def test_matches_axis_unique(self):
        points=np.random.default_rng(4).uniform(-60,60,(10000,3))
        points=np.concatenate([points,points+.00001])
        actual=voxel_indices(points)
        expected=np.unique(np.floor(points/.025).astype(np.int64),axis=0,return_index=True)[1]
        self.assertEqual(set(actual),set(expected))
