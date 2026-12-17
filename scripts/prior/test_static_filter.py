import tempfile
import unittest
from pathlib import Path

import numpy as np

from build_scene import finish
from static_filter import clear_rays, mounts, transient_mask
from terrain import read_pcd


class StaticFilterTest(unittest.TestCase):
    def test_disappearance(self):
        # Three captures see a transient surface. Later the rays reach the
        # background. An independently observed lower surface must survive.
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            t = np.arange(10) * 500000000
            pose = np.array([[v,0,0,0,0,0,0,1] for v in t])
            np.savez(p/'session.npz', stamps=t, sources=['depth']*10, odom=pose, path=pose)
            obstacle = np.array([1.525, .125, .225])
            ground = np.array([1.525, .125, -.375])
            origin = mounts()['depth'][0]
            far = origin + 2*(obstacle-origin)
            for j in range(10):
                np.save(p/f'{j}.npy', [ground, obstacle if j<3 else far])
            meta = finish(p, filter_dynamic=True)
            self.assertEqual(meta['dynamic_filter']['removed'], 1)
            self.assertEqual(meta['global_points'], 2)
            old,_ = read_pcd(p/'export/unfiltered/elevation_map.pcd')
            new,_ = read_pcd(p/'export/elevation_map.pcd')
            reject,votes = read_pcd(p/'export/dynamic_candidates.pcd')
            np.testing.assert_allclose(old[0],obstacle)
            np.testing.assert_allclose(new[0],ground)
            np.testing.assert_allclose(reject[0],obstacle)
            self.assertEqual(votes[0],3)

    def test_obscured_and_reobserved(self):
        point = np.array([[1.525,.125,.225]])
        def check(later, offsets=None, timing=None):
            scans = [point]*3 + later
            stamps = np.arange(len(scans))*500000000 if timing is None else np.array(timing)
            return bool(transient_mask(point,lambda: iter(scans),stamps,
                        ['lidar']*len(scans),[np.eye(4)]*len(scans),
                        {'lidar': offsets or [np.zeros(3)]})[0])
        self.assertTrue(check([point*2]*5))
        self.assertFalse(check([point*.5]*5))  # closer occluder
        self.assertFalse(check([point+[0,2,0]]*5))  # no coverage
        self.assertFalse(check([np.empty((0,3))]*5))
        self.assertFalse(check([point*2]*5+[point]))  # recurring static surface
        self.assertFalse(check([point*2]*5,[np.zeros(3),np.array([0,.3,0])]))
        self.assertFalse(check([point*2]*4,timing=[0,1,2,1000000000,1000000001,
                                                   1100000000,1200000000]))
        self.assertFalse(check([np.vstack([point*2,point*.8])]*5))

    def test_static_neighbor_veto(self):
        point = np.array([[1.525,.125,.225]])
        shifted = point+[0,.05,0]
        samples = [np.vstack([shifted,point if i<3 else point*2]) for i in range(9)]
        removed = transient_mask(np.vstack([point,shifted]),lambda: iter(samples),
                                 np.arange(9)*500000000,['depth']*9,[np.eye(4)]*9,
                                 {'depth':[np.zeros(3)]})
        self.assertFalse(removed.any())

    def test_unseen_close_and_noisy(self):
        p = np.array([[1.,0.,0.]])
        self.assertFalse(clear_rays(p*1.1,np.zeros(3),p)[0])
        self.assertFalse(clear_rays(np.vstack((p*2,p+[0,-.002,0])),np.zeros(3),p)[0])

    def test_ray_must_cross_voxel(self):
        # The same angle crosses a near voxel but misses a distant one.
        scan = np.array([[5., .1, 0.]])
        points = np.array([[1.,0.,0.],[4.,0.,0.]])
        np.testing.assert_array_equal(clear_rays(scan,np.zeros(3),points),[True,False])
        blocked = np.vstack((scan,[.8, -.03, 0.]))
        self.assertFalse(clear_rays(blocked,np.zeros(3),points).any())


if __name__=='__main__':
    unittest.main()
