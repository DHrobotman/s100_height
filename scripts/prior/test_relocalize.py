import tempfile
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial import cKDTree

from terrain import apply, planar, close_pose
from relocalize import RouteSearch, locate, unique_fit, refine_pair, rays_blocked
from online import height_conflict


class RelocalizeTest(unittest.TestCase):
    def test_mid_route_unknown_heading_and_new_odom(self):
        rng=np.random.default_rng(215)
        cloud=rng.uniform([-2.,-1.,-.4],[1.,2.,.7],(2100,3))
        expected=planar(6,1,.35,np.deg2rad(113))
        odom=planar(9,-4,.03,-.47)
        saved=apply(expected,cloud)
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            (folder/'localization').mkdir()
            route=[planar(x,1,.35,0) for x in range(13)]
            np.savez(folder/'localization/poses.npz',map_base=route)
            search=RouteSearch(folder,saved)
            result=locate(cKDTree(saved),apply(odom,cloud),odom,search,None)
            self.assertIsNotNone(result)
            self.assertTrue(close_pose(result[0]@odom,expected))
            self.assertFalse(search.candidates(cloud[cloud[:,2]<-.3]))

    def test_local_refinement_and_two_frame_consistency(self):
        rng=np.random.default_rng(27)
        xyz=rng.uniform([-3,-3,-.4],[3,3,1.],(1300,3))
        tree=cKDTree(xyz)
        first=xyz+rng.normal(0,.005,xyz.shape)
        second=xyz+rng.normal(0,.005,xyz.shape)
        scans=[(first,np.eye(4)),(second,np.eye(4))]
        fit=refine_pair(tree,scans,planar(.075,0,0,.01))
        self.assertIsNotNone(fit)
        np.testing.assert_allclose(fit[0],np.eye(4),atol=.003)
        scans[1]=(second+[.12,0,0],np.eye(4))
        self.assertIsNone(refine_pair(tree,scans,np.eye(4)))
        self.assertIsNone(refine_pair(tree,scans,planar(10,0,0,0)))

    def test_blocked_lidar_rays(self):
        theta=np.linspace(-1.,1.,100)
        rays=np.column_stack([np.cos(theta),np.sin(theta),np.zeros(len(theta))])
        self.assertFalse(rays_blocked(cKDTree(3*rays),np.eye(4),3*rays))
        walls=np.vstack([rays,1.4*rays,3*rays])
        self.assertTrue(rays_blocked(cKDTree(walls),np.eye(4),3*rays))

    def test_ambiguity(self):
        a,b=np.eye(4),planar(0,4,0,0)
        self.assertIsNone(unique_fit([(a,.94),(b,.92)]))
        self.assertIsNone(unique_fit([(a,.71)]))
        self.assertIsNone(unique_fit([]))
        self.assertIs(unique_fit([(a,.94),(b,.86)])[0],a)

    def test_height_guard(self):
        prior=np.zeros(300)
        live=np.zeros(300)
        age=np.zeros(300)
        live[:200]=.6
        self.assertTrue(height_conflict(prior,live,age,False))
        self.assertFalse(height_conflict(prior,live,age+1,False))
        live[145:]=0.
        self.assertTrue(height_conflict(prior,live,age,True))
        self.assertFalse(height_conflict(prior,live,age,False))
        self.assertFalse(height_conflict(prior,prior,age,True))


if __name__=='__main__':
    unittest.main()
