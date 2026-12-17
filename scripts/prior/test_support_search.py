"""Regression checks for map support, visibility and conservative prior queries."""
from unittest import TestCase
from unittest.mock import Mock

import numpy as np
from scipy.spatial import cKDTree

from check_heights import metrics
from support_search import SupportSearch
from terrain import SIZE, apply, close_pose, layer_mean, planar, supported_surface


class SurfaceTest(TestCase):
    def test_neighbours_can_resolve_but_cannot_invent_a_layer(self):
        # The central column alone is ambiguous. Two neighbours support the
        # lower layer. The isolated high column must retain its own height.
        xyz=np.array([[.025,.025,-.375],[.025,.025,.125],[.025,.025,.425],
                      [-.025,.025,-.375],[.025,-.025,-.375],[.075,.025,.825]])
        support=np.array([10,10,3,10,10,3])
        self.assertEqual(len(supported_surface(xyz[:3],support[:3])[0]),0)
        heights,votes=supported_surface(xyz[::-1],support[::-1])
        self.assertEqual(len(heights),4)
        centre=(heights[:,:2]==.025).all(axis=1)
        np.testing.assert_allclose(heights[centre,2],[-.375])
        np.testing.assert_array_equal(votes[centre],[10])
        self.assertAlmostEqual(heights[-1,2],.825)

    def test_dense_neighbour_does_not_overrule_thin_step(self):
        xyz=np.array([[.025,.025,-.375],[.025,.025,-.125],[.025,.025,.425],
                      [.075,.025,-.375]])
        heights,_=supported_surface(xyz,np.array([3,12,3,5000]))
        np.testing.assert_allclose(heights[:,2],[-.125,-.375])

    def test_average_only_matching_layer_and_break_ties_upward(self):
        bins=np.array([0,0,0,2,2,3,3])
        z=np.array([-.425,-.375,.45,-.38,-.08,-.35,.15])
        score=np.array([13.,8.,3.,4.,20.,5.,5.])
        for order in (slice(None),slice(None,None,-1)):
            h=layer_mean(bins[order],z[order],score[order])
            np.testing.assert_allclose(h[:4],[-.4,np.nan,-.08,.15])
            self.assertTrue(np.isnan(h[4:]).all())

    def test_layers_unsorted_and_no_vertical_bleed(self):
        # A weak overhead echo, a real step, two equally strong competing
        # layers in a broad column, and a thin high return in a separate cell.
        xyz=np.array([[0,0,.8],[0,0,-.4],[0,0,-.35],
                      [.05,0,-.4],[.05,0,-.15],[.05,0,-.1],
                      [.125,0,-.4],[.125,0,-.35],[.125,0,.5],[.125,0,.55],
                      [.175,0,.2]])
        heights,votes=supported_surface(xyz,np.array([3,24,12,3,16,8,15,10,15,10,4]))
        np.testing.assert_allclose(heights,[[0,0,-.4],[.05,0,-.15],[.175,0,.2]])
        np.testing.assert_array_equal(votes,[24,16,4])

    def test_heldout_heights_and_conflict_recovery(self):
        terrain=Mock()
        terrain.crop.return_value=np.zeros(SIZE)
        frames=[]
        for t,level in enumerate([.8,0,.8,0]):
            live=np.full(SIZE,level,dtype=float)
            live[:SIZE//2]=np.nan
            frames.append((t,np.eye(4),live,np.zeros(SIZE)))
        result=metrics(terrain,frames,np.eye(4),1)
        self.assertEqual(result['frames'],3)
        self.assertEqual(result['blocked'],1)
        self.assertEqual(result['live_pct'],50)
        self.assertAlmostEqual(result['fused_pct'],83.33)


class SupportSearchTest(TestCase):
    def setUp(self):
        rng=np.random.default_rng(42)
        self.local=rng.uniform([-2,-1,-.45],[3,2,.9],(1500,3))
        self.votes=rng.integers(3,40,len(self.local))
        self.pose=planar(1.2,2,.1,np.deg2rad(75))
        self.map=apply(self.pose,self.local)
        self.path=self.pose[None,:3,3]

    def test_coarse_to_fine(self):
        field=SupportSearch.build(self.map,self.votes,self.path)
        guesses=field.seeds(self.local)
        candidates=field.optimize(self.local,guesses)
        result,_=field.verify(cKDTree(self.map),self.local,candidates)
        self.assertIsNotNone(result)
        self.assertTrue(close_pose(result[0],self.pose))
        self.assertFalse(field.seeds(self.local[self.local[:,2]<-.3]))

    def test_indistinguishable_rooms_do_not_commit(self):
        other=self.pose.copy()
        other[1,3]+=4.48
        both=np.vstack((self.map,apply(other,self.local)))
        field=SupportSearch.build(both,np.tile(self.votes,2),self.path)
        result,competitors=field.verify(cKDTree(both),self.local,[self.pose,other])
        self.assertEqual(len(competitors),2)
        self.assertIsNone(result)

    def test_fallback_without_counts_or_large_volume(self):
        self.assertIsNone(SupportSearch.build(self.map,None,self.path))
        self.assertIsNone(SupportSearch.build(self.map,self.votes*0+3,self.path))
        self.assertIsNone(SupportSearch.build(self.map*1000,self.votes,self.path))
