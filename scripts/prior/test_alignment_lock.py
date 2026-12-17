import time
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock,patch

import numpy as np
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from online import Fusion, SIZE, consistent_view
from terrain import XY, planar
from walls import WallMap
from benchmark_relocalize import scan


class AlignmentLockTest(TestCase):
    def test_bias_scope(self):
        node=Mock()
        for mode,strategy,enabled in [('hybrid','manual',False),('prior','manual',True),
                                      ('live','manual',True),('hybrid','loop',True),
                                      ('hybrid','prior_pgo',True)]:
            args=SimpleNamespace(scene=Path('sample'),mode=mode,initial=None,
                                 map_from_odom=None,ground=-.38,strategy=strategy,
                                 height_bias=enabled)
            with self.subTest(mode=mode,strategy=strategy), patch('online.Terrain'), \
                    patch('online.RouteSearch'), patch('online.ThreadPoolExecutor'), \
                    patch('online.read_pcd',return_value=(np.zeros((2,3)),None)):
                self.assertIsNone(Fusion(node,args).bias)

    def setUp(self,auto=False):
        args=SimpleNamespace(scene=Path('sample'),mode='hybrid',initial=None,
                             map_from_odom=None,ground=-.38,relocalize_timeout=20.,
                             auto_relocalize=auto)
        node=Mock()
        node.create_publisher.side_effect=lambda *a: Mock(get_subscription_count=Mock(return_value=0))
        with patch('online.Terrain'),patch('online.RouteSearch'),patch('online.read_pcd',return_value=(np.zeros((2,3)),None)),patch('online.ThreadPoolExecutor'):
            self.f=Fusion(node,args)
        self.f.poses.append((1_000_000_000,))
        self.f.terrain.crop.return_value=np.zeros(SIZE)
        self.f.pose=Mock(return_value=np.eye(4))

    def finish(self,sec,generation=None,fit=np.eye(4)):
        job=Future()
        if isinstance(fit,Exception):
            job.set_exception(fit)
        else:
            job.set_result(None if fit is None else (fit,.94))
        self.f.submitted=time.monotonic()
        self.f.job=(self.f.generation if generation is None else generation,round(sec*1e9),np.eye(4),job)
        self.f.poll_match()

    def trigger(self):
        self.assertTrue(self.f.relocalize(None,Trigger.Response()).success)
        self.assertIsNotNone(self.f.lidar_sub)
        self.assertEqual(self.f.search_state,'searching')

    def lock(self):
        self.trigger()
        self.f.poses.append((2_000_000_000,))
        self.finish(1.1)
        self.assertIsNone(self.f.align)
        self.assertEqual(self.f.search_state,'confirming')
        self.finish(1.9)
        self.assertIsNone(self.f.deadline)
        self.assertEqual(self.f.search_state,'locked')
        np.testing.assert_array_equal(self.f.align,np.eye(4))

    def feed(self,t):
        m=scan(np.ones((100,3)))
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(t,10**9)
        self.f.match(m)

    def test_startup_and_timeout_without_scans(self):
        self.assertIsNotNone(self.f.lidar_sub)
        self.f.emit(Header(),np.zeros(SIZE),np.zeros(SIZE))
        self.assertEqual(self.f.status,'live_fallback_waiting_trigger')
        self.assertFalse(self.f.refine(None,Trigger.Response()).success)
        self.trigger()
        self.feed(1_000_000_000)
        self.f.worker.submit.assert_not_called()
        self.f.deadline=0.
        self.f.poll_match()
        self.assertEqual(self.f.search_state,'timeout')
        self.assertIsNotNone(self.f.lidar_sub)
        self.assertIsNone(self.f.align)

    def test_auto_first_lock_motion_idle_confirmation_and_reset(self):
        self.setUp(auto=True)
        f=self.f
        self.assertEqual(f.search_state,'searching')
        self.assertEqual(f.deadline,np.inf)
        self.assertIsNotNone(f.lidar_sub)
        f.reset()
        self.assertEqual(f.search_state,'searching')
        for sec,x,yaw,submitted in [(1.,0.,0.,True),(1.5,.1,.1,False),
                                    (1.8,.31,0.,True),(2.,.31,.18,True),
                                    (3.,.31,.18,False),(4.1,.31,.18,True)]:
            f.pose.return_value=planar(x,0,0,yaw)
            self.feed(round(sec*1e9))
            self.assertEqual(f.job is not None,submitted)
            if submitted:
                self.finish(sec,fit=None)
        f.poses.append((7_000_000_000,))
        for sec in (6.2,6.3):
            self.feed(round(sec*1e9))
            self.assertIsNotNone(f.job)
            self.finish(sec)
        self.assertFalse(f.auto_pending)
        self.assertEqual(f.search_state,'locked')
        f.worker.submit.reset_mock()
        self.feed(11_000_000_000)
        f.reset()
        self.feed(12_000_000_000)
        f.worker.submit.assert_not_called()
        self.assertEqual(f.search_state,'odom_reset')
        self.assertIsNone(f.deadline)
        self.trigger()
        self.assertTrue(np.isfinite(f.deadline))

    def test_no_timeout_or_background_icp_after_lock(self):
        self.lock()
        self.f.pose.return_value[0,3]=2.
        for sec,level,status in [(10,0.,'aligned'),(11,.4,'live_fallback_height_conflict'),
                                 (12,0.,'aligned'),(600,0.,'aligned')]:
            h=Header(frame_id='base_link_fix')
            h.stamp.sec=sec
            self.f.emit(h,np.full(SIZE,level),np.zeros(SIZE))
            self.assertEqual(self.f.status,status)
            self.feed(sec*10**9)
            np.testing.assert_array_equal(self.f.align,np.eye(4))
        self.assertEqual(len(self.f.cache),2)
        self.f.worker.submit.assert_not_called()
        self.assertEqual(self.f.terrain.crop.call_args.args[0][0,3],2.)
        self.assertEqual(self.f.pubs['fused'].publish.call_count,4)

    def test_box_front_does_not_shorten_top_and_conflict_still_falls_back(self):
        self.lock()
        f = self.f
        f.args.ground = -.50
        # 1 m long, 60 cm wide, 40 cm high. Only the front row is visible.
        x, y = XY.T
        box = (x > 1.05) & (x < 2.05) & (abs(y) < .30)
        front = box & (x < 1.15)
        self.assertEqual((box.sum(), front.sum()), (60, 6))
        prior = np.full(SIZE, f.args.ground)
        prior[box] += .40
        prior[:3] = [np.nan, -.40, -.50]
        f.terrain.crop.return_value = prior
        live = prior.copy()
        live[box] = np.nan
        live[front] = -.40
        # Unmapped return, low step, new drop and additional obstacle.
        live[:4] = [-.20, -.50, -.75, -.15]
        h = Header(frame_id='base_link_fix')
        def emit(i, values):
            h.stamp.sec, h.stamp.nanosec = divmod(2_000_000_000+i*100_000_000, 10**9)
            f.emit(h, values, np.where(np.isfinite(values), 0., np.nan))
            msg = f.pubs['fused'].publish.call_args.args[0]
            return np.frombuffer(msg.data, '<f4').reshape(SIZE, -1)
        for i in range(5):
            grid = emit(i, live)
            self.assertEqual(f.status, 'aligned')
            np.testing.assert_allclose(grid[box, 2], -.10)
            np.testing.assert_array_equal(grid[box, 5], 1)
        np.testing.assert_allclose(grid[:4, 2], [-.20, -.40, -.75, -.15])
        np.testing.assert_array_equal(grid[:4, 5], [2, 1, 5, 4])
        fallback = emit(5, np.full(SIZE, -.85))
        self.assertEqual(f.status, 'live_fallback_height_conflict')
        np.testing.assert_allclose(fallback[box, 2], -.85)
        np.testing.assert_array_equal(fallback[box, 5], 2)
        recovered = emit(6, live)
        self.assertEqual(f.status, 'aligned')
        np.testing.assert_allclose(recovered[box, 2], -.10)

    def test_static_wall_veto_and_live_wall_during_fallback(self):
        self.lock()
        f = self.f
        xyz = np.array([[1.02,y,z] for y in np.arange(-.95,1,.1)
                       for z in np.arange(-.35,.86,.1)])
        f.wall_map = WallMap(xyz)
        f.terrain.crop.return_value = np.full(SIZE, -.38)
        h = Header(frame_id='base_link_fix')
        h.stamp.sec = 2
        m = scan(xyz+[1.,0.,0.])
        m.header.stamp.sec = 2
        f.match(m)
        def check(nsec, level):
            h.stamp.nanosec = nsec
            f.emit(h, np.full(SIZE,level), np.zeros(SIZE))
            msg = f.pubs['fused'].publish.call_args.args[0]
            return np.frombuffer(msg.data, '<f4').reshape(SIZE, -1)
        first = check(0, -.38)
        static, lidar = first[:,5]==6, first[:,5]==7
        self.assertTrue(static.any() and lidar.any())
        np.testing.assert_equal(first[static | lidar,2], 1.)
        blocked = check(100000000, .2)
        self.assertEqual(f.status, 'live_fallback_height_conflict')
        np.testing.assert_equal(blocked[static,5], 2)
        np.testing.assert_equal(blocked[lidar,5], 7)
        expired = check(400000000, -.38)
        np.testing.assert_equal(expired[static,5], 6)
        self.assertFalse((expired[:,5]==7).any())

    def test_manual_restart_and_stale_job(self):
        self.lock()
        self.trigger()
        old=self.f.generation
        self.trigger()
        self.f.poses.append((3_000_000_000,))
        new=planar(2,0,.1,1.)
        self.finish(2.1,old)
        self.assertIsNone(self.f.proposal)
        self.finish(2.2,fit=new)
        np.testing.assert_array_equal(self.f.align,np.eye(4))
        self.f.emit(Header(),np.zeros(SIZE),np.zeros(SIZE))
        self.assertEqual(self.f.status,'aligned')
        self.finish(2.5,fit=new)
        np.testing.assert_array_equal(self.f.align,new)

    def test_vertical_correction_is_local_and_reset_on_new_lock(self):
        self.lock()
        h=Header(frame_id='base_link_fix')
        live=np.full(SIZE,-.38)
        live[0]=np.nan
        for i in range(101):
            h.stamp.sec,h.stamp.nanosec=divmod(2_000_000_000+i*100_000_000,10**9)
            self.f.terrain.crop.return_value=np.full(SIZE,-.38-.002*i)
            self.f.emit(h,live,np.zeros(SIZE))
        self.assertAlmostEqual(self.f.bias.shift,.20)
        out=self.f.pubs['fused'].publish.call_args.args[0]
        grid=np.frombuffer(out.data,'<f4').reshape(SIZE,-1)
        self.assertAlmostEqual(grid[0,2],-.38)
        self.assertEqual(grid[0,5],1)
        np.testing.assert_array_equal(self.f.align,np.eye(4))
        self.assertEqual(self.f.tf_pub.publish.call_args.args[0].transform.translation.z,0.)
        self.f.worker.submit.assert_not_called()
        self.trigger()
        self.f.poses.append((13_000_000_000,))
        self.finish(12.3)
        self.finish(12.7)
        self.assertEqual(self.f.bias.shift,0.)
        self.assertIsNone(self.f.bias.previous)

    def test_preserve_previous_on_miss_exception_and_late_result(self):
        self.lock()
        previous=self.f.align
        evidence=self.f.lower
        self.trigger()
        self.finish(2.,fit=None)
        self.finish(2.,fit=RuntimeError('matcher failed'))
        self.assertEqual(self.f.search_state,'failed')
        self.trigger()
        self.f.deadline=0.
        self.finish(2.)
        self.assertEqual(self.f.search_state,'timeout')
        self.assertIs(self.f.align,previous)
        self.assertIs(self.f.lower,evidence)

    def test_refine_requires_two_recent_frames_and_keeps_old_fit_on_rejection(self):
        self.lock()
        previous=self.f.align
        self.feed(1_900_000_000)
        self.feed(1_900_000_000)
        self.assertFalse(self.f.refine(None,Trigger.Response()).success)
        self.feed(2_000_000_000)
        with patch('online.time.monotonic',return_value=time.monotonic()+1.):
            self.assertFalse(self.f.refine(None,Trigger.Response()).success)
        self.assertTrue(self.f.refine(None,Trigger.Response()).success)
        self.assertFalse(self.f.refine(None,Trigger.Response()).success)
        self.finish(2.,fit=None)
        self.assertEqual(self.f.search_state,'rejected')
        self.assertIs(self.f.align,previous)
        self.assertTrue(self.f.refine(None,Trigger.Response()).success)
        new=planar(.05,0,0,0)
        self.finish(2.,fit=new)
        np.testing.assert_array_equal(self.f.align,new)
        self.assertFalse(self.f.cache)

    def test_odom_reset_cannot_reuse_transform_or_restart_icp(self):
        self.lock()
        self.trigger()
        old=self.f.generation
        self.f.reset()
        self.f.reset()
        self.finish(2.,old)
        self.assertIsNone(self.f.align)
        self.assertTrue(self.f.odom_invalid)
        self.assertIsNotNone(self.f.lidar_sub)
        self.f.emit(Header(),np.zeros(SIZE),np.zeros(SIZE))
        self.assertEqual(self.f.status,'live_fallback_odom_reset')
        self.trigger()
        self.assertIsNone(self.f.align)

    def test_support_group_rejects_walk_and_late_vote(self):
        self.f.confirmations=3
        self.trigger()
        for sec,x in [(1.1,0.),(1.3,.05),(1.5,.10),(1.7,4.5),(3.,4.5),(4.3,4.5)]:
            self.f.poses.append((round(sec*1e9),))
            self.finish(sec,fit=planar(x,0,0,0))
            self.assertIsNone(self.f.align)
        self.f.poses.append((4_500_000_000,))
        self.finish(4.5,fit=planar(4.5,0,0,0))
        self.assertEqual(self.f.search_state,'locked')
        np.testing.assert_allclose(self.f.align,planar(4.5,0,0,0))
        self.feed(4_600_000_000)
        self.f.worker.submit.assert_not_called()

    def test_orientation_at_edge_of_height_map(self):
        self.assertFalse(consistent_view(np.eye(4),planar(0.,0.,0.,.03)))
        self.assertTrue(consistent_view(np.eye(4),planar(0.,0.,0.,.01)))
        self.assertFalse(consistent_view(np.eye(4),planar(0.,0.,0.,.01) @ planar(.07,0,0,0)))
