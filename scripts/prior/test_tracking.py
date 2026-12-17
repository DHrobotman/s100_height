import json
from unittest import TestCase
from unittest.mock import Mock
from types import SimpleNamespace

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header

from terrain import planar
from tracking import Tracking
from relocalize import observable
import test_alignment_lock


def correction(t,x):
    tr=TransformStamped(child_frame_id='sapphire_odom')
    tr.header.frame_id='sapphire_map'
    tr.header.stamp.sec,tr.header.stamp.nanosec=divmod(t,10**9)
    tr.transform.translation.x=float(x)
    tr.transform.rotation.w=1.
    return tr


class TrackingTest(TestCase):
    def setUp(self):
        self.node=Mock()
        self.node.create_publisher.side_effect=lambda *a: Mock(get_subscription_count=Mock(return_value=2))
        self.graph=Tracking(self.node,'loop')

    def test_anchor_causal_lookup_and_jump_latch(self):
        graph=self.graph
        fit=planar(1,2,.1,1.57)
        self.assertFalse(graph.lock(10**9,fit,.92))
        graph.update(correction(10**9,.5))
        graph.update(correction(2*10**9,.6))
        self.assertTrue(graph.lock(10**9,fit,.92))
        np.testing.assert_allclose(graph.transform(10**9,np.eye(4),fit),fit)
        self.assertIsNone(graph.transform(1_500_000_000,np.eye(4),fit))
        expected=fit@planar(.1,0,0,0)
        np.testing.assert_allclose(graph.transform(2*10**9,np.eye(4),fit,True),expected)
        graph.update(correction(3*10**9,1.2))
        self.assertIsNone(graph.transform(3*10**9,np.eye(4),fit,True))
        self.assertTrue(graph.jump)
        self.assertIsNone(graph.transform(2*10**9,np.eye(4),fit))
        graph.reset()
        self.assertIsNone(graph.at(3*10**9))
        self.assertIsNone(graph.anchor)

    def test_pose_frame_invalid(self):
        m=correction(42,0.)
        m.header.frame_id='map'
        self.graph.update(m)
        m.header.frame_id='sapphire_map'
        m.transform.rotation.w=0.
        self.graph.update(m)
        self.assertIsNone(self.graph.at(42))

    def test_factor_is_not_applied_twice(self):
        graph=Tracking(self.node,'prior_pgo')
        graph.update(correction(10**9,.5))
        fit=planar(1,2,0,1.57)
        self.assertTrue(graph.lock(10**9,fit,.92))
        anchor=graph.anchor.copy()
        measured=fit@planar(.07,0,0,0)
        recording=SimpleNamespace(node_name='rosbag2_recorder')
        self.node.get_subscriptions_info_by_topic.return_value=[recording]
        self.assertFalse(graph.submit(10**9,measured,.95))
        self.node.get_subscriptions_info_by_topic.return_value.append(SimpleNamespace(node_name='sapphire_ros'))
        self.assertFalse(graph.submit(10**9,measured,.81))
        self.assertTrue(graph.submit(10**9,measured,.95))
        self.assertFalse(graph.submit(10**9,measured,.95))
        msg=graph.observations.publish.call_args.args[0]
        self.assertAlmostEqual(msg.pose.pose.position.x,.57)
        np.testing.assert_array_equal(graph.anchor,anchor)
        self.assertEqual(graph.backend_status(),'submitted')
        graph.diagnostics(DiagnosticArray(status=[DiagnosticStatus(name='sapphire/odometry',values=[
            KeyValue(key='pcd_prior_last_stamp_ns',value='1000000000'),
            KeyValue(key='pcd_prior_last_accepted',value='1')])]))
        self.assertEqual(graph.backend_status(),'accepted')
        graph.update(correction(2*10**9,.57))
        np.testing.assert_allclose(graph.transform(2*10**9,np.eye(4),fit),measured)

    def test_degenerate_geometry(self):
        rng=np.random.default_rng(123)
        a=rng.uniform(-2.,2.,(800,3))
        a[:,2]=0
        self.assertFalse(observable(a))
        a[:250,0]=1.
        a[:250,2]=rng.uniform(-1.,1.,250)
        self.assertFalse(observable(a))
        a[250:500,1]=1.
        a[250:500,2]=rng.uniform(-1.,1.,250)
        self.assertTrue(observable(a))

    def test_output_follows_graph_and_preserves_live_on_jump(self):
        fixture=test_alignment_lock.AlignmentLockTest()
        fixture.setUp()
        f=fixture.f
        f.tracking=self.graph
        self.graph.update(correction(1_900_000_000,.5))
        fixture.lock()
        hdr=Header(frame_id='base_link_fix')
        for sec,x,status in [(2,.6,'aligned'),(3,1.2,'live_fallback_pgo_jump')]:
            self.graph.update(correction(sec*10**9,x))
            hdr.stamp.sec=sec
            f.emit(hdr,np.full(2760,.18),np.zeros(2760))
            self.assertEqual(f.status,status)
        self.assertAlmostEqual(f.terrain.crop.call_args.args[0][0,3],.1)
        self.assertEqual(f.terrain.crop.call_count,1)
        data=f.pubs['fused'].publish.call_args.args[0].data
        self.assertTrue(np.all(np.frombuffer(data,'<f4').reshape(-1,7)[:,5]==2))
        metrics=json.loads(self.graph.metrics.publish.call_args.args[0].data)
        self.assertEqual(metrics['overlap'],2760)
