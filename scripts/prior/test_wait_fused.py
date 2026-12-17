import io
import unittest
from contextlib import redirect_stderr, redirect_stdout
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Header, String

import wait_fused as gate
from online import message
from terrain import SIZE

SEC = 10**9


def timestamp(ns):
    sec, nano = divmod(ns, SEC)
    return Time(sec=sec, nanosec=nano)


def data():
    o = Odometry(child_frame_id='sapphire_base_link')
    o.header.frame_id = 'sapphire_odom'
    o.pose.pose.orientation.w = 1.
    o.header.stamp = timestamp(2*SEC)
    p = message(Header(frame_id='base_link_fix'), np.zeros(SIZE),
                np.full(SIZE,3), np.zeros(SIZE), -.38)
    return o, p


class WaitFusedTest(unittest.TestCase):
    def run_check(self, *, status='aligned', search='locked', publishers=1, invalid=False,
                  shutdown='Failed to close the session(Error code: -128 )'):
        node = Mock()
        node.count_publishers.return_value = publishers
        node.get_clock().now().nanoseconds = 2_100_000_000
        callbacks = {}
        def subscribe(cls, topic, cb, qos):
            callbacks[topic] = cb
        node.create_subscription.side_effect = subscribe
        odom,frame = data()
        if invalid:
            frame.header.frame_id = 'bad'
        frame.header.stamp.sec = 2
        tick = [0.]
        def spin(*args, **kwargs):
            tick[0] += .1
            frame.header.stamp.nanosec += 1
            callbacks['/sapphire/odometry'](odom)
            callbacks[gate.SEARCH](String(data=search))
            callbacks[gate.STATUS](String(data=status))
            callbacks[gate.FUSED](frame)
        err = io.StringIO()
        with patch.object(gate, 'rclpy') as ros, patch.object(gate, 'time') as clock, \
                redirect_stdout(io.StringIO()), redirect_stderr(err):
            clock.monotonic.side_effect = lambda: tick[0]
            ros.create_node.return_value = node
            ros.spin_once.side_effect = spin
            ros.try_shutdown.side_effect = RuntimeError(shutdown)
            gate.main(['--timeout','.5'])
            self.assertEqual(ros.spin_once.call_count, 3)
            node.destroy_node.assert_called_once()
        self.assertIn('Zenoh', err.getvalue())

    def test_close_timeout_preserves_success(self):
        self.run_check()

    def test_fallback_or_search_never_allows_planning(self):
        for status in ('live_fallback_waiting_trigger','live_fallback','live_fallback_height_conflict'):
            with self.subTest(status=status), self.assertRaisesRegex(SystemExit,'未启动规划器'):
                self.run_check(status=status)
        with self.assertRaisesRegex(SystemExit,'searching'):
            self.run_check(search='searching')

    def test_close_timeout_preserves_failure(self):
        with self.assertRaisesRegex(SystemExit, '多个发布者'):
            self.run_check(publishers=2)
        with self.assertRaisesRegex(ValueError, '坐标系'):
            self.run_check(invalid=True)

    def test_other_shutdown_errors_are_fatal(self):
        with self.assertRaisesRegex(RuntimeError, 'other failure'):
            self.run_check(shutdown='other failure')

    def test_navigation_requires_aligned_depth_taps_and_history(self):
        s = gate.Ready(SimpleNamespace(height_topic=gate.FUSED,stage='navigation',
                                       input_max_age=.7,sync_tolerance=.06))
        s.report(gate.SEARCH,'locked')
        s.report(gate.STATUS,'aligned')
        odom,p = data()
        s.receive('odom',odom)
        for ns in (1900000000,1950000000,2000000000):
            p.header.stamp = timestamp(ns)
            s.receive('height',p)
        d = Image(header=Header(frame_id='camera'),encoding='16UC1',width=1,height=1,
                  step=2,data=[1,0])
        for i in range(3,-1,-1):
            d.header.stamp = timestamp(2*SEC-i*300000000)
            s.receive('depth',d)
        history = SimpleNamespace(header=odom.header, sample_stamps=[
            timestamp(2*SEC-i*50000000) for i in range(10)],state=np.zeros(1820),wheel_history=[-1]*40)
        history.header.frame_id = 'sapphire_base_link'
        history.state[3::182] = 1.
        self.assertFalse(s.ready(2*SEC))
        s.receive('history',history)
        self.assertTrue(s.ready(2*SEC))
        self.assertFalse(s.ready(3*SEC))
        s.streams['history'][0] -= 100000000
        self.assertFalse(s.ready(2*SEC))
        s.streams['history'][0] += 100000000
        s.streams['depth'][0] -= 66_600_000
        self.assertTrue(s.ready(2*SEC))
        s.streams['depth'][0] -= 20_000_000
        self.assertFalse(s.ready(2*SEC))
        s.streams['depth'].popleft()
        self.assertFalse(s.ready(2*SEC))
        history.sample_stamps[-1].nanosec += 10000
        with self.assertRaises(ValueError):
            s.receive('history',history)
        s.report(gate.STATUS,'live_fallback')
        self.assertFalse(s.streams['height'])

    def test_ground_or_duplicate_frames_do_not_count(self):
        s = gate.Ready(SimpleNamespace(height_topic=gate.FUSED,stage='perception',
                                       input_max_age=.7,sync_tolerance=.06))
        s.report(gate.SEARCH,'locked')
        s.report(gate.STATUS,'aligned')
        odom,p = data()
        s.receive('odom',odom)
        p.header.stamp = timestamp(2*SEC)
        for _ in range(4):
            s.receive('height',p)
        self.assertFalse(s.ready(2*SEC))
        s.receive('height',message(p.header,np.zeros(SIZE),np.zeros(SIZE),np.zeros(SIZE),-.38))
        self.assertFalse(s.streams['height'])
