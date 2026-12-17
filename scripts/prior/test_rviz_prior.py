import unittest

import numpy as np
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from rviz_prior import prior_in_map, visible_points, state_label, GREEN, CONFLICT
from terrain import apply


def transform(name, xyz, angles):
    m = TransformStamped(child_frame_id='sapphire_odom')
    m.header.frame_id = name
    tr = m.transform
    tr.translation.x, tr.translation.y, tr.translation.z = map(float, xyz)
    q = Rotation.from_euler('xyz', angles).as_quat()
    tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w = map(float, q)
    a = np.eye(4)
    a[:3,:3] = Rotation.from_quat(q).as_matrix()
    a[:3,3] = xyz
    return m, a


class ViewTest(unittest.TestCase):
    def test_height_boundary_and_recovery(self):
        xyz = np.array([[1,0,1.], [0,0,1.01], [0,0,-1.5]])
        initial = xyz.copy()
        base = np.eye(4)
        np.testing.assert_array_equal(visible_points(xyz,base,np.eye(4)), [True,False,True])
        base[2,3] = -.1
        self.assertTrue(visible_points(xyz,base,np.eye(4)).all())
        np.testing.assert_array_equal(xyz,initial)

    def test_local_grid_is_clear(self):
        body = np.array([[4.,2.95,.6],[-.5,-2.95,-.45],[4.2,2.,.4],[1.,3.1,1.1]])
        _, base = transform('base_link_fix', [1,0,0], [.1,0,1.2])
        xyz = apply(np.linalg.inv(base),body)
        np.testing.assert_array_equal(visible_points(xyz,base,np.eye(4),True),
                                      [False,False,True,False])
        np.testing.assert_array_equal(visible_points(xyz,base,np.eye(4)),
                                      [True,True,True,False])

    def test_tilt_and_registration(self):
        current,a = transform('map', [2,1,3], [.03,.1,1.8])
        prior,b = transform('prior_map', [0,-2,1], [.02,-.06,.8])
        _,base = transform('base_link_fix', [0,1,-.2], [.1,.2,.3])
        pose = prior_in_map(current,prior)
        np.testing.assert_allclose(pose@b,a,atol=1e-10)
        points = np.array([[10.,5.,.1],[-10.,-3.,.1],[0.,0.,.1]])
        expected = apply(base,apply(a,apply(np.linalg.inv(b),points)))[:,2] <= 1.
        self.assertTrue(expected.any() and not expected.all())
        np.testing.assert_array_equal(visible_points(points,base,pose),expected)

    def test_last_request_is_distinct_from_active_fit(self):
        for state in ('searching','refining','confirming','timeout','rejected','failed'):
            label,color=state_label('aligned',True,state)
            self.assertIn(state.upper(),label)
            self.assertIn('PCD + LIVE',label)
            self.assertNotEqual(color,GREEN)
        self.assertIn('WAIT TRIGGER',state_label('live_fallback_waiting_trigger',False)[0])

    def test_conflict_is_not_success(self):
        for status,tf in [(CONFLICT,True),('live_fallback',False),('aligned',False)]:
            self.assertNotEqual(state_label(status,tf)[1], GREEN)
        self.assertEqual(state_label('aligned', True)[1], GREEN)
