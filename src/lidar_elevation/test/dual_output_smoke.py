"""Exercise both map consumers with camera observations and timestamped odometry only."""
import math
import subprocess
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


# Independent reference from the driver's T_base_camera_front matrix.
MOUNT = np.array([[-0.005136160, -0.004160530, 0.999978155],
                  [-0.999702820, -0.023809310, -0.005233810],
                  [0.023830570, -0.999707860, -0.004037010]])
OFFSET = np.array([0.326089820, 0.049371720, -0.037615250])


def stamp(ms):
    return Time(sec=100 + ms // 1000, nanosec=(ms % 1000) * 1000000)


def pose(ms):
    yaw, pitch = ms * 0.0015, 0.12
    c, s = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rotation = np.array([[c*cp, -s, c*sp], [s*cp, c, s*sp], [-sp, 0., cp]])
    origin = np.array([ms * .0005, ms * .0002, .45])
    return rotation, origin


def odometry(ms):
    msg = Odometry(header=Header(stamp=stamp(ms), frame_id='sapphire_odom'),
                   child_frame_id='sapphire_base_link')
    _, t = pose(ms)
    p = msg.pose.pose.position
    p.x, p.y, p.z = t
    cy, sy = math.cos(ms*.00075), math.sin(ms*.00075)
    cp, sp = math.cos(.06), math.sin(.06)
    q = msg.pose.pose.orientation
    q.x, q.y, q.z, q.w = -sy*sp, cy*sp, sy*cp, cy*cp
    return msg


def observation(ms, world_points, frame='stereo_camera'):
    rotation, origin = pose(ms)
    camera_points = ((world_points - origin) @ rotation - OFFSET) @ MOUNT
    header = Header(stamp=stamp(ms), frame_id=frame)
    return point_cloud2.create_cloud_xyz32(header, camera_points.tolist())


def read_fdm(msg):
    assert (msg.width, msg.height) == (46, 60)
    assert msg.row_step == 46 * msg.point_step and len(msg.data) == 60 * msg.row_step
    cells = point_cloud2.read_points(msg)
    np.testing.assert_allclose(cells['x'].reshape(60, 46)[0], -.5 + .1 * np.arange(46), atol=1e-6)
    np.testing.assert_allclose(cells['y'].reshape(60, 46)[:, 0], -2.95 + .1 * np.arange(60), atol=1e-6)
    assert np.isfinite(cells['z']).all() and (cells['height_valid'] == 1).all()
    return cells


def main():
    compact = '--compact' in sys.argv
    rclpy.init()
    node = rclpy.create_node('stereo_map_test')
    odom = node.create_publisher(Odometry, '/sapphire/odometry', qos_profile_sensor_data)
    cloud = node.create_publisher(PointCloud2, '/stereo/elevation_cloud', qos_profile_sensor_data)
    clock = node.create_publisher(Clock, '/clock', 10)
    received = {}
    for topic in ['/local_mapping/depth_world', '/elevation_mapping_node/height_map', '/cloud_height_map', '/elevation_mapping_node/height_map_masked']:
        received[topic] = []
        qos = qos_profile_sensor_data if topic == '/local_mapping/depth_world' else 10
        node.create_subscription(PointCloud2, topic, received[topic].append, qos)
    debug, fdm, loco, masked = received.values()
    proc = subprocess.Popen([sys.argv[1], '--ros-args', '-p', 'use_sim_time:=true',
                             '-p', 'depth_cloud_topic:=/stereo/elevation_cloud',
                             '-p', f'compact_height_map:={str(compact).lower()}',
                             '-p', 'outlier_filter_enabled:=false'])

    def wait_for(check, seconds=5):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert proc.poll() is None, 'mapping process exited'
            if check():
                return True
            rclpy.spin_once(node, timeout_sec=.01)
        return check()

    try:
        assert wait_for(lambda: all(p.get_subscription_count() for p in (odom, cloud, clock)) and
                        all(node.count_publishers(t) for t in received))
        points = np.array([[.88, .05, .15], [.88, -.20, .32]])
        # Stream the initial stationary pose while DDS matches the readers,
        # just as the robot streams odometry before the first stereo frame.
        for ms in range(-6000, -1000, 200):
            initial = odometry(0)
            initial.header.stamp = stamp(ms)
            clock.publish(Clock(clock=stamp(200)))
            odom.publish(initial)
            if wait_for(lambda: fdm and loco and masked and masked[-1].header.stamp == stamp(ms) and fdm[-1].header.stamp == stamp(ms)
                        and loco[-1].header.stamp == stamp(ms), .25):
                break
        else:
            raise AssertionError('initial stationary maps were not delivered')
        # A cloud arrives before its second bracketing pose. No latest-pose fallback.
        odom.publish(odometry(0))
        for seeded in (read_fdm(fdm[-1]), point_cloud2.read_points(loco[-1])):
            if 'observed' in seeded.dtype.names:
                assert (seeded['observed'] == 0).all() and (seeded['filled'] == 1).all()
            assert (seeded['height_valid'] == 1).all()
            np.testing.assert_allclose(seeded['z'], -.38, atol=1e-6)
        initial_mask = point_cloud2.read_points(masked[-1])
        assert (initial_mask['height_valid'] == 0).all()
        assert np.isnan(initial_mask['observation_age']).all()
        masked.clear()
        fdm.clear()
        loco.clear()
        cloud.publish(observation(40, points))
        assert not wait_for(lambda: bool(fdm or loco), .15)
        odom.publish(odometry(80))
        assert wait_for(lambda: all(len(v) == 1 for v in received.values()))
        # The same landmark is now seen from another position and orientation.
        # The second landmark is absent from frame 2, and must remain in both maps.
        odom.publish(odometry(160))
        cloud.publish(observation(120, points[:1]))
        assert wait_for(lambda: all(len(v) == 2 for v in received.values()))
        for msg, shadow in zip(fdm, masked):
            read_fdm(msg)
            assert msg.header == shadow.header
            cells = point_cloud2.read_points(shadow)
            legacy = point_cloud2.read_points(msg)
            seen = cells['height_valid'] == 1
            assert seen.any() and not seen.all()
            assert np.isfinite(cells['observation_age'][seen]).all()
            assert np.isnan(cells['observation_age'][~seen]).all()
            np.testing.assert_array_equal(cells['z'], legacy['z'])
            if not compact:
                np.testing.assert_array_equal(cells['height_valid'], legacy['observed'])
                np.testing.assert_allclose(cells['observation_age'], legacy['observation_age'], equal_nan=True)
        for msg, expected in zip(debug, [points, points[:1]]):
            assert msg.header.frame_id == 'sapphire_odom'
            xyz = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'])
            np.testing.assert_allclose(xyz, expected, atol=2e-6)
        for msg, dims in [(fdm[-1], (46, 60)), (loco[-1], (176, 1))]:
            assert (msg.width, msg.height) == dims and msg.row_step == msg.width * msg.point_step
            assert msg.header.frame_id == 'base_link_fix' and msg.header.stamp == stamp(120)
            samples = point_cloud2.read_points(msg)
            if msg is fdm[-1] and compact:
                assert set(samples.dtype.names) == {'x','y','z','height_valid','ground'}
                continue
            missing = samples['observed'] == 0
            assert missing.any() and (~missing).any()
            prior = samples['filled'] == 1
            assert prior.any() and not (prior & ~missing).any()
            np.testing.assert_allclose(samples['z'][prior], -.38, atol=1e-6)
            assert np.isnan(samples['z'][missing & ~prior]).all()
            assert np.array_equal(samples['height_valid'] > 0, (~missing) | prior)
            observed = samples[samples['observed'] > 0.5]
            _, origin = pose(120)
            y = 120 * .0015
            heading = np.array([[math.cos(y), -math.sin(y)], [math.sin(y), math.cos(y)]])
            for landmark in points:
                xy = (landmark - origin)[:2] @ heading
                near = observed[np.hypot(observed['x'] - xy[0], observed['y'] - xy[1]) < .10]
                assert any(abs(z - (landmark[2] - origin[2])) < .01 for z in near['z'])
        assert 'obs_measured' in [f.name for f in loco[-1].fields]
        if not compact:
            assert 'observation_age' in [f.name for f in fdm[-1].fields]
        cloud.publish(observation(150, points, frame='base_link'))
        odom.publish(odometry(500))  # gap exceeds the interpolation limit
        cloud.publish(observation(190, points))
        assert not wait_for(lambda: len(fdm) > 2 or len(loco) > 2, .2)
        # Move the odometry window with no further depth frames. After a full
        # turn the original landmarks should reappear with their real ages.
        def move_without_cloud(ms, x, yaw, base_z=.45):
            msg = odometry(ms)
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = 0.
            msg.pose.pose.position.z = base_z
            q = msg.pose.pose.orientation
            q.x, q.y, q.z, q.w = 0., 0., math.sin(yaw / 2), math.cos(yaw / 2)
            odom.publish(msg)
            clock.publish(Clock(clock=stamp(ms + 1100)))
            assert wait_for(lambda: fdm[-1].header.stamp == stamp(ms) and
                            loco[-1].header.stamp == stamp(ms))
            return read_fdm(fdm[-1])

        behind = move_without_cloud(5000, 0., math.pi)
        np.testing.assert_allclose(behind['z'], -.38, atol=1e-6)
        restored = move_without_cloud(10000, 0., 2 * math.pi)
        for landmark in points:
            nearby = (np.hypot(restored['x'] - landmark[0], restored['y'] - landmark[1]) < .1)
            match = restored[nearby]
            if not compact:
                match = match[match['observed'] == 1]
                assert (match['observation_age'] > 9.).all()
            assert any(abs(z - (landmark[2] - .45)) < .01 for z in match['z'])
        # Overlap the startup disk and unobserved terrain at a different body
        # height. Their boundary must not draw an arc through the ground prior.
        overlap = move_without_cloud(10500, 2., .4, base_z=.65)
        np.testing.assert_allclose(overlap['z'], -.38, atol=1e-6)
        outside = move_without_cloud(11000, 12., 0.)
        assert np.isnan(point_cloud2.read_points(loco[-1])['z']).all()
        returned = move_without_cloud(12000, 0., 0.)
        for estimated in (outside, returned):
            np.testing.assert_allclose(estimated['z'], -.38, atol=1e-6)
            if not compact:
                assert (estimated['filled'] == 1).all() and (estimated['observed'] == 0).all()
                assert np.isnan(estimated['raw_height']).all()
        assert node.count_subscribers('/sapphire/deskewed') == 0
        print('Two maps, observation history and capture-time camera extrinsics verified.')
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
