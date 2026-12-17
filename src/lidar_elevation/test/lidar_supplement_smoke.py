"""Verify dual-LiDAR /sapphire/elevation_cloud supplements stereo blind spots,
handles out-of-order midpoint timestamps monotonically, and filters overhangs."""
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


MOUNT = np.array([[-0.005136160, -0.004160530, 0.999978155],
                  [-0.999702820, -0.023809310, -0.005233810],
                  [0.023830570, -0.999707860, -0.004037010]])
OFFSET = np.array([0.326089820, 0.049371720, -0.037615250])


def stamp(ms):
    return Time(sec=100 + ms // 1000, nanosec=(ms % 1000) * 1000000)


def odometry(ms, x=0.0, y=0.0, z=0.45, yaw=0.0):
    msg = Odometry(header=Header(stamp=stamp(ms), frame_id='sapphire_odom'),
                   child_frame_id='sapphire_base_link')
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
    msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
    return msg


def stereo_cloud(ms, world_points):
    origin = np.array([0.0, 0.0, 0.45])
    camera_points = ((world_points - origin) - OFFSET) @ MOUNT
    return point_cloud2.create_cloud_xyz32(
        Header(stamp=stamp(ms), frame_id='stereo_camera'),
        camera_points.tolist())


def lidar_odom_cloud(ms, world_points):
    return point_cloud2.create_cloud_xyz32(
        Header(stamp=stamp(ms), frame_id='sapphire_odom'),
        world_points.tolist())


def main():
    rclpy.init()
    node = rclpy.create_node('lidar_supplement_test')
    odom_pub = node.create_publisher(Odometry, '/sapphire/odometry', qos_profile_sensor_data)
    depth_pub = node.create_publisher(PointCloud2, '/stereo/rgb_pointcloud', qos_profile_sensor_data)
    lidar_pub = node.create_publisher(PointCloud2, '/sapphire/elevation_cloud', qos_profile_sensor_data)
    clock_pub = node.create_publisher(Clock, '/clock', 10)

    fdm_msgs = []
    loco_msgs = []
    lidar_dbg_msgs = []
    node.create_subscription(PointCloud2, '/elevation_mapping_node/height_map', fdm_msgs.append, 10)
    node.create_subscription(PointCloud2, '/cloud_height_map', loco_msgs.append, 10)
    node.create_subscription(PointCloud2, '/local_mapping/lidar_world', lidar_dbg_msgs.append, qos_profile_sensor_data)

    projected = '--project' in sys.argv
    proc = subprocess.Popen([
        sys.argv[1], '--ros-args',
        '-p', 'use_sim_time:=true',
        '-p', 'project_fdm_pose:='+str(projected).lower(),
        '-p', 'outlier_filter_enabled:=true',
        '-p', 'grid_outlier_min_neighbors:=1',
    ])

    def wait_for(check, seconds=5.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert proc.poll() is None, 'mapping process exited unexpectedly'
            if check():
                return True
            rclpy.spin_once(node, timeout_sec=0.01)
        return check()

    try:
        assert wait_for(lambda: all(
            p.get_subscription_count() >= 1
            for p in (odom_pub, depth_pub, lidar_pub, clock_pub)
        ))

        # Seed startup pose and odometry history covering [0, 200] ms.
        for ms in range(-2000, -400, 200):
            clock_pub.publish(Clock(clock=stamp(200)))
            odom_pub.publish(odometry(ms))
            if wait_for(lambda: len(fdm_msgs) >= 1 and len(loco_msgs) >= 1, 0.2):
                break
        for ms in range(0, 220, 20):
            odom_pub.publish(odometry(ms, z=.50 if projected and ms>=160 else .45))
        rclpy.spin_once(node, timeout_sec=0.05)
        fdm_msgs.clear()
        loco_msgs.clear()

        # 1) Stereo arrives FIRST at t=140 ms with a dense forward patch at x=1.0, y=0.0, z=0.25 (rel -0.20)
        stereo_patch = np.array([
            [1.00 + dx * 0.03, 0.00 + dy * 0.03, 0.25]
            for dx in (-1, 0, 1) for dy in (-1, 0, 1)
        ])
        depth_pub.publish(stereo_cloud(140, stereo_patch))
        # First capture stays unchanged in both modes. Receive
        # both stereo-only messages before counting the next pair.
        assert wait_for(lambda: fdm_msgs and loco_msgs
                        and fdm_msgs[-1].header.stamp == stamp(140)
                        and loco_msgs[-1].header.stamp == stamp(140))

        # 2) Dual-LiDAR arrives SECOND with midpoint stamp t=100 ms (< 140 ms!):
        #    - Rear blind-spot terrain at x=-0.40, y=0.0, z=0.15 (rel -0.30, inside both FDM and loco [-0.5..1.0])
        #      Wait: self_filter_x_min is -0.48, so use rear x=-0.50 for FDM and side y=-1.50 for FDM,
        #      plus forward-right blind-spot x=0.20, y=-0.45, z=0.15 (outside self_filter y_min=-0.36, inside loco!)
        #    - Overhanging doorframe cluster at x=0.80, y=0.50, z=1.35 (rel +0.90 < spatial_max_height 1.20,
        #      but > HeightFilter ramp cap 0.50 m -> must be rejected by lidar_height_filter!)
        lidar_points = []
        # Lateral/rear blind-spot scan rings (spaced 0.11 m apart -> fails stereo's 0.10 m filter,
        # while every point in a 4-point segment has >=2 neighbors within LiDAR's 0.25 m radius filter!)
        for k in (-1.5, -0.5, 0.5, 1.5):
            lidar_points.append([-0.50, k * 0.11, 0.20])         # rear blind spot in FDM (-0.5, 0)
            lidar_points.append([0.20 + k * 0.11, -1.50, 0.15])  # right blind spot in FDM
            lidar_points.append([0.20 + k * 0.11, -0.40, 0.15])  # side blind spot inside loco & FDM
            lidar_points.append([0.80 + k * 0.05, 0.50, 1.35])   # overhang (+0.90 m above base)
        lidar_dbg_msgs.clear()
        fdm_count_before = len(fdm_msgs)
        loco_count_before = len(loco_msgs)
        lidar_pub.publish(lidar_odom_cloud(100, np.array(lidar_points)))

        assert wait_for(lambda: len(fdm_msgs) > fdm_count_before
                        and len(loco_msgs) > loco_count_before
                        and len(lidar_dbg_msgs) >= 1)

        # The projected FDM view may advance to the measured +20 ms pose.
        assert fdm_msgs[-1].header.stamp == stamp(160 if projected else 140)
        assert loco_msgs[-1].header.stamp == stamp(140)

        # Overhang cluster at z=1.35 must be stripped by lidar_height_filter before fusion.
        dbg_xyz = point_cloud2.read_points_numpy(lidar_dbg_msgs[-1], field_names=['x', 'y', 'z'])
        assert len(dbg_xyz) == 12, f'expected 12 ground/step LiDAR points after overhang filter, got {len(dbg_xyz)}'
        assert np.all(dbg_xyz[:, 2] < 0.30)

        fdm_cells = point_cloud2.read_points(fdm_msgs[-1])
        obs_fdm = fdm_cells[fdm_cells['observed'] == 1]

        dz = .05 if projected else 0.
        if projected:
            assert abs(float(obs_fdm['observation_age'].min())-.02) < .001

        # Stereo forward patch still present (rel z = 0.25 - 0.45 = -0.20)
        near_front = obs_fdm[np.hypot(obs_fdm['x'] - 1.0, obs_fdm['y'] - 0.0) < 0.12]
        assert len(near_front) >= 1 and np.any(np.abs(near_front['z'] + dz - (-0.20)) < 0.02)

        # Rear LiDAR blind-spot patch present in FDM at x=-0.50 (rel z = 0.20 - 0.45 = -0.25)
        near_rear = obs_fdm[np.hypot(obs_fdm['x'] - (-0.50), obs_fdm['y'] - 0.0) < 0.15]
        assert len(near_rear) >= 1 and np.any(np.abs(near_rear['z'] + dz - (-0.25)) < 0.02)

        # Lateral LiDAR blind-spot patch present in FDM at y=-1.50 (rel z = 0.15 - 0.45 = -0.30)
        near_side = obs_fdm[np.hypot(obs_fdm['x'] - 0.20, obs_fdm['y'] - (-1.50)) < 0.15]
        assert len(near_side) >= 1 and np.any(np.abs(near_side['z'] + dz - (-0.30)) < 0.02)

        # Side blind-spot patch also present in locomotion map at x=0.20, y=-0.40
        loco_cells = point_cloud2.read_points(loco_msgs[-1])
        obs_loco = loco_cells[loco_cells['observed'] == 1]
        near_loco = obs_loco[np.hypot(obs_loco['x'] - 0.20, obs_loco['y'] - (-0.40)) < 0.12]
        assert len(near_loco) >= 1 and np.any(np.abs(near_loco['z'] - (-0.30)) < 0.02)

        # No overhang contamination at (0.80, 0.50)
        overhang_fdm = obs_fdm[np.hypot(obs_fdm['x'] - 0.80, obs_fdm['y'] - 0.50) < 0.15]
        assert len(overhang_fdm) == 0

        print('Dual-LiDAR elevation supplement verified: out-of-order fusion, blind-spot fill, overhang filter.')
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
