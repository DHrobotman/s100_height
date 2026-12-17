"""Run with a private ROS_DOMAIN_ID; argument is the mapping node executable."""
import math
import os
import subprocess
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

assert os.environ.get('ROS_DOMAIN_ID') == '173', 'Use isolated test domain 173'
rclpy.init()
node = rclpy.create_node('elevation_smoke')
received = []
sub = node.create_subscription(PointCloud2, '/project3_test/map', received.append, 10)
pub = node.create_publisher(PointCloud2, '/project3_test/cloud', qos_profile_sensor_data)
br = StaticTransformBroadcaster(node)
tf = TransformStamped()
tf.header.stamp = node.get_clock().now().to_msg()
tf.header.frame_id = 'sapphire_odom'
tf.child_frame_id = 'sapphire_base_link'
tf.transform.rotation.w = 1.0
br.sendTransform(tf)
compact = '--compact' in sys.argv[2:]
proc = subprocess.Popen([sys.argv[1], '--ros-args',
    '-p', 'compact_height_map:=' + str(compact).lower(),
    '-p', 'outlier_filter_enabled:=false',
    '-p', 'spatial_history_enabled:=false',
    '-p', 'mean_fill_enabled:=false',
    '-p', 'height_filter_origin_frame:=sapphire_base_link',
    '-p', 'cloud_topic:=/project3_test/cloud', '-p', 'map_length:=4.0',
    '-p', 'resolution:=0.2', '-p', 'scan_window_seconds:=0.6',
    '-r', '/elevation_mapping_node/height_map:=/project3_test/map'])
try:
    start = time.monotonic()
    while time.monotonic()-start < 3:
        h = Header(stamp=node.get_clock().now().to_msg(), frame_id='sapphire_odom')
        pub.publish(point_cloud2.create_cloud_xyz32(h, [(1., 0., .2), (-1., 0., .4)]))
        rclpy.spin_once(node, timeout_sec=.05)
        assert proc.poll() is None, 'node exited'
    assert received, 'no map received'
    assert received[-1].point_step == (16 if compact else 48)
    assert {'x', 'y', 'z', 'ground'} <= {f.name for f in received[-1].fields}
    vals = list(point_cloud2.read_points(received[-1], field_names=('x', 'z'), skip_nans=True))
    assert any(v[0] > 0 and abs(v[1]-.2)<.01 for v in vals), vals
    assert any(v[0] < 0 and abs(v[1]-.4)<.01 for v in vals), vals
    start = time.monotonic()
    while time.monotonic()-start < 1.5:
        rclpy.spin_once(node, timeout_sec=.1)
    assert not list(point_cloud2.read_points(received[-1], field_names=('z',), skip_nans=True)), 'stale map survived'
    print('ROS smoke passed: front/rear world points, TF, publication, dropout expiry')
finally:
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
    node.destroy_node()
    rclpy.shutdown()
