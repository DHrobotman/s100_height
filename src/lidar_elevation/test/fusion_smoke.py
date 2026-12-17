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
depth_pub = node.create_publisher(PointCloud2, '/project3_test/depth', qos_profile_sensor_data)
world_depth=[]
debug_sub=node.create_subscription(PointCloud2,'/local_mapping/depth_world',world_depth.append,qos_profile_sensor_data)
br = StaticTransformBroadcaster(node)
tf = TransformStamped()
tf.header.stamp = node.get_clock().now().to_msg()
tf.header.frame_id = 'sapphire_odom'
tf.child_frame_id = 'sapphire_base_link'
tf.transform.rotation.w = math.sqrt(.5)
tf.transform.rotation.z = math.sqrt(.5)
tf.transform.translation.x = .8
tf.transform.translation.z = 1.0
br.sendTransform(tf)
proc = subprocess.Popen([sys.argv[1], '--ros-args',
    '-p', 'outlier_filter_enabled:=false',
    '-p', 'spatial_history_enabled:=false',
    '-p', 'mean_fill_enabled:=false',
    '-p', 'height_filter_origin_frame:=sapphire_base_link',
    '-p', 'cloud_topic:=/project3_test/cloud', '-p', 'depth_cloud_topic:=/project3_test/depth',
    '-p', 'depth_body_to_base:=[0.2,0.0,0.1,0.0,0.0,0.0,1.0]', '-p', 'map_length:=8.0',
    '-p', 'resolution:=0.04', '-p', 'height_map_resolution:=0.2', '-p', 'scan_window_seconds:=1.0',
    '-r', '/elevation_mapping_node/height_map:=/project3_test/map'])
try:
    start = time.monotonic()
    while time.monotonic()-start < 3:
        h = Header(stamp=node.get_clock().now().to_msg(), frame_id='sapphire_odom')
        pub.publish(point_cloud2.create_cloud_xyz32(h, [(1., 0., .2), (-1., 0., .4), (1.,1.,3.)]))
        dh=Header(stamp=h.stamp,frame_id='base_link')
        depth_pub.publish(point_cloud2.create_cloud_xyz32(dh,[(1.,0.,-.4), (1.,0.,2.)]))
        rclpy.spin_once(node, timeout_sec=.05)
        assert proc.poll() is None, 'node exited'
    assert received, 'no map received'
    vals = list(point_cloud2.read_points(received[-1], field_names=('x', 'z'), skip_nans=True))
    assert any(v[0] > 0 and abs(v[1]-.2)<.01 for v in vals), vals
    assert any(v[0] < 0 and abs(v[1]-.4)<.01 for v in vals), vals
    fields=list(point_cloud2.read_points(received[-1],field_names=('z','raw_height','observed'),skip_nans=False))
    assert len(fields)==1600, 'expected 40x40 output for 8m test map'
    assert any(math.isnan(v[0]) for v in fields), 'unknown cells were filled'
    assert all((v[2]==1 and v[0]==v[1]) or (v[2]==0 and math.isnan(v[0])) for v in fields), 'unknown cell has a height'
    assert all(not math.isfinite(v[0]) or v[0]<2 for v in fields), 'high input was not filtered'
    assert world_depth, 'depth world transform never published'
    transformed=list(point_cloud2.read_points(world_depth[-1],field_names=('x','y','z')))
    assert len(transformed)==1, 'high depth point was not rejected'
    assert any(abs(v[0]-.8)<1e-5 and abs(v[1]-1.2)<1e-5 and abs(v[2]-.7)<1e-5 for v in transformed), transformed
    assert any(abs(v[1]-.7)<.01 for v in vals), 'depth-only cell missing from fused map'
    start = time.monotonic()
    while time.monotonic()-start < 1.5:
        rclpy.spin_once(node, timeout_sec=.1)
    assert not list(point_cloud2.read_points(received[-1], field_names=('z',), skip_nans=True)), 'stale map survived'
    print('Fusion smoke passed: world LiDAR unchanged, rotated/translated body depth, same stamp on both streams, fusion, expiry')
finally:
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
    node.destroy_node()
    rclpy.shutdown()
