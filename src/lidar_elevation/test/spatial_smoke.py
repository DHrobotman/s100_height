"""Exercise spatial retention under yaw and translation using live ROS TF."""
import math
import os
import signal
import subprocess
import sys
import time
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from rclpy.qos import qos_profile_sensor_data

assert os.environ.get('ROS_DOMAIN_ID') == '174', 'Use isolated test domain 174'
rclpy.init()
node = rclpy.create_node('spatial_history_smoke')
latest = []
sub = node.create_subscription(PointCloud2, '/project3_spatial/map', lambda m: latest.__setitem__(slice(None), [m]), 10)
pub = node.create_publisher(PointCloud2, '/project3_spatial/cloud', qos_profile_sensor_data)
br = TransformBroadcaster(node)
proc = subprocess.Popen([sys.argv[1], '--ros-args',
    '-p', 'outlier_filter_enabled:=false',
    '-p', 'cloud_topic:=/project3_spatial/cloud', '-p', 'depth_enabled:=false',
    '-p', 'height_filter_origin_frame:=sapphire_base_link',
    '-r', '/elevation_mapping_node/height_map:=/project3_spatial/map'])

def phase(seconds, x=0., yaw=0., height=None):
    deadline = time.monotonic()+seconds
    while time.monotonic()<deadline:
        stamp = node.get_clock().now().to_msg()
        tf=TransformStamped();tf.header=Header(stamp=stamp,frame_id='sapphire_odom')
        tf.child_frame_id='sapphire_base_link';tf.transform.translation.x=x
        tf.transform.translation.z=1.
        tf.transform.rotation.z=math.sin(yaw/2);tf.transform.rotation.w=math.cos(yaw/2)
        br.sendTransform(tf)
        if height is not None:
            pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp,frame_id='sapphire_odom'),[(-1.,0.,height)]))
        rclpy.spin_once(node,timeout_sec=.03)
        time.sleep(.01)
        assert proc.poll() is None, 'mapping node exited'

def values():
    assert latest, 'no output'
    m=latest[-1]
    assert m.width*m.height==1600 and m.header.frame_id=='sapphire_odom'
    return list(point_cloud2.read_points(m,field_names=('x','y','z','observed','recent','observation_age'),skip_nans=True))

try:
    phase(2.5,height=.3)
    original=values();assert len(original)==1, original
    phase(1.6,yaw=math.pi)  # no point clouds, turn 180 degrees, exceed 1-second window
    rotated=values();assert len(rotated)==1, rotated
    assert all(abs(rotated[0][i]-original[0][i])<1e-5 for i in range(2)), (original,rotated)
    # The one-second weighted estimate can shift by micrometers while its
    # older samples expire; that is separate from spatial XY/yaw stability.
    assert abs(rotated[0][2]-original[0][2])<.001, (original,rotated)
    assert rotated[0][3]==1 and rotated[0][4]==0 and rotated[0][5]>1, rotated
    phase(1.5,yaw=math.pi,height=-.1)  # same world cell, lower new measurement
    phase(1.2,yaw=math.pi)
    lowered=values();assert len(lowered)==1 and abs(lowered[0][2]+.1)<.005, lowered
    phase(1.3,x=6.,yaw=math.pi)  # cloud dropout must NOT freeze spatial bounds
    assert not values(), 'world cell retained outside 8m rolling map'
    phase(.8,x=0.,yaw=math.pi)
    assert not values(), 'evicted history resurrected when returning'
    print('Spatial ROS smoke passed: 1600 cells, retained >1s, fixed world XY through yaw, lower update, TF-only recenter, eviction')
finally:
    proc.send_signal(signal.SIGINT)
    try:proc.wait(timeout=5)
    except subprocess.TimeoutExpired:proc.kill();proc.wait()
    node.destroy_node();rclpy.shutdown()
