"""Verify mean completion and provenance on the published 0.2 m map."""
import math,os,signal,subprocess,sys,time
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from rclpy.qos import qos_profile_sensor_data
assert os.environ.get('ROS_DOMAIN_ID')=='175'
adaptive='--adaptive' in sys.argv
rclpy.init();node=rclpy.create_node('mean_fill_smoke');latest=[]
sub=node.create_subscription(PointCloud2,'/mean_fill_test/map',lambda m:latest.__setitem__(slice(None),[m]),10)
pub=node.create_publisher(PointCloud2,'/mean_fill_test/cloud',qos_profile_sensor_data)
br=StaticTransformBroadcaster(node);tf=TransformStamped()
tf.header.frame_id='sapphire_odom';tf.child_frame_id='sapphire_base_link'
tf.transform.rotation.w=1.;tf.transform.translation.z=1.;br.sendTransform(tf)
p=subprocess.Popen([sys.argv[1],'--ros-args','-p','outlier_filter_enabled:=false','-p','depth_enabled:=false',
    '-p','cloud_topic:=/mean_fill_test/cloud','-p','height_filter_origin_frame:=sapphire_base_link',
    '-p',f'mean_fill_max_radius_cells:={0 if adaptive else 1}','-p','history_max_age_seconds:=2.0','-r','/elevation_mapping_node/height_map:=/mean_fill_test/map'])
try:
    deadline=time.monotonic()+3
    while time.monotonic()<deadline:
        pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(),frame_id='sapphire_odom'),
            [(.9,-.1,.1),(.9,.1,.2),(.9,.3,.3),(-.9,1.1,.4)]))
        rclpy.spin_once(node,timeout_sec=.05);time.sleep(.01)
        assert p.poll() is None
    assert latest and latest[-1].width*latest[-1].height==1600
    rows=list(point_cloud2.read_points(latest[-1],field_names=('x','y','z','raw_height','observed','filled','observation_age','fill_radius'),skip_nans=False))
    def at(x,y):return next(r for r in rows if abs(r[0]-x)<1e-4 and abs(r[1]-y)<1e-4)
    measured=[at(.9,y) for y in (-.1,.1,.3)]
    assert all(r[4]==1 and r[5]==0 and r[2]==r[3] for r in measured)
    hole=at(1.1,.1)
    assert abs(hole[2]-sum(r[2] for r in measured)/3)<1e-5, (measured,hole)
    assert hole[4]==0 and hole[5]==1 and math.isnan(hole[3]) and math.isnan(hole[6]),hole
    single=at(-.7,1.1)
    assert single[5]==1 and single[4]==0 and abs(single[2]-at(-.9,1.1)[2])<1e-5, 'one neighbor should suffice'
    if adaptive:
        assert all(math.isfinite(r[2]) for r in rows), 'whole map should be filled when support exists'
        assert max(r[7] for r in rows) > 1., 'far cells should record expanded search radius'
        assert all(r[7]==0 for r in measured)
        assert abs(at(1.3,.1)[2]-hole[2])<1e-5, 'nearest supporting window must use measured cells only'
    else:
        assert math.isnan(at(1.3,.1)[2]), 'iterative filling propagated past immediate neighbors'
    deadline=time.monotonic()+2.8
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    assert not list(point_cloud2.read_points(latest[-1],field_names=('z',),skip_nans=True)), 'filled cells persisted after source history expired'
    print('Adaptive' if adaptive else 'Fixed-radius', 'Mean-fill ROS smoke passed: 1600 cells, arithmetic mean, provenance, no propagation, no persistent fabricated history')
finally:
    p.send_signal(signal.SIGINT)
    try:p.wait(timeout=5)
    except subprocess.TimeoutExpired:p.kill();p.wait()
    node.destroy_node();rclpy.shutdown()
