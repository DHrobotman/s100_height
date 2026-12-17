"""ROS test: remove isolated returns and spikes before history/mean filling."""
import math,os,signal,subprocess,sys,time
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from rclpy.qos import qos_profile_sensor_data
assert os.environ.get('ROS_DOMAIN_ID')=='176'
rclpy.init();node=rclpy.create_node('outlier_smoke');latest=[];debug=[]
sub=node.create_subscription(PointCloud2,'/outlier_test/map',lambda m:latest.__setitem__(slice(None),[m]),10)
dsub=node.create_subscription(PointCloud2,'/local_mapping/lidar_world',lambda m:debug.__setitem__(slice(None),[m]),qos_profile_sensor_data)
pub=node.create_publisher(PointCloud2,'/outlier_test/cloud',qos_profile_sensor_data)
br=StaticTransformBroadcaster(node);tf=TransformStamped()
tf.header.frame_id='sapphire_odom';tf.child_frame_id='sapphire_base_link'
tf.transform.rotation.w=1.;tf.transform.translation.z=1.;br.sendTransform(tf)
p=subprocess.Popen([sys.argv[1],'--ros-args','-p','depth_enabled:=false',
    '-p','cloud_topic:=/outlier_test/cloud','-p','height_filter_origin_frame:=sapphire_base_link',
    '-r','/elevation_mapping_node/height_map:=/outlier_test/map'])
plane=[(.90+x*.04,-.18+y*.04,0.) for x in range(11) for y in range(11)]
step=[(-.90+x*.04,-.18+y*.04,.4) for x in range(8) for y in range(8)]
# A tight high cluster survives radius filtering, but lacks neighboring height cells.
spike=[(1.101+i*.001,.021+i*.001,.8) for i in range(3)]
points=plane+step+spike+[(2.,2.,.3)]
try:
    deadline=time.monotonic()+3
    while time.monotonic()<deadline:
        pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(),frame_id='sapphire_odom'),points))
        rclpy.spin_once(node,timeout_sec=.05);time.sleep(.01)
        assert p.poll() is None
    assert latest and debug
    kept=list(point_cloud2.read_points(debug[-1],field_names=('x','y','z'),skip_nans=True))
    assert not any(abs(v[0]-2)<.01 and abs(v[1]-2)<.01 for v in kept), 'isolated 3D point survived'
    assert any(v[2]>.7 for v in kept), 'test spike did not reach the grid stage'
    def check():
        m=latest[-1];assert m.width*m.height==1600
        rows=list(point_cloud2.read_points(m,field_names=('x','y','z','raw_height','observed','filled'),skip_nans=False))
        observed=[r for r in rows if r[4]==1]
        assert observed and all(r[2]<.41 for r in observed), 'unsupported spike entered map/history'
        assert any(r[0]>0 and abs(r[2])<.01 for r in observed), 'ground lost'
        assert any(r[0]<0 and abs(r[2]-.4)<.01 for r in observed), 'real raised surface lost'
        assert all(not math.isfinite(r[2]) or r[2]<.41 for r in rows), 'spike contaminated filling'
        return len(observed)
    count=check()
    deadline=time.monotonic()+1.5
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    assert check()>0, 'history disappeared'
    print(f'Outlier ROS smoke passed: {len(points)} input -> {len(kept)} radius-filtered points; {count} observed coarse cells, spike absent from history/filling, real step preserved')
finally:
    p.send_signal(signal.SIGINT)
    try:p.wait(timeout=5)
    except subprocess.TimeoutExpired:p.kill();p.wait()
    node.destroy_node();rclpy.shutdown()
