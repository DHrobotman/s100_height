"""Run after a test build, with scripts/runtime_env.sh sourced. Uses a local ROS domain."""
import os
import signal
import subprocess
import time
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
# The S100 runtime script otherwise resets the child launch to the live robot domain.
os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='119', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                  S100_RUNTIME_ENV='/opt/ros/humble/setup.bash')
import rclpy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from diagnostic_msgs.msg import DiagnosticArray
import yaml
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

ROOT = Path(__file__).resolve().parents[1]
FIELDS = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(['x','y','z','intensity'])]
FIELDS.append(PointField(name='timestamp', offset=16, datatype=PointField.FLOAT64, count=1))


def stamp(ms):
    return Time(sec=1700000000 + ms//1000, nanosec=(ms%1000)*1000000)


def make_scan(mount, sign):
    x, y = np.mgrid[0.35:3.5:0.04, -2:2:0.04]
    floor = np.column_stack((sign*x.ravel(), y.ravel(), np.full(x.size, -0.38)))
    u, v = np.mgrid[-2:2:0.06, 0:2.2:0.06]
    wall = np.column_stack((np.full(u.size, sign*3.6), u.ravel(), v.ravel()))
    side = np.column_stack((sign*(2+u.ravel()), np.full(u.size, 2.1), v.ravel()))
    scene = np.vstack((floor, wall, side, [sign*8, 0, 0]))
    data = np.zeros(len(scene), dtype=[('xyz','<f4',3), ('i','<f4'), ('t','<f8')])
    data['xyz'] = (scene - mount[:3,3]) @ mount[:3,:3]
    data['i'] = 20
    return data,scene,mount


def turn_scan(scan, end, i, pivot, rate):
    data, scene, mount = scan
    seconds = np.linspace(end-98, end-9+i*3, len(data))/1000
    data['t'] = 1700000000 + seconds
    # Rotate about the IMU, so gravity is the only accelerometer reading.
    theta = np.maximum(seconds-1.5, 0)*rate
    c,s = np.cos(theta),np.sin(theta)
    x,y,z = (scene-pivot).T
    body = np.column_stack((x*c+y*s, y*c-x*s, z))+pivot
    data['xyz'] = (body-mount[:3,3]) @ mount[:3,:3]
    return data


def run(mode, directory, standalone=False):
    tf = yaml.safe_load((ROOT/'src/sapphire_ros2/config/calibration_results_s100.yaml').read_text())['extrinsic_transforms']
    imu = np.array(tf['imu_front_to_base'])
    front = imu @ tf['lidar_front_to_imu_front']
    scans = [make_scan(front,1), make_scan(front @ tf['lidar_back_to_lidar_front'],-1)]
    node = rclpy.create_node('s100_integration_test')
    pubs = [node.create_publisher(PointCloud2, '/'+name+'_lidar', qos) for name in ['front','rear']]
    clock = node.create_publisher(Clock, '/clock', 10)
    ip = node.create_publisher(Imu, '/front_lidar/imu', qos)
    dp = node.create_publisher(PointCloud2, '/stereo/rgb_pointcloud', qos)
    messages = {}
    links = set()
    diagnostics = []
    laser_scans = []
    mounts = []
    node.create_subscription(LaserScan, '/sapphire/laser_scan', laser_scans.append, qos)
    node.create_subscription(TFMessage, '/tf_static', lambda m: mounts.extend(
        t for t in m.transforms if t.child_frame_id == 'base_link'), QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(TFMessage, '/tf', lambda m: links.update(
        (t.header.frame_id,t.child_frame_id) for t in m.transforms), qos)
    node.create_subscription(DiagnosticArray, '/sapphire/diagnostics', diagnostics.append, qos)
    stamps = []
    poses = []
    rate = .35 if mode=='dual' else 0.
    def receive(msg):
        stamps.append((msg.header.stamp.sec,msg.header.stamp.nanosec))
        messages['odom'] = msg
        poses.append(msg.pose.pose)
    node.create_subscription(Odometry, '/sapphire/odometry', receive, qos)
    for topic in ['/sapphire/elevation_cloud','/sapphire/deskewed','/local_mapping/lidar_world',
                  '/local_mapping/depth_world','/elevation_mapping_node/height_map','/cloud_height_map']:
        node.create_subscription(PointCloud2, topic, lambda m,t=topic: messages.update({t:m}), qos)
    launch = (['ros2','launch','sapphire_ros2','sapphire.launch.py','elevation_cloud_enabled:=false']
              if standalone else [str(ROOT/'scripts/start_mapping.sh')])
    proc = subprocess.Popen([*launch, 'lidar_mode:='+mode, 'use_sim_time:=true',
                             'map_directory:='+directory], start_new_session=True)

    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.002)
            assert proc.poll() is None, 'launch failed'

    try:
        for _ in range(100):
            spin(.05)
            if all(p.get_subscription_count() for p in [ip]+([] if standalone else [dp])+(pubs if mode=='dual' else pubs[:1])):
                break
        spin(.25)
        assert ip.get_subscription_count() and pubs[0].get_subscription_count()
        assert bool(dp.get_subscription_count()) == (not standalone)
        assert bool(pubs[1].get_subscription_count()) == (mode=='dual')
        motion = Imu()
        a = motion.linear_acceleration
        a.x,a.y,a.z = imu[2,:3].tolist()
        for frame in range(30):
            end = (frame+1)*100
            clock.publish(Clock(clock=stamp(end)))
            for ms in range(end-100,end,5):
                motion.header.stamp = stamp(ms)
                w = motion.angular_velocity
                w.x,w.y,w.z = (imu[2,:3]*(rate if ms>=1500 else 0.)).tolist()
                ip.publish(motion)
                if ms % 20 == 15: spin(.01)
            for i, scan in enumerate(scans):
                data = turn_scan(scan, end, i, imu[:3,3], rate)
                pubs[i].publish(PointCloud2(header=Header(stamp=stamp(end-9+i*3),frame_id='sensor'),
                    width=len(data),height=1,fields=FIELDS,point_step=24,row_step=24*len(data),
                    data=data.tobytes(),is_dense=True))
            dp.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp(end-30),frame_id='base_link'),
                       [[.8+i*.025,j*.025,-.2] for i in range(6) for j in range(6)]))
            spin(.045)
        spin(.5)
        print(mode, 'odom count',len(stamps),'widths', {k:v.width for k,v in messages.items() if k!='odom'},flush=True)
        assert len(stamps)>100 and stamps==sorted(set(stamps))
        assert diagnostics and diagnostics[-1].status[0].level == b'\x00'
        assert {('sapphire_map','sapphire_odom'), ('sapphire_odom','sapphire_base_link'),
                ('sapphire_odom','base_yaw')} <= links, links
        odom=messages['odom']
        assert (odom.header.frame_id,odom.child_frame_id)==('sapphire_odom','sapphire_base_link')
        assert mounts and all(t.header.frame_id == 'sapphire_base_link' for t in mounts)
        for t in mounts:
            v,r=t.transform.translation,t.transform.rotation
            assert (v.x,v.y,v.z,r.x,r.y,r.z,r.w)==(0.,0.,0.,0.,0.,0.,1.)
        assert len(laser_scans)>3
        scan=laser_scans[-1]
        assert scan.header.frame_id=='base_link' and len(scan.ranges)==360
        assert scan.header.stamp==messages['/sapphire/deskewed'].header.stamp
        assert (scan.range_min,scan.range_max,scan.time_increment)==(.25,5.,0.)
        np.testing.assert_allclose(np.degrees([scan.angle_min,scan.angle_max,scan.angle_increment]),[-180,179,1],atol=1e-5)
        ranges=np.asarray(scan.ranges)
        assert np.all(np.isposinf(ranges) | ((ranges>=.25) & (ranges<=5.)))
        # In the turning sequence, the fixed front wall rotates right in base_link.
        elapsed=scan.header.stamp.sec-1700000000+scan.header.stamp.nanosec*1e-9
        forward=180-round(np.degrees(max(0.,elapsed-1.5)*rate))
        print(mode,'standalone',standalone,'scans',len(laser_scans),'front bin',forward,flush=True)
        assert abs(np.min(ranges[forward-3:forward+4])-3.6)<.12
        if mode=='dual':
            assert abs(np.min(ranges.take(np.arange(forward-183,forward-176),mode='wrap'))-3.6)<.12
        if standalone:
            assert '/sapphire/elevation_cloud' not in messages
            return
        cloud=messages['/sapphire/elevation_cloud']
        assert cloud.header.frame_id=='sapphire_odom' and cloud.point_step==12
        assert cloud.width > messages['/sapphire/deskewed'].width
        xyz = np.frombuffer(cloud.data,dtype='<f4').reshape(-1,3)
        # Fixed scene landmarks should remain aligned in the first base frame.
        q=poses[0].orientation
        p=poses[0].position
        last=odom.pose.pose.orientation
        delta=2*np.arctan2(last.z*q.w-last.w*q.z,last.w*q.w+last.z*q.z)
        print('yaw change',delta,'angular velocity',odom.twist.twist.angular.z,flush=True)
        assert abs(delta-1.495*rate)<.05
        assert abs(odom.twist.twist.angular.z-rate)<.03
        rot=np.array([[1-2*q.y**2-2*q.z**2,2*(q.x*q.y-q.z*q.w),2*(q.x*q.z+q.y*q.w)],
                      [2*(q.x*q.y+q.z*q.w),1-2*q.x**2-2*q.z**2,2*(q.y*q.z-q.x*q.w)],
                      [2*(q.x*q.z-q.y*q.w),2*(q.y*q.z+q.x*q.w),1-2*q.x**2-2*q.y**2]])
        body=(xyz-[p.x,p.y,p.z]) @ rot
        assert np.isfinite(body).all() and np.max(np.linalg.norm(body[:,:2],axis=1))<5.6
        wall=body[(body[:,2]>.1) & (np.abs(body[:,1])<1.8)]
        wall_error = np.percentile(np.abs(np.abs(wall[:,0])-3.6),95)
        print('wall error p95 (m)',wall_error,flush=True)
        assert len(wall)>500 and wall_error<.04
        assert np.max(body[:,2])<1.55
        floor=body[np.abs(body[:,2]+.38)<.03]
        assert np.sum(floor[:,0]>.5)>4000
        assert (np.sum(floor[:,0]<-.5)>4000)==(mode=='dual')
        for name in ['lidar','depth']:
            assert messages['/local_mapping/'+name+'_world'].width>0
        for name,size in [('/elevation_mapping_node/height_map',2760),('/cloud_height_map',176)]:
            grid=point_cloud2.read_points(messages[name])
            assert len(grid)==size and np.sum(grid['observed'])>10
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=15)
        node.destroy_node()
        assert proc.returncode in [0,130,-2],proc.returncode


if __name__=='__main__':
    rclpy.init()
    try:
        with TemporaryDirectory() as directory:
            run('dual',directory,standalone=True)
            for mode in ['dual','front']:
                run(mode,directory)
    finally:
        rclpy.shutdown()
