"""Measure one-shot ROS service latency locally. Never publish the bag or navigation TF."""
import argparse
from pathlib import Path
import sqlite3
import time
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_srvs.srv import Trigger

from build_scene import points, pose_row, stamp
from online import Fusion, SENSOR
from terrain import apply, flat, interpolate, planar, Rotation


def synthetic(tree, base, seed):
    # Known-pose control, not an independent scan. Keep the first return per
    # angular bin and add 1 cm Gaussian noise to each coordinate.
    near=tree.query_ball_point(base[:3,3],5.2)
    local=apply(np.linalg.inv(base),tree.data[near])
    x,y,z=local.T
    d=np.hypot(x,y)
    local=local[(d>.55)&(z> -1)&(z<np.minimum(1,.5+.3*np.maximum(d-1,0)))]
    x,y,z=local.T
    r=np.linalg.norm(local,axis=1)
    key=np.floor(np.arctan2(y,x)*90).astype(int)*512+np.floor(np.arcsin(z/r)*45).astype(int)
    order=np.argsort(r)
    idx=order[np.unique(key[order],return_index=True)[1]]
    return local[idx]+np.random.default_rng(seed).normal(0,.01,(len(idx),3))


def bag_frames(path):
    # Older deskewed clouds have already lost the high-resolution points.
    # Approximate the default body, spatial and ramp filters in node.cpp.
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as db:
        def read(topic,cls):
            query='select data from messages where topic_id=(select id from topics where name=?) order by timestamp'
            for row in db.execute(query,(topic,)):
                yield deserialize_message(row[0],cls)
        rows=[pose_row(m.header,m.pose.pose) for m in read('/sapphire/odometry',Odometry)
              if m.header.frame_id=='sapphire_odom' and m.child_frame_id=='sapphire_base_link']
        topics={r[0] for r in db.execute('select name from topics')}
        topic='/local_mapping/lidar_world' if '/local_mapping/lidar_world' in topics else '/sapphire/deskewed'
        clouds=[m for m in read(topic,PointCloud2) if m.header.frame_id=='sapphire_odom']
    if not clouds or not rows:
        raise ValueError('Need /sapphire/odometry and /local_mapping/lidar_world or /sapphire/deskewed')
    print(topic,len(clouds),'scans')
    times=np.array([stamp(m.header) for m in clouds])
    poses,ok=interpolate(rows,times,100_000_000)
    for t,m,pose,valid in zip(times,clouds,poses,ok):
        if not valid:
            continue
        p=points(m)
        if topic=='/sapphire/deskewed':
            x,y,z=apply(np.linalg.inv(pose),p).T
            d=np.linalg.norm(p[:,:2]-pose[:2,3],axis=1)
            h=p[:,2]-pose[2,3]
            body=(x>-.48)&(x<.5)&(abs(y)<.36)&(z>-.36)&(z<.45)
            p=p[(d<=5.2)&(h>=-1)&(h<=np.minimum(1,.5+.3*np.maximum(d-1,0)))&~body]
        yield (t-times[0])*1e-9,pose,p


def scan(xyz):
    fields=[PointField(name=k,offset=4*i,datatype=7,count=1) for i,k in enumerate('xyz')]
    m=PointCloud2(height=1,width=len(xyz),point_step=12,row_step=len(xyz)*12,
                  data=xyz.astype('<f4').tobytes(),fields=fields)
    m.header.frame_id='sapphire_odom'
    return m


def odom(pose):
    m=Odometry(child_frame_id='sapphire_base_link')
    m.header.frame_id='sapphire_odom'
    p,q=m.pose.pose.position,m.pose.pose.orientation
    p.x,p.y,p.z=map(float,pose[:3,3])
    q.x,q.y,q.z,q.w=map(float,Rotation.from_matrix(pose[:3,:3]).as_quat())
    return m


def run(node,args):
    settings=SimpleNamespace(scene=args.scene,mode='hybrid',initial=None,map_from_odom=None,
                             ground=-.38,relocalize_timeout=args.timeout)
    start=time.monotonic()
    f=Fusion(node,settings)
    print('setup_ms',round((time.monotonic()-start)*1000,1))
    client=node.create_client(Trigger,'/elevation/relocalize')
    refine=node.create_client(Trigger,'/elevation/refine')
    lidar=node.create_publisher(PointCloud2,'/local_mapping/lidar_world',SENSOR)
    if not client.wait_for_service(timeout_sec=3.):
        raise RuntimeError('local trigger not ready')

    locks=[]

    def trial(label,frames,truth=None,local=False,offset=0.):
        frames=[(dt,odom(a),scan(x)) for dt,a,x in frames]
        if not frames:
            raise ValueError('empty test window')
        # Independent trials. Feed interpolated odometry at each cloud timestamp.
        f.reset()
        while f.job is not None:
            rclpy.spin_once(node,timeout_sec=.005)
        first=frames[0][1]
        first.header.stamp=node.get_clock().now().to_msg()
        f.odom(first)
        if local:
            # Set a known previous lock with a controlled XY and yaw drift.
            f.align=truth[1]@planar(args.drift,0,0,np.deg2rad(.5))@np.linalg.inv(truth[0])
            f.odom_invalid=False
            f.lidar_sub=node.create_subscription(PointCloud2,'/local_mapping/lidar_world',f.match,SENSOR)
            for _,o,c in frames:
                until=time.monotonic()+.1
                while time.monotonic()<until:
                    rclpy.spin_once(node,timeout_sec=.002)
                o.header.stamp=c.header.stamp=node.get_clock().now().to_msg()
                f.odom(o)
                lidar.publish(c)
            until=time.monotonic()+.1
            while len(f.cache)<2 and time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.002)
        start=time.monotonic()
        request=(refine if local else client).call_async(Trigger.Request())
        i=len(frames) if local else 0
        while time.monotonic()-start<args.timeout+2:
            rclpy.spin_once(node,timeout_sec=.003)
            if request.done() and f.deadline is None:
                break
            if i<len(frames) and time.monotonic()-start>=frames[i][0]:
                _,o,c=frames[i]
                o.header.stamp=c.header.stamp=node.get_clock().now().to_msg()
                f.odom(o)
                lidar.publish(c)
                i+=1
        elapsed=(time.monotonic()-start)*1000
        if not request.done() or not request.result().success or f.deadline is not None:
            raise RuntimeError('request did not complete')
        result=''
        if f.search_state=='locked':
            if args.bag and args.check_heights:
                locks.append((label,offset+elapsed/1000,f.align.copy()))
            result='translation='+str(f.align[:3,3].round(3))
            if truth is not None:
                est=f.align@truth[0]
                err=np.linalg.norm(est[:3,3]-truth[1][:3,3])
                yaw=Rotation.from_matrix(est[:3,:3]@truth[1][:3,:3].T).magnitude()
                result=f'error_m={err:.4f} angle_deg={np.degrees(yaw):.3f}'
        print(f'trial={label} {f.search_state} ms={elapsed:.1f} frames={i} {result}',flush=True)
        if args.bag and f.search_state=='locked':
            for dt,o,c in frames[i:i+2]:
                until=time.monotonic()+.1
                while time.monotonic()<until:
                    rclpy.spin_once(node,timeout_sec=.002)
                o.header.stamp=c.header.stamp=node.get_clock().now().to_msg()
                f.odom(o)
                lidar.publish(c)
            until=time.monotonic()+.1
            while len(f.cache)<2 and time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.002)
            start=time.monotonic()
            req=refine.call_async(Trigger.Request())
            while time.monotonic()-start<1:
                rclpy.spin_once(node,timeout_sec=.002)
                if req.done() and f.deadline is None:
                    break
            print('bag refinement',f.search_state if req.done() and req.result().success else 'unavailable',
                  'ms',round((time.monotonic()-start)*1000,1))

    try:
        if args.bag:
            data=list(bag_frames(args.bag))
            for start in args.starts:
                trial(f'bag_{start}',[(t-start,a,x) for t,a,x in data if start<t<=start+args.timeout],offset=start)
            if locks:
                from check_heights import observations,metrics
                obs=observations(args.bag)
                for label,when,fit in locks:
                    print(f'height {label} start={when:.2f}',metrics(f.terrain,obs,fit,when),flush=True)
        else:
            with np.load(args.scene/'localization/poses.npz') as d:
                route,poses=d['map_base'],d['odom_base']
            for i in range(10,len(route),100):
                target,pose=flat(route[i]),flat(poses[i])
                if args.drift is not None:
                    frames=[(.1*k,pose,apply(pose,synthetic(f.tree,target,i+k))) for k in range(2)]
                    trial(i,frames,(pose,target),True)
                else:
                    scans=[apply(pose,synthetic(f.tree,target,i+k)) for k in range(4)]
                    trial(i,[(.05+j*.1,pose,scans[j%4]) for j in range(int(args.timeout*10))],(pose,target))
    finally:
        f.worker.shutdown()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('scene',type=Path)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--bag',type=Path)
    mode.add_argument('--drift',type=float,help='test local correction with translation in metres and 0.5 deg yaw')
    parser.add_argument('--starts',nargs='+',type=float,default=[0.,20.])
    parser.add_argument('--timeout',type=float,default=20.)
    parser.add_argument('--check-heights',action='store_true',
                        help='Evaluate the original lock without refinement on later masked heights')
    args=parser.parse_args()
    if args.check_heights and not args.bag:
        parser.error('--check-heights requires --bag')
    rclpy.init(args=[])
    # All inputs, outputs and the service use private names, even if a live
    # ROS daemon shares this domain. No bag commands or transforms are replayed.
    topics=['/sapphire/odometry','/local_mapping/lidar_world','/elevation_mapping_node/height_map_masked']
    topics+=['/elevation/'+t for t in ('relocalize','refine','relocalization_status','static_prior','live_observation',
                                      'fused','prior_status','prior_metrics','observation_mask','map_from_odom')]
    prefix='/benchmark_'+str(time.monotonic_ns())
    remaps=['--ros-args']+[v for topic in topics for v in ['-r',topic+':='+prefix+topic]]
    node=rclpy.create_node('prior_benchmark',cli_args=remaps)
    try:
        run(node,args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
