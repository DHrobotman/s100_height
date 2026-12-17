"""Record already filtered stereo/LiDAR clouds, apply the latest optimized trajectory at save."""
import argparse
import json
from pathlib import Path
import shutil
import fcntl
import os
import time
from collections import Counter

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data as SENSOR, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry, Path as Trajectory
from std_srvs.srv import Trigger
from std_msgs.msg import Float64MultiArray
from keyframes import save_index

from terrain import RES, interpolate, apply, merge, save_pcd, keys


def stamp(h):
    return h.stamp.sec*10**9+h.stamp.nanosec


def pose_row(h,p):
    a,q=p.position,p.orientation
    return stamp(h),a.x,a.y,a.z,q.x,q.y,q.z,q.w


def points(msg):
    if msg.is_bigendian or msg.height!=1 or msg.point_step<12 or len(msg.data)<msg.width*msg.point_step:
        raise ValueError('expected filtered XYZ cloud')
    fields={f.name:f.offset for f in msg.fields if f.datatype==7 and f.count==1}
    if [fields.get(s) for s in 'xyz']!=[0,4,8]:
        raise ValueError('unexpected XYZ offsets')
    return np.ndarray((msg.width,3),dtype='<f4',buffer=msg.data,strides=(msg.point_step,4))


def finish(folder, minimum=3, filter_dynamic=False, keep_scans=False):
    folder=Path(folder)
    with np.load(folder/'session.npz') as d:
        stamps=d['stamps']
        odom=d['odom']
        path=d['path']
        labels=d['sources']
        loops=d['loops'] if 'loops' in d else np.empty((0,48))
        received=bool(d['received']) if 'received' in d else False
    # Pose samples were stored in nanoseconds relative to a common integer epoch.
    od,ok1=interpolate(odom,stamps,120_000_000)
    world,ok2=interpolate(path,stamps,500_000_000)
    valid=ok1&ok2
    if not valid.any() or valid.mean()<.8:
        raise ValueError(f'trajectory coverage {valid.mean():.1%}, need >=80%')
    selected=np.flatnonzero(valid)
    selected=selected[np.argsort(stamps[selected])]
    correction=world[selected]@np.linalg.inv(od[selected])
    def frames():
        for j,mat in zip(selected,correction):
            xyz=np.load(folder/f'{j}.npy')
            yield apply(mat,xyz)
    xyz,count,top=merge(frames(),minimum)
    unfiltered=None
    removed=None
    if filter_dynamic:
        import static_filter as sf
        removed=sf.transient_mask(xyz,frames,stamps[selected],labels[selected],
                                  world[selected],sf.mounts())
        if removed.all():
            raise ValueError('dynamic filtering rejected the entire map')
        unfiltered=(xyz,count,top)
        xyz,count=xyz[~removed],count[~removed]
        # Removing the highest point must expose any surviving lower surface.
        columns=keys(xyz)>>21
        top=np.r_[columns[1:]!=columns[:-1],True]
    meta=dict(format='s100-prior-1',resolution=RES,frame='sapphire_map',
              start_base=world[selected[0]].tolist(),min_observations=minimum,
              captures=dict(Counter(labels[selected].tolist())),dropped=int((~valid).sum()),
              global_points=len(xyz),elevation_cells=int(top.sum()))
    export=folder/'export'
    if export.exists():
        # A previous failed write in our own private staging directory.
        shutil.rmtree(export)
    export.mkdir()
    if filter_dynamic:
        raw,votes,raw_top=unfiltered
        meta['dynamic_filter']=dict(method='visibility-v1',removed=int(removed.sum()),
            before=len(raw),before_cells=int(raw_top.sum()),min_clear=sf.MIN_CLEAR,
            separation_s=sf.SEPARATION/1e9,max_span_s=sf.SHORT/1e9,margin_m=sf.MARGIN,protect_radius_m=sf.PROTECT_RADIUS)
        original=export/'unfiltered'
        original.mkdir()
        save_pcd(original/'global_map.pcd',raw,votes)
        save_pcd(original/'elevation_map.pcd',raw[raw_top],votes[raw_top])
        if removed.any():
            save_pcd(export/'dynamic_candidates.pcd',raw[removed],votes[removed])
    save_pcd(export/'global_map.pcd',xyz,count)
    save_pcd(export/'elevation_map.pcd',xyz[top],count[top])
    (export/'localization').mkdir()
    np.savez_compressed(export/'localization'/'poses.npz',stamps=stamps[selected],
                        map_base=world[selected],odom_base=od[selected],sources=labels[selected])
    dest=export/'localization'
    shutil.copyfile(folder/'session.npz',dest/'session.npz')
    if keep_scans:
        # Keep exactly the input of finish(), including rejected timestamps.
        # The ordinal matches session.npz, not the sorted pose or keyframe ID.
        # Link within the same staging directory before its atomic rename.
        scans=export/'scans'
        scans.mkdir()
        for i in range(len(stamps)):
            os.link(folder/f'{i}.npy',scans/f'{i}.npy')
        meta['scan_archive']=dict(format='sapphire_odom_xyz_npy_v1',count=len(stamps),
                                  index='localization/session.npz')
    meta['loop_constraints']=len(loops) if received else None
    meta['lidar_keyframes']=save_index(dest,folder,selected,labels,world,correction,xyz)
    (export/'metadata.yaml').write_text(json.dumps(meta,indent=2)+'\n')
    return meta


def current_path():
    # Only deserialize Sapphire's growing transient-local Path at finalization.
    node=rclpy.create_node('scene_final_trajectory')
    paths=[]
    node.create_subscription(Trajectory,'/sapphire/trajectory',paths.append,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end=time.monotonic()+6
    try:
        while not paths and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.2)
        if not paths or paths[-1].header.frame_id!='sapphire_map':
            raise ValueError('missing /sapphire/trajectory in sapphire_map')
        return paths[-1]
    finally:
        node.destroy_node()


class Recorder:
    def __init__(self,node,dest,minimum,filter_dynamic=False,keep_scans=False):
        self.filter_dynamic=filter_dynamic
        self.keep_scans=keep_scans
        self.node=node
        self.dest=dest
        self.minimum=minimum
        self.work=dest.with_name('.'+dest.name+'.partial')
        if dest.exists():
            raise FileExistsError(dest)
        self.work.mkdir(parents=True)
        self.last={}
        self.odom=[]
        self.constraints=None
        node.create_subscription(Float64MultiArray,'/sapphire/pgo/constraints',self.on_constraints,1)
        self.frames=[]
        self.done=False
        self.error=None
        node.create_subscription(Odometry,'/sapphire/odometry',self.on_pose,SENSOR)
        for source in ('depth','lidar'):
            node.create_subscription(PointCloud2,'/local_mapping/'+source+'_world',
                                     lambda m,s=source:self.cloud(m,s),SENSOR)
        node.create_service(Trigger,'/global_mapping/save',self.save)
        node.create_timer(5.,lambda:node.get_logger().info(
            f'captures {dict(Counter(s for _,s in self.frames))}, odometry {len(self.odom)}, {self.error or "recording"}'))
        node.get_logger().info(f'Recording to {self.work}, use save_global_map.sh to finish')

    def on_constraints(self,m):
        dims=m.layout.dim
        if (len(dims)!=2 or dims[0].label!='sapphire_loop_v1' or dims[1].size!=48 or
                len(m.data)!=dims[0].size*48 or m.layout.data_offset):
            return
        rows=np.asarray(m.data,dtype=np.float64).reshape(-1,48)
        if np.isfinite(rows).all() and (self.constraints is None or len(rows)>=len(self.constraints)):
            self.constraints=rows.copy()

    def on_pose(self,m):
        if self.error:
            return
        if m.header.frame_id!='sapphire_odom' or m.child_frame_id!='sapphire_base_link':
            return
        row=pose_row(m.header,m.pose.pose)
        if self.odom:
            dt=row[0]-self.odom[-1][0]
            if dt < -500000000:
                self.error='clock reset during recording'
            if dt<=0:
                return
        self.odom.append(row)

    def cloud(self,m,source):
        t=stamp(m.header)
        if self.error or m.header.frame_id!='sapphire_odom' or t-self.last.get(source,-10**9)<180000000:
            return
        if not self.odom or not m.width:
            return
        try:
            if shutil.disk_usage(self.work).free<512*1024**2:
                self.error='low disk space, stopped accepting scans'
                return
            # Store actual sample positions; only deduplicate within the individual scan.
            p=points(m)
            p=p[np.isfinite(p).all(1)]
            if not len(p):
                return
            _,idx=np.unique(keys(p),return_index=True)
            np.save(self.work/f'{len(self.frames)}.npy',p[idx])
            self.frames.append((t,source))
            self.last[source]=t
        except (ValueError,OSError) as exc:
            self.error=str(exc)
            self.node.get_logger().error(self.error)

    def save(self,req,response):
        try:
            if self.dest.exists() or self.done:
                raise FileExistsError(self.dest)
            if len(self.frames)<self.minimum:
                raise ValueError('not enough frames yet')
            path=current_path()
            times,labels=zip(*self.frames)
            epoch=min(times)
            def relative(rows):
                return np.array([(t-epoch,*r) for t,*r in rows])
            rows=[pose_row(p.header,p.pose) for p in path.poses]
            if len(rows)<2:
                raise ValueError('trajectory does not cover recording')
            np.savez_compressed(self.work/'session.npz',stamps=np.array(times)-epoch,epoch=epoch,
                     received=self.constraints is not None,
                     loops=self.constraints if self.constraints is not None else np.empty((0,48)),
                     sources=labels,odom=relative(self.odom),path=relative(rows))
            self.node.get_logger().info(f'Finalizing {len(times)} captures, dynamic filter={self.filter_dynamic}')
            meta=finish(self.work,self.minimum,self.filter_dynamic,self.keep_scans)
            if self.dest.exists():
                raise FileExistsError(self.dest)
            (self.work/'export').rename(self.dest)
            self.done=True
            response.success=True
            response.message=f'{self.dest} {meta["captures"]}, {meta["elevation_cells"]} cells'
            response.message+=f', {meta["lidar_keyframes"]} LiDAR keyframes, loops={meta["loop_constraints"]}'
            if self.filter_dynamic:
                response.message+=f', {meta["dynamic_filter"]["removed"]} transient voxels removed'
            if self.keep_scans:
                response.message+=f', {meta["scan_archive"]["count"]} scans retained'
        except Exception as exc:
            response.success=False
            response.message=str(exc)
        self.node.get_logger().info(response.message)
        return response


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('scene',type=Path)
    parser.add_argument('--min-observations',type=int,default=3)
    parser.add_argument('--filter-dynamic',action='store_true',
                        help='Reject short-lived returns with repeated clear-ray evidence at save time')
    parser.add_argument('--keep-scans',action='store_true',
                        help='Keep deduplicated stereo and lidar frames for offline map reconstruction')
    args=parser.parse_args()
    if args.min_observations<1:
        parser.error('min observations must be positive')
    if args.filter_dynamic:
        from static_filter import mounts
        mounts()  # fail early if calibration cannot be read
    lock_dir=Path.home()/'.ros'
    lock_dir.mkdir(exist_ok=True)
    lock=(lock_dir/('s100_mapper_'+str(int(os.getenv('ROS_DOMAIN_ID','0')))+'.lock')).open('a')
    try:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('A global mapper is already running in this ROS domain')
    rclpy.init(args=[])
    n=rclpy.create_node('global_mapping')
    try:
        rec=Recorder(n,args.scene.resolve(),args.min_observations,args.filter_dynamic,args.keep_scans)
        while rclpy.ok() and not rec.done:
            rclpy.spin_once(n,timeout_sec=.5)
        if rec.done:
            shutil.rmtree(rec.work)
    except (KeyboardInterrupt,ExternalShutdownException):
        print('Mapping interrupted. Unfinalized captures were retained.',flush=True)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
        lock.close()


if __name__=='__main__':
    main()
