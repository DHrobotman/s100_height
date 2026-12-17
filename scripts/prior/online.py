"""Read-only static map and local live observation fusion for FDM."""
import argparse
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data as SENSOR
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image,PointCloud2,PointField
from std_msgs.msg import Header,String
from std_srvs.srv import Trigger
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from tracking import Tracking
from relocalize import RouteSearch,locate,refine_pair
from build_scene import points,pose_row,stamp
from walls import WallMap, LiveWalls, WALL_Z, PCD_WALL, LIDAR_WALL, overlay
from terrain import (Terrain,XY,SIZE,WIDTH,HEIGHT,combine,filled,interpolate,close_pose,
                     read_pcd,flat,planar,LowerEvidence,HeightBias)

LIVE='/elevation_mapping_node/height_map_masked'
FIELDS=['x','y','z','height_valid','ground','source','observation_age']


def read_live(msg):
    if msg.width!=WIDTH or msg.height!=HEIGHT or msg.is_bigendian or msg.row_step!=msg.width*msg.point_step:
        raise ValueError('unsupported masked height layout')
    offsets={f.name:f.offset for f in msg.fields if f.datatype==PointField.FLOAT32 and f.count==1}
    def field(k):
        return np.ndarray(SIZE,dtype='<f4',buffer=msg.data,offset=offsets[k],strides=(msg.point_step,))
    if not (np.allclose(field('x'),XY[:,0],atol=1e-5) and np.allclose(field('y'),XY[:,1],atol=1e-5)):
        raise ValueError('unexpected FDM lattice')
    valid=(field('height_valid')==1)&np.isfinite(field('z'))
    return np.where(valid,field('z'),np.nan),np.where(valid,field('observation_age'),np.nan)


def message(header,z,source,age,ground):
    data=np.empty((SIZE,len(FIELDS)),dtype='<f4')
    data[:,:2]=XY
    data[:,2]=filled(z,ground)
    data[:,3]=1.
    data[:,4]=np.nan
    data[:,5]=source
    data[:,6]=age
    fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1)
            for i,k in enumerate(FIELDS)]
    step=4*len(fields)
    return PointCloud2(header=header,width=WIDTH,height=HEIGHT,fields=fields,
                       point_step=step,row_step=step*WIDTH,data=data.tobytes(),is_dense=False)


def consistent_view(a,b):
    # Limit disagreement in the entire FDM footprint to one 10 cm output
    # cell. Check the extremal grid centres, not only the body origin.
    if not close_pose(a,b):
        return False
    corners=XY[[0,WIDTH-1,-WIDTH,-1]]
    delta=(a[:3,:2]-b[:3,:2])@corners.T+(a[:3,3]-b[:3,3])[:,None]
    return np.max(np.linalg.norm(delta,axis=0)) <= .10


def height_conflict(prior,live,age,blocked):
    # A dense or repetitive 3D map can pass ICP in the wrong corridor.
    overlap=np.isfinite(prior)&np.isfinite(live)&(age>=0)&(age<=.6)
    if overlap.sum()<200:
        return blocked
    fraction=np.mean(abs(prior[overlap]-live[overlap])>.20)
    return bool(fraction>(.40 if blocked else .55))


class Fusion:
    def __init__(self,node,args):
        self.node=node
        self.args=args
        auto_search=args.mode!='live' and not args.map_from_odom
        path=args.scene/'global_map.pcd'
        global_cloud=read_pcd(path) if auto_search or (args.mode!='live' and path.is_file()) else None
        self.terrain=Terrain(args.scene,global_cloud) if args.mode!='live' else None
        self.wall_map=WallMap(global_cloud[0]) if global_cloud is not None else None
        self.live_walls=LiveWalls()
        self.confirmations=2
        self.poses=deque(maxlen=600)
        self.lower=LowerEvidence()
        self.manual=planar(*args.map_from_odom) if args.map_from_odom else None
        self.align=self.manual
        self.tracking=Tracking(node,getattr(args,'strategy','manual'))
        # A changing PGO correction must not be applied twice.
        self.bias=(HeightBias(args.ground) if args.mode=='hybrid' and
                   self.tracking.strategy=='manual' and getattr(args,'height_bias',True) else None)
        self.odom_invalid=False
        self.lidar_sub=None
        self.cache=deque(maxlen=2)
        self.proposal=None
        self.generation=0
        self.deadline=None
        self.auto_pending=getattr(args,'auto_relocalize',False)
        self.attempt_pose=None
        self.started=None
        self.trigger_stamp=-1
        self.search_state='waiting_trigger'
        self.search_pub=None
        self.job=None
        self.worker=None
        self.last_match=-np.inf
        self.last_attempt=-np.inf
        self.last_output=-1
        self.pending=None
        self.status=None
        self.blocked=False
        self.pubs={name:node.create_publisher(PointCloud2,'/elevation/'+name,1)
                   for name in ('static_prior','live_observation','fused')}
        self.mask=node.create_publisher(Image,'/elevation/observation_mask',1)
        self.report=node.create_publisher(String,'/elevation/prior_status',5)
        self.tf_pub=node.create_publisher(TransformStamped,'/elevation/map_from_odom',2)
        node.create_subscription(Odometry,'/sapphire/odometry',self.odom,SENSOR)
        if args.mode!='prior':
            node.create_subscription(PointCloud2,LIVE,self.live,1)
            self.lidar_sub=node.create_subscription(
                PointCloud2,'/local_mapping/lidar_world',self.match,SENSOR)
        if self.terrain and self.manual is None:
            xyz,support=global_cloud
            self.tree=cKDTree(xyz)
            self.search=RouteSearch(args.scene,xyz,support) if not args.initial else None
            if self.search is not None and support is not None and self.search.support is not None:
                self.confirmations=3
            self.worker=ThreadPoolExecutor(max_workers=1)
            node.get_logger().info(f'loaded {args.scene}, initial={args.initial or "route search"}')
            node.create_service(Trigger,'/elevation/relocalize',self.relocalize)
            node.create_service(Trigger,'/elevation/refine',self.refine)
            self.done=node.create_guard_condition(self.poll_match)
            node.create_timer(.1,self.poll_match)
            self.search_pub=node.create_publisher(String,'/elevation/relocalization_status',5)
            node.create_timer(.5,self.report_search)
            if self.auto_pending:
                self.begin_search()
                node.get_logger().info('Automatic first localization active until lock.')
            else:
                node.get_logger().info('Waiting for /elevation/relocalize. No automatic ICP.')
        if args.mode=='prior':
            node.create_timer(.05,self.prior_only)

    def report_search(self):
        if self.search_state in ('submitted','unconfirmed'):
            self.search_state=self.tracking.backend_status()
        if self.search_pub is not None:
            self.search_pub.publish(String(data=self.search_state))

    def set_search_state(self,state):
        self.search_state=state
        self.report_search()

    def stop_search(self,state):
        # A running worker may finish later. Its result belongs to this request only.
        self.generation+=1
        if self.deadline is not None:
            elapsed=(time.monotonic()-self.started)*1000
            self.node.get_logger().info(f'Relocalization {state} elapsed_ms={elapsed:.1f}')
        self.deadline=None
        self.proposal=None
        if self.args.mode=='prior' and self.lidar_sub is not None and self.align is None:
            self.node.destroy_subscription(self.lidar_sub)
            self.lidar_sub=None
        self.set_search_state(state)

    def reset(self):
        self.poses.clear()
        self.live_walls=LiveWalls()
        self.tracking.reset()
        if self.bias is not None:
            self.bias.reset()
        self.pending=None
        self.last_output=-1
        if self.align is not None or self.deadline is not None:
            self.align=None
            self.cache.clear()
            self.stop_search('odom_reset')
            self.blocked=False
            self.lower=LowerEvidence()
            if self.auto_pending:
                self.begin_search()
            else:
                self.odom_invalid=True
                self.node.get_logger().warning('Odometry discontinuity: prior disabled until explicit relocalization or restart')

    def odom(self,m):
        if m.header.frame_id!='sapphire_odom' or m.child_frame_id!='sapphire_base_link':
            return
        row=pose_row(m.header,m.pose.pose)
        if not np.isfinite(row).all() or not .98<np.linalg.norm(row[4:])<1.02:
            return
        if self.poses:
            prev=self.poses[-1]
            if row[0]<prev[0]-500000000 or row[0]-prev[0]>1000000000 or np.linalg.norm(np.subtract(row[1:4],prev[1:4]))>.6:
                self.reset()
            elif row[0]<=prev[0]:
                return
        self.poses.append(row)
        if self.pending is not None and stamp(self.pending.header)<=row[0]:
            cloud,self.pending=self.pending,None
            self.live(cloud)

    def pose(self,t):
        if len(self.poses)<2 or t<self.poses[0][0] or t>self.poses[-1][0]:
            return None
        i=len(self.poses)-1
        while i>1 and self.poses[i-1][0]>=t:
            i-=1
        a,valid=interpolate([self.poses[i-1],self.poses[i]],[t],100000000)
        return flat(a[0]) if valid[0] else None

    def relocalize(self,req,response):
        self.begin_search()
        response.success=True
        response.message='Request accepted. Check /elevation/relocalization_status for the result.'
        return response

    def begin_search(self):
        # Only replace the active transform once a new candidate is confirmed.
        self.generation+=1
        self.proposal=None
        self.last_match=self.last_attempt=-np.inf
        self.attempt_pose=None
        self.trigger_stamp=self.poses[-1][0] if self.poses else -1
        self.started=time.monotonic()
        self.deadline=np.inf if self.auto_pending else self.started+self.args.relocalize_timeout
        if self.lidar_sub is None:
            self.lidar_sub=self.node.create_subscription(
                PointCloud2,'/local_mapping/lidar_world',self.match,SENSOR)
        self.set_search_state('searching')

    def refine(self,req,response):
        # A separate, bounded operation. Never escalate to a global search.
        now=time.monotonic()
        if self.align is None or self.deadline is not None or self.job is not None:
            response.message='Need a locked transform and an idle matcher.'
            return response
        if len(self.cache)!=2 or not self.poses:
            response.message='Waiting for two recent LiDAR scans.'
            return response
        scans=[]
        for received,m in self.cache:
            t=stamp(m.header)
            pose=self.pose(t)
            if pose is None or now-received>.35 or not 0<=self.poses[-1][0]-t<=350_000_000:
                response.message='Stale LiDAR scan or missing odometry.'
                return response
            # Retain the array buffer without copying the complete cloud.
            try:
                scans.append((points(m),pose))
            except ValueError as exc:
                response.message=str(exc)
                return response
        seed=self.tracking.transform(t,pose,self.align)
        if seed is None or (self.tracking.strategy=='prior_pgo' and self.blocked):
            response.message='Need valid PGO correction and consistent height observations.'
            return response
        self.generation+=1
        self.started=self.submitted=now
        self.deadline=now+min(.35,self.args.relocalize_timeout)
        self.set_search_state('refining')
        work=self.worker.submit(refine_pair,self.tree,scans,seed,self.tracking.strategy=='prior_pgo')
        self.job=(self.generation,t,pose,work)
        work.add_done_callback(lambda _:self.done.trigger())
        response.success=True
        response.message='Local correction requested. Check /elevation/relocalization_status.'
        return response

    def searching(self):
        if self.deadline is None:
            return False
        if time.monotonic()>=self.deadline:
            self.stop_search('timeout')
            self.node.get_logger().warning('Relocalization timed out. Active transform unchanged.')
            return False
        return True

    def match(self,m):
        if m.header.frame_id!='sapphire_odom' or not m.width:
            return
        t=stamp(m.header)
        if self.args.mode!='prior':
            try:
                self.live_walls.add(t,points(m))
            except ValueError as exc:
                self.node.get_logger().warning(str(exc),throttle_duration_sec=5.)
                return
        if self.align is None and self.deadline is None:
            return
        if self.align is not None and (not self.cache or t-stamp(self.cache[-1][1].header)>=50_000_000):
            self.cache.append((time.monotonic(),m))
        if not self.searching() or self.job is not None:
            return
        # Rate limit unsuccessful searches. Confirm on the next independent scan.
        interval=.08 if self.proposal is not None else (.18 if self.auto_pending or self.confirmations==3 else .75)
        elapsed=t*1e-9-self.last_attempt
        if t<=self.trigger_stamp or elapsed<interval:
            return
        pose=self.pose(t)
        if pose is None:
            return
        # Do not suppress independent confirmation scans while stationary.
        if self.auto_pending and not self.proposal and self.attempt_pose is not None and elapsed<2.:
            old=self.attempt_pose
            if (np.linalg.norm(pose[:2,3]-old[:2,3])<.30
                    and pose[:2,0]@old[:2,0]>np.cos(np.deg2rad(10.))):
                return
        # A slow search must not block odometry, real-time height or the trigger.
        try:
            cloud=points(m).copy()
        except ValueError as exc:
            self.node.get_logger().warning(str(exc),throttle_duration_sec=5.)
            return
        self.attempt_pose=pose.copy()
        self.last_attempt=t*1e-9
        self.submitted=time.monotonic()
        work=self.worker.submit(locate,self.tree,cloud,pose,self.search,self.args.initial)
        self.job=(self.generation,t,pose,work)
        work.add_done_callback(lambda _:self.done.trigger())

    def poll_match(self):
        active=self.searching()
        if self.job is None or not self.job[-1].done():
            return
        generation,capture,pose,work=self.job
        t=capture*1e-9
        self.job=None
        if not active or generation!=self.generation:
            return
        try:
            result=work.result()
        except Exception as exc:
            self.node.get_logger().error(f'localization error: {exc}')
            self.stop_search('failed')
            return
        elapsed=(time.monotonic()-self.submitted)*1000
        self.node.get_logger().info(f'Relocalization scan_ms={elapsed:.1f} candidate={result is not None}')
        refining=self.search_state=='refining'
        if result is None:
            if refining:
                self.stop_search('rejected')
                return
            self.proposal=None
            self.set_search_state('searching')
            return
        fit,score=result
        # Compare all proposed transforms at the same capture pose. Adjacent
        # pairs alone can walk along a corridor, even if each passes the gate.
        group=self.proposal or []
        if refining or not 0<t-self.last_match<2.5:
            group=[]
        group=[entry for entry in group if t-entry[2]<2.5]
        same=consistent_view if self.confirmations>2 else close_pose
        # Only retain a consecutive suffix. Re-evaluate each pair at the
        # latest body origin, which may have moved since the previous vote.
        bases=[old@pose for old,_,_ in group]+[fit@pose]
        for i in range(len(group)-1,-1,-1):
            if any(not same(bases[i],b) for b in bases[i+1:]):
                group=group[i+1:]
                break
        group=group+[(fit,score,t)]
        consistent=refining or len(group)>=self.confirmations
        if consistent and not refining and self.confirmations>2:
            # Average at the latest body origin to avoid lever-arm error.
            bases=np.array([candidate@pose for candidate,_,_ in group])
            mean=np.eye(4)
            mean[:3,:3]=Rotation.from_matrix(bases[:,:3,:3]).mean().as_matrix()
            mean[:3,3]=bases[:,:3,3].mean(axis=0)
            fit=mean@np.linalg.inv(pose)
            score=min(value for _,value,_ in group)
        fresh=self.poses and 0<=self.poses[-1][0]*1e-9-t<(.35 if refining else 2.5)
        if refining and not fresh:
            self.stop_search('rejected')
            return
        base=fit@pose
        self.node.get_logger().info(
            f'map position={base[:3,3].round(3)}, score={score:.3f}, confirmed={bool(consistent and fresh)}')
        self.last_match=t
        if consistent and fresh:
            if refining and self.tracking.strategy=='prior_pgo':
                # The solver applies this correction once. Do not also move the anchor.
                sent=not self.blocked and self.tracking.submit(capture,fit,score)
                self.stop_search('submitted' if sent else 'rejected')
                return
            if not self.tracking.lock(capture,fit,score):
                if self.auto_pending:
                    self.proposal=None
                    self.set_search_state('missing_pgo')
                    return
                self.stop_search('missing_pgo')
                return
            self.auto_pending=False
            self.align=fit.copy()
            if self.bias is not None:
                self.bias.reset()
            self.cache.clear()
            self.odom_invalid=False
            self.blocked=False
            self.lower=LowerEvidence()
            self.stop_search('locked')
            self.node.get_logger().info('Locked prior_map from sapphire_odom. ICP stopped until next request')
        else:
            self.proposal=group[-(self.confirmations-1):] if fresh else None
            self.set_search_state('confirming')

    def prior_only(self):
        if len(self.poses)<2:
            return
        t=self.poses[-1][0]
        if t<=self.last_output:
            return
        h=Header(frame_id='base_link_fix')
        h.stamp.sec,h.stamp.nanosec=divmod(t,10**9)
        self.emit(h,np.full(SIZE,np.nan),np.full(SIZE,np.nan))

    def live(self,m):
        if m.header.frame_id!='base_link_fix' or stamp(m.header)<self.last_output:
            return
        if not self.poses or stamp(m.header)>self.poses[-1][0]:
            self.pending=m
            return
        try:
            live,age=read_live(m)
        except (KeyError,ValueError,TypeError) as exc:
            self.node.get_logger().error(str(exc),throttle_duration_sec=5.)
            return
        self.emit(m.header,live,age)

    def emit(self,h,live,age):
        t=stamp(h)
        robot=self.pose(t)
        self.last_output=t
        transform=self.tracking.transform(t,robot,self.align,commit=True) if robot is not None else None
        aligned=self.terrain is not None and transform is not None
        prior=np.full(SIZE,np.nan,np.float32)
        shift=0.
        if aligned:
            base=transform@robot
            prior=self.terrain.crop(base,live)
            if self.bias is not None and self.tracking.strategy=='manual':
                prior=self.bias.correct(t*1e-9,prior,live,age)
                shift=self.bias.shift
            tr=TransformStamped()
            tr.header.stamp=h.stamp
            tr.header.frame_id='prior_map'
            tr.child_frame_id='sapphire_odom'
            tr.transform.translation.x,tr.transform.translation.y,tr.transform.translation.z=map(float,transform[:3,3])
            q=Rotation.from_matrix(transform[:3,:3]).as_quat()
            tr.transform.rotation.x,tr.transform.rotation.y,tr.transform.rotation.z,tr.transform.rotation.w=map(float,q)
            self.tf_pub.publish(tr)
        # Keep recent lower-surface evidence across a temporary height veto.
        # A veto affects which measurements are used, never the locked transform.
        confirmed=self.lower.update(base,t*1e-9,prior,live,age,
                                    ground=self.args.ground) if aligned else False
        conflict=False
        if aligned and self.args.mode=='hybrid':
            self.blocked=height_conflict(prior,live,age,self.blocked)
            conflict=self.blocked
            aligned=not conflict
        status=('live_fallback_odom_reset' if self.odom_invalid and self.args.mode=='hybrid' else
                'live_fallback_pgo_jump' if self.tracking.jump and self.args.mode=='hybrid' else
                'live_fallback_missing_pgo' if self.align is not None and robot is not None and transform is None and self.args.mode=='hybrid' else
                'live_fallback_height_conflict' if conflict else
                'live' if self.args.mode=='live' else
                'aligned_manual' if aligned and self.manual is not None else
                'aligned' if aligned else
                'waiting_alignment' if self.args.mode=='prior' else
                'live_fallback_waiting_trigger' if self.search_state=='waiting_trigger' and self.manual is None else
                'live_fallback')
        if self.status!=status:
            self.node.get_logger().info(status)
            self.status=status
        self.report.publish(String(data=status))
        if self.args.mode=='prior' and not aligned:
            return
        if aligned:
            z,src=combine(prior,live,age,confirmed,ground=self.args.ground)
        else:
            # Preserve the legacy spatial history when the alignment is lost.
            z,src=live,(np.isfinite(live).astype(np.uint8)*2)
        # Keep synthetic wall heights out of the height veto and drift estimator.
        # Never project the map through a rejected transform.
        static=self.wall_map.crop(base,self.args.ground,shift) if aligned and self.wall_map else np.zeros(SIZE,bool)
        lidar,wall_age=self.live_walls.crop(robot,t,self.args.ground)
        z,src=overlay(z,src,static,lidar)
        observed_age=np.where(lidar,wall_age,age)
        # The model always receives finite ground for a double miss. Source 0
        # remains distinguishable from real level ground for offline inspection.
        out=message(h,z,src,observed_age,self.args.ground)
        self.pubs['fused'].publish(out)
        self.tracking.report(t,status,prior,live,age,src,shift)
        if self.mask.get_subscription_count():
            self.mask.publish(Image(header=h,width=WIDTH,height=HEIGHT,encoding='mono8',
                                    step=WIDTH,data=src.tobytes()))
        for name,arr,code,mask,wall_code in [('static_prior',prior,1,static,PCD_WALL),
                                             ('live_observation',live,2,lidar,LIDAR_WALL)]:
            if self.pubs[name].get_subscription_count():
                self.pubs[name].publish(message(h,np.where(mask,WALL_Z,arr),
                    np.where(mask,wall_code,np.isfinite(arr)*code),
                    np.full(SIZE,np.nan) if code==1 else observed_age,self.args.ground))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('scene',type=Path)
    p.add_argument('--mode',choices=['live','prior','hybrid'],default='hybrid')
    p.add_argument('--strategy',choices=['manual','loop','prior_pgo'],default='manual')
    p.add_argument('--ground',type=float,default=-.38)
    p.add_argument('--auto-relocalize',action='store_true',
                   help='search until the first lock, then require explicit requests')
    p.add_argument('--height-bias',action=argparse.BooleanOptionalAction,default=True,
                   help='track slow vertical drift in hybrid mode with manual tracking')
    p.add_argument('--relocalize-timeout',type=float,default=20.,
                   help='seconds per explicit relocalization request')
    g=p.add_mutually_exclusive_group()
    g.add_argument('--initial',nargs=4,type=float,metavar=('X','Y','Z','YAW'))
    g.add_argument('--map-from-odom',nargs=4,type=float,metavar=('X','Y','Z','YAW'))
    args=p.parse_args()
    if args.auto_relocalize and (args.mode=='live' or args.map_from_odom is not None):
        p.error('automatic first localization requires a searchable scene')
    if args.strategy!='manual' and (args.map_from_odom is not None or args.mode=='live'):
        p.error('PGO tracking requires a scene with relocalization enabled')
    if not 0<args.relocalize_timeout<np.inf:
        p.error('relocalize timeout must be positive and finite')
    if not np.isfinite([args.ground]+(args.initial or args.map_from_odom or [])).all():
        p.error('nonfinite transform or ground')
    rclpy.init(args=[])
    n=rclpy.create_node('prior_elevation')
    fusion=None
    try:
        fusion=Fusion(n,args)
        rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if fusion and fusion.worker:
            fusion.worker.shutdown()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
