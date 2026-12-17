"""Time-indexed PGO corrections. No writes to the navigation TF tree."""
from collections import deque
import json
import time

import numpy as np
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data as SENSOR
from std_msgs.msg import String

from build_scene import stamp


class Tracking:
    def __init__(self,node,strategy):
        self.node=node
        self.strategy=strategy
        self.history=deque(maxlen=1200)
        self.metrics=node.create_publisher(String,'/elevation/prior_metrics',2)
        self.last_report=-np.inf
        self.last_score=None
        self.last_observation=None
        self.outcome='none'
        self.observations=None
        self.reset()
        if strategy!='manual':
            node.create_subscription(TransformStamped,'/sapphire/pgo/map_from_odom',self.update,SENSOR)
        if strategy=='prior_pgo':
            self.observations=node.create_publisher(Odometry,'/sapphire/pgo/pcd_observation',2)
            node.create_subscription(DiagnosticArray,'/sapphire/diagnostics',self.diagnostics,SENSOR)

    def reset(self):
        self.history.clear()
        self.anchor=None
        self.previous=None
        self.jump=False
        self.last_score=None
        self.last_observation=None
        self.outcome='none'

    def update(self,m):
        if m.header.frame_id!='sapphire_map' or m.child_frame_id!='sapphire_odom':
            return
        t=stamp(m.header)
        if self.history and t<=self.history[-1][0]:
            return
        p,q=m.transform.translation,m.transform.rotation
        xyz=np.array([p.x,p.y,p.z])
        quat=np.array([q.x,q.y,q.z,q.w])
        if not np.isfinite(xyz).all() or not .98<np.linalg.norm(quat)<1.02:
            return
        a=np.eye(4)
        a[:3,:3]=Rotation.from_quat(quat).as_matrix()
        a[:3,3]=xyz
        self.history.append((t,a))

    def at(self,t):
        # A new optimization is a discrete step. Never interpolate across it
        # or let a future update change an older cloud's pose.
        for when,value in reversed(self.history):
            if when<=t:
                return value if t-when<=100_000_000 else None
        return None

    def lock(self,t,fit,score):
        if self.strategy!='manual':
            correction=self.at(t)
            if correction is None:
                return False
            self.anchor=fit@np.linalg.inv(correction)
        self.previous=fit
        self.last_score=float(score)
        self.jump=False
        return True

    def transform(self,t,robot,fixed,commit=False):
        if self.strategy=='manual' or fixed is None:
            return fixed
        if self.jump or self.anchor is None:
            return None
        correction=self.at(t)
        if correction is None:
            return None
        candidate=self.anchor@correction
        # Evaluate motion at the robot, not at an arbitrary distant map origin.
        change=np.linalg.inv(self.previous@robot)@candidate@robot
        if np.linalg.norm(change[:3,3])>.35 or Rotation.from_matrix(change[:3,:3]).magnitude()>.12:
            self.jump=True
            return None
        if commit:
            self.previous=candidate
        return candidate

    def submit(self,t,fit,score):
        # A bag recorder is also a subscriber but cannot apply a prior.
        listeners=self.node.get_subscriptions_info_by_topic('/sapphire/pgo/pcd_observation')
        if (self.anchor is None or self.jump or self.at(t) is None or score<.85 or
                sum(info.node_name=='sapphire_ros' for info in listeners)!=1 or
                self.observations.get_subscription_count()==0 or self.outcome=='submitted'):
            return False
        measured=np.linalg.inv(self.anchor)@fit
        msg=Odometry(child_frame_id='sapphire_odom')
        msg.header.frame_id='sapphire_map'
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(int(t),10**9)
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        p.x,p.y,p.z=map(float,measured[:3,3])
        q.x,q.y,q.z,q.w=map(float,Rotation.from_matrix(measured[:3,:3]).as_quat())
        # Conservative isotropic noise floors, not calibrated probabilities.
        for i in (0,7,14):
            msg.pose.covariance[i]=(.05+.3*(1-score))**2
            msg.pose.covariance[i+21]=(.02+.1*(1-score))**2
        self.observations.publish(msg)
        self.last_score=float(score)
        self.last_observation=t
        self.sent_at=time.monotonic()
        self.outcome='submitted'
        return True

    def backend_status(self):
        if self.outcome=='submitted' and time.monotonic()-self.sent_at>30:
            self.outcome='unconfirmed'
        return self.outcome

    def diagnostics(self,msg):
        if self.last_observation is None:
            return
        for status in msg.status:
            if status.name!='sapphire/odometry':
                continue
            fields={kv.key:kv.value for kv in status.values}
            try:
                when=int(fields['pcd_prior_last_stamp_ns'])
                accepted=int(fields['pcd_prior_last_accepted'])
            except (KeyError,ValueError):
                continue
            if abs(when-self.last_observation)<10_000:
                self.outcome='accepted' if accepted else 'rejected'

    def report(self,t,status,prior,live,age,src,height_bias=0.):
        now=time.monotonic()
        if now-self.last_report<.5 or not self.metrics.get_subscription_count():
            return
        self.last_report=now
        valid=np.isfinite(prior)&np.isfinite(live)&(age>=0)&(age<=.6)
        residual=live[valid]-prior[valid]
        data=dict(stamp_ns=int(t),strategy=self.strategy,status=status,match_score=self.last_score,
                  prior_stamp_ns=self.last_observation,backend=self.backend_status(),
                  height_bias_m=float(height_bias),
                  overlap=len(residual),median_dz_m=float(np.median(residual)) if len(residual) else None,
                  p95_abs_dz_m=float(np.percentile(abs(residual),95)) if len(residual) else None,
                  sources=np.bincount(src,minlength=8).tolist())
        self.metrics.publish(String(data=json.dumps(data,allow_nan=False)))
