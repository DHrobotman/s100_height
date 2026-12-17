"""Evaluate a fixed lock on subsequent bag frames, with no ROS publications."""
import sqlite3

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from build_scene import pose_row, stamp
from online import LIVE, read_live, height_conflict
from terrain import HeightBias, LowerEvidence, combine, filled, flat, interpolate


def observations(path):
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True) as db:
        def read(topic, cls):
            for row, in db.execute('SELECT data FROM messages WHERE topic_id='
                                   '(SELECT id FROM topics WHERE name=?) ORDER BY timestamp', (topic,)):
                yield deserialize_message(row, cls)
        first = next(read('/local_mapping/lidar_world', PointCloud2), None)
        if first is None:
            raise ValueError('height validation needs /local_mapping/lidar_world')
        epoch = stamp(first.header)
        rows = [pose_row(m.header,m.pose.pose) for m in read('/sapphire/odometry',Odometry)
                if m.header.frame_id=='sapphire_odom' and m.child_frame_id=='sapphire_base_link']
        frames = [(stamp(m.header), *read_live(m)) for m in read(LIVE,PointCloud2)
                  if m.header.frame_id=='base_link_fix']
    if not frames:
        raise ValueError('no masked heights in base_link_fix')
    poses, valid = interpolate(rows, [t for t,_,_ in frames], 100_000_000)
    return [((t-epoch)*1e-9, flat(p), live, age)
            for (t,live,age),p,ok in zip(frames,poses,valid) if ok]


def metrics(terrain, observations, alignment, start):
    lower = LowerEvidence()
    bias = HeightBias()
    blocked = False
    rows = []
    for t,pose,live,age in observations:
        if t < start:
            continue
        base = alignment@pose
        prior = bias.correct(t, terrain.crop(base, live), live, age)
        confirmed = lower.update(base,t,prior,live,age)
        blocked = height_conflict(prior,live,age,blocked)
        out = live if blocked else combine(prior,live,age,confirmed)[0]
        if not np.isfinite(filled(out)).all():
            raise ValueError('non-finite fused output')
        obs = np.isfinite(live)
        known = np.isfinite(out)
        overlap = obs & np.isfinite(prior) & (age>=0) & (age<=.6)
        rows.append((blocked, obs.mean(), known.mean(), (known & ~obs).mean(),
                     (obs & ~known).mean(), overlap.sum(), (overlap & (abs(prior-live)>.2)).sum()))
    if not rows:
        return dict(frames=0)
    blocked, live, fused, added, lost, overlap, conflict = np.array(rows).T
    return dict(frames=len(rows), blocked=int(blocked.sum()),
                live_pct=round(100*live.mean(),2), fused_pct=round(100*fused.mean(),2),
                added_pct=round(100*added.mean(),2), lost_pct=round(100*lost.mean(),2),
                conflict_pct=round(100*conflict.sum()/overlap.sum(),2) if overlap.sum() else None)
