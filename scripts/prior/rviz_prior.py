"""Render the saved elevation PCD on a workstation. Never write to /tf or navigation."""
import argparse
from itertools import compress
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from online import LIVE, read_live
from terrain import XY, Terrain

ALIGNED = ('aligned', 'aligned_manual')
CONFLICT = 'live_fallback_height_conflict'
MAX_SILENCE = 1.0
GREEN = (0.14, 0.96, 0.36)
GRAY = (.65, .65, .65)
GRID_MIN = XY.min(axis=0) - .05
GRID_MAX = XY.max(axis=0) + .05
AMBER = (1., 0.60, 0.10)
CHUNK = 16000
MAX_BODY_Z = 1.0


def matrix(tr):
    v, q = tr.transform.translation, tr.transform.rotation
    a = np.eye(4)
    a[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    a[:3, 3] = [v.x, v.y, v.z]
    return a


def prior_in_map(current, prior):
    if (current.header.frame_id != 'map' or prior.header.frame_id != 'prior_map'
            or current.child_frame_id != 'sapphire_odom' or prior.child_frame_id != 'sapphire_odom'):
        raise ValueError('unexpected map transform frames')
    return matrix(current) @ np.linalg.inv(matrix(prior))


def visible_points(xyz, base_from_map, map_from_prior, clear_local=False):
    """Cut in base_link_fix, including the full tilt of both transforms."""
    transform = base_from_map @ map_from_prior
    body = xyz @ transform[:3,:3].T + transform[:3,3]
    keep = body[:,2] <= MAX_BODY_Z
    if clear_local:
        # Avoid drawing the background through the local FDM grid.
        keep &= ~((body[:,:2] >= GRID_MIN) & (body[:,:2] <= GRID_MAX)).all(axis=1)
    return keep


def set_pose(marker, a):
    pos, q = marker.pose.position, marker.pose.orientation
    pos.x, pos.y, pos.z = map(float, a[:3, 3])
    q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(a[:3, :3]).as_quat())


def state_label(status, have_transform, search=None):
    label,color=fusion_label(status,have_transform)
    if search in ('submitted','unconfirmed','missing_pgo','searching','confirming','refining','rejected','timeout','failed','odom_reset'):
        return f'{search.upper()} | {label}', AMBER
    if search=='accepted':
        return f'PGO ACCEPTED | {label}',color
    if status in ('live_fallback_pgo_jump','live_fallback_missing_pgo'):
        return ('PGO JUMP | LIVE ONLY' if status.endswith('jump') else 'WAIT PGO | LIVE ONLY'),AMBER
    if status=='live_fallback_waiting_trigger':
        return 'WAIT TRIGGER | LIVE ONLY', AMBER
    return label,color


def fusion_label(status, have_transform):
    if not status:
        return 'UNALIGNED / NO DATA', AMBER
    if status not in (*ALIGNED, CONFLICT):
        return 'UNALIGNED / LIVE ONLY', AMBER
    if not have_transform:
        return 'UNALIGNED / WAIT TF', AMBER
    if status == CONFLICT:
        return 'HEIGHT CONFLICT / LIVE ONLY', AMBER
    return ('MANUAL  |  PCD + LIVE' if status == 'aligned_manual' else 'ALIGNED  |  PCD + LIVE'), GREEN


def make_marker(ns, kind, color, frame='map'):
    m = Marker(ns=ns, type=kind)
    m.header.frame_id = frame
    m.pose.orientation.w = 1.
    m.color.r, m.color.g, m.color.b = color
    m.color.a = 1.
    m.lifetime.sec = 2
    return m


def observed(m):
    z, age = read_live(m)
    keep = np.isfinite(z) & (age >= 0.) & (age <= .6)
    xyz = np.column_stack([XY[keep], z[keep]]).astype('<f4')
    fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate('xyz')]
    return PointCloud2(header=m.header, width=len(xyz), height=1, fields=fields,
                       point_step=12, row_step=12*len(xyz), data=xyz.tobytes(), is_dense=True)


class PriorView(Node):
    def __init__(self, scene):
        super().__init__('pcd_relocalization_view')
        self.scene = scene.name
        xyz = Terrain(scene).xyz
        self.xyz = xyz
        self.center = (xyz.min(0) + xyz.max(0)) * .5
        # Keep each serialized message well below the local Zenoh transport
        # limit. Each chunk has its own ID, so RViz retains the entire scene.
        self.parts = []
        for i in range(0,len(xyz),CHUNK):
            marker = make_marker(self.scene, Marker.POINTS, GRAY)
            marker.id = len(self.parts)
            marker.lifetime.sec = 5
            marker.scale.x = marker.scale.y = .036
            original = [Point(x=x,y=y,z=z) for x,y,z in xyz[i:i+CHUNK].tolist()]
            self.parts.append((marker, original))
        self.part = 0
        self.last_send = -np.inf
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.status = self.last_label = None
        self.search = None
        self.search_time = -np.inf
        self.status_time = self.fit_time = self.last_live = -np.inf
        self.fit = None
        self.last_transform = None
        self.map_pub = self.create_publisher(Marker, '/prior_view/global_elevation', 12)
        self.note_pub = self.create_publisher(MarkerArray, '/prior_view/status', 1)
        self.live_pub = self.create_publisher(PointCloud2, '/prior_view/observed', 1)
        self.create_subscription(String, '/elevation/relocalization_status', self.on_search, 2)
        self.create_subscription(String, '/elevation/prior_status', self.on_status, 2)
        self.create_subscription(TransformStamped, '/elevation/map_from_odom', self.on_fit, 2)
        self.create_subscription(PointCloud2, LIVE, self.on_live, 1)
        self.create_timer(.08, self.draw)
        self.get_logger().info(f'{scene}: {len(xyz)} elevation cells, fixed frame map')

    def on_search(self, msg):
        self.search, self.search_time = msg.data, time.monotonic()

    def on_status(self, msg):
        self.status, self.status_time = msg.data, time.monotonic()
        if self.status not in (*ALIGNED, CONFLICT):
            self.fit = None

    def on_fit(self, msg):
        if msg.header.frame_id == 'prior_map' and msg.child_frame_id == 'sapphire_odom':
            self.fit, self.fit_time = msg, time.monotonic()

    def on_live(self, m):
        now = time.monotonic()
        if m.header.frame_id != 'base_link_fix' or now-self.last_live < .09:
            return
        self.last_live = now
        if self.live_pub.get_subscription_count():
            self.live_pub.publish(observed(m))

    def draw(self):
        now = time.monotonic()
        status = self.status if now-self.status_time < MAX_SILENCE else None
        pose = None
        if status in (*ALIGNED, CONFLICT) and self.fit and now-self.fit_time < MAX_SILENCE:
            # Compare transforms at the same capture time, even during loop closure.
            try:
                current = self.buffer.lookup_transform(
                    'map', 'sapphire_odom', Time.from_msg(self.fit.header.stamp))
                pose = prior_in_map(current, self.fit)
                self.last_transform = (pose, now, self.fit.header.stamp)
            except (TransformException, ValueError):
                if self.last_transform and now-self.last_transform[1] < .35:
                    pose = self.last_transform[0]
        else:
            self.last_transform = None
        search = self.search if now-self.search_time < MAX_SILENCE else None
        label, color = state_label(status, pose is not None, search)
        if label != self.last_label:
            self.get_logger().info(label)
            self.last_label = label
            self.part = 0
            self.last_send = -np.inf
        # Preview in file coordinates while searching. Never write this
        # placeholder into TF, the planner, or the registration estimate.
        preview = pose is None
        display = np.eye(4) if preview else pose
        if self.map_pub.get_subscription_count() and (self.part or now-self.last_send >= 1.):
            if self.part == 0:
                # One time and pose for all chunks. Recompute from the full PCD
                # each pass so that climbing a ramp can expose previously cut points.
                when = Time() if preview else Time.from_msg(self.last_transform[2])
                try:
                    tr = self.buffer.lookup_transform('base_link_fix', 'map', when)
                except TransformException:
                    self.get_logger().warning('Waiting for base_link_fix to clip PCD', throttle_duration_sec=5.)
                    return
                self.display = display
                self.clip_stamp = tr.header.stamp
                clear_local = now-self.last_live < MAX_SILENCE and self.live_pub.get_subscription_count() > 0
                self.keep = visible_points(self.xyz, matrix(tr), display, clear_local)
                if not np.isfinite(self.last_send):
                    self.get_logger().info(f'PCD z <= {MAX_BODY_Z:.1f} m in base_link_fix: '
                                           f'{self.keep.sum()}/{len(self.keep)} visible')
                self.last_send = now
            marker, original = self.parts[self.part]
            start = self.part * CHUNK
            marker.points = list(compress(original, self.keep[start:start+CHUNK]))
            marker.action = Marker.ADD if marker.points else Marker.DELETE
            marker.header.stamp = self.clip_stamp
            set_pose(marker, self.display)
            marker.color.a = .32 if preview else .45
            self.map_pub.publish(marker)
            self.part = (self.part+1) % len(self.parts)
        legend = make_marker('map_state', Marker.TEXT_VIEW_FACING, color)
        legend.text = f'{self.scene} / {label}'
        anchor = display @ np.r_[self.center, 1.]
        legend.pose.position.x = float(anchor[0])-14.
        legend.pose.position.y = float(anchor[1])
        legend.pose.position.z = 2.
        legend.scale.z = 1.05
        note = make_marker('registration', Marker.TEXT_VIEW_FACING, color, 'base_link_fix')
        note.text = label
        note.pose.position.z = 1.75
        note.scale.z = .28
        arrow = make_marker('robot', Marker.ARROW, (1., .30, .10), 'base_link_fix')
        arrow.pose.position.z = .45
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .85, .15, .21
        self.note_pub.publish(MarkerArray(markers=[note, arrow, legend]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scene', type=Path)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = PriorView(args.scene)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
