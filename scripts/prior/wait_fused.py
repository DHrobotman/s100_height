"""Check a running perception session before allowing CFM/FDM to start."""
import argparse
from collections import deque
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as SENSOR
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import String

from online import SIZE, WIDTH, HEIGHT, XY, stamp

FUSED = '/elevation/fused'
STATUS = '/elevation/prior_status'
SEARCH = '/elevation/relocalization_status'


def check_height(m, fused):
    if (m.header.frame_id != 'base_link_fix' or m.width != WIDTH or m.height != HEIGHT
            or m.is_bigendian or m.row_step != WIDTH*m.point_step
            or len(m.data) != m.row_step*HEIGHT):
        raise ValueError('高程图坐标系或布局错误')
    offsets = {f.name:f.offset for f in m.fields if f.datatype == PointField.FLOAT32
               and f.count == 1 and f.offset+4 <= m.point_step}
    def field(name):
        if name not in offsets:
            raise ValueError('高程图缺少字段 '+name)
        return np.ndarray(SIZE, dtype='<f4', buffer=m.data, offset=offsets[name],
                          strides=(m.point_step,))
    if not (np.allclose(field('x'), XY[:,0], atol=1e-5)
            and np.allclose(field('y'), XY[:,1], atol=1e-5)
            and np.isfinite(field('z')).all() and (field('height_valid') == 1).all()):
        raise ValueError('高程网格无效')
    if fused:
        src = field('source')
        age = field('observation_age')
        # Fallback also publishes finite ground. Require actual prior and live data.
        return bool(np.isin(src, [1,3,4,5,6]).any() and ((age >= 0) & (age <= .6)).any())
    return True


def check_history(m):
    stamps = [s.sec*10**9+s.nanosec for s in m.sample_stamps]
    if (m.header.frame_id != 'sapphire_base_link' or len(stamps) != 10
            or stamps[0] != stamp(m.header) or stamps[-1] <= 0
            or np.any(abs(np.diff(stamps)+50_000_000) > 1000)
            or len(m.state) != 1820 or len(m.wheel_history) != 40
            or not np.isin(m.wheel_history, [-1,0,1]).all()):
        raise ValueError('本体历史格式、轮接触或采样时间错误')
    state = np.asarray(m.state).reshape(10,182)
    if (not np.isfinite(state).all() or np.hypot(*state[0,:2]) > .001
            or abs(state[0,2]) > .001 or abs(state[0,3]-1.) > .001
            or np.any(abs(np.hypot(state[:,2], state[:,3])-1.) > .001)):
        raise ValueError('本体历史包含无效状态')


class Ready:
    def __init__(self, args):
        self.args = args
        self.fused = args.height_topic == FUSED
        self.status = {}
        self.streams = {'odom':deque(maxlen=256), 'height':deque(maxlen=16)}
        if args.stage == 'navigation':
            self.streams.update(history=deque(maxlen=32), depth=deque(maxlen=192))
        self.camera = None
        self.reason = '等待传感器输入'

    def report(self, topic, value):
        self.status[topic] = (value, time.monotonic())
        if not self.locked():
            self.streams['height'].clear()

    def locked(self):
        if not self.fused:
            return True
        for topic, expected in ((SEARCH,'locked'), (STATUS,'aligned')):
            value, last = self.status.get(topic, ('无消息', -np.inf))
            if value != expected or time.monotonic()-last > 1.5:
                self.reason = f'{topic} = {value}，需要持续收到 {expected}'
                return False
        return True

    def receive(self, stream, msg):
        t = stamp(msg.header)
        if t <= 0:
            raise ValueError(f'{stream} 时间戳无效')
        queue = self.streams[stream]
        if stream == 'height':
            if not self.locked() or not check_height(msg, self.fused):
                queue.clear()
                return
        elif stream == 'odom':
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            v = msg.twist.twist
            if (msg.header.frame_id != 'sapphire_odom' or msg.child_frame_id != 'sapphire_base_link'
                    or not np.isfinite([p.x,p.y,p.z,v.linear.x,v.linear.y,v.angular.z]).all()
                    or not .98 < q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w < 1.02):
                raise ValueError('里程计坐标系或位姿无效')
        elif stream == 'history':
            check_history(msg)
        elif stream == 'depth':
            pixel = {'16UC1':2, '32FC1':4}.get(msg.encoding)
            if (not pixel or not msg.header.frame_id or not msg.width or not msg.height
                    or msg.step < pixel*msg.width or len(msg.data) < msg.step*msg.height):
                raise ValueError('深度图格式无效')
            if self.camera != msg.header.frame_id:
                self.camera = msg.header.frame_id
                queue.clear()
        if not queue or t > queue[-1]:
            queue.append(t)

    def ready(self, now):
        if not self.locked():
            return False
        max_age = self.args.input_max_age*1e9
        tolerance = self.args.sync_tolerance*1e9
        for stream, queue in self.streams.items():
            count = 3 if stream == 'height' else 1
            if len(queue) < count or not 0 <= now-queue[-count] <= max_age or queue[-1] > now:
                self.reason = f'{stream} 缺失、过期或时间戳超前'
                return False
        # Same common source time and four depth taps as sand_nav::snapshot.
        latest = t = min(q[-1] for q in self.streams.values())
        if 'depth' in self.streams:
            tolerance = int(tolerance)
            while latest-t <= min(20_000_000, tolerance):
                end = t
                for i in range(4):
                    offset = i*300_000_000
                    past = [d for d in self.streams['depth'] if d <= t-offset+tolerance]
                    if not past:
                        self.reason = 'depth 历史不足'
                        return False
                    end = min(end, past[-1]+offset+tolerance)
                if end == t:
                    break
                t = end
            else:
                self.reason = 'depth 四帧无法同步'
                return False
        for stream, queue in self.streams.items():
            for i in range(4 if stream == 'depth' else 1):
                target = t-i*300_000_000
                closest = min(queue, key=lambda s: abs(s-target))
                if abs(closest-target) > tolerance or (i == 0 and now-closest > max_age):
                    self.reason = f'{stream} 与规划快照不同步，偏差 {(closest-target)/1e6:.1f} ms'
                    return False
        return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', choices=['perception','navigation'], default='perception')
    parser.add_argument('--height_topic', default=FUSED)
    parser.add_argument('--odometry_topic', default='/sapphire/odometry')
    parser.add_argument('--history_topic', default='/fdm/proprio_history')
    parser.add_argument('--depth_topic', default='/stereo/depthmap')
    parser.add_argument('--input_max_age', type=float, default=.7)
    parser.add_argument('--sync_tolerance', type=float, default=.06)
    parser.add_argument('--timeout', type=float, default=15.)
    args = parser.parse_args(argv)
    if not (0 < args.input_max_age < np.inf and 0 <= args.sync_tolerance < .15
            and 0 < args.timeout < np.inf):
        parser.error('invalid timeout or synchronization parameters')
    state = Ready(args)
    rclpy.init(args=[])
    n = rclpy.create_node('cfm_height_check')
    try:
        topics = {'odom':(args.odometry_topic, Odometry), 'height':(args.height_topic, PointCloud2)}
        if args.stage == 'navigation':
            from diffusion_fdm_deployment.msg import FdmProprioHistory
            topics.update(history=(args.history_topic,FdmProprioHistory),depth=(args.depth_topic,Image))
        if state.fused:
            for topic in (SEARCH, STATUS):
                n.create_subscription(String,topic,lambda msg,k=topic: state.report(k,msg.data),5)
        for stream, (topic,cls) in topics.items():
            n.create_subscription(cls,topic,lambda msg,k=stream: state.receive(k,msg),SENSOR)
        deadline = time.monotonic()+args.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(n,timeout_sec=.1)
            if not state.ready(n.get_clock().now().nanoseconds):
                continue
            names = [topic for topic,_ in topics.values()]
            if state.fused:
                names.extend((STATUS, SEARCH))
            for topic in names:
                if n.count_publishers(topic) > 1:
                    raise SystemExit(f'{topic} 有多个发布者，未启动规划器')
            print('感知输入已就绪' if args.stage == 'perception' else '高程、里程计、深度和本体历史同步检查通过')
            return
        raise SystemExit(f'未启动规划器。{state.reason}。保留感知服务，确认就绪后重试 navigation')
    finally:
        n.destroy_node()
        try:
            rclpy.try_shutdown()
        except RuntimeError as exc:
            if 'Failed to close the session' not in str(exc):
                raise
            print(f'警告，关闭 Zenoh 会话失败，保留原检查结果。{exc}', file=sys.stderr, flush=True)


if __name__=='__main__':
    main()
