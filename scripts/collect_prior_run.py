"""Collect one independent traversal on the S100. Source runtime_env.sh first."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
import yaml

ROOT = Path(__file__).resolve().parents[1]
DISK = Path('/mnt/data')
RAW = {'/front_lidar', '/rear_lidar', '/front_lidar/imu'}
OUTPUT = {'/sapphire/odometry', '/local_mapping/lidar_world',
          '/elevation_mapping_node/height_map_masked'}
PGO = '/sapphire/pgo/map_from_odom'


def preflight(node):
    parent = DISK / 's100_height_bags'
    if not DISK.is_mount() or not parent.is_dir() or not os.access(parent, os.W_OK):
        raise SystemExit(f'请检查挂载点 {DISK} 和录包目录 {parent} 的写权限')
    time.sleep(2)
    busy = sorted(t for t in OUTPUT if node.count_publishers(t))
    if busy:
        raise SystemExit(f'已有定位或高程节点在发布，取消重复启动 {busy}')
    missing = sorted(t for t in RAW | {'/stereo/rgb_pointcloud'} if not node.count_publishers(t))
    if missing:
        raise SystemExit(f'未发现传感器发布者 {missing}')
    print(f'已检查传感器发布者及录包目录 {parent}', flush=True)
    return parent


def bag_bytes(folder):
    # Never open the active SQLite file. Even a read-only query can block rosbag2.
    return sum(f.stat().st_size for f in folder.glob('*.db3'))


def wait_for_streams(node, folder, topics, running, timeout):
    deadline = time.monotonic() + timeout
    start_size = bag_bytes(folder)
    pending = set(topics)
    subs = {}
    types = {'/front_lidar/imu': Imu, '/sapphire/odometry': Odometry}
    try:
        while running():
            # Check the recorder subscription before sampling one live message per topic.
            for topic in pending - subs.keys():
                if any(s.node_name == 'rosbag2_recorder'
                       for s in node.get_subscriptions_info_by_topic(topic)):
                    subs[topic] = node.create_subscription(
                        types.get(topic, PointCloud2), topic,
                        lambda _, t=topic: pending.discard(t), qos_profile_sensor_data, raw=True)
            if not pending and bag_bytes(folder) > start_size:
                return True
            if time.monotonic() > deadline:
                reason = f'未确认订阅和数据 {sorted(pending)}' if pending else '录包文件未增长'
                raise SystemExit(f'录包启动超时，{reason}')
            rclpy.spin_once(node, timeout_sec=.2)
            for topic in subs.keys() - pending:
                node.destroy_subscription(subs.pop(topic))
    finally:
        for sub in subs.values():
            node.destroy_subscription(sub)
    return False


def collect(parent, node):
    out = parent / time.strftime('scene2_%Y%m%d_%H%M%S')
    children = []
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)

    def start(script, *args):
        children.append(subprocess.Popen(['bash', 'scripts/' + script, *args], cwd=ROOT,
                                         stdin=subprocess.DEVNULL, start_new_session=True))

    def running():
        for child in children:
            if child.poll() is not None:
                raise SystemExit(f'采集进程提前退出 {child.args[1]}，请检查日志')
        return not stopping

    try:
        start('record_prior_debug.sh', '--raw', str(out))
        if wait_for_streams(node, out, RAW, running, 20):
            start('start_mapping.sh', 'lidar_mode:=dual', 'compact_height_map:=true',
                  'outlier_filter_enabled:=false')
            if wait_for_streams(node, out, OUTPUT, running, 45):
                print('关键话题有数据，录包文件正在增长。请静止 10 秒，再遥控走一圈。回到起点停稳 10 秒后按 Ctrl+C。', flush=True)
            while running():
                time.sleep(.5)
    finally:
        for child in children:  # Finalize the bag while the publishers still exist.
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                child.wait()
        print(f'录包目录 {out}', flush=True)
    meta = out / 'metadata.yaml'
    if not meta.exists():
        raise SystemExit('未找到 metadata.yaml，请检查录包是否正常关闭')
    topics = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']['topics_with_message_count']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in topics}
    for name in sorted(RAW | OUTPUT | {PGO}):
        print(name, counts.get(name, 0))
    if any(not counts.get(t) for t in RAW | OUTPUT | {PGO}):
        raise SystemExit('部分验证话题没有数据，请保留本次录包并检查输出')
    print(f'录制完成 {out}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='只检查环境和传感器发布者')
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('prior_recorder_check')
    try:
        folder = preflight(node)
        if not args.check:
            collect(folder, node)
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except RuntimeError as exc:
            print(f'预检节点退出警告 {exc}')
