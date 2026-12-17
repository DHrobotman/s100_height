#!/usr/bin/env python3
import argparse
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import yaml

ROOT = Path(__file__).resolve().parents[1]
REQUIRED_ODOM = ('/sapphire/odometry', 'nav_msgs/msg/Odometry')
STEREO_CANDIDATES = ('/stereo/rgb_pointcloud', '/stereo/elevation_cloud')
LIDAR_ELEVATION_TOPIC = '/sapphire/elevation_cloud'
MAP_OUTPUTS = {'/elevation_mapping_node/height_map', '/cloud_height_map', '/elevation_map_dynamic',
               '/elevation_mapping_node/height_map/observed', '/elevation_mapping_node/height_map/filled',
               '/local_mapping/depth_world', '/local_mapping/lidar_world', '/clock'}


def validate_bag(path):
    with (path / 'metadata.yaml').open() as stream:
        info = yaml.safe_load(stream)['rosbag2_bagfile_information']
    topics = {item['topic_metadata']['name']: item for item in info['topics_with_message_count']}
    odom_name, odom_kind = REQUIRED_ODOM
    odom_item = topics.get(odom_name)
    if not odom_item or odom_item['topic_metadata']['type'] != odom_kind or odom_item['message_count'] <= 0:
        raise ValueError(f'缺少有效话题 {odom_name} ({odom_kind})，请使用项目三采集脚本重新录制')
    stereo_topic = None
    for candidate in STEREO_CANDIDATES:
        item = topics.get(candidate)
        if item and item['topic_metadata']['type'] == 'sensor_msgs/msg/PointCloud2' and item['message_count'] > 0:
            stereo_topic = candidate
            break
    lidar_item = topics.get(LIDAR_ELEVATION_TOPIC)
    has_lidar = bool(
        lidar_item
        and lidar_item['topic_metadata']['type'] == 'sensor_msgs/msg/PointCloud2'
        and lidar_item['message_count'] > 0
    )
    if not stereo_topic and not has_lidar:
        raise ValueError(
            f'缺少有效点云话题（需包含 {STEREO_CANDIDATES} 或 {LIDAR_ELEVATION_TOPIC} 之一）'
        )
    for filename in info['relative_file_paths']:
        if not (path / filename).is_file():
            raise ValueError(f'缺少 bag 数据文件：{filename}')
    return topics, stereo_topic, has_lidar


def shutdown(proc):
    if proc and proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description='回放定位输出，重新生成高程图；不重跑定位')
    parser.add_argument('bag', type=Path)
    parser.add_argument('rate', nargs='?', type=float, default=1.)
    parser.add_argument('--loop', action='store_true')
    parser.add_argument('--all-topics', action='store_true',
                        help='播放包内所有话题（包括相机深度图和点云），同时生成高程图')
    parser.add_argument('--no-spatial-history', action='store_true', help='仅显示最近一秒，不保留空间历史')
    parser.add_argument('--no-lidar', action='store_true', help='禁用雷达高程补充点云，仅使用双目点云对照')
    parser.add_argument('--mean-fill', action=argparse.BooleanOptionalAction, default=False,
                        help='启用空缺格补全（默认关闭）')
    parser.add_argument('--no-outlier-filter', action='store_true', help='关闭点云与栅格离群过滤，用于对照')
    parser.add_argument('--mean-fill-radius', type=int, default=1, help='均值补全初始搜索半径，单位为0.2米格子，默认1')
    parser.add_argument('--mean-fill-max-radius', type=int, default=0, help='补全最大搜索半径，单位格；0表示允许搜索整个局部图')
    parser.add_argument('--mean-fill-min-neighbors', type=int, default=1, help='补全所需最少有效邻格，默认1')
    parser.add_argument('--history-max-age', type=float, default=0., help='历史保留秒数上限；0 表示仅按空间范围淘汰')
    parser.add_argument('--map-frame', default='sapphire_odom')
    parser.add_argument('--base-frame', default='sapphire_base_link')
    parser.add_argument('--output-frame', default='base_yaw')
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error('rate 必须为有限正数')
    if not math.isfinite(args.history_max_age) or args.history_max_age < 0:
        parser.error('history-max-age 必须为有限非负数')
    if not 1<=args.mean_fill_radius<40 or not 1<=args.mean_fill_min_neighbors<=(2*(args.mean_fill_max_radius or 39)+1)**2-1:
        parser.error('均值补全半径必须为1～39，邻格数量必须在邻域容量内')
    if args.mean_fill_max_radius!=0 and not args.mean_fill_radius<=args.mean_fill_max_radius<40:
        parser.error('补全最大半径必须为0或不小于初始半径且小于40')
    topics, stereo_topic, has_lidar = validate_bag(args.bag)
    use_lidar = has_lidar and not args.no_lidar
    depth_topic = stereo_topic or '/stereo/rgb_pointcloud'
    probe_topic = stereo_topic if stereo_topic else LIDAR_ELEVATION_TOPIC
    if not stereo_topic and args.no_lidar:
        parser.error('该 bag 仅含雷达高程点云，不能同时指定 --no-lidar')
    node = player = None
    try:
        node = subprocess.Popen(['ros2', 'run', 'lidar_elevation', 'lidar_elevation_node', '--ros-args',
                                 '-p', 'use_sim_time:=true', '-p', f'map_frame:={args.map_frame}',
                                 '-p', f'base_frame:={args.base_frame}',
                                 '-p', f'output_frame:={args.output_frame}',
                                 '-p', f'depth_cloud_topic:={depth_topic}',
                                 '-p', f'lidar_cloud_enabled:={str(use_lidar).lower()}',
                                 '-p', f'lidar_cloud_topic:={LIDAR_ELEVATION_TOPIC}',
                                 '-p', f'spatial_history_enabled:={str(not args.no_spatial_history).lower()}',
                                 '-p', f'history_max_age_seconds:={args.history_max_age}',
                                 '-p', f'mean_fill_enabled:={str(args.mean_fill).lower()}',
                                 '-p', f'outlier_filter_enabled:={str(not args.no_outlier_filter).lower()}',
                                 '-p', f'mean_fill_radius_cells:={args.mean_fill_radius}',
                                 '-p', f'mean_fill_max_radius_cells:={args.mean_fill_max_radius}',
                                 '-p', f'mean_fill_min_neighbors:={args.mean_fill_min_neighbors}',
                                 '-p', 'scan_window_seconds:=0.5'], start_new_session=True)
        ready = False
        for _ in range(30):
            if node.poll() is not None:
                raise RuntimeError('高程节点启动失败')
            # Discover using this process's domain and middleware, not a daemon
            # left running with a different RMW implementation.
            result = subprocess.run(['ros2', 'topic', 'info', probe_topic,
                                     '--no-daemon', '--spin-time', '1'],
                                    capture_output=True, text=True, timeout=5)
            match = re.search(r'Subscription count:\s*(\d+)', result.stdout)
            if match and int(match.group(1)) >= 1:
                ready = True
                break
            time.sleep(.2)
        if not ready:
            raise RuntimeError('高程节点订阅未就绪，请检查 ROS 通信配置')
        command = ['ros2', 'bag', 'play', str(args.bag.resolve()), '--clock', '100',
                   '--rate', str(args.rate), '--qos-profile-overrides-path',
                   str(ROOT / 'scripts/qos_replay.yaml')]
        if args.loop:
            command += ['--loop']
        base_topics = {REQUIRED_ODOM[0]}
        if stereo_topic:
            base_topics.add(stereo_topic)
        if use_lidar:
            base_topics.add(LIDAR_ELEVATION_TOPIC)
        selected = topics.keys() - MAP_OUTPUTS if args.all_topics else base_topics | (
            topics.keys() & {'/tf', '/tf_static'})
        command += ['--topics', *sorted(selected)]
        print(f'回放 ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID")}，速率={args.rate}；Ctrl+C 结束', flush=True)
        player = subprocess.Popen(command, start_new_session=True)
        while player.poll() is None:
            if node.poll() is not None:
                raise RuntimeError('高程节点在回放期间退出')
            time.sleep(.2)
        if player.returncode not in (0, -signal.SIGINT, 130):
            raise RuntimeError(f'bag 回放异常退出：{player.returncode}')
    except KeyboardInterrupt:
        pass
    finally:
        shutdown(player)
        shutdown(node)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, RuntimeError, subprocess.SubprocessError, OSError, yaml.YAMLError) as error:
        print(f'错误：{error}', file=sys.stderr)
        sys.exit(1)
