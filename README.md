# S100 定位与局部高程图

[静态 PCD 建图、局部查询与先验融合操作说明](PRIOR_MAP.md)

Sapphire 使用前后双雷达（默认 `lidar_mode:=dual`）和 IMU 估计里程计，并按需发布局部裁剪的全分辨率去畸变雷达点云 `/sapphire/elevation_cloud`（`sapphire_odom` 系，无订阅者时不构建消息）。高程节点同时订阅双目相机点云（联合启动默认 `/stereo/rgb_pointcloud`）、双雷达高程点云 `/sapphire/elevation_cloud` 和 `/sapphire/odometry`，在连续的 `sapphire_odom` 系内做方差加权多源融合。联合启动时局部图以机身为中心，覆盖 11 × 11 m，分辨率为 0.05 m，最近观测窗口为 0.5 秒，历史格按空间淘汰。以机身为圆心，保留 FDM 矩形绕机身转一圈所覆盖的圆盘，按格子外边缘计算半径约 5.04 m。圆内实测高度默认不按时间过期，移出圆盘的格子被清除。

| 用途 | 发布话题 | 栅格约定 |
| --- | --- | --- |
| FDM | `/elevation_mapping_node/height_map` | 46 列 × 60 行，0.1 m，按行存储 |
| loco | `/cloud_height_map` | 16 × 11，0.1 m，176 点，先遍历同一 x 下的 y |

两路输出默认都标记为 `base_link_fix`，与水平机身系 `base_yaw` 对齐。首个有效里程计位姿建立初始圆盘。节点在内存中按 0.05 m 网格保存圆盘内融合后的实测高程。原地转动只改变 FDM 查询矩形的朝向，点云离开相机视野后，对应位置的历史实测值仍可查询。缓存更新独立于输出话题的订阅情况。

FDM 每帧发布 2760 个有限的 `z`，全部标记为 `height_valid=1`。默认优先使用圆盘内的实测高程，其余格子按**当前**机身下方 `initial_ground_offset`（默认 0.38 m）的水平地面估计。完整格式中实测格为 `observed=1, filled=0`，估计格为 `observed=0, filled=1`。地面估计只用于当帧输出。有深度帧时使用采集时刻位姿，深度中断而里程计继续更新时，按新位姿查询历史地图。紧凑格式 `compact_height_map:=true` 使用相同的尺寸和高程。

loco 使用启动时机身下方的水平面作为初始圆盘的地面估计，平移后新进入窗口的未知格为 `z=NaN, height_valid=0`。两路输出的邻域和台阶补全默认关闭。

## 对时和外参

节点使用相机消息的 `header.stamp`，在相邻的 Sapphire 位姿之间对平移做线性插值、对旋转做球面插值，再按以下顺序变换每个点：

```text
p_odom = T_odom_base(t_cloud) × T_base_camera × p_camera
```

联合启动默认接收已转换到机身系 `base_link` 的 `/stereo/rgb_pointcloud`，因此将 `camera_to_base` 设为单位变换。单独运行高程节点时，默认接收光学系 `stereo_camera` 点云，外参取自 S100 双目节点的 `T_base_camera_front`。高程节点参数 `camera_to_base` 的顺序为 `[x, y, z, qx, qy, qz, qw]`，默认值为 `[0.32608982, 0.04937172, -0.03761525, 0.50564567, -0.49632748, 0.50618881, -0.49168525]`。节点用同一组外参发布 `sapphire_base_link → stereo_camera` 静态 TF。切换时先停止此前手动启动的相机静态 TF 发布器。

节点校验点云帧和里程计父子帧，并支持双目与雷达帧在滑动窗口内交错到达（按采集时刻有序重放，输出位姿时间戳保持单调不回退）。雷达点云使用独立的 3D 离群滤波（默认半径 `0.25 m`、最少邻点 `2`）、悬空物坡度包络滤波（`lidar_height_filter_enabled:=true`）以及更高的测距权重（`lidar_noise_multiplier:=1.0`，双目默认 `2.0`），补充机身侧后方盲区与远距地形。里程计尚未覆盖采集时刻时，节点默认最多等待 0.3 秒；相邻位姿间隔大于 0.2 秒时跳过该区间的插值。RViz 可使用 `map` 作为 Fixed Frame，原始点云的 QoS 选择 Best Effort。要查看实际参与融合的世界系点，可订阅 `/local_mapping/depth_world`（双目）和 `/local_mapping/lidar_world`（双雷达）。

## S100 定位配置

本工作区使用 Sapphire 的 `Pipeline` 和 `LidarInput`。联合启动读取 `src/sapphire/cfg/params.toml` 以及 `cfg/sensors/L2Airy.toml` 的点时间、量程和噪声参数。S100 适配层从 `src/sapphire_ros2/config/calibration_results_s100.yaml` 读取前雷达、后雷达和前 IMU 的安装变换，使用 `/front_lidar/imu`，加速度默认按 g 输入。两个雷达都使用绝对秒 `timestamp`。原有 `dual_lidar_sync_tolerance_sec` 仅保留启动参数兼容性，新版按逐点时间及 IMU 覆盖范围分批处理。

定位分支保留 0.10 m 输入体素和 0.25 m 配准体素。高程分支按订阅需求复用 IMU 轨迹，对体素过滤前的有效点去畸变，使用各批次修正后的位姿转换到 `sapphire_odom`，在机身水平半径 5.5 m、高差 ±1.5 m 内裁剪。回环修正单独发布到 `sapphire_map → sapphire_odom`。全局地图及轨迹在 `sapphire_map` 下发布。可用 `map_directory:=/path/to/maps` 指定地图保存目录，默认在系统临时目录下创建独立会话。

`sapphire.launch.py` 单独启动默认使用前雷达。通用配置文件入口为 `profile.launch.py`，使用传入的传感器配置。S100 联合运行请用下面的脚本。

### S100 二维激光扫描

Sapphire 定位收敛后，有兼容订阅者且扫描时间有匹配位姿时，按扫描周期发布 `/sapphire/laser_scan`（`sensor_msgs/msg/LaserScan`，Best Effort，队列深度 1）。单独启动定位即可使用，关闭 `elevation_cloud_enabled` 也可发布。Sapphire 发布 `sapphire_base_link → base_link` 单位静态 TF。联合启动时高程节点不再重复发布这条 TF。

前后雷达按 S100 外参校准并去畸变，按扫描时间变换到 `base_link` 后再筛选。沿用 L1 的扫描尺寸，机身系 Z 为 −0.15 到 +0.30 m，XY 距离为 0.25 到 5.0 m。每帧 360 格，从 −180° 到 +179°，每度一格。下标 0、90、180、270 分别对应后、右、前、左。每格保留本周期最近回波，空格为 +inf，不累积历史帧。所有方向共用一个位姿，`time_increment=0`。

定位运行时，在已加载工作区环境的终端查看单帧消息。

```bash
ros2 topic echo /sapphire/laser_scan --qos-reliability best_effort --once
```

## 编译和启动

本机已在 `.migration/deps/usr` 安装工作区私有依赖。迁移到新机器时，先安装 ROS 2 Humble、PCL、Eigen、Boost、TBB、spdlog、yaml-cpp 开发包和 libmetis5。若缺少 GTSAM 4.3、small_gicp 1.0.1 或 toml++ 3.4，可在 Ubuntu 22.04 上执行 `./scripts/prepare_sapphire_deps.sh`。请在目标架构上重新构建，避免复制其他架构的编译产物。

在 S100 工作空间根目录运行。联合启动入口同时启动 Sapphire 和高程节点；若 Sapphire 已在运行，使用 `./scripts/start_mapping.sh start_localization:=false` 只启动高程节点。使用替换版本前，先结束旧高程节点，让两路输出各有一个发布者。

```bash
./build.sh
./scripts/start_mapping.sh
```

双目输入由 S100 的 `robot-camera` 和 `perception-stereo` 提供。相机条目停止时，可在板端执行 `robot-launch start robot-camera`（即使相机暂未开启，前后双雷达点云仍可独立维持 360° 局部高程图）。联合启动默认开启前后双雷达（`lidar_mode:=dual`）及 `calibration_results_s100.yaml` 标定外参；如需仅使用前雷达或关闭雷达高程补充，可传入 `lidar_mode:=front` 或 `lidar_cloud_enabled:=false`。

## 离线回放

录制 `/sapphire/odometry`、双目点云（`/stereo/rgb_pointcloud` 或 `/stereo/elevation_cloud`）以及 `/sapphire/elevation_cloud` 即可重算多源融合后的两路高程图（旧包仅含双目点云也可直接回放；新包可通过 `--no-lidar` 对照仅双目效果）。需要在 RViz 中按地图坐标系显示时，一并录制 `/tf` 和 `/tf_static`。回放默认使用 ROS 域 25 和仿真时间。

```bash
./scripts/replay_offline_elevation.sh /绝对路径/bag目录
```


## 本地验证

```bash
BUILD_TESTING=ON ./build.sh
source scripts/runtime_env.sh
ctest --test-dir build/sapphire_ros2 --output-on-failure
ctest --test-dir build/lidar_elevation --output-on-failure
python3 scripts/smoke_s100_pipeline.py
```

端到端测试在本机 ROS 域 119 使用仿真时钟，分别输入双雷达转向场景和单前雷达静止场景，检查里程计、TF、诊断、点云密度、墙面位置及两路高程输出。测试启动阶段尚未获得里程计时，可能丢弃最初几帧。实机验证需要同步的原始前后雷达、前 IMU 和双目数据。

### FDM 实测掩码与合成点云回归

原始 height_map 和 /cloud_height_map 保持不变。订阅 /elevation_mapping_node/height_map_masked 可得到同网格、同源时间、相同 z 的 FDM 对照图。height_valid 为 1 表示存在真实观测（含历史），为 0 表示仅有填充值。observation_age 为该输出格最近一次实测距融合时刻的秒数，没有观测时为 NaN。默认空间历史按范围淘汰，不按年龄淘汰。未订阅时跳过对照图序列化。

在 src/lidar_elevation 下运行以下命令可重复合成测试。三档前进速度均叠加相同的轻微横向摆动。各跑 50 帧，前 10 帧预热，输出剩余 40 帧 add 和 snapshot 的平均进程 CPU 时间和所有帧的栅格校验值。此时间不含 ROS 发布、输入滤波与推理。

```bash
g++ -std=c++17 -O3 -DNDEBUG -Iinclude test/grid_benchmark.cpp -o /tmp/lidar_grid_bench
for i in 1 2 3; do nice -n 19 /tmp/lidar_grid_bench; done
```
