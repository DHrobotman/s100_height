# Sapphire ROS 2

ROS 2 Humble interface for [Sapphire](https://github.com/wagdeer/sapphire).

Put this package next to the core. The build uses `../sapphire` directly.

```text
ros2_ws/src/
├── sapphire/
└── sapphire_ros2/
```

[sapphire_ros1](https://github.com/wagdeer/sapphire_ros1) is the ROS 1 Noetic package. Topic names, frames, and QoS match that package and are listed in [docs/INTERFACE_CONTRACT.md](docs/INTERFACE_CONTRACT.md).

## Docker

Use the image. It already has Humble and the libraries.

```bash
docker build -f docker/Dockerfile -t sapphire:humble .
docker run --rm -it -v ~/ros2_ws:/workspace sapphire:humble
```

`~/ros2_ws/src` needs both `sapphire` and `sapphire_ros2`. Inside the container:

```bash
source /opt/ros/humble/setup.bash
cd /workspace
colcon build --symlink-install --packages-select sapphire_ros2
source install/setup.bash
```

## Without Docker

| Library | Version | Ubuntu 22.04 |
|---|---|---|
| Eigen | 3.4 | `libeigen3-dev` |
| PCL | 1.12 or newer | `libpcl-dev` |
| OpenMP | | `libomp-dev` |
| spdlog | | `libspdlog-dev` |
| GTSAM | 4.3 | `ppa:borglab/gtsam-release-4.3` |
| small_gicp | 1.0.1 | see below |

toml++ 3.4 is downloaded by CMake when it is not already installed. Message and TF packages are listed in `package.xml`.

```bash
sudo apt install build-essential cmake git software-properties-common \
  libeigen3-dev libpcl-dev libomp-dev libspdlog-dev
sudo add-apt-repository -y ppa:borglab/gtsam-release-4.3
sudo apt install -y libgtsam-dev
```

small_gicp 1.0.1 is built in [docker/Dockerfile](docker/Dockerfile).

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select sapphire_ros2
source install/setup.bash
```

## Run

`config_file` is required. The node subscribes to the LiDAR and IMU topics named in the sensor profile.

```bash
ros2 launch sapphire_ros2 profile.launch.py \
  config_file:=/path/to/sapphire/cfg/sensors/L1Mid.toml \
  rviz:=true
```

The node publishes `/sapphire/odometry` and provides `/sapphire/deskewed`, `/sapphire/laser_scan`, and `/sapphire/laser_scan_world` on demand. It publishes `/sapphire/trajectory`, `/sapphire/pgo/map`, and `/sapphire/pgo/graph` when the profile sets `pgo.enabled` to true.

S100 uses a body-frame height cut and 360 one-degree bins in `base_link`. The following projection defaults apply to generic profiles.

`/sapphire/laser_scan` is a `sensor_msgs/LaserScan` in `pose_frame`: the deskewed cloud cropped to a gravity-aligned slab around the pose origin and projected into the pose frame. `/sapphire/laser_scan_world` carries the same scan re-expressed in `world_frame`, so it can be compared against the world map without a transform; `publish_laser_scan_world:=false` turns it off. Like the other outputs, both are published only while they have subscribers. Both are documented in [docs/INTERFACE_CONTRACT.md](docs/INTERFACE_CONTRACT.md), along with the `laser_scan_*` parameters that shape them.

## Play a bag

```bash
ros2 launch sapphire_ros2 profile.launch.py \
  config_file:=/path/to/sapphire/cfg/sensors/L1Mid.toml \
  use_sim_time:=true \
  trajectory_output:=/path/to/trajectory.tum
```

In another terminal:

```bash
ros2 bag play your_bag --clock
```

Stop the launch with Ctrl-C after the bag ends. That writes `trajectory.tum`. `kill -9` does not. `trajectory_output` replaces the path stored in the TOML profile. Pass it: several profiles point at `/workspace/results/...`.

Dataset profiles and bag conversion are in [DATASET_REPLAY.md](https://github.com/wagdeer/sapphire/blob/master/docs/DATASET_REPLAY.md). ROS 2 has no separate HILTI launch file. That page lists the topics, frames, and time offset for each rig.

## Multi-LiDAR replay

The same node accepts a calibrated rig. For example, with the core installed into the sourced workspace:

```bash
cfg="$(ros2 pkg prefix sapphire_ros2)/share/sapphire/cfg"
ros2 launch sapphire_ros2 profile.launch.py \
  config_file:="$cfg/sensors/L2Airy.toml" \
  trajectory_output:=/tmp/sapphire-dual.tum
```

When the core and wrapper are installed in separate prefixes, use the core's `share/sapphire/cfg` directory. Play the original LiDAR and IMU topics specified in the rig. The estimator publishes the calibrated base pose for multiple LiDARs. The same registration interface accepts one LiDAR.

## License

MIT.
