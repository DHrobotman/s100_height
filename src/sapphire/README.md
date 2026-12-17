# Sapphire

LiDAR-inertial odometry. The library is C++17 and has no ROS dependency. `Pipeline` runs this frontend itself: point-to-plane registration on a rolling voxel map, `iEskf`, and asynchronous submap bundle adjustment.

[中文说明](README.zh.md)

## Configuration

Sensor registrations live in `cfg/sensors/` and use the shared `cfg/params.toml`. Settings are grouped by module, including `[io]`, `[odometry]`, `[submap]`, `[pgo]`, `[sensor.lidar]`, and `[sensor.imu]`. Set `io.map_directory` to choose the map root. Omitting it uses the system temporary directory, typically `/tmp`. Each run gets a `YYYYMMDD-HHMMSS_profile` directory. A nonempty launch parameter `map_directory` overrides the root. Module profiles default to gravity-aligned output and leave feedback BA off.

`odometry.voxel_size` downsamples the deskewed scan. `odometry.input_voxel_size` downsamples the merged scan before deskew, keeping one original point per cell; zero disables it and it must not exceed `odometry.voxel_size`. `odometry.crop_box` removes the body return. `methodB.max_range_m` is the optional frontend cutoff; zero disables it. `methodB.map_range_m` is the sealed-submap range. `pgo.map_voxel_size` is the global-map leaf. After stopping sensor input, call `finishMapping()` before reading the final trajectory or map.

### Registered LiDAR rigs

Load shared algorithm settings and a calibrated rig with `loadLidarRig("cfg/params.toml", "cfg/sensors/L2Airy.toml")`. Construct one `Pipeline` from `rig.config` and one `LidarInput` from the registered sources. All LiDARs use the motion trajectory from one IMU for deskewing. Feed that IMU to the pipeline, call `enqueue(id, cloud)` as each calibrated clock delivers a packet, and drain `processNext()` after IMU or LiDAR arrivals. Drain `processNext(true)` after the last input and before `finishMapping()`.

After deskewing and voxel sampling, each distinct subvoxel addressed in the local map counts as one probe. The shared setting `odometry.min_prob_num` defaults to six probes. Tracking also requires a supported plane match. A whole packet with fewer usable returns than this minimum can be discarded immediately. Small tails cut from a normal packet remain eligible for the next update. Each normal packet arrival triggers a scan ending at the earlier of its last valid point and the latest IMU sample. All currently queued rays up to and including that boundary contribute. Later rays carry forward to the next LiDAR event. An IMU arrival can wake an event that has no covered rays yet. All LiDARs use one IMU history to deskew overlapping scans in their common reference frame. Timestamps must share a clock domain. The queue holds up to one million points and evicts the oldest endpoint first. Shutdown drains covered tails and accounts for evicted or IMU-uncovered points.

## Demos

**S3E**

![S3E RViz mapping](docs/sapphire.gif)

**HILTI 2022**

![HILTI 2022 construction stairs RViz mapping](docs/hilti-2022.gif)

**HILTI 2023**

![HILTI 2023 RViz mapping](docs/hilti-2023.gif)

**Newer College 2020**

![Newer College RViz mapping](docs/newer_college.gif)

## Dependencies

| Package | Version |
|---|---|
| CMake | 3.16+ |
| Compiler | C++17 |
| TBB | |
| Eigen | 3.4 |
| PCL | 1.12+ |
| OpenMP | |
| GTSAM | 4.3 |
| small_gicp | 1.0.1 |
| spdlog | |
| toml++ | 3.4, downloaded automatically if missing |

For ROS, use the Dockerfile in the wrapper repository. Both images already contain Eigen, PCL, OpenMP, spdlog, GTSAM, and small_gicp. The Noetic image also installs toml++ 3.4. The Humble image does not, so CMake downloads it when it is missing.

- [sapphire_ros1](https://github.com/wagdeer/sapphire_ros1): ROS 1 Noetic, `docker/Dockerfile`
- [sapphire_ros2](https://github.com/wagdeer/sapphire_ros2): ROS 2 Humble, `docker/Dockerfile`

To build only the core on Ubuntu 22.04:

```bash
sudo apt update
sudo apt install -y build-essential cmake git software-properties-common \
  libeigen3-dev libpcl-dev libomp-dev libspdlog-dev libtbb-dev
sudo add-apt-repository -y ppa:borglab/gtsam-release-4.3
sudo apt install -y libgtsam-dev
```

Those packages are Eigen 3.4, PCL 1.12, OpenMP, spdlog, and GTSAM 4.3.

small_gicp 1.0.1:

```bash
sudo rm -rf /tmp/small_gicp
git clone --depth 1 --branch v1.0.1 https://github.com/koide3/small_gicp.git /tmp/small_gicp
cmake -S /tmp/small_gicp -B /tmp/small_gicp/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF \
  -DBUILD_EXAMPLES=OFF \
  -DBUILD_BENCHMARKS=OFF \
  -DBUILD_WITH_MARCH_NATIVE=OFF
cmake --build /tmp/small_gicp/build -j"$(nproc)"
sudo cmake --install /tmp/small_gicp/build
```

## Build

```bash
git clone https://github.com/wagdeer/sapphire.git
cd sapphire
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

Tests:

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build -j"$(nproc)"
cmake --build build --target test
```

## Install

```bash
cmake --install build --prefix /opt/sapphire
```

Add `/opt/sapphire` to `CMAKE_PREFIX_PATH`, then `find_package(sapphire REQUIRED)` and link `sapphire`.

## ROS

Put the core next to the wrapper. The wrapper compiles that `sapphire` directory.

```text
ws/src/
├── sapphire/
└── sapphire_ros1/    or sapphire_ros2/
```

Sensor profiles are in `cfg/sensors/`. Replaying a recorded dataset is described in [docs/DATASET_REPLAY.md](docs/DATASET_REPLAY.md).

## Credits

- [DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry): pipeline and submap design
- [small_gicp](https://github.com/koide3/small_gicp): voxel KdTree and parallel sort
- [GTSAM](https://github.com/borglab/gtsam): submap ISAM2

## License

MIT.

## Historical Method B comparison

The table below is the old A/B record. It is not the current benchmark. `benchmarks/method_b.md` and `benchmarks/method_b.csv` stay as that history. The cells are `main` → Method B from those runs. All of them started with an empty map.

| NCLT session | Distance (km) | Final APE (m) | Native Z RMSE (m) | Frontend P99 (ms) | Online peak RSS (MiB) | Export peak RSS (MiB) |
|---|---:|---:|---:|---:|---:|---:|
| 2012-01-08 | 6.49 | 2.832 → 1.297 | 12.303 → 3.912 | 84.54 → 23.44 | 1714.37 → 369.21 | 2939.88 → 453.79 |
| 2012-06-15 | 4.09 | 2.875 → 2.674 | 10.855 → 2.108 | 119.70 → 37.17 | 1227.30 → 326.11 | 1909.26 → 373.96 |
| 2013-01-10 | 1.14 | 1.176 → 0.775 | 5.476 → 1.617 | 89.51 → 23.12 | 387.92 → 301.60 | 526.82 → 307.77 |

On S3E, Method B lowered frontend P99 in all 33 paired runs, with a median paired reduction of 69.6%. Of the 21 runs with trajectory ground truth, final APE improved in 11 and native Z RMSE improved in 18.

[Full comparison](benchmarks/method_b.md) · [CSV](benchmarks/method_b.csv)
