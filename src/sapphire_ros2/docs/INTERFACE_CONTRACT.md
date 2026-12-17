# Interface

`sapphire_ros1` and `sapphire_ros2` take the same parameters and publish the same topics. Queue settings differ because ROS 1 has no QoS.

## Parameters

The table and scan description below give the generic profile defaults. For calibrated S100 launches, Sapphire publishes the identity TF from `sapphire_base_link` to `base_link`. It projects each deskewed cycle in `base_link`, including the height cut of −0.15 to +0.30 m. Planar range is 0.25 to 5.0 m. The 360 bearings run from −180° to +179° at 1° intervals. Points round to the nearest bearing and wrap at the rear. All bearings share the cycle timestamp and `time_increment` is zero.

| Parameter | Default | Meaning |
|---|---|---|
| `config_file` | required | Absolute path to a TOML profile in the core `cfg/` directory |
| `world_frame` | `map` | Parent frame for poses and map-frame clouds |
| `lidar_frame` | `lidar` | LiDAR frame name |
| `imu_frame` | `imu` | IMU frame name |
| `pose_frame` | `lidar` | `lidar` or `imu`. Odometry, TF, the path, and the TUM file all use this frame |
| `lidar_time_offset` | `0.0` | Seconds added to the scan header and to every point time |
| `imu_time_offset` | `0.0` | Seconds added to every IMU stamp |
| `trajectory_output` | empty | TUM path. Empty uses `output.trajectory_dir` from the profile |
| `map_directory` | required | Fresh Method B map directory. The caller passes it. An empty path and a directory that already exists and is not empty are rejected before mapping starts |
| `laser_scan_z_below` | `0.10` | Keep points with world z >= pose z - value, in metres |
| `laser_scan_z_above` | `1.0` | Keep points with world z <= pose z + value, in metres |
| `laser_scan_z_offset` | `0.0` | Shift the slab relative to the pose origin, in metres |
| `laser_scan_angle_min` | `-pi` | Scan start angle in `pose_frame`, in radians |
| `laser_scan_angle_max` | `pi` | Scan end angle in `pose_frame`, in radians |
| `laser_scan_angle_increment` | `0.25 deg` | Angular width of one bin, in radians |
| `laser_scan_range_min` | `0.3` | Readings below this range are dropped, in metres |
| `laser_scan_range_max` | `50.0` | Readings above this range are dropped, in metres |
| `publish_laser_scan_world` | `true` | Publish the diagnostic scan re-expressed in `world_frame` |

Launch arguments override the topic names. The node itself subscribes to `lidar/points` and `imu/data`, and the launch file remaps those names.

An invalid laser scan parameter stops the node at startup, like a bad `config_file`.

## Topics

| Direction | Default name | Type |
|---|---|---|
| Input | `/front_lidar` | `sensor_msgs/PointCloud2` |
| Input | `/front_lidar/imu` | `sensor_msgs/Imu` |
| Output | `/sapphire/odometry` | `nav_msgs/Odometry` |
| Output | `/sapphire/deskewed` | `sensor_msgs/PointCloud2` |
| Output | `/sapphire/laser_scan` | `sensor_msgs/LaserScan` |
| Output | `/sapphire/laser_scan_world` | `sensor_msgs/LaserScan` |
| Output | `/sapphire/trajectory` | `nav_msgs/Path` |
| Output | `/sapphire/pgo/map` | `sensor_msgs/PointCloud2` |
| Output | `/sapphire/pgo/graph` | `visualization_msgs/MarkerArray` |

Odometry, the deskewed cloud, the trajectory, the PGO map, and the PGO graph are always advertised. An empty trajectory or an empty map is not published.

## Queues

| Stream | ROS 1 | ROS 2 |
|---|---|---|
| LiDAR | queue 1 | best effort, keep last 1 |
| IMU | queue 100 | best effort, keep last 100 |
| Odometry | queue 10 | reliable, keep last 10 |
| Deskewed cloud | queue 1 | best effort, keep last 1 |
| Laser scan | queue 1 | best effort, keep last 1 |
| Diagnostic world-frame scan | queue 1 | best effort, keep last 1 |
| Trajectory | queue 1, latched | reliable, transient local, keep last 1 |
| PGO map and graph | queue 1, latched | reliable, transient local, keep last 1 |

LiDAR and IMU are processed on separate threads. A scan is dropped when IMU samples covering the end of that scan do not arrive in time.

## Scan cycles

A rig produces one batch per LiDAR, so a scan cycle spans several batches. Publishing each batch on its own makes `/sapphire/deskewed` and `/sapphire/laser_scan` alternate between partial fields of view, and two batches of one cycle can share a stamp. Both topics are therefore published once per scan cycle, from one cloud merged across the registered LiDARs.

The cycle is published when every registered LiDAR has contributed, or when it has been waiting longer than 0.25 s. A LiDAR that is late or missing therefore costs one partial cycle, not a stall. The timeout is evaluated when the next batch arrives, so a cycle that is still incomplete when the data stops altogether is not published. Every batch is already in the world frame, so merging them is a rigid concatenation of correct world points.

The merged cloud is one snapshot of the world and carries one timestamp: the latest point timestamp of its newest batch. That timestamp is the stamp of both topics.

The scan is projected with the transform a consumer reads from TF at that same stamp. The node keeps the last 3 s of the transforms it broadcasts on TF and interpolates them at the scan stamp, linearly for the translation and with a shortest-path slerp for the rotation, which is what a TF consumer computes for the same stamp. The projection and the placement therefore cannot disagree, and the scan stays aligned with the map while the robot turns. A cycle whose stamp is not bracketed by poses within 0.1 s is dropped with a throttled warning; the pose is never extrapolated.

## Laser scan

`/sapphire/laser_scan` is the deskewed cloud projected into a 2D scan in `pose_frame`. `header.stamp` is the stamp of the scan the cloud belongs to, and `header.frame_id` is the `pose_frame` name, so the same transform the node broadcasts for odometry applies.

Each point is kept when its **world** z falls inside `[pose z - laser_scan_z_below, pose z + laser_scan_z_above]`. The slab is cut along the world z axis, which the gravity alignment keeps parallel to gravity, so a pitched or rolled robot still gets a horizontal slice and does not drag the cut through the ground. The survivors are transformed into `pose_frame`, binned by azimuth, and each bin keeps its nearest reading. Empty bins hold `+inf`, and `intensities` carries the intensity of the point that won the bin.

`scan_time` is the point-time span of the whole cloud. `sensor_msgs/LaserScan` has no per-ray time array, so `time_increment` is the uniform approximation `scan_time / ranges.size()`.

The scan and the deskewed cloud are published only while they have subscribers. `sapphire_ros1` does not publish the scan.

## Diagnostic world-frame scan

`/sapphire/laser_scan_world` carries the same scan as `/sapphire/laser_scan`, re-expressed in `world_frame` with the same pose and the same stamp. Every finite reading is placed where a consumer of the pose-frame scan draws it, `T_world_pose * (range * cos, range * sin, 0)`, and the resulting world points are re-binned by azimuth around the world origin. A consumer of this message needs no transform, so the scan can be compared directly against `/sapphire/deskewed` and the world map when a placement looks wrong.

Readings are quantised to the new bins, and two readings that fall into one world bin keep only the nearer one, so this message has fewer returns than the pose-frame scan. It is published only while it has subscribers, and `publish_laser_scan_world:=false` turns it off.

## Trajectory file

On shutdown the node stops accepting LiDAR and IMU, calls `finishMapping()`, and waits for that call to return. It then reads the final pose-graph snapshot, global map, and trajectory, publishes those outputs, and writes the TUM file once. `trajectory_output` overrides `output.trajectory_dir`. An empty output path writes nothing and is not a failure. A configured trajectory with no poses fails shutdown. The live `/sapphire/trajectory` topic still updates during the run.

A malformed cloud or IMU message is logged and dropped. A bad `config_file` or an unknown parameter value stops the node at startup.
