# 拼帧后、去畸变前的输入降采样

- **状态：** 草案。还没改代码。
- **日期：** 2026-12-10
- **适用：** `cfg/params.toml` 配 `cfg/sensors/L2Airy.toml` 这种双雷达。两台 AIRY 96 线拼成一帧后，去畸变和后端仍在遍历全量点。
- **结论：** 新增 `odometry.input_voxel_size`。`cfg/params.toml` 设为 `0.1`。拼帧完成之后、`deskew()` 之前，每个 0.1 m 格子留一个原始点，时间戳原样保留。去畸变之后现有的 `odometry.voxel_size = 0.25` 采样不动。

## 1. 目标与非目标

### 目标

降低每一帧去畸变的点数，以及关键帧交给后端之后的点数。配准用的 0.25 m 密度保持不变。

`cfg/sensors/` 下的设备文件共用 `cfg/params.toml`。这个键写在 `params.toml` 里，所以走同一份算法参数的设备都会启用。代码默认 `0`，未写这个键的配置保持现在的全量去畸变。

### 非目标

- 不改 `odometry.voxel_size`，也不改 `Registration::VoxelSampler` 的 15 位打包哈希。
- 不把 `deterministicVoxelDownsample` 用到这条路径上。那个函数输出质心，并平均 `timestamp`。
- 不在单台雷达的 `preprocessLidar` 里降采样。重叠区要等两帧都变到车体坐标系、拼成一帧之后再并。
- 不改 `L2Airy.toml` 的 `blind_radius`、`max_range_m`。距离门限仍是 0.5 m 到 40 m。
- 不改后端 1 m 体素、`Moments::fit` 的 6 点门槛、关键帧选取条件。
- 不改去畸变公式、IMU 时间窗，以及 `LidarData` 的 `start_time` / `end_time`。

## 2. 现在点云走到哪里

ROS 路径把每台雷达解码成完整点云，再交给 `LidarInput`。`LidarInput::Impl::accept`（私有，由 `enqueue` / `queuePacket` 调用）对每一台调用 `preprocessLidar`：

- 丢掉坐标或时间戳非有限的点。
- 在该雷达坐标系里丢掉距离小于 `blind_radius` 或大于 `max_range_m` 的点。`L2Airy.toml` 没有 `blind_area`，没有车体裁剪盒。
- 用 `T_to_base` 变到车体坐标系。

`LidarInput::pop` 按时间把前后雷达拼成一帧，交给 `Pipeline::pushPreparedLidar`。这里没有空间降采样。

`Registration::process` 收下这帧之后：

1. `track()` 先 `deskew()`。每个点按自己的 `timestamp` 补偿到扫描结束时刻。输入是拼帧后的全部点。
2. `prepareMapProbes` 对去畸变结果做 `VoxelSampler`，格子是 `odometry.voxel_size`（0.25 m）。每个格子留离格子中心最近的一个点。
3. `observe()` 和 `insertScan()` 只用这份 0.25 m 的点。
4. 初始化第一帧的 `initializeMap()` 不走这层采样，把 `measures_.lidar.pc` 整帧插入局部地图。

关键帧在 `Pipeline::Impl::processScan` 里提交，云是 `registration_.deskewed()`，也就是去畸变后的全量点。后端这些循环按点遍历这份云：

- `pack`：子图，距离上限是 `submap.max_range_m`（30 m），格子 1 m。
- `updateLocalPlanes`：`odometry.enable_map_feedback = true` 时启用。
- `addLidarFactors`：只累加距原点 25 m 以内的点（`squaredNorm() < 625`）。

所以把 `odometry.voxel_size` 调大，只让配准和局部地图插入变稀。去畸变和后端仍按拼帧后的点数计。

单雷达的 `Pipeline::pushLidar` 不经过 `LidarInput`，但同样进入 `Registration::process`。过滤器放在 `process` 入口，两条路径都覆盖。

## 3. 采样规则

新函数放在 `voxel_filter.hpp` / `voxel_filter.cpp`，名字用 `keepNearestVoxelPoint`。

对输入里的每个点：

- 格子下标是 `round(p / leaf)`，与 `VoxelSampler` 一致，不用 `deterministicVoxelDownsample` 的 `floor`。
- 格子中心是 `leaf * 下标`。
- 每个格子保留离中心最近的那个原始 `Point`。`x/y/z`、`intensity`、`timestamp` 都是该点自己的，不平均。
- 距离相等时保留输入顺序里更早的点。
- 坐标非有限的点跳过。调用前 `preprocessLidar` 已经丢掉这些点，这里只是守住函数自己的输入。

返回新的 `PointCloud`。复制 `header`、`sensor_origin_`、`sensor_orientation_`，`width` 为点数，`height` 为 1，`is_dense` 沿用输入（`deterministicVoxelDownsample` 就是这么做的；`VoxelSampler` 则固定写 `true`，这里按输入走，避免凭空改语义）。不修改调用方传入的云，也不改 `LidarData` 的起止时间。扫描时间窗仍按预处理时的首尾点，不因边界点被丢掉而缩小。

输出顺序写死：按输入顺序输出被保留的点。这样同一输入重复运行结果一致，也和上游按点遍历的语义一致（`VoxelSampler` 是按格子首次出现顺序输出，这里不要照抄它）。

体素键用三个 `int64` 坐标，不要复用 `VoxelSampler` 里每个轴 15 位的打包键。0.1 m、40 m 量程用那种打包也放得下，但这个函数会被单独测试，键域不要绑在那个哈希宽度上。

`leaf` 和下标计算用 `float`，与 `VoxelSampler` 的 `float inv_voxel_size_` + `round().cast<int>()` 保持一致；用 double 会在格子边界上和配准采样差一点点，没有实际收益。

`leaf` 必须有限且大于 0，否则抛 `std::invalid_argument`。关闭功能由调用方判断，不把 `0` 传进这个函数。

## 4. 接到哪一次调用

只改 `Registration::process`，在 `measures_ = std::move(scan)` 之前：

```cpp
bool Registration::process(MeasureGroup scan) {
  if (input_voxel_size_ > 0. && scan.lidar.pc && !scan.lidar.pc->empty()) {
    auto reduced = keepNearestVoxelPoint(*scan.lidar.pc, input_voxel_size_);
    scan.lidar.pc = std::move(reduced);
  }
  measures_ = std::move(scan);
  return (this->*state_)();
}
```

`input_voxel_size_` 在构造函数里从 `config.odometry.input_voxel_size` 拷出。

这一帧之后的走向：

- `initializeFilter` 只用 IMU，点变少没有影响。
- `initializeMap` 插入的是过滤后的 `measures_.lidar.pc`。第一帧局部地图不再吃全量点。
- `deskew()` 只补偿留下来的点。每个点仍用自己的时间戳。
- `deskewed()` 是这些点补偿后的结果。关键帧、`/sapphire/deskewed`、`/sapphire/laser_scan` 和后端都看见这份更稀的云。`/sapphire/laser_scan` 现在的 `z_above = 1.0` 和 0.25° 分桶是按全量点云调的，输入降到 0.1 m 之后扫描会明显变稀，需要重新看密度，必要时调小 `laser_scan_angle_increment`。
- 去畸变之后，`VoxelSampler` 仍按 0.25 m 再留一次，供 `observe()` 和 `insertScan()`。
- 风险：`prepareMapProbes` 要求采样结果不少于 `min_probes_`。输入变稀之后 0.25 m 采样出来的点可能低于这个门槛，`initializeMap()` 和 `track()` 会提前返回失败。上真机前先确认 0.1 m 下 `min_probes_` 仍然够用。

双雷达的重叠点已经在车体坐标系里拼在一起，所以 0.1 m 格子会把前后雷达打到同一处的点并成一个，再送去畸变。

每个扫描打一条 `spdlog::debug`，带上过滤前和过滤后的点数。不要用 `info`，10 Hz 会把日志打满。

## 5. 配置

`Config::Odometry` 增加：

```cpp
/// Voxel leaf applied to the merged scan before deskew.
/// Zero keeps every point. Positive leaves one original point per cell.
double input_voxel_size = 0.;
```

`config.cpp` 的 `kNumbers` 增加：

```cpp
OPT("odometry.input_voxel_size", odometry.input_voxel_size, NumberRule::Nonnegative),
```

`validateConfig` 增加两条：

- 值必须有限，且大于等于 0。`NumberRule::Nonnegative` 已挡住负数和非有限数时，这里与现有校验风格对齐再查一次。
- 值大于 `odometry.voxel_size` 时抛 `std::invalid_argument`。输入比配准格子还粗时，0.25 m 采样补不回丢掉的点。相等允许。

`cfg/params.toml` 的 `[odometry]` 写成：

```toml
voxel_size = 0.25
input_voxel_size = 0.1
```

`README.md` 和 `README.zh.md` 里说明 `odometry.voxel_size` 的那一句，补上这一层：它作用在拼帧之后、去畸变之前；`0` 表示关闭；`odometry.voxel_size` 仍是去畸变之后的配准采样。

## 6. 要改的文件

| 文件 | 改动 |
|---|---|
| `include/sapphire/common/types.hpp` | `input_voxel_size`，默认 `0` |
| `include/sapphire/common/voxel_filter.hpp` | 声明 `keepNearestVoxelPoint` |
| `src/common/voxel_filter.cpp` | 实现 |
| `src/common/config.cpp` | 注册键，并在 `validateConfig` 里要求它不大于 `voxel_size` |
| `include/sapphire/frontend/registration.hpp` | 保存 `input_voxel_size_` |
| `src/frontend/registration.cpp` | 构造时赋值；`process` 入口过滤 |
| `cfg/params.toml` | `input_voxel_size = 0.1` |
| `README.md`、`README.zh.md` | 补上一句参数说明 |
| `tests/voxel_filter_test.cpp` | 第 7 节的过滤测试 |
| `tests/config_test.cpp` | 第 7 节的配置测试 |

不改 `lidar_input.cpp`、`preprocessLidar`、`L2Airy.toml`、`deskew()` 和 `VoxelSampler::filter`。

## 7. 测试

`voxel_filter_test.cpp`：

- 同一格子里两个点，保留离中心更近的那个，`timestamp` 和 `intensity` 都是它自己的。
- 两个格子各留一个点。
- 到中心的距离相同，保留输入里更早的点。同一输入再跑一次，输出一致。
- `leaf <= 0` 抛异常。
- 输出云的 `header`、`sensor_origin_`、`sensor_orientation_`、`is_dense` 继承输入。
- 输出顺序等于输入顺序（被丢掉的点不影响其余点的相对顺序）。
- 每个格子最多留一个点：同一格子里放三个点，输出只有一个。

`config_test.cpp`：

- 不写这个键时值为 `0`。
- `0.1` 能读入。
- 负数被拒绝。
- 大于 `odometry.voxel_size` 被拒绝。
- 等于 `odometry.voxel_size` 可以通过。

现有配准测试把 `odometry.voxel_size` 设成 `0.01`，新字段默认是 `0`，那些测试不启用这层过滤。

## 8. 行为上会变什么

`params.toml` 设为 `0.1` 之后，共用这份文件的设备都在去畸变前丢掉近处的重复点。96 线在近处点距只有几厘米，双雷达重叠区会再重复一次，这一层减的是这部分。40 m 附近相邻线的间距已经接近或大于 0.1 m，远处几乎留得住。

单台雷达里，落在同一个小格子里的点是相邻线、时间几乎相同。留下来的点再用自己的时间戳去畸变。前后雷达重叠区的两个点时间可能差一截，格子里只留一个；留下的仍是一次真实测量，位置不会被平均到两个时刻之间。

后端 1 m 格子要至少 6 个点、并且来自至少 2 帧，才会拟合平面。0.1 m 的输入在墙面上仍能凑满。不要把这个值调到 `odometry.voxel_size` 以上；配置校验会拒绝。若 0.1 m 仍不够，只在 `0.1` 和 `0.25` 之间往上试。
