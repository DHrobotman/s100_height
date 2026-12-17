# S100 静态高程先验与实时融合

脚本运行在 S100 的 ~/s100_height 下，继承 scripts/runtime_env.sh 的 ROS 域和中间件。需要 ROS 2 Humble、rclpy、std_srvs、NumPy 和 SciPy。建图、先验查询均为旁路进程，不发布运动指令，不替换 /cloud_height_map，不改变原链路及其 CPU 优化。

## 录制独立验证数据

S100 部署新版本后，保持遥控，确认前后雷达、前雷达 IMU 和双目驱动正在发布数据。不要同时运行两套 Sapphire。先录包，再启动定位，采集一条完整的独立闭环轨迹。无需启动 CFM、FDM 或建图服务。

在已挂载 NVMe 的 S100 上，推荐用一个终端执行

```bash
cd ~/s100_height && bash scripts/collect_prior_run.sh
```

可加 `--check` 只检查录包目录和发布者。正常运行时，脚本先确认录包器已订阅双雷达和 IMU、对应话题有数据且录包文件在增长，再启动 Sapphire 和实时高程。录制期间不打开数据库，结束后从 metadata.yaml 核对各话题条数。看到“关键话题有数据，录包文件正在增长”后静止 10 秒，再遥控走一圈。回到相同位置和朝向停稳 10 秒后按一次 Ctrl+C。脚本先关闭录包，再关闭本次启动的定位和高程节点，打印话题计数与 `/mnt/data/s100_height_bags/scene2_时间` 路径。此模式用于后续离线匹配，不加载旧 PCD。

也可以分两个终端手动执行。终端一先检查剩余空间。省略 `--raw` 可减少磁盘流量，但不能从传感器输入重跑 Sapphire。

```bash
cd ~/s100_height
df -h /mnt/data
mountpoint -q /mnt/data && bash scripts/record_prior_debug.sh --raw "/mnt/data/s100_height_bags/scene2_$(date +%Y%m%d_%H%M%S)"
```

终端二在没有正在运行的定位实例时执行。

```bash
cd ~/s100_height
bash scripts/start_mapping.sh lidar_mode:=dual compact_height_map:=true outlier_filter_enabled:=false
```

确认 `/sapphire/odometry`、`/local_mapping/lidar_world`、`/elevation_mapping_node/height_map_masked` 和 `/sapphire/pgo/map_from_odom` 已被录制。前后静止各约 10 秒，走过开阔区、转角和重复走廊，尽量回到相同位置和朝向。保持定位运行，先在终端一按 Ctrl+C 并等待写盘完成。默认保存为 `~/prior_debug_时间`。建议记下起点与终点实际偏差。原始选项额外记录双雷达和前雷达 IMU，不包含原始双目点云。未启动先验服务时没有 /elevation/fused 和先验状态属于正常现象。

## 建图

先确认现有 Sapphire 和实时高程节点在运行。如果已启动 start_cfm_pipeline.sh，无需再次启动定位。仅需要传感器建图且尚未启动定位时，在独立终端执行以下命令。

```bash
cd ~/s100_height
bash scripts/start_mapping.sh compact_height_map:=true outlier_filter_enabled:=false
```

选择方便回到的起点并记住机身朝向。待定位稳定后开始录制。在已有外部遥控模式下从多个方向覆盖需要建图的区域，尽量排除移动物体。保持该终端运行。

```bash
cd ~/s100_height
bash scripts/start_global_mapping.sh maps/scene_001
```

结束前停稳几秒，保持定位与建图进程运行。另开终端执行保存。成功后建图进程自动退出，定位与实时地图继续运行。不要提前 Ctrl+C。新建场景请使用新的目录名，已有场景不覆盖。

```bash
cd ~/s100_height
bash scripts/save_global_map.sh
```

- global_map.pcd 为过滤后多帧三维体素，elevation_map.pcd 为同一水平格中最高的稳定体素。二者都是二进制 PCD，含 x、y、z 和 support，单位米。
- metadata.yaml 保存起始机身位姿、坐标系、有效帧数、分辨率等。localization/poses.npz 保存与关键帧对应的校正位姿和里程计位姿。复制地图时请保留整个目录。
- 点云来自 /local_mapping/depth_world 和 /local_mapping/lidar_world，已由现有高程节点按采集时间做外参、运动及自遮挡处理。每源最短采样间隔 180 ms，按 5 cm 体素去重，默认至少三个独立采样帧支持。可用 --min-observations 调整。每个传感器帧单独计票。重复观测只能减少瞬态噪声，静止行人等仍可能进入地图。
- 保存时读取最新 /sapphire/trajectory，按采集时刻分别插值地图与 odom 位姿，使用 T_map_base × inverse(T_odom_base) 修正点云。拒绝超出时间覆盖和长间隔的帧，覆盖率低于 80% 时停止导出。该轨迹为保存时刻的最新解，后续回环不会改写已保存的地图。
- 保存失败时看终端日志，保持进程运行可再次尝试。隐藏目录 .scene_001.partial 存放未完成的临时采样，成功后清除。该流程面向单层地形，不支持同一 XY 位置多个楼层。

### 采集可重建的新场景

以下命令用于已同步支持 `--keep-scans` 的原 S100。有定位与实时高程在运行时无需重复启动。确认硬盘已挂载且空间足够，使用新目录名，双雷达与双目都必须有持续增长的 captures 计数。

```bash
cd ~/s100_height
mountpoint -q /mnt/data && df -h /mnt/data
bash scripts/start_global_mapping.sh --help | grep -- --keep-scans
mountpoint -q /mnt/data && bash scripts/start_global_mapping.sh /mnt/data/s100_height_bags/scene_003 --filter-dynamic --keep-scans
```

遥控走过有墙角、台阶上下沿、独立障碍物、悬空物和空旷地面的路线。尽量从正面、侧面和反向观察相同结构，记下几处已知高度和位置。回到起点停稳，定位与建图均保持运行，另一终端执行 `cd ~/s100_height && bash scripts/save_global_map.sh`。确认输出含 `scans retained` 后保留整个场景目录。另一次从不同位置启动的独立验证包用于检验跨次重定位和盲格补全，不能用同次建图数据充当独立验证。

`--keep-scans` 在保存期间用同一文件系统内的硬链接把全部采样帧保留到 `scans/<序号>.npy`，临时文件清理后仍占用磁盘。序号对应 `localization/session.npz` 的 stamps 和 sources，含保存时未匹配到位姿的帧，不能直接当作 poses.npz 的索引。数据是经过空间过滤和单帧去重的 sapphire_odom 坐标系 XYZ，无法恢复原始图像和被滤掉的点。未指定该选项时保持原清理策略。

离线重建需指定不存在的输出目录，默认使用原场景的最低帧数与动态过滤开关。可用 `--min-observations` 或 `--no-filter-dynamic` 做对照。重建只导出结果，不复制逐帧存档。动态过滤依赖项目中的外参，请使用与采集时相同的标定。

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 python3 scripts/prior/rebuild_scene.py maps/scene_003 maps/scene_003_rebuilt
```

### 新场景留存数据

- `localization/session.npz` 保留接收的完整有序里程计、保存时的 Sapphire 轨迹、各帧来源和相对 epoch 的纳秒时间。loops 为保存前最后收到的回环约束快照，可能包含本次定位中早于开始建图的约束。received 为假表示没有快照，不能据此断言没有回环。保存时仍在构建的子图可能尚未进入快照。
- `/sapphire/pgo/constraints` 的每行包含源和目标关键帧 ID、二者的绝对秒时间戳、全局标志、目标系下源 IMU 位姿 xyz 和 xyzw、按行展开的 6×6 协方差（旋转在前）。它记录已接受的局部和全局回环，不包含所有惯导因子。
- `localization/keyframes.npz` 保存通过稳定性筛选的雷达关键帧、与 poses.npz 对应的位置索引、点云偏移和极坐标高度描述子。首次及距离上帧至少 0.4 m 或转向 0.25 rad 时选择有足够几何结构的帧。全局匹配时最多补两组候选，仍检查其它路线候选。没有足够有效帧时不生成该文件，旧图沿用原路线搜索。
- `PYTHONNOUSERSITE=1 python3 scripts/prior/audit_scene.py maps/scene_002` 可检查固定起点变换与保存轨迹之间的差异。此差异没有外部真值，不代表真实定位误差。

### 可选的动态障碍物过滤

新建场景时，可用下列命令代替上面的录制命令。仍在另一终端执行 `bash scripts/save_global_map.sh`。需要 PyYAML 和项目内的 S100 外参文件。

```bash
cd ~/s100_height
bash scripts/start_global_mapping.sh maps/scene_002 --filter-dynamic
```

录制时尽量在行人离开后再次观察原位置，让传感器看到后面的墙或地面，并持续几秒。保存时，脚本用校正后的逐帧点云检查短暂出现的体素。首次和末次命中相隔不足 2 秒，且在这段时间之外至少 3 次看到同方向远 20 cm 以上的表面，才可能剔除。每次计票至少间隔 0.5 秒。缺测和被遮挡不计票。邻近长期稳定表面的点受保护。双雷达合并点云没有逐点来源，按两个雷达原点分别检查，两者都通过才计票。

过滤只在保存时运行，增加导出时间和存储占用，不改变实时避障。它不识别物体类别，停留较久的行人、紧贴静态表面或离开后未再观测到背景的物体可能残留。已保存场景没有逐帧数据，不能仅凭最终 PCD 重跑此检查。

- 场景根目录的 `global_map.pcd` 和 `elevation_map.pcd` 为过滤结果。移除高点后按剩余体素重新取最高点。
- `unfiltered/` 保留动态过滤前的两张图。发生剔除时才生成 `dynamic_candidates.pcd`，可对照检查。统计见 `metadata.yaml` 的 `dynamic_filter`。
- 需要使用新先验时，将下面查询命令的场景路径改为 `maps/scene_002`。不加 `--filter-dynamic` 保持原流程。

## 查询和融合

如需单独验证，保持原定位及实时高程运行，在独立终端执行以下命令并保持运行。如果启动脚本已经启动 fdm-prior-elevation，请勿重复启动。

```bash
cd ~/s100_height
bash scripts/start_prior_elevation.sh maps/scene_002 --mode hybrid
```

在另一终端查看状态。

```bash
cd ~/s100_height
source scripts/runtime_env.sh
ros2 topic echo /elevation/prior_status --once
ros2 topic hz /elevation/fused
```

- hybrid 以先验为基准，叠加近期真实观测。启动后显示 live_fallback_waiting_trigger，使用现有实时地图。手动触发后，多帧独立配准一致且确认帧有效时锁定 prior_map 与 sapphire_odom 之间的变换，停止 ICP。锁定后只缓存最近两帧 /local_mapping/lidar_world 用于按需校正，仍有点云传输开销。实时双目和双雷达融合继续运行。
- prior 只使用先验按 odom 截取，未对齐时显示 waiting_alignment，暂停输出。手动触发对齐需要当前雷达点云。
- live 输出实时观测及原空间历史，不加载先验。
- 默认沿 localization/poses.npz 保存的整条建图轨迹及附近区域搜索位置，按 5° 间隔搜索完整航向，使用多分辨率体素密度和三维点云配准，并允许小幅倾角修正。无需返回建图起点。位置远离路线、地图外、空旷或重复结构区域可能失败或误配。单次请求内允许重试，默认 20 秒超时，可用 --relocalize-timeout 修改。默认 manual 策略锁定后仅用里程计推进局部查询，不再自动重新定位，长期里程计漂移也不会自动修正。已知位置可单独启动并传 --initial X Y Z YAW，指定当前机身在旧地图中的近似位置与朝向，单位米和弧度。应与实际位置相差约几十厘米和几度以内。空旷平地或重复结构可能配准失败或错误匹配。请先在 RViz 对照静态图和实时图。
- 已经独立测得旧地图到本次 odom 的坐标关系时，可用 --map-from-odom X Y Z YAW 明确指定 T_map_odom，脚本不再做配准。此模式标记 aligned_manual，输入错误没有自动保护。

### 墙体与墙内缺测格

`/elevation/fused` 使用独立墙体层。读取 `global_map.pcd` 时直接提取竖直结构，保留地表查询和定位使用的原始数据。在 hybrid 和 live 模式下，节点也持续订阅 `/local_mapping/lidar_world`，从最近 0.3 秒内至多四帧的数据提取实时墙体，按当前位姿重新投影。纯 prior 模式只使用静态墙体。原始高程节点的 `height_map`、`height_map_masked` 和 `/cloud_height_map` 维持原样。

1. 在地图系或里程计系按 10 cm 量化 XYZ。同一水平格至少有 6 个不同高度层，跨度至少 70 cm，中间不能连续缺失超过两层。投影到当前机身水平系后，竖直段下端不高于配置地面上方 40 cm，上端至少达到地面上方 80 cm，且邻接另一根合格竖直列。孤立高点、地面与天花板的组合不会直接成为墙体。
2. 只在有两侧墙面支持的位置补短缺口。水平或竖直方向最多补 3 格，对角线最多补 2 格。各方向独立使用原有墙面，避免将推断结果继续向外扩张。不把单侧遮挡后的整个区域或封闭房间填满。宽墙的深处、稀疏到不满足门限的表面仍可能漏掉，高柜和密集竖直物也可能被标成墙体。
3. 地表偏差和冲突检查使用原始地表值。融合末尾将墙面及上述内部格设为相对机身 `z=1.0 m`，这个值表示阻挡，不代表墙的实际高度。回退时禁用静态墙体，保留有效实时墙体。既无地表也无墙体证据的格子沿用默认地面。旧二维地图无法提取静态墙体。

`/elevation/static_prior` 和 `/elevation/live_observation` 分别显示两层结果。用 `/elevation/fused` 的 source 或 `/elevation/observation_mask` 区分来源。同时命中时优先标记静态墙体。原始 `height_map_masked` 仍可用于对照。`audit_coverage.py` 和 `--check-heights` 统计单层地表融合，不计末端墙体覆盖。墙体效果需另行核对融合输出与轨迹。高程输入增强不保证规划器一定拒绝穿墙轨迹。

### 静态凸起保护

在 `hybrid` 已对齐且没有回退时，对每个 10 cm 格使用修正后的局部先验。先验高于 `--ground` 超过 6 cm（默认 z > −0.32 m）时，任何低于该先验的实时观测都保留先验高度，输出 `source=1`。较低的回波既不参与均值，也不累计为降低高程的证据。较高的实时回波仍按下表融合。没有先验时继续接纳 0.6 秒内的实测值。

例如，雷达连续打在箱体前立面时，前缘格仍保留先验箱顶高度。箱体实际搬走后也会保留，直至更新地图或离开先验融合模式。地面附近和更低处仍允许三次稳定观测确认落差。全局高程冲突判断使用原实时图，回退后不再保护先验。

此规则只按相对机身的高度判断，未做射线遮挡检测或物体识别。上坡地面也可能受到保护，低矮物体或下坡台阶可能低于门限。保护范围限于成功选出的先验表面，无法补回建图时缺失的箱顶。低置信度的结构候选仍只填补主层和实时图均无数据的格子。

### 固定变换下的高程偏差修正

默认的 `--mode hybrid --strategy manual` 在局部 PCD 查询之后、冲突检查和融合之前跟踪缓慢变化的垂直偏差。每次仅给有先验的格子加同一高度，保持台阶相对高度。原始地图、已锁定的变换、TF 和里程计保持不变。该功能不能校正水平漂移、航向或局部倾斜。live、prior、loop、prior_pgo 均不启用。

- 在 0.6 秒内的真实观测中，选取距配置地面高度 18 cm 内且有 PCD 对应点的格子。以实时减先验的中位数估算偏差。至少 200 格、占候选的 65% 以上须在该值 6 cm 内，分布在两个水平方向上的标准差均须达到 30 cm。机身前向坐标小于 1.2 m 的区域至少要有 40 个候选格，中位数也须与全局一致。
- 初始偏差或相邻估计跳变超过 8 cm、绝对偏差超过 30 cm 时拒绝更新。每次至少要有 40 个格子的采集时间比上次更新所用的最新采集时间晚 25 ms 以上。相邻两次估计相隔不超过 0.6 秒且相差不超过 4 cm 时才可更新。连续两次偏差超过 6 cm 开始补偿，回到 3 cm 内逐步退回零。正常更新速率上限为每秒 8 cm，单次不超过 2 cm。
- 观测不足时短暂保持，超过 2.5 秒未获得合格估计则清零。成功重新锁定、手动校正成功或里程计重置时也清零。大幅突变、错误匹配和长期缺测仍可能导致高程冲突回退。没有触发周期性配准。
- `/elevation/prior_metrics` 中的 `height_bias_m` 为本帧加到局部先验上的米数，正值表示抬高。高度冲突判断和残差统计使用修正后的高度。`/elevation/static_prior` 显示修正后的局部先验。保留 `/elevation/map_from_odom` 的原始对齐变换。
- 在 `scripts/start_prior_elevation.sh` 或 `scripts/prior/audit_coverage.py` 命令后加 `--no-height-bias` 可关闭修正，复测旧行为。默认的 `benchmark_relocalize.py --check-heights` 也包含此修正。

### 重定位与地表提取

加载时在内存中从 `global_map.pcd` 提取静态地表，保留原始地图和最高点导出文件。只在已有实测体素的位置计算高度。流程如下。

1. 每个 5 cm 水平格先按观测帧数计票，上下相邻高度各贡献 65%。再加上八邻域同高度体素各 25% 的票数，每个邻格的贡献最多为本体素纵向得分的一半，避免密集地面回波压掉窄台阶。邻域只计一次，不迭代传递，不改写原始 support。
2. 每列选最高分的实测高度，同分选较高者。至少有三个体素时，若与主峰相距超过 12.5 cm 的竞争层得分超过主峰的 70%，该列不进入主层。主峰有至少两个同高度邻格时，竞争门限为 80%。
3. 将地表投到 10 cm 输出格，选得分最高的细格作基准，同分选较高者。只对与基准相差不超过 7.5 cm 的实测细格求均值，避免把台阶上下两层平均成斜坡。无先验且无近期观测时仍按约定填地。

4. 加载地图时对主层未选定的列再提取候选。只从 16 cm 内原主层查询至多 32 个邻格，至少需要 5 个，且高度中位绝对偏差不超过 15 cm。同高度至少有 4 个相邻体素，或有 5 个连续竖向体素且同高度至少有 2 个邻格时，按支持度和距邻域中位高度的差值排序，仅选差值不超过 15 cm 的本列实测点。新候选不参与下一列的投票。
5. 投影后只在主层和实时图（含历史）都为空的 10 cm 格中使用候选。没有合适实测点仍按原规则填地。该机制判断表面连续性，不能可靠辨别所有台阶、墙体和悬空物，也没有修改定位变换。

只有二维高程文件时，可在显式指定变换的模式中沿用 `elevation_map.pcd` 的最高值投影。每个输出格仍只表示一层高度，不能同时表达桌面和桌下地面。对细杆和悬空结构仍需保留实时检测。

在观测次数有差异的场景，定位使用 12.5 cm 粗网格和 8 cm 细网格。将观测次数截断并按邻域峰值归一化，降低重复驻留位置的影响。按回波与地图的几何距离、命中体素的支持度、射线中途已有回波的程度排序。若多个相距较远的结果得分接近则暂不锁定。密度搜索不确定时，独立的几何搜索必须同时胜过已有竞争者。小于 1000 点、计数完全一致或细网格超过 2400 万格时只用原几何搜索。空间重复、平面退化时可能需要移到有门框、拐角等独特结构的区域再确认。所有策略均不在锁定后周期性触发搜索。

### 先验跟踪策略

在独立的 `scripts/start_prior_elevation.sh maps/scene_002 --mode hybrid` 命令后加 `--strategy loop` 或 `--strategy prior_pgo`。集成启动脚本使用 `scene2 prior_strategy:=loop` 或 `scene2 prior_strategy:=prior_pgo`。集成脚本会自动搜索至首次锁定。单独启动先验节点时，加 `--auto-relocalize` 可启用同样的行为。

| 策略 | 首次锁定后 | 手动调用 /elevation/refine |
|---|---|---|
| manual（默认） | 固定 prior_map ← sapphire_odom | 直接更新固定变换 |
| loop | 固定旧地图与 Sapphire 优化地图之间的关系，跟随后端修正 | 重新确定两张地图的关系 |
| prior_pgo（实验） | 同 loop | 向 Sapphire 请求增加一条绝对位姿约束，等待后端优化，不再同时移动两图锚点 |

后两种模式要求新版 Sapphire 发布 `/sapphire/pgo/map_from_odom`，它在有已优化关键帧时使用最后一帧的后端修正，在首个子图完成前沿用实时修正。该话题不发布到 TF。查询时只取不晚于采集时刻且时间差不超过 100 ms 的值。缺失时 hybrid 暂时回退，恢复数据后继续使用先验。若同一机身位置因更新跳动超过 35 cm 或 0.12 rad，锁存 live_fallback_pgo_jump，等待手动全局重定位。没有周期性 ICP。

独立运行 prior_pgo 时，启动定位还要显式传入 `prior_pgo_enabled:=true`，集成入口会按策略设置该参数。仅在已锁定后手动调用局部校正才可提交约束。两帧需通过几何可观测性、配准分数、位姿一致性和变化范围检查。使用分数设置保守的各向同性噪声，尚未实机标定。后端在子图封存时关联 0.45 秒内最近的关键帧，使用 Huber 鲁棒核，试算通过后提交。优化结果可影响后续子图和回访，不直接改写导航 TF。等待子图封存可能耗时数秒以上。

`/elevation/relocalization_status` 的 submitted 表示已发出请求，accepted 和 rejected 表示后端反馈，unconfirmed 表示 30 秒内没有得到匹配时间戳的反馈，不能视为已撤销。missing_pgo 表示锁定时缺少时间匹配的修正。重新请求全局定位不撤销已提交给后端的因子。`/elevation/prior_metrics` 按需发布 JSON，包括匹配分数、后端反馈、有效重叠格数、实时减先验的高度差中位数、绝对差 P95 和各来源格数。分数是几何匹配指标。

## 输出约定

保持 base_link_fix 水平机身系，46 列 × 60 行、10 cm，x 位于 [-0.5,4.0]，y 位于 [-2.95,2.95]。对齐后每次用当前位姿查询半径 5.3 m 的局部点并投影。使用传感器时间，不对长于 100 ms 的 odom 缺口外推。

**地图外或图内空洞同时没有近期观测时，输出 z=-0.38 m、height_valid=1。** 可用 --ground 修改相对高度。填地只作用于输出，不回写 PCD。人工填地可能掩盖未见过的坑洼及落差。

|话题|用途|
|---|---|
| /elevation/fused | FDM 对照输入，PointCloud2，含 source、observation_age |
| /elevation/static_prior | 静态局部图，按需发布 |
| /elevation/live_observation | 实时观测图，按需发布 |
| /elevation/observation_mask | mono8，每格为下表的来源代码，按需发布 |
| /elevation/map_from_odom | 对齐成功时的变换，仅供诊断，不改写系统 TF |
| /elevation/prior_status | 当前融合输入与回退状态 |
| /elevation/relocalization_status | 最近一次配准请求的状态，独立于当前融合输入 |

|source|来源|
|---|---|
|0|默认地面|
|1|静态先验，含受保护的凸起|
|2|实时图。配准成功的 hybrid 只使用 0.6 s 内观测，live 和回退模式保留原图历史|
|3|差值不超过 6 cm 时先验占 70%，实时占 30%，受保护凸起仅允许等高或更高的观测参与|
|4|新观测高于先验超过 6 cm，采用新观测|
|5|先验不高于配置地面上方 6 cm，较低表面经地图坐标下三次不同观测时间确认后覆盖|
|6|已对齐的 PCD 墙面和有双侧证据的墙内格，z=1.0 m|
|7|实时雷达墙体，z=1.0 m|

## 导航接入

工作站上的 `~/start_cfm_pipeline.sh` 通过 SSH 将参数转发给 S100，下面的启动命令在两端通用。查看服务日志和 ROS 状态的命令在 S100 上执行。

S100 的 `~/start_cfm_pipeline.sh` 提供 RK3588 连接函数并加载 `~/s100_height/scripts/cfm_pipeline.sh`。建议分阶段启动，先在遥控下确认地图对齐。

```bash
# 仅检查选中的路径与必要文件，不启停服务
bash ~/start_cfm_pipeline.sh perception scene4 --check
# 启动定位、高程和自动首次重定位
bash ~/start_cfm_pipeline.sh perception scene4
# 本地工作站，在 s100_height 根目录打开同一张地图
bash scripts/view_prior_rviz.sh maps/scene_004
# 确认 locked 和 aligned 后，再按需启动规划器预览
bash ~/start_cfm_pipeline.sh navigation publish_commands:=false
```

`scene4`、`scene004`、`scene_004` 均指向 `scene_004`。编号至少补足三位，支持后续新增的编号。先在 S100 的 `/mnt/data/s100_height_bags/` 查找同名目录，目录不存在时再查 `~/s100_height/maps/`。已找到的目录缺少必要文件时，在停止现有服务之前报错。可用 `prior_scene:=maps/scene_004` 或指定绝对路径明确选择其他目录。

切换地图需重新执行 `perception`，会停止旧规划器与感知服务。启动后可在遥控下移动机器人，搜索成功后停止自动配准。`navigation` 与 `restart-navigation` 复用感知阶段的定位和地图，不能传入新场景。省略 `publish_commands:=false` 时延续原有的指令发布设置。仅需实时高程可用 `perception live`。

### 手动定位和小范围校正

首次定位或位置明显错误时用 `/elevation/relocalize`。此服务会重新执行全局搜索，指定了 `--initial` 时按给定初值进行配准。搜索过程中继续使用上次有效变换，第一次没有有效变换时继续使用实时图。全局搜索沿保存轨迹生成候选，兼顾回波终点和射线经过的空间，拒绝明显穿过密集障碍物的候选。使用带观测计数的地图时，要求 2.5 秒内连续三帧独立匹配通过，按确认时刻的同一机身位置对比，平移差小于 8 cm、相对转角小于 0.05 rad，并且输出格网四角对应位置的三维偏差均不超过一个格宽（10 cm）才允许提交。显式初值和传统几何搜索保留两帧确认。确认后一次性更新变换，清空与旧坐标有关的低表面证据。新全局请求可替代进行中的请求，旧请求的迟到结果会丢弃。

已经锁定、仅有小幅漂移时可以用以下命令。保持订阅状态话题的终端可连续查看请求进度。

```bash
ros2 service call /elevation/refine std_srvs/srv/Trigger '{}'
ros2 topic echo /elevation/relocalization_status
```

此服务只用两帧近期点云，各自用上次变换和采集时刻的里程计位姿初始化局部配准，限制单次校正到 15 cm 和 0.06 rad 以内。没有有效锁定、匹配器忙、缓存不足、点云距最新里程计或接收距请求超过 350 ms 时会拒绝受理。局部校正不自动转为全局搜索。首次锁定后只能通过手动请求再次配准，失败或超时保留原变换。

服务返回成功只表示请求已受理。`/elevation/relocalization_status` 中 waiting_trigger 表示等待，searching、confirming、refining 分别表示全局搜索、独立确认和局部校正。locked 表示本次锁定，timeout、rejected、failed 分别表示超时、校正未通过和计算异常。日志 elapsed_ms 为服务端从受理到完成耗时，scan_ms 包含工作线程调度和结果回调，局部校正的 scan_ms 包含两帧。状态指示与实际输出分开，重试失败后仍可能使用旧的有效对齐。

默认 manual 策略下，Sapphire 在同次运行中自行检测回环和优化位姿图。`prior_map ← sapphire_odom` 只用于查询旧地图，不会向 Sapphire 增加回环约束。锁定后该变换不会跟随 Sapphire 的 `sapphire_map ← sapphire_odom` 修正而改变。

`/elevation/prior_status` 中 `aligned` 表示先验可用，`live_fallback` 表示仅使用实时图。对齐后若至少 200 个格有共同近期观测，且超过 55% 的高差大于 20 cm，输出 `live_fallback_height_conflict` 并暂时停用先验。冲突比例降至 40% 及以下再恢复。高度冲突和恢复不会重新配准或改写变换。若锁定后出现里程计时间回退超过 0.5 秒、间断超过 1 秒或相邻位姿位移超过 0.6 米，清除旧变换，输出 `live_fallback_odom_reset`。此时需要显式重定位。回退时仍在 `/elevation/fused` 发布实时图。先验模式下，启动导航需要 `locked` 和 `aligned`，实时回退不能通过启动检查。

```bash
# 仅实时融合
bash ~/start_cfm_pipeline.sh
# 场景 2 一键启动，等待自动重定位和先验融合
bash ~/start_cfm_pipeline.sh scene2
# 指定其他地图
bash ~/start_cfm_pipeline.sh prior_scene:=maps/scene_001
```

显式指定 `height_topic:=...` 时，话题优先于场景参数。只有选用 `/elevation/fused` 才会启动先验进程。

录包脚本 `bash ~/record_cfm_debug.sh` 会记录两路图、来源、变换和配准状态。

## 本地 RViz2 查看重定位

工作站连接 S100 的 ROS 域后，从本地项目根目录运行以下命令。使用与 S100 相同的场景副本。配准消息不含场景名称，切换场景时请同步修改两端的路径。

```bash
bash scripts/view_prior_rviz.sh maps/scene_002
```

固定坐标系为 `map`。半透明灰色为本地查询采用的地表，仅显示水平机身系 `base_link_fix` 中 z ≤ 1.0 m 的点。每轮从完整地表重新裁剪，原文件和实机融合结果不变。需要收到机身 TF 才能计算高度。显示实时观测时，灰色背景会让出机身附近的高程网格区域。青色为最近 0.6 秒的双目和雷达观测，红色箭头为机身朝向。可选中金色图层查看 `/elevation/fused`。

- `UNALIGNED` 下仅按文件原始坐标预览灰色点，显示的相对位置不具备定位意义。
- `HEIGHT CONFLICT / LIVE ONLY` 下显示配准候选位置。高度检查未通过，输出仅使用实时图。
- `ALIGNED | PCD + LIVE` 下先验已参与融合。显示变换为同一时刻的 `T_map_odom × inverse(T_prior_odom)`。可视化仅发布 `/prior_view/` 下的话题，不写系统 TF。

## 回归

```bash
cd ~/s100_height
source scripts/runtime_env.sh
PYTHONNOUSERSITE=1 python3 -m unittest discover -s scripts/prior -p 'test*.py'
```


### 实机录包离线验证

从工程根目录执行，`BAG` 指向单个已关闭的 SQLite 录包。起始秒相对第一帧雷达世界点云计算。程序只在隔离的 ROS 域回放配准所需点云和插值位姿，不发送运动指令。

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=190 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
BAG=~/sru-height-diagnostics/scene2_20261216_182108/scene2_20261216_182108_0.db3
python3 scripts/prior/benchmark_relocalize.py maps/scene_002 --bag "$BAG" --starts 0 10 20 30 40 50 60 --timeout 5 --check-heights
```

`--check-heights` 使用每次首次锁定的固定变换回放该次锁定之后的高程帧，不叠加后续局部校正。blocked 是触发冲突回退的帧数。live_pct、fused_pct 分别为原始有效高程和融合后填地前的平均有效格比例。added_pct、lost_pct 分别为新增和失去观测的格子占总格数的比例。历史观测超过 0.6 秒且无先验时会按原有约定填地。conflict_pct 是重叠且近期观测中高差超过 20 cm 的比例。覆盖率和配准分数都不能代替外部真值。

### scene_002 实机数据的工作站回放

地图内录包 `scene2_20261216_182108` 时长 70.82 秒，含 649 帧雷达世界点云与 1293 帧带观测掩码的高程图。下表记录一次工作站服务回放。先测 5 秒时限，对超时起点再测 20 秒时限。起点为相对第一帧雷达世界点云的秒数。计时从请求发起到服务锁定，含等待新扫描，不含地图加载。工作线程负载和帧调度会影响结果。

| 触发时间 | 5 秒内锁定耗时 | 延长至 20 秒复测 |
|---|---:|---:|
| 0 秒 | 0.628 秒 | — |
| 10 秒 | 1.428 秒 | — |
| 20 秒 | 超时 | 超时 |
| 30 秒 | 超时 | 18.721 秒 |
| 40 秒 | 超时 | 8.734 秒 |
| 50 秒 | 0.740 秒 | — |
| 60 秒 | 0.526 秒 | — |

- 地图内同样七个起点，旧版 5 秒内锁定 2 次，本次 4 次。30、40 秒两次延长试验都在录包约第 48.7 秒锁定，属于同一处场景。地图外录包 `scene2_20261216_181416` 在 0、8、16、24、32 秒触发，5 次均未锁定。
- 固定第 0 秒触发后取得的同一变换，取第 0.63 秒以后的 1283 帧对照。最高点先验回退 1047 帧，支持度地表回退 0 帧。重叠近期格的高差超过 20 cm 的比例由 60.63% 降到 28.39%。填地前有效覆盖率由 63.50% 提高到 73.96%，仅实时图为 61.88%。新版新增覆盖占总格数 16.04%，原历史有效但缺少先验和近期观测的格子占 3.95%，后者按约定填地。
- 下面旧版的 24 个合成位置按相同 2.5 秒时限复测，本次 20 个锁定，旧版 21 个锁定。实机数据无外部真值，旧图可能有错层和重影，不能由锁定状态推断绝对精度。此处没有测量新版 S100 板端延迟，也没有实机导航或新回环的验证。

### scene_002 静态凸起保护对照

使用下文盲区补全复核的命令和同一固定变换，回放 1283 帧，启用默认垂直偏差修正。保护门限为 6 cm，另按 20 cm 分组以便与旧版凸起统计对照。计数包含跨帧重复的格子。

| 指标 | 原融合 | 启用凸起保护 |
|---|---:|---:|
| 先验高出配置地面超过 20 cm 的格次 | 614204 | 614204 |
| 其中被三次低观测覆盖的格次 | 89742 | 0 |
| 其中输出比先验低超过 20 cm 的格次 | 75174 | 0 |
| 融合后与近期实测相差超过 20 cm 的比例 | 5.78% | 10.67% |
| 高程冲突回退帧数 | 0 | 0 |

`audit_coverage.py` 的 `raised_prior_cells` 统计未回退帧内受保护的格次，`raised_prior_lower_returns` 统计其中有近期较低观测的格次，`raised_prior_lowered` 统计其中输出低于先验的格次。本次分别为 785668、253907、0。逐格核对新增凸起和无先验实时补充，两类均保持原有实时高度。录包没有外部真值，保留先验会同时保留地图错层或已被移走的障碍物。

### scene_002 结构候选复核

对本页的 `audit_coverage.py` 命令追加 `--primary-only` 可复现主层基线。默认启用结构候选。两次使用同一个固定变换和 1283 帧，逐格检查原主层或实时数据存在时的先验值完全一致。共恢复 44222 个双缺测格次。4912 个新增格次能通过后续三次稳定观测复核，其中 3412 个高差不超过 10 cm，1337 个超过 20 cm。统计单位是随帧重复的格次。

| 指标 | 主层 | 主层及结构候选 |
|---|---:|---:|
| 全窗口填地前覆盖 | 75.20% | 76.45% |
| PCD 高度带有点区域的融合覆盖 | 96.37% | 97.99% |
| 首次后续观测有效补全率 | 49.03% | 50.90% |
| 三次稳定观测有效补全率 | 79.30% | 81.67% |
| 稳定盲格含填地平均绝对高差 | 12.59 cm | 12.29 cm |
| 稳定凸起识别率 | 45.07% | 50.43% |
| 稳定平地误判为凸起 | 4.30% | 4.49% |
| 稳定已补盲格中高差超过 20 cm | 11.55% | 12.11% |
| 融合前冲突率及回退帧数 | 28.92%，0 | 28.92%，0 |

本地查询耗时中位数从 1.61 ms 增至 1.95 ms，P95 从 2.14 ms 增至 2.49 ms。调参与评估使用同一录包。新增候选会引入误抬高和错层，尚需在独立场景复核。旧录包的 326 帧雷达归档重建后，全局图、高程图、动态过滤前全局图逐字节一致。另用双源合成数据经 ROS 服务保存和重建，未验证实机双源新建图。

### scene_002 地表分层对照（启用凸起保护前）

同一次锁定、同一组 1283 帧，固定填地高度 −0.38 m。本表当前列使用 `--primary-only`，旧版为只按纵向支持度选峰、输出格取最高值的版本。启用凸起保护后，融合后与近期观测的高差统计会变化。调整和验证使用同一录包，不能据此推算新场景或板端性能。

| 指标 | 旧版 | 当前 |
|---|---:|---:|
| 全窗口填地前覆盖 | 73.96% | 75.20% |
| PCD 高度带有点区域的融合覆盖 | 94.76% | 96.37% |
| 同区域中实时盲格获先验补充 | 88.88% | 92.41% |
| 首次新观测可验证，已补且高差 ≤10 cm | 46.10% | 49.03% |
| 三次稳定观测可验证，已补且高差 ≤10 cm | 75.05% | 79.30% |
| 稳定盲格含缺测填地的平均绝对高差 | 13.72 cm | 12.59 cm |
| 稳定平地误判为凸起 | 5.21% | 4.30% |
| 稳定凸起识别为凸起 | 44.12% | 45.07% |
| 全部稳定凸起中已补且高差 ≤10 cm | 18.40% | 21.69% |
| 已补稳定凸起中高差 ≤10 cm | 24.52% | 27.94% |
| 融合前先验与近期观测重叠格高差 >20 cm | 28.39% | 28.92% |
| 融合后与近期观测高差 >20 cm 占全部近期格 | 6.01% | 5.78% |
| 冲突回退帧数 | 0 | 0 |

以默认填地为参照，稳定盲格共 144145 个格次，其中平地为相差不超过 10 cm 的 123027 个，凸起为高出超过 20 cm 的 19080 个。固定分母包含未补格，以便观察漏补。仅统计已补格时，两版的稳定凸起格次分别为 14317 和 14808。凸起识别仍有过半漏检。首次新观测与三次稳定观测的结果差异较大，后者更偏向平地。

新增覆盖包含先验与实时感知分歧较大的区域。两版都具备先验的同一批近期格中，融合前高差超过 20 cm 的比例从 27.97% 降到 27.35%。只有新版具备先验的近期格中，该比例为 57.03%。冲突门限和实时修正规则保持原值。

### scene_002 盲区补全复核（旧版基线）

本次用 scene2_20261216_182108 的同一次锁定做离线分析。用已保存的 4×4 变换复测，单位为帧次乘栅格数，保留重复发布。以下为本机路径，脚本只读取数据。

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
bag=~/sru-height-diagnostics/scene2_20261216_182108
python3 scripts/prior/audit_coverage.py maps/scene_002 "${bag}/scene2_20261216_182108_0.db3" \
  --alignment "${bag}_analysis/lock.npy" --start 0.63 --horizon 5
```

全部 1283 × 2760 格计入分母，固定填地不计入分子。实时图含历史，近期指观测年龄不超过 0.6 秒。盲格指实时图连历史也没有有效高度的格子。

| 统计区域 | 实时含历史 | 仅近期 | 融合填地前 | 原盲格获得先验的比例 |
|---|---:|---:|---:|---:|
| 全窗口 | 61.88% | 43.69% | 73.96% | 42.07% |
| 地面格心在 PCD 平面凸包内 | 61.96% | 43.75% | 74.06% | 42.21% |
| global_map 在该格相对高度 −1 至 1.2 m 内有点 | 76.59% | 55.48% | 94.76% | 88.88% |

在未补上的格子中，凸包外无点、凸包内无点、仅高度越界、有点但未选出地表分别占全窗口约 0.13%、21.87%、0.01%、4.04%。凸包内可能包含未建图的凹边、墙后或遮挡区。PCD 已做建图筛选，缺点也可能来自筛选。即便接纳带内全部有点格，配合当前近期观测也只能覆盖 78.00%，且无法保证高度可用。

将当前盲格中心按里程计投到接下来 5 秒的实时图，取最近的 10 cm 网格中心，将高度折算回原机身高度。只用采集时间晚于当前帧的近期观测，末尾不足 5 秒的帧不参与回看。取前三次采集间隔超过 25 ms 且高差范围不超过 6 cm 的中位数作稳定参考。后续观测与当前共享里程计，格心有量化误差，稳定样本更偏向平整区域，结果仅反映一致性。

| 回看依据 | 后来可核对的盲格 | 其中已补 | 已补且差值 ≤10 cm 占可核对盲格 | 已补中差值 ≤10 cm | 已补中差值 >20 cm |
|---|---:|---:|---:|---:|---:|
| 首次新观测 | 301174 | 247181 | 46.10% | 56.17% | 36.40% |
| 三次一致 | 144145 | 131115 | 75.05% | 82.51% | 12.69% |

在 131115 个稳定可核对且已补的格次中，与固定填地 −0.38 m 对比，平均绝对高差从 12.42 cm 降到 11.02 cm。以 10 cm 为界，3753 个由超差变为吻合，10974 个由吻合变为超差。后续稳定高度高出默认地面 20 cm 以上的 14317 个已补格次中，24.52% 的高差在 10 cm 内。建议分开评估平地误抬高、凸起漏补和整体覆盖。

### 旧版本本地耗时验证

测试在独立的 ROS 名称下调用服务，只投递配准所需的点云和位姿。命令在项目根目录执行。

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=191 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 scripts/prior/benchmark_relocalize.py maps/scene_002 --timeout 2.5
python3 scripts/prior/benchmark_relocalize.py maps/scene_002 --drift 0.073
python3 scripts/prior/benchmark_relocalize.py maps/scene_002 --bag ~/sru-height-diagnostics/session_20250827_014707_134039/bag/bag_0.db3 --starts 20 0 33
```

本机 Core Ultra 5 125H 的 ROS 服务测试，从客户端发起请求到匹配器结束，排除启动加载、命令行进程启动和下一张高程图的发布等待。按建图轨迹每隔 100 帧取一个位置，从 scene_002 自身按角度分箱保留最近回波，叠加 1 cm 高斯噪声。单次全局测试使用 4 帧不同噪声的点云循环发送，频率 10 Hz。局部校正测试预置 7.3 cm 平移和 0.5° 航向偏差。此对照适合测时，不能代表独立实机定位精度。

| 测试 | 锁定 | 成功耗时中位数 | 成功耗时 P95 |
|---|---:|---:|---:|
| 已有锁定，缓存两帧局部校正 | 24/24 | 34.0 ms | 41.2 ms |
| 未知位置，全局搜索，测试时限 2.5 s | 21/24 | 650.4 ms | 766.5 ms |

旧包使用 /sapphire/deskewed 的降采样点云，近似复现空间裁剪和自遮挡过滤，按原相对时间送入匹配器。第 20 秒请求用 8.47 秒锁定，随后一次局部校正 32.5 ms 拒绝并保留旧变换。第 0 和 33 秒的请求均在 20 秒后超时。旧包没有独立真值，无法验证锁定位置是否正确。12 月 16 日的 cfm_debug_20261216_123858 缺少匹配所需雷达点云。实机验证应录制 /local_mapping/lidar_world、/sapphire/odometry、/elevation/relocalization_status、/elevation/prior_status 和 /elevation/map_from_odom。
