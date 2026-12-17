#include <array>
#include <chrono>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <sapphire/system/lidar_input.hpp>
#include <stdexcept>

namespace {

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

sapphire::Point point(double stamp, const Eigen::Vector3f& position) {
  sapphire::Point result{};
  result.getVector3fMap() = position;
  result.data[3] = 1.f;
  result.timestamp = stamp;
  return result;
}

constexpr std::size_t kChannels = 16;

// A firing produces simultaneous returns from several vertically separated beams.
sapphire::PointCloudConstPtr firings(std::initializer_list<sapphire::Point> values) {
  auto cloud = std::make_shared<sapphire::PointCloud>();
  for (const auto& value : values) {
    for (std::size_t ring = 0; ring < kChannels; ++ring) {
      auto ray = value;
      ray.z += .002f * ring;
      cloud->push_back(ray);
    }
  }
  return cloud;
}

struct TemporaryMap {
  std::filesystem::path path = std::filesystem::temp_directory_path() /
                               ("sapphire-lidar-input-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));

  ~TemporaryMap() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
};

// Split one synthetic room observation into three disjoint planes, each
// measured by a different LiDAR. Compare the actual estimator output with
// a single native packet containing the same calibrated rays.
void compareSensorPartitions() {
  using namespace sapphire;
  TemporaryMap one_map, three_map;
  Config config;
  config.pgo.enabled = config.methodB.enabled = true;
  config.methodB.local_feedback = false;
  config.methodB.map_directory = one_map.path.string();
  Pipeline one(config);
  config.methodB.map_directory = three_map.path.string();
  Pipeline three(config);
  auto left = Isometry3d::Identity(), right = Isometry3d::Identity();
  left.translation().x() = 2.;
  right.translation().y() = -1.;
  const auto identity = Isometry3d::Identity();
  LidarInput native(one, {{0, identity, config.odometry.crop_box, 0., 0.}});
  LidarInput rig(three, {{7, right, std::nullopt}, {2, identity, std::nullopt}, {5, left, std::nullopt}});
  double imu_stamp = 0.;
  int compared = 0;
  for (int frame = 0; frame < 35; ++frame) {
    auto full = std::make_shared<PointCloud>();
    const double start = .01 + frame * .1;
    while (imu_stamp < start + .08) {
      ImuData imu{imu_stamp, {0., 0., 9.80665}, {0., 0., 0.}};
      one.pushImu(imu);
      three.pushImu(imu);
      imu_stamp += .005;
    }
    std::array<PointCloudPtr, 3> parts;
    for (int axis = 0; axis < 3; ++axis) {
      parts[axis] = std::make_shared<PointCloud>();
      for (int row = 0; row < 12; ++row) {
        for (int col = 0; col < 12; ++col) {
          Eigen::Vector3f position;
          position[axis] = 5.f;
          position[(axis + 1) % 3] = row * .5f;
          position[(axis + 2) % 3] = col * .5f;
          // Exactly representable translations let us check equality at float precision.
          position.x() -= (frame / 8) * .0625f;
          const auto stamp = start + .0004 * (12 * row + col);
          full->push_back(point(stamp, position));
          if (axis == 1) position.x() -= 2.f;
          if (axis == 2) position.y() += 1.f;
          parts[axis]->push_back(point(stamp, position));
        }
      }
    }
    check(native.enqueue(0, full), "single-source rig did not submit its native window");
    rig.queuePacket(7, parts[2]);
    rig.queuePacket(5, parts[1]);
    rig.queuePacket(2, parts[0]);
    // Explicitly drain this known complete input interval.
    check(rig.processNext(), "three-source observation was not delivered");
    const auto a = one.latestResult(), b = three.latestResult();
    check(a.converged == b.converged && a.stamp == b.stamp, "partitioning changed estimator timestamps");
    if (!a.converged) continue;
    ++compared;
    check(a.T_world_lidar.matrix().isApprox(b.T_world_lidar.matrix(), 1e-10), "changing sensor count changed the pose for the same rays");
    const auto ac = one.latestDeskewed(), bc = three.latestDeskewed();
    check(ac && bc && ac->size() == bc->size() && !ac->empty(), "deskewed cloud size differs");
    for (std::size_t i = 0; i < ac->size(); ++i)
      check(ac->at(i).getVector3fMap().isApprox(bc->at(i).getVector3fMap(), 1e-6f), "source plane lost or transformed twice");
  }
  check(compared > 15 && rig.stats().multi_lidar_batches == 35, "insufficient converged comparisons");
  one.finishMapping();
  three.finishMapping();
}

}  // namespace

int main() {
  compareSensorPartitions();
  TemporaryMap map;
  sapphire::Config config;
  config.pgo.enabled = true;
  config.methodB.enabled = true;
  config.methodB.map_directory = map.path.string();
  sapphire::Pipeline pipeline(config);

  using sapphire::LidarInput;
  const auto identity = sapphire::Isometry3d::Identity();
  sapphire::Isometry3d secondary = identity;
  secondary.translate(Eigen::Vector3d(1., 0., 0.));
  secondary.rotate(Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ()));
  LidarInput input(pipeline, {{2, secondary, std::nullopt, .5, 10.}, {1, identity, sapphire::Config::Odometry::CropBox{}, 0., 10.}});

  const Eigen::Vector3f observed(4.f, 0.f, 0.f);
  const Eigen::Vector3f origin = Eigen::Vector3f::Zero();
  const double invalid_time = std::numeric_limits<double>::quiet_NaN();

  auto tiny = std::make_shared<sapphire::PointCloud>();
  for (std::size_t count = 0; count <= 3; ++count) {
    if (count) tiny->push_back(point(.01 * count, observed));
    check(!input.enqueue(1, tiny), "an abnormal original packet submitted an observation");
  }
  {
    LidarInput edge(pipeline, {{1, identity, std::nullopt}});
    auto sparse = std::make_shared<sapphire::PointCloud>(*tiny);
    for (int count : {4, 5}) {
      sparse->push_back(point(.01 * count, observed));
      edge.queuePacket(1, sparse);
    }
    check(edge.stats().pending_points == 0 && edge.stats().abnormal.frames == 2 && edge.stats().abnormal.points == 9,
          "sparse originals must be accounted for without triggering a batch");
    sparse->push_back(point(.06, observed));
    edge.queuePacket(1, sparse);
    check(edge.stats().pending_points == 6, "six valid rays must be admitted for a matching attempt");

    auto filtered = std::make_shared<sapphire::PointCloud>();
    filtered->points.assign(100, point(.04, origin));
    filtered->front() = point(.04, observed);
    LidarInput cropped(pipeline, {{1, identity, sapphire::Config::Odometry::CropBox{}}});
    check(!cropped.enqueue(1, filtered) && cropped.stats().abnormal.points == 100, "cropped packet admitted");
    pipeline.pushLidar(filtered);
  }
  pipeline.pushLidar(tiny);
  check(input.stats().abnormal.frames == 4 && input.stats().abnormal.points == 6 &&
            input.stats().pending_points == 0 && input.stats().batches == 0 && !pipeline.initialized(),
        "abnormal returns must be dropped before initialization");
  check(pipeline.abnormalLidarPackets().frames == 9 && pipeline.abnormalLidarPackets().points == 218,
        "native and registered packet rejection counters are inconsistent");

  // Three packets from the same source arrive while the IMU is behind.
  input.queuePacket(1, firings({point(.011, observed), point(.012, origin), point(invalid_time, observed)}));
  input.queuePacket(1, firings({point(.032, observed)}));
  input.queuePacket(1, firings({point(.071, observed), point(.102, observed)}));
  input.queuePacket(2, firings({point(.085, observed), point(.089, origin)}));
  pipeline.pushImu({.001, {0., 0., 9.8}, {0., 0., 0.}});
  pipeline.pushImu({.095, {0., 0., 9.8}, {0., 0., 0.}});
  input.queuePacket(2, firings({point(.245, observed)}));
  check(input.processNext() && input.processNext() && input.processNext() && !input.processNext(),
        "each covered endpoint must fire without waiting for a peer or a future packet");
  // An out-of-order packet corrects the current epoch with existing IMU history.
  input.queuePacket(2, firings({point(.082, observed)}));
  check(input.processNext() && !input.processNext(), "late covered packet did not fire");
  pipeline.pushImu({.130, {0., 0., 9.8}, {0., 0., 0.}});
  check(input.processNext() && !input.processNext(), "pending packet did not fire on IMU coverage");
  auto stats = input.stats();
  check(stats.emitted_points == 6 * kChannels && stats.batches == 5 && stats.pending_points == kChannels && stats.overflow_points == 0 &&
            stats.filtered_points == 2 * kChannels && stats.invalid_points == kChannels,
        "packet processing lost an observation");
  input.queuePacket(1, firings({point(.025, observed)}));
  check(input.processNext() && input.stats().late_points == 0, "covered old packet was discarded");
  check(!input.processNext(true), "uncovered shutdown tail generated an observation");
  check(input.stats().pending_points == 0 && input.stats().imu_uncovered_points == kChannels && input.stats().late_points == 0,
        "uncovered shutdown tail was not accounted for");

  LidarInput bounded(pipeline, {{1, identity, std::nullopt}, {2, secondary, std::nullopt}});
  auto burst = std::make_shared<sapphire::PointCloud>();
  burst->points.assign(10000, point(.02, observed));
  for (std::size_t count = 0; count < LidarInput::kMaxPendingPoints; count += burst->size()) bounded.queuePacket(1, burst);
  bounded.queuePacket(2, firings({point(.15, observed), point(.17, observed)}));
  const auto limited = bounded.stats();
  check(limited.overflow_points == LidarInput::kMaxPendingPoints && limited.pending_points == 2 * kChannels && limited.peak_pending_points <= LidarInput::kMaxPendingPoints,
        "overload must evict and account for the oldest whole window");
  bounded.queuePacket(1, firings({point(.05, observed)}));
  check(bounded.processNext(), "an earlier packet with available IMU history must fire");

  double last_imu = .130;
  for (int i = 0; i < 26; ++i) {
    const double start = .31 + .10 * i;
    auto first = std::make_shared<sapphire::PointCloud>();
    auto second = std::make_shared<sapphire::PointCloud>();
    for (int a = 0; a < 3; ++a) {
      for (int j = 0; j < 8; ++j) {
        for (int k = 0; k < 8; ++k) {
          Eigen::Vector3f reference;
          reference[a] = 4.f;
          reference[(a + 1) % 3] = j * .5f;
          reference[(a + 2) % 3] = k * .5f;
          first->push_back(point(start + .002 * k, reference));
          second->push_back(point(start + .004 + .002 * k, secondary.inverse().cast<float>() * reference));
        }
      }
    }
    while (last_imu <= start + .020) {
      last_imu += .01;
      pipeline.pushImu({last_imu, {0., 0., 9.8}, {0., 0., 0.}});
    }
    input.queuePacket(1, first);
    if (i != 16) input.queuePacket(2, second);
    while (input.processNext()) {
    }
  }

  while (input.processNext(true)) {
  }
  check(input.stats().batches == 33 && input.stats().multi_lidar_batches == 27, "outage stalled another source");
  check(pipeline.latestResult().converged && pipeline.latestResult().stamp > 2., "multi-LiDAR input did not reach production tracking");
  const auto deskewed = pipeline.latestDeskewed();
  check(deskewed && !deskewed->empty(), "production deskewed cloud is empty");
  for (const auto& p : *deskewed) {
    const auto position = p.getVector3fMap();
    check((position.array() - 4.f).abs().minCoeff() < 1e-3f, "transformed rays must lie on the same reference surfaces");
  }
  // An IMU-covered prefix fires immediately. IMU arrivals alone do not turn
  // the retained tail into a separate mini-scan. Check the actual ray stamps.
  const auto stamps = [&]() {
    std::vector<double> result;
    const auto cloud = pipeline.latestDeskewed();
    check(static_cast<bool>(cloud), "missing deskewed output");
    for (const auto& p : *cloud) result.push_back(p.timestamp);
    std::sort(result.begin(), result.end());
    return result;
  };
  auto dense = std::make_shared<sapphire::PointCloud>();
  std::vector<double> head_stamps, tail_stamps;
  for (int firing = 0; firing < 2048; ++firing) {
    const double stamp = 3.45 + (firing - 1023) * .00005;
    for (std::size_t ring = 0; ring < kChannels; ++ring) {
      Eigen::Vector3f xyz;
      const int axis = firing % 3;
      xyz[axis] = 4.f;
      xyz[(axis + 1) % 3] = .15f * ring;
      xyz[(axis + 2) % 3] = .1f * (firing % 32);
      dense->push_back(point(stamp, xyz));
      (stamp <= 3.45 ? head_stamps : tail_stamps).push_back(stamp);
    }
  }
  std::reverse(dense->begin(), dense->end());
  const auto before_split = input.stats();
  pipeline.pushImu({3.45, {0., 0., 9.8}, {0., 0., 0.}});
  input.queuePacket(1, dense);
  check(input.processNext() && stamps() == head_stamps, "every covered ray must fire on arrival");
  pipeline.pushImu({3.80, {0., 0., 9.8}, {0., 0., 0.}});
  check(!input.processNext() && input.stats().pending_points == tail_stamps.size(), "an IMU tick emitted a carry-over tail");
  auto next = std::make_shared<sapphire::PointCloud>(*dense);
  const auto carried = tail_stamps.size();
  for (auto& ray : *next) {
    ray.timestamp += .15;
    tail_stamps.push_back(ray.timestamp);
  }
  std::sort(tail_stamps.begin(), tail_stamps.end());
  input.queuePacket(2, next);
  check(input.processNext() && stamps() == tail_stamps && !input.processNext(), "the next packet must use every remaining ray exactly once");
  check(input.stats().splits == before_split.splits + 1 && input.stats().emitted_tail_points == before_split.emitted_tail_points + carried,
        "split and carried-ray accounting disagrees with the deskewed output");
  // The raw packet rule must not touch a three-ray remainder of a normal scan.
  auto mostly_covered = std::make_shared<sapphire::PointCloud>(*dense);
  for (auto& ray : *mostly_covered) ray.timestamp = 3.76;
  for (int i = 0; i < 3; ++i) mostly_covered->at(i).timestamp = 3.81 + i * .01;
  input.queuePacket(1, mostly_covered);
  check(input.processNext() && input.stats().pending_points == 3, "a three-ray tail of a normal packet was lost");
  input.queuePacket(1, tiny);
  check(input.stats().abnormal.frames == 5 && input.stats().abnormal.points == 9 && input.stats().pending_points == 3,
        "an abnormal packet disturbed a healthy pending tail");
  pipeline.pushImu({3.95, {0., 0., 9.8}, {0., 0., 0.}});
  auto following = std::make_shared<sapphire::PointCloud>(*dense);
  for (auto& ray : *following) ray.timestamp = 3.90;
  input.queuePacket(1, following);
  std::vector<double> expected{3.81, 3.81 + .01, 3.81 + .02};
  expected.insert(expected.end(), following->size(), 3.90);
  check(input.processNext() && stamps() == expected, "healthy three-ray tail was not carried to the next event");
  // Distinguish rays before IMU startup from rays whose bracketing samples
  // were once available and have since been evicted from the IMU ring.
  for (int i = 1; i <= 20010; ++i)
    pipeline.pushImu({4. + i * .001, {0., 0., 9.8}, {0., 0., 0.}});
  input.queuePacket(1, firings({point(0., observed), point(2., observed), point(23., observed)}));
  check(input.processNext() && input.stats().late_points == kChannels && input.stats().imu_uncovered_points == 2 * kChannels,
        "startup and evicted IMU coverage must be counted separately");
  pipeline.finishMapping();
}
