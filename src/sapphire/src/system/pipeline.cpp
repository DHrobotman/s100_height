#include <sapphire/system/pipeline.hpp>

#include <pcl/common/transforms.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <sapphire/backend/voxelmap.hpp>
#include <sapphire/frontend/registration.hpp>
#include <sapphire/common/ring_buffer.hpp>
#include <spdlog/spdlog.h>

namespace sapphire {

// The old deskew header owned this alias. The frontend still buffers IMU at the
// same capacity: 20000 samples is 50 s at 400 Hz.
inline constexpr std::size_t kImuBufferCapacity = 20000;
using ImuBuffer = RingBuffer<ImuData, kImuBufferCapacity>;

namespace {

OdometryResult applyGlobalCorrection(const OdomFrameSample& sample, const Isometry3d& T_map_odom) {
  OdometryResult result;
  result.T_world_lidar = T_map_odom * sample.T_odom_lidar;
  result.v_world = T_map_odom.rotation() * sample.v_odom;
  result.stamp = sample.stamp;
  result.converged = sample.converged;
  result.omega_lidar = sample.omega_lidar;
  return result;
}

constexpr std::size_t kMappingImuCapacity = 1000;

ImuBuffer::const_iterator firstImuAfter(const ImuBuffer& buffer, double stamp) {
  return std::upper_bound(buffer.begin(), buffer.end(), stamp, [](double time, const ImuData& sample) { return time < sample.stamp; });
}

FilterImuSample toFilterSample(const ImuData& imu) { return {imu.stamp, imu.accel.cast<float>(), imu.gyro.cast<float>()}; }

Isometry3d imuPose(const Eigen::Matrix3f& rotation, const Eigen::Vector3f& position) {
  auto pose = Isometry3d::Identity();
  pose.linear() = Eigen::Quaterniond(rotation.cast<double>()).normalized().toRotationMatrix();
  pose.translation() = position.cast<double>();
  return pose;
}

OdomFrameSample lidarSample(const Isometry3d& odom_from_imu, const Isometry3d& imu_from_lidar,
                              const Eigen::Vector3d& imu_velocity, const Eigen::Vector3d& gyro,
                              const Eigen::Vector3d& gyro_bias, double stamp) {
  // The rigid lever arm is expressed in the IMU frame, as is the angular velocity.
  const Eigen::Vector3d lidar_velocity =
      imu_velocity + odom_from_imu.linear() * (gyro - gyro_bias).cross(imu_from_lidar.translation());
  return {odom_from_imu * imu_from_lidar, lidar_velocity, stamp, true, imu_from_lidar.linear().transpose() * (gyro - gyro_bias)};
}

}  // namespace

class Pipeline::Impl {
 public:
  Impl(Pipeline& pipeline, const Config& config, PoseGraphBackend& backend, RevisitExchange& exchange, LocalPlaneExchange& local_planes)
      : pipeline_(pipeline), config_(config), backend_(backend), registration_(config, exchange, local_planes) {}

  void pushImu(const ImuData& imu) {
    if (!imu.isFinite()) return;
    {
      std::lock_guard lock(imu_mutex_);
      if (!imu_.empty() && imu.stamp <= imu_.back().stamp) return;
      if (imu_.empty()) first_imu_stamp_ = imu.stamp;
      imu_.push_back(imu);
      propagate(imu);
    }
    imu_ready_.notify_one();
  }

  void recordAbnormalLidarPacket(std::size_t raw_points) {
    std::lock_guard lock(abnormal_mutex_);
    ++abnormal_.frames;
    abnormal_.points += raw_points;
  }

  AbnormalLidarPackets abnormalLidarPackets() const {
    std::lock_guard lock(abnormal_mutex_);
    return abnormal_;
  }

  void pushLidar(const PointCloudConstPtr& points) {
    if (!points) return;
    if (pipeline_.isAbnormalLidarPacket(points->size())) {
      recordAbnormalLidarPacket(points->size());
      return;
    }
    std::lock_guard scan_lock(scan_mutex_);
    MeasureGroup scan;
    scan.lidar = preprocessLidar(*points, config_.odometry.crop_box, config_.methodB.max_range_m);
    const auto end = scan.lidar.end_time;
    if (pipeline_.isAbnormalLidarPacket(scan.lidar.pc->size())) {
      recordAbnormalLidarPacket(points->size());
      return;
    }
    if (last_scan_stamp_ && end <= *last_scan_stamp_) return;
    std::unique_lock imu_lock(imu_mutex_);
    if (!imu_ready_.wait_for(imu_lock, Pipeline::kImuCoverageWait, [&] { return !imu_.empty() && imu_.back().stamp >= end; })) return;
    processScan(std::move(scan), std::move(imu_lock));
  }

  bool pushPreparedLidar(LidarData data) {
    std::lock_guard scan_lock(scan_mutex_);
    MeasureGroup scan;
    scan.lidar = std::move(data);
    return processScan(std::move(scan), std::unique_lock(imu_mutex_));
  }

  std::optional<ImuCoverage> imuCoverage() const {
    std::lock_guard lock(imu_mutex_);
    if (imu_.empty()) return std::nullopt;
    return ImuCoverage{first_imu_stamp_, imu_.front().stamp, imu_.back().stamp};
  }

  bool processScan(MeasureGroup scan, std::unique_lock<std::mutex> imu_lock) {
    const double end = scan.lidar.end_time;
    if (scan.lidar.pc->empty() || (last_scan_stamp_ && end < *last_scan_stamp_)) return false;
    // Select this scan's window without consuming the bracketing sample.
    if (previous_boundary_ && scan.lidar.start_time < previous_boundary_->secs) {
      auto first = firstImuAfter(imu_, scan.lidar.start_time);
      if (first != imu_.cbegin()) --first;
      for (; first != imu_.cend() && first->stamp < previous_boundary_->secs; ++first)
        scan.prior_imu.push_back(toFilterSample(*first));
      scan.prior_imu.push_back(*previous_boundary_);
    }
    const auto after_end = firstImuAfter(imu_, end);
    const auto first = last_scan_imu_ ? firstImuAfter(imu_, last_scan_imu_->stamp) : imu_.cbegin();
    for (auto imu = first; imu != after_end; ++imu) {
      last_scan_imu_ = *imu;
      scan.imu.push_back(toFilterSample(*imu));
      rememberMappingImu(*imu);
    }
    if (!last_scan_imu_) return false;
    const auto& before = *last_scan_imu_;
    scan.end_imu = toFilterSample(before);
    if (after_end != imu_.cend()) {
      const auto& after = *after_end;
      rememberMappingImu(after);
      if (before.stamp < end) {
        // Split the bracketing IMU interval at the LiDAR reference time.
        // The future sample stays queued for the next scan.
        const double fraction = (end - before.stamp) / (after.stamp - before.stamp);
        scan.end_imu = {end, ((1. - fraction) * before.accel + fraction * after.accel).cast<float>(),
                        ((1. - fraction) * before.gyro + fraction * after.gyro).cast<float>()};
      }
    }
    imu_lock.unlock();
    last_scan_stamp_ = end;
    const auto boundary = scan.end_imu;
    previous_boundary_ = boundary;
    const bool tracked = registration_.process(std::move(scan), want_full_.load());
    const auto& filter = registration_.filter();
    if (!initialized_.load(std::memory_order_relaxed) && registration_.initialized()) {
      const auto state = filter.GetSysState();
      init_result_ = {state.bg.cast<double>(), state.ba.cast<double>(), Eigen::Quaterniond(imuPose(state.R.R_, state.p).linear()),
                      registration_.accelerationStd(), registration_.accelerationScale()};
      initialized_.store(true, std::memory_order_release);
    }
    if (!tracked) return false;

    const auto nav = filter.GetNavState();
    const auto state = filter.GetSysState();
    if (!nav.R.R_.allFinite() || !nav.p.allFinite() || !nav.v.allFinite()) {
      throw std::runtime_error("filter produced a non-finite state");
    }
    const Isometry3d pose = imuPose(nav.R.R_, nav.p);
    const OdomFrameSample sample = lidarSample(pose, config_.extrinsics.T_imu_lidar, nav.v.cast<double>(),
                                               boundary.gyr.cast<double>(), state.bg.cast<double>(), nav.timestamp);
    if (registration_.matches() >= 64 && shouldSubmit(nav.timestamp, pose)) {
      if (!mapping_gravity_) mapping_gravity_ = filter.GetGravity().cast<double>();
      InertialFrame frame{
          {nav.timestamp, pose, registration_.deskewed()},
          {nav.v.cast<double>(), state.bg.cast<double>(), state.ba.cast<double>(), *mapping_gravity_, registration_.accelerationScale()},
          {mapping_imu_.begin(), mapping_imu_.end()}};
      if (pipeline_.submitInertialFrame(std::move(frame))) {
        registration_.rememberKeyframe(nav.timestamp, pose);
        last_keyframe_stamp_ = nav.timestamp;
        last_keyframe_pose_ = pose;
        while (mapping_imu_.size() > 2 && mapping_imu_[1].stamp <= nav.timestamp) {
          mapping_imu_.pop_front();
        }
      }
    }
    pipeline_.publishLiveCorrection(registration_.globalFromOdom(), nav.timestamp, filter.GetGravity().cast<double>());
    backend_.recordOdometrySample(sample);

    {
      std::lock_guard lock(output_mutex_);
      latest_ = sample;
      deskewed_ = registration_.deskewed();
      full_ = registration_.fullDeskewed();
      deskewed_pose_ = pose;
      accel_bias_ = state.ba.cast<double>();
      gyro_bias_ = state.bg.cast<double>();
      map_revision_ = registration_.revisitVersion();
    }
    {
      std::lock_guard lock(imu_mutex_);
      tip_ = filter;
      propagated_ = sample;
      tip_->SetTipMeasurement(boundary);
      for (auto imu = firstImuAfter(imu_, boundary.secs); imu != imu_.cend(); ++imu) propagate(*imu);
    }
    return true;
  }

  Pipeline& pipeline_;
  const Config config_;
  PoseGraphBackend& backend_;
  Registration registration_;
  std::atomic<bool> initialized_{false};
  ImuInitializer::Result init_result_{};
  mutable std::mutex output_mutex_;
  OdomFrameSample latest_;
  std::atomic<bool> want_full_{false};
  PointCloudConstPtr full_;
  PointCloudConstPtr deskewed_;
  Isometry3d deskewed_pose_ = Isometry3d::Identity();
  Eigen::Vector3d accel_bias_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
  std::size_t map_revision_ = 0;
  mutable std::mutex imu_mutex_;
  std::optional<OdomFrameSample> propagated_;

 private:
  void rememberMappingImu(const ImuData& imu) {
    if (!mapping_imu_.empty() && imu.stamp <= mapping_imu_.back().stamp) return;
    mapping_imu_.push_back(imu);
    if (mapping_imu_.size() > kMappingImuCapacity) mapping_imu_.pop_front();
  }

  bool shouldSubmit(double stamp, const Isometry3d& pose) const {
    if (!last_keyframe_stamp_) return true;
    const double interval = stamp - *last_keyframe_stamp_;
    return interval >= .20 && (interval >= .8 || (pose.translation() - last_keyframe_pose_.translation()).norm() >= .65 ||
                               Eigen::AngleAxisd(last_keyframe_pose_.linear().transpose() * pose.linear()).angle() >= .15);
  }

  void propagate(const ImuData& imu) {
    if (!tip_) return;
    DynamicState state;
    if (tip_->PredictTip(toFilterSample(imu), state)) {
      // The output is at the current IMU timestamp. PredictTip integrates the
      // interval with an averaged gyro, but the lever arm needs the endpoint gyro.
      propagated_ = lidarSample(imuPose(state.R, state.p), config_.extrinsics.T_imu_lidar, state.v.cast<double>(),
                                imu.gyro, tip_->GetSysState().bg.cast<double>(), state.time);
    }
  }

  std::mutex scan_mutex_;
  std::condition_variable imu_ready_;
  mutable std::mutex abnormal_mutex_;
  AbnormalLidarPackets abnormal_;
  ImuBuffer imu_;
  double first_imu_stamp_ = 0.;
  std::deque<ImuData> mapping_imu_;
  std::optional<ImuData> last_scan_imu_;
  std::optional<FilterImuSample> previous_boundary_;
  std::optional<double> last_scan_stamp_, last_keyframe_stamp_;
  Isometry3d last_keyframe_pose_ = Isometry3d::Identity();
  std::optional<iEskf> tip_;
  std::optional<Eigen::Vector3d> mapping_gravity_;
};

Pipeline::Pipeline(const Config& config)
    : pgo_backend_(config),
      impl_(std::make_unique<Impl>(*this, config, pgo_backend_, pgo_backend_.revisitExchange(), pgo_backend_.localPlanes())) {
  spdlog::info("[pipeline] ready: methodB");
}

Pipeline::~Pipeline() = default;

bool Pipeline::isAbnormalLidarPacket(std::size_t points) const {
  return points < static_cast<std::size_t>(impl_->config_.odometry.min_prob_num);
}

bool Pipeline::submitInertialFrame(InertialFrame&& frame) { return pgo_backend_.addInertialFrame(std::move(frame)); }

void Pipeline::publishLiveCorrection(const Isometry3d& transform, double stamp, const Eigen::Vector3d& gravity_odom) {
  pgo_backend_.setLiveCorrection(transform, stamp, gravity_odom);
}

bool Pipeline::initialized() const { return impl_->initialized_.load(std::memory_order_acquire); }

const ImuInitializer::Result& Pipeline::imuInitResult() const {
  if (!initialized()) throw std::logic_error("IMU initialization is incomplete");
  return impl_->init_result_;
}

size_t Pipeline::keyframeCount() const { return pgo_backend_.stats().keyframes; }

size_t Pipeline::submapTargetRevision() const {
  std::lock_guard lock(impl_->output_mutex_);
  return impl_->map_revision_;
}

void Pipeline::requestFullDeskew(bool enabled) { impl_->want_full_.store(enabled); }

Pipeline::FullScan Pipeline::fullScan() const {
  std::lock_guard lock(impl_->output_mutex_);
  return {impl_->full_, impl_->deskewed_pose_, impl_->latest_.stamp};
}

OdometryResult Pipeline::latestResult(bool local) const {
  OdomFrameSample sample;
  {
    std::lock_guard lock(impl_->output_mutex_);
    sample = impl_->latest_;
  }
  return applyGlobalCorrection(sample, local ? Isometry3d::Identity() : pgo_backend_.T_map_odom());
}

PointCloudConstPtr Pipeline::latestDeskewed(bool local) const {
  const Isometry3d T_map_odom = local ? Isometry3d::Identity() : pgo_backend_.T_map_odom();
  PointCloudConstPtr body;
  Isometry3d pose;
  {
    std::lock_guard lock(impl_->output_mutex_);
    body = impl_->deskewed_;
    pose = impl_->deskewed_pose_;
  }
  if (!body) return {};
  auto cloud = std::make_shared<PointCloud>();
  pcl::transformPointCloud(*body, *cloud, (T_map_odom * pose).matrix());
  return cloud;
}

std::optional<OdometryResult> Pipeline::latestPropagatedResult(bool local) const {
  std::optional<OdomFrameSample> sample;
  {
    std::lock_guard lock(impl_->imu_mutex_);
    sample = impl_->propagated_;
  }
  if (!sample) return std::nullopt;
  return applyGlobalCorrection(*sample, local ? Isometry3d::Identity() : pgo_backend_.T_map_odom());
}

Eigen::Vector3d Pipeline::accelBias() const {
  std::lock_guard lock(impl_->output_mutex_);
  return impl_->accel_bias_;
}

Eigen::Vector3d Pipeline::gyroBias() const {
  std::lock_guard lock(impl_->output_mutex_);
  return impl_->gyro_bias_;
}

void Pipeline::pushLidar(const PointCloudConstPtr& points) { impl_->pushLidar(points); }

void Pipeline::recordAbnormalLidarPacket(std::size_t raw_points) { impl_->recordAbnormalLidarPacket(raw_points); }

AbnormalLidarPackets Pipeline::abnormalLidarPackets() const { return impl_->abnormalLidarPackets(); }

bool Pipeline::pushPreparedLidar(LidarData data) { return impl_->pushPreparedLidar(std::move(data)); }

std::optional<Pipeline::ImuCoverage> Pipeline::imuCoverage() const { return impl_->imuCoverage(); }

void Pipeline::pushImu(const ImuData& imu) { impl_->pushImu(imu); }

}  // namespace sapphire
