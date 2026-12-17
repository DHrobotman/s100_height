#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <sapphire/common/voxel_filter.hpp>
#include <sapphire/system/lidar_input.hpp>
#include <stdexcept>
#include <utility>

namespace sapphire {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

struct Stream {
  LidarInput::Source source;
  Isometry3f transform;
  bool identity;
};

struct Packet {
  double start;
  PointCloudConstPtr points;
  bool trigger = true;
};
using PacketKey = std::pair<double, LidarInput::Id>;  // end stamp, then source for deterministic ties

void validate(const LidarInput::Source& source) {
  const auto& transform = source.T_reference_lidar;
  const auto rotation = transform.linear();
  if (!transform.matrix().allFinite() || !transform.cast<float>().matrix().allFinite() ||
      !(rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-9) || std::abs(rotation.determinant() - 1.) > 1e-9 ||
      !transform.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1e-9)) {
    throw std::invalid_argument("LiDAR transform must be finite and rigid");
  }
  if (!std::isfinite(source.min_range_m) || !std::isfinite(source.max_range_m) || source.min_range_m < 0. || source.max_range_m < 0. ||
      (source.max_range_m > 0. && source.min_range_m > source.max_range_m)) {
    throw std::invalid_argument("invalid LiDAR range");
  }
  if (source.crop_box) {
    const auto& box = *source.crop_box;
    if (!Eigen::Vector3d(box.min_x, box.min_y, box.min_z).allFinite() || !Eigen::Vector3d(box.max_x, box.max_y, box.max_z).allFinite() ||
        box.min_x > box.max_x || box.min_y > box.max_y || box.min_z > box.max_z) {
      throw std::invalid_argument("invalid LiDAR crop box");
    }
  }
}

}  // namespace

class LidarInput::Impl {
 public:
  explicit Impl(std::vector<Source> sources) {
    if (sources.empty()) throw std::invalid_argument("at least one LiDAR source is required");
    std::sort(sources.begin(), sources.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    for (const auto& source : sources) {
      if (!streams.empty() && streams.back().source.id == source.id) throw std::invalid_argument("duplicate LiDAR source");
      validate(source);
      streams.push_back({source, source.T_reference_lidar.cast<float>(), source.T_reference_lidar.matrix() == Isometry3d::Identity().matrix()});
    }
  }

  const Stream& lookup(Id id) const {
    const auto stream = std::lower_bound(streams.begin(), streams.end(), id, [](const Stream& input, Id value) { return input.source.id < value; });
    if (stream == streams.end() || stream->source.id != id) throw std::invalid_argument("unregistered LiDAR source");
    return *stream;
  }

  void recordAbnormal(Id id, std::size_t raw_points) {
    lookup(id);
    std::lock_guard lock(mutex);
    ++counters.input_frames;
    ++counters.abnormal.frames;
    counters.abnormal.points += raw_points;
  }

  bool accept(Id id, const PointCloud& cloud, const Pipeline& pipeline) {
    const auto& stream = lookup(id);
    const auto& source = stream.source;
    std::size_t invalid = 0;
    auto data = preprocessLidar(cloud, source.crop_box ? &*source.crop_box : nullptr, source.min_range_m, source.max_range_m,
                                stream.identity ? nullptr : &stream.transform, invalid);
    if (pipeline.isAbnormalLidarPacket(data.pc->size())) return false;
    std::lock_guard lock(mutex);
    ++counters.input_frames;
    counters.filtered_points += cloud.size() - data.pc->size() - invalid;
    counters.invalid_points += invalid;
    counters.pending_points += data.pc->size();
    packets.emplace(PacketKey{data.end_time, id}, Packet{data.start_time, std::move(data.pc)});
    while (counters.pending_points > kMaxPendingPoints) {
      const auto end = packets.begin()->first.first;
      do {
        auto oldest = packets.begin();
        const auto count = oldest->second.points->size();
        counters.overflow_points += count;
        counters.pending_points -= count;
        packets.erase(oldest);
      } while (!packets.empty() && packets.begin()->first.first == end);
    }
    counters.peak_pending_points = std::max(counters.peak_pending_points, counters.pending_points);
    return true;
  }

  LidarData pop(double first_imu, double earliest, double latest, bool flush) {
    std::lock_guard lock(mutex);
    while (!packets.empty()) {
      const auto trigger = flush ? packets.begin() : std::find_if(packets.begin(), packets.end(), [](const auto& entry) { return entry.second.trigger; });
      if (trigger == packets.end()) return {};
      const auto pending_before = counters.pending_points;
      const double cut = std::min(trigger->first.first, latest);
      PointCloudConstPtr output;
      PointCloudPtr merged;
      double start = kInfinity;
      std::optional<Id> first_source;
      bool joint = false;
      for (auto it = packets.begin(); it != packets.end();) {
        const auto [end, id] = it->first;
        auto& packet = it->second;
        if (packet.start > cut && !(flush && cut == latest)) {
          ++it;
          continue;
        }
        const auto previous_size = packet.points->size();
        auto prefix = takePrefix(packet, end, cut, first_imu, earliest, latest, flush);
        const auto remaining = packet.points ? packet.points->size() : 0;
        counters.pending_points -= previous_size - remaining;
        if (prefix.pc) {
          counters.emitted_tail_points += packet.trigger ? 0 : prefix.pc->size();
          counters.splits += remaining != 0;
          packet.trigger = false;
          start = std::min(start, prefix.start_time);
          if (!first_source) first_source = id;
          joint |= *first_source != id;
          if (!output) {
            output = std::move(prefix.pc);
          } else {
            if (!merged) merged = std::make_shared<PointCloud>(*output);
            *merged += *prefix.pc;
          }
        }
        if (remaining)
          ++it;
        else
          it = packets.erase(it);
      }
      if (!output) {
        if (counters.pending_points < pending_before) continue;
        return {};
      }
      if (merged) output = std::move(merged);
      ++counters.batches;
      counters.multi_lidar_batches += joint;
      counters.emitted_points += output->size();
      last_epoch = std::max(last_epoch, cut);
      return {start, last_epoch, std::move(output)};
    }
    return {};
  }

  Stats stats() const {
    std::lock_guard lock(mutex);
    return counters;
  }
  std::mutex consumer;

 private:
  LidarData takePrefix(Packet& packet, double end, double cut, double first_imu, double earliest, double latest, bool flush) {
    if (packet.start >= earliest && end <= cut) return {packet.start, end, std::move(packet.points)};

    auto covered = std::make_shared<PointCloud>();
    auto tail = std::make_shared<PointCloud>();
    double start = kInfinity, tail_start = kInfinity;
    for (const Point& point : *packet.points) {
      if (point.timestamp < earliest || (flush && point.timestamp > latest)) {
        if (point.timestamp >= first_imu && point.timestamp < earliest)
          ++counters.late_points;
        else
          ++counters.imu_uncovered_points;
      } else if (point.timestamp <= cut) {
        start = std::min(start, point.timestamp);
        covered->push_back(point);
      } else {
        tail_start = std::min(tail_start, point.timestamp);
        tail->push_back(point);
      }
    }
    packet.start = tail_start;
    packet.points = tail->empty() ? nullptr : std::move(tail);
    return {start, cut, covered->empty() ? nullptr : std::move(covered)};
  }

  std::vector<Stream> streams;
  mutable std::mutex mutex;
  std::multimap<PacketKey, Packet> packets;
  Stats counters;
  double last_epoch = -kInfinity;
};

LidarInput::LidarInput(Pipeline& pipeline, std::vector<Source> sources) : pipeline_(pipeline), impl_(std::make_unique<Impl>(std::move(sources))) {}

LidarInput::~LidarInput() = default;

bool LidarInput::enqueue(Id id, const PointCloudConstPtr& cloud) {
  if (!cloud || !queuePacket(id, cloud, cloud->size())) return false;
  return processNext();
}

void LidarInput::queuePacket(Id id, const PointCloudConstPtr& cloud) {
  if (cloud) queuePacket(id, cloud, cloud->size());
}

bool LidarInput::queuePacket(Id id, const PointCloudConstPtr& cloud, std::size_t raw_points) {
  if (discardAbnormalPacket(id, raw_points) || !cloud) return false;
  if (impl_->accept(id, *cloud, pipeline_)) return true;
  impl_->recordAbnormal(id, raw_points);
  pipeline_.recordAbnormalLidarPacket(raw_points);
  return false;
}

bool LidarInput::discardAbnormalPacket(Id id, std::size_t raw_points, std::size_t available_points) {
  if (!pipeline_.isAbnormalLidarPacket(available_points)) return false;
  impl_->recordAbnormal(id, raw_points);
  pipeline_.recordAbnormalLidarPacket(raw_points);
  return true;
}

LidarInput::BatchResult LidarInput::processNextBatch(bool flush) {
  std::lock_guard lock(impl_->consumer);
  const auto coverage = pipeline_.imuCoverage();
  if (!coverage && !flush) return BatchResult::empty;
  const auto bounds = coverage.value_or(Pipeline::ImuCoverage{kInfinity, kInfinity, -kInfinity});
  auto data = impl_->pop(bounds.first_received, bounds.oldest, bounds.newest, flush);
  if (!data.pc) return BatchResult::empty;
  return pipeline_.pushPreparedLidar(std::move(data)) ? BatchResult::corrected : BatchResult::consumed;
}

LidarInput::Stats LidarInput::stats() const { return impl_->stats(); }

}  // namespace sapphire
