#pragma once

#include <filesystem>
#include <sapphire/system/lidar_input.hpp>
#include <string>
#include <vector>

namespace sapphire {

struct LidarRig {
  struct Lidar {
    LidarInput::Source source;
    std::string topic;
    std::vector<LidarInput::Id> overlaps;
    Config::Sensor::Lidar decode;
  };

  Config config;
  std::vector<Lidar> lidars;
  std::string imu_topic;
  double acceleration_scale = 1.;
};

/// Read the shared algorithm and the calibrated registration together.
LidarRig loadLidarRig(const std::filesystem::path& algorithm, const std::filesystem::path& sensors = {});

}  // namespace sapphire
