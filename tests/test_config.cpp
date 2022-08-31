// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <numbers>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/config.hpp"

TEST(Config, LoadConfig)
{
  const std::string yaml_str = R"(
variables:
  var1: !ScalarVariableConfig
    prior: 1.
    stdev: -1.
  var2: !SE3VariableConfig
    prior:
      x: 1.2
      y: 2.2
      z: 3.2
      qw: 0.5
      qx: 0.5
      qy: -0.5
      qz: 0.5
    stdev: [-1, -1, -1, 1, 1, 1]
    parent: null

sensors:
  sensor1: !LidarConfig
    frame: var2
    clock: null
  sensor2: !CameraConfig
    frame: var2
    clock: clock1
    intrinsics: camera_intrinsics

data_sources:
  - !RosbagSourceConfig
    filename: my_rosbag
    datasets:
      - name: my_dataset
        topic: /my_topic
        frame: null
        extractor: my_extractor
    t_beg: null
    t_len: 4s

residuals:
  - type: AccelerationMeasurement
    dataset: my_dataset
    sensor: my_sensor
)";

  const auto config = smooth::calib::CalibrationConfig::Create(YAML::Load(yaml_str));

  ASSERT_EQ(config.variables.size(), 2);
  ASSERT_EQ(config.variables.at("var1").index(), 2);
  ASSERT_EQ(config.variables.at("var2").index(), 1);
  ASSERT_EQ(config.sensors.size(), 2);
  ASSERT_EQ(config.sensors.at("sensor1").index(), 3);
  ASSERT_EQ(config.sensors.at("sensor2").index(), 1);
  ASSERT_EQ(config.data_sources.size(), 1);

  auto rbconfig = std::get<smooth::calib::RosbagSource::Config>(config.data_sources[0]);
  ASSERT_FALSE(rbconfig.t_beg.has_value());
  ASSERT_TRUE(rbconfig.t_len.has_value());
  ASSERT_EQ(rbconfig.t_len.value(), std::chrono::seconds(4));
}
