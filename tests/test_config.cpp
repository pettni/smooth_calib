// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <numbers>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/config.hpp"
#include "smooth/calib/sensors/camera.hpp"

using namespace smooth;
using namespace smooth::calib;

TEST(Config, LoadConfig)
{
  const std::string yaml_str = R"(
variables:
  var1: !Scalar
    prior: 2.
    stdev: -1.
  var2: !SE3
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
  sensor1: !Lidar
    frame: var2
    clock: null
  sensor2: !Camera
    frame: var2
    clock: clock1
    intrinsics: camera_intrinsics

data_sources:
  - !Rosbag
    filename: my_rosbag
    datasets:
      - name: my_dataset
        topic: /my_topic
        frame: null
        reader: my_extractor
    t_beg: null
    t_len: 4s

transforms:

residuals:
  - !Acceleration
    dataset: my_dataset
    sensor: my_sensor
    stdev: [1, 1, 1]
    g: 9.81
)";

  CalibrationProblem::Config::AddDefaultFactories();
  const auto config = CalibrationProblem::Config::FromYaml(YAML::Load(yaml_str));

  ASSERT_EQ(config.variables.size(), 2);

  auto v1 = std::dynamic_pointer_cast<Var<double>>(config.variables.at("var1"));
  ASSERT_NE(v1, nullptr);
  ASSERT_EQ(v1->prior_val(), 2);
  ASSERT_EQ(v1->prior_std().x(), -1);

  auto v2 = std::dynamic_pointer_cast<Var<SE3d>>(config.variables.at("var2"));
  ASSERT_NE(v2, nullptr);
  ASSERT_EQ(v2->prior_val().r3().y(), 2.2);
  ASSERT_EQ(v2->prior_std().w(), 1);

  ASSERT_EQ(config.sensors.size(), 2);
  auto s1 = std::dynamic_pointer_cast<Lidar::Config>(config.sensors.at("sensor1"));
  auto s2 = std::dynamic_pointer_cast<Camera::Config>(config.sensors.at("sensor2"));
  ASSERT_NE(s1, nullptr);
  ASSERT_NE(s2, nullptr);
  ASSERT_EQ(s1->frame, "var2");
  ASSERT_EQ(s1->clock, std::nullopt);
  ASSERT_EQ(s2->frame, "var2");
  ASSERT_EQ(s2->clock, "clock1");
  ASSERT_EQ(s2->intrinsics, "camera_intrinsics");

  ASSERT_EQ(config.data_sources.size(), 1);

  auto rbconfig = std::dynamic_pointer_cast<RosbagSource>(config.data_sources[0]);
  ASSERT_NE(rbconfig, nullptr);
}
