// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <cxxopts.hpp>
#include <open3d/visualization/utility/DrawGeometry.h>
#include <smooth/calib/visualizer.hpp>
#include <smooth/spline/fit.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/data_sources/rosbag_source.hpp"
#include "smooth/calib/detail/config_impl.hpp"
#include "smooth/calib/detail/yaml_impl.hpp"
#include "smooth/calib/ext/magic_enum/magic_enum.hpp"

using namespace smooth;
using namespace smooth::calib;

int main(int argc, const char ** argv)
{
  cxxopts::Options options("rosbag_test", "Just read a rosbag..");

  // clang-format off
  options.add_options()
    ("c,config", "YAML config file path", cxxopts::value<std::string>())
    ("h,help", "Print usage");
  // clang-format on

  auto result = options.parse(argc, argv);

  if (result.count("config") == 0 || result.count("help")) {
    std::cout << options.help() << std::endl;
    exit(0);
  }

  const auto filename = result["config"].as<std::string>();
  spdlog::info("Opening config file {}", filename);
  const auto yaml   = YAML::LoadFile(filename);
  const auto config = yaml.as<RosbagSource::Config>();

  RosbagSource rb{config};
  const auto datasets = rb.read();

  // find dataset
  auto it = std::find_if(
    datasets.begin(), datasets.end(), [](const SensorData & data) { return data.type == SensorData::Type::POSE3D; });
  auto pose_data = std::get<TypedTimeSeries<SE3d>>(it->data);

  const auto t_S0           = pose_data[0].t_S;
  const auto time_transform = [&](const auto & sample) {
    return std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t_S0).count();
  };
  const auto pose_transform = [&](const auto & sample) { return sample.y; };

  auto ts = pose_data | std::views::transform(time_transform);
  auto xs = pose_data | std::views::transform(pose_transform);

  auto spline = fit_spline(ts, xs, spline_specs::PiecewiseLinear<SE3d>{});

  auto spline_geometry = create_pose_trajectory_geometry(spline, spline.t_min(), spline.t_max());

  open3d::visualization::DrawGeometries(spline_geometry);

  return EXIT_SUCCESS;
}
