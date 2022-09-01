// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <ranges>

#include <cxxopts.hpp>
#include <open3d/visualization/utility/DrawGeometry.h>
#include <smooth/calib/visualizer.hpp>
#include <smooth/spline/fit.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/config.hpp"
#include "smooth/calib/sensors/accelerometer.hpp"
#include "smooth/calib/sensors/gyro.hpp"

using namespace smooth;
using namespace smooth::calib;

template<class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};

void plot_timeseries(const TypedTimeSeries<SE3d> & tts)
{
  const auto t_S0           = tts[0].t_S;
  const auto time_transform = [&](const auto & sample) {
    return std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t_S0).count();
  };
  const auto pose_transform = [&](const auto & sample) { return sample.y; };
  auto ts                   = tts | std::views::transform(time_transform);
  auto xs                   = tts | std::views::transform(pose_transform);
  auto spline               = fit_spline(ts, xs, spline_specs::PiecewiseLinear<SE3d>{});
  auto spline_geometry      = create_pose_trajectory_geometry(spline, spline.t_min(), spline.t_max());
  open3d::visualization::DrawGeometries(spline_geometry);
}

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
  const auto yaml = YAML::LoadFile(filename);

  CalibrationConfig::create_default_factories();
  const auto config = CalibrationConfig::Create(yaml);

  spdlog::info("CREATING VARIABLES");
  std::unordered_map<std::string, std::shared_ptr<VarBase>> vars;
  for (const auto & [name, cfg] : config.variables) {
    vars[name] = cfg->create_variable();
    spdlog::info(
      "  Created {} at {} with dof={}", name, reinterpret_cast<void *>(vars.at(name).get()), vars.at(name)->dof());
  }

  spdlog::info("CREATING SENSORS");
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors;
  for (const auto & [name, cfg] : config.sensors) {
    sensors[name] = cfg->create_sensor(vars);
    spdlog::info("  New sensor: {}\n", sensors.at(name)->description());
  }

  // spdlog::info("READING DATASETS");
  // std::unordered_map<std::string, Dataset> datasets;
  // for (const auto & data_source : config.data_sources) {
  //   std::visit(
  //     overloaded{
  //       [&](const RosbagSource::Config & cfg) {
  //         RosbagSource rb{cfg};
  //         for (auto & [name, dataset] : rb.read()) {
  //           datasets[name] = std::move(dataset);
  //           spdlog::info("  Added {}", name);
  //         }
  //       },
  //     },
  //     data_source);
  // }
  //
  // // find SE3 dataset
  // auto it = std::find_if(datasets.begin(), datasets.end(), [](const auto & item) {
  //   return std::holds_alternative<TypedTimeSeries<SE3d>>(item.second);
  // });
  // // plot_timeseries(std::get<TypedTimeSeries<SE3d>>(it->second));
  //
  return EXIT_SUCCESS;
}
