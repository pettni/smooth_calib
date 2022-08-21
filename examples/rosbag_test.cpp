// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <cxxopts.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/data_sources/rosbag_source.hpp"

template<>
struct YAML::convert<smooth::calib::RosbagSource::Config>
{
  static bool decode(const YAML::Node &, smooth::calib::RosbagSource::Config &);
};

int main(int argc, const char ** argv)
{
  cxxopts::Options options("rosbag_test", "Just read a rosbag..");

  // clang-format off
  options.add_options()
    ("c,config", "YAML config file path", cxxopts::value<std::string>())
    ("h,help", "Print usage");
  // clang-format on

  auto result = options.parse(argc, argv);

  if (result.count("help")) {
    std::cout << options.help() << std::endl;
    exit(0);
  }

  const auto filename = result["config"].as<std::string>();
  spdlog::info("Opening config file {}", filename);
  const auto yaml   = YAML::LoadFile(filename);
  const auto config = yaml.as<smooth::calib::RosbagSource::Config>();

  smooth::calib::RosbagSource rb(config);

  const auto datasets = rb.read();

  for (const auto & dataset : datasets) {
    const auto & ss_dataset = std::get<smooth::calib::SingleSensorData>(dataset);

    fmt::print("NEW DATASET FOR SENSOR {}\n", ss_dataset.sensor);

    const auto & r3_data =
      std::get<smooth::calib::TypedTimeSeries<smooth::calib::Vec3d>>(ss_dataset.data);
    for (const auto & sample : r3_data) {
      fmt::print("{}: {}, {}, {}\n", sample.t_S.count(), sample.y.x(), sample.y.y(), sample.y.z());
    }
  }

  return EXIT_SUCCESS;
}
