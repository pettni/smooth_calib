// Copyright (C) 2022 Petter Nilsson. MIT License.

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

  const auto config = CalibrationConfig::Create(yaml);

  // create variables
  spdlog::info("CREATING VARIABLES");

  std::unordered_map<std::string, std::shared_ptr<VarBase>> vars;
  for (const auto & [var_name, var_config] : config.variables) {
    std::visit(
      overloaded{
        [&](const PinholeIntrinsicsVariableConfig & piv_config) {
          Eigen::VectorXd prior(9), stdev(9);
          prior << piv_config.camera_matrix.prior, piv_config.distortion.prior;
          stdev << piv_config.camera_matrix.stdev, piv_config.distortion.stdev;
          vars[var_name] = Var<VecXd>::Create(prior, stdev);
        },
        [&](const ScalarVariableConfig & s_config) {
          vars[var_name] = Var<double>::Create(s_config.prior, Eigen::VectorXd{{s_config.stdev}});
        },
        [&](const SE3VariableConfig & se3_config) {
          vars[var_name] = Var<SE3d>::Create(se3_config.prior, se3_config.stdev);
        },
        [&](const ThreeAxisIntrinsicsVariableConfig & taiv_config) {
          Eigen::VectorXd prior(12), stdev(12);
          ThreeAxisSensor::Bias(prior)             = taiv_config.bias.prior;
          ThreeAxisSensor::Scaling(prior)          = taiv_config.scaling.prior;
          ThreeAxisSensor::CrossSensitivity(prior) = taiv_config.cross_sensitivity.prior;
          ThreeAxisSensor::Bias(stdev)             = taiv_config.bias.stdev;
          ThreeAxisSensor::Scaling(stdev)          = taiv_config.scaling.stdev;
          ThreeAxisSensor::CrossSensitivity(stdev) = taiv_config.cross_sensitivity.stdev;

          vars[var_name] = Var<VecXd>::Create(prior, stdev);
        },
      },
      var_config);

    spdlog::info(
      "  Created {} at {} with dof={}",
      var_name,
      reinterpret_cast<void *>(vars[var_name].get()),
      vars[var_name]->dof());
  }

  spdlog::info("CREATING SENSORS");
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors;
  for (const auto & [sensor_name, sensor_config] : config.sensors) {
    std::shared_ptr<Sensor> sensor;
    std::visit(
      overloaded{
        [&](const AccelerometerConfig & cfg) {
          sensor        = std::make_shared<Accelerometer>(sensor_name);
          auto intr_var = std::dynamic_pointer_cast<Var<VecXd>>(vars.at(cfg.intrinsics));
          if (intr_var == nullptr) { throw std::runtime_error(fmt::format("No variable {} found", cfg.intrinsics)); }
          sensor->set_intr(intr_var);
        },
        [&](const GyroConfig & cfg) {
          sensor        = std::make_shared<Gyro>(sensor_name);
          auto intr_var = std::dynamic_pointer_cast<Var<VecXd>>(vars.at(cfg.intrinsics));
          if (intr_var == nullptr) { throw std::runtime_error(fmt::format("No variable {} found", cfg.intrinsics)); }
          sensor->set_intr(intr_var);
        },
        [&](const auto & x) {},
      },
      sensor_config);

    const std::string frame                = std::visit([](const auto & cfg) { return cfg.frame; }, sensor_config);
    const std::optional<std::string> clock = std::visit([](const auto & cfg) { return cfg.clock; }, sensor_config);

    auto P_BS_var = std::dynamic_pointer_cast<Var<SE3d>>(vars.at(frame));
    if (P_BS_var == nullptr) { throw std::runtime_error(fmt::format("No variable {} found", frame)); }
    sensor->set_P_BS(std::move(P_BS_var));

    if (clock.has_value()) {
      auto t_BS_var = std::dynamic_pointer_cast<Var<double>>(vars.at(clock.value()));
      if (t_BS_var == nullptr) { throw std::runtime_error(fmt::format("No variable {} found", clock.value())); }
      sensor->set_t_BS(std::move(t_BS_var));
    } else {
      sensor->t_BS()->prior_std().setConstant(1, -1);
    }

    sensors[sensor_name] = std::move(sensor);
  }

  for (const auto & [sensor_name, sensor] : sensors) { spdlog::info("  New sensor: {}", sensor->description()); }

  spdlog::info("READING DATASETS");
  std::unordered_map<std::string, Dataset> datasets;
  for (const auto & data_source : config.data_sources) {
    std::visit(
      overloaded{
        [&](const RosbagSource::Config & cfg) {
          RosbagSource rb{cfg};
          for (auto & [name, dataset] : rb.read()) {
            datasets[name] = std::move(dataset);
            spdlog::info("  Added {}", name);
          }
        },
      },
      data_source);
  }

  // find SE3 dataset
  auto it = std::find_if(datasets.begin(), datasets.end(), [](const auto & item) {
    return std::holds_alternative<TypedTimeSeries<SE3d>>(item.second);
  });
  // plot_timeseries(std::get<TypedTimeSeries<SE3d>>(it->second));

  return EXIT_SUCCESS;
}
