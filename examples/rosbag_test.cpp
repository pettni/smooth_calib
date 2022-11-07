// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <cxxopts.hpp>
#include <smooth/calib/visualizer.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/calibrator.hpp"
#include "smooth/calib/config.hpp"
#include "smooth/calib/data/plot.hpp"
#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/solver/solver.hpp"
#include "smooth/calib/utils.hpp"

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

  auto parse_results = options.parse(argc, argv);

  if (parse_results.count("config") == 0 || parse_results.count("help")) {
    std::cout << options.help() << std::endl;
    exit(0);
  }

  spdlog::set_level(spdlog::level::trace);

  const auto filename = parse_results["config"].as<std::string>();
  spdlog::info("Opening config file {}", filename);
  const auto yaml = YAML::LoadFile(filename);

  CalibrationProblem::Config::AddDefaultFactories();
  RosbagSource::AddDefaultReaders();

  const auto config                = CalibrationProblem::Config::FromYaml(yaml);
  const CalibrationProblem problem = create_problem(config);

  // plot_timeseries(std::get<TypedTimeSeries<Vec3d>>(problem.datasets.at("imu_rate_data")), "rate");
  plot_timeseries(std::get<TypedTimeSeries<Vec3d>>(problem.datasets.at("imu_acc_data")), "accel");
  plot_timeseries(std::get<TypedTimeSeries<Vec3d>>(problem.datasets.at("imu_acc_data_smooth")), "accel_smooth");

  std::terminate();

  Visualizer viz{
    map_values(problem.sensors),
    problem.residuals,
    Visualizer::Config{
      .num_traj_pts      = 200,
      .wait_for_keypress = true,
    },
  };

  // find SE3 dataset and transform it
  auto odom_data = std::get<TypedTimeSeries<SE3d>>(problem.datasets.at("odom"));
  // transform it
  const SE3d tf_pre = odom_data[0].y.inverse();
  for (auto & x : odom_data) { x.y = tf_pre * x.y; }

  std::function<SE3d(double)> motion_prior = fit_spline(odom_data);

  Calibrator cal{
    problem.residuals,
    motion_prior,
    Calibrator::Config{
      .variable_manager =
        VariableManager::Config{
          .kin_dt                  = 0.5,
          .fix_initial_translation = true,
          .fix_initial_orientation = true,
        },
    },
  };

  std::vector<RedVarVariant> x0 = cal.get_x0();
  std::vector<RedVarVariant> x  = x0;

  auto callback = [&](const auto & x_cur) {
    // std::cout << x_cur << std::endl;
    const auto xx = std::invoke(cal, x_cur);
    viz.update(cal.vm());
  };

  const SolveOptions opts{
    .strat    = StrategyType::Ceres,
    .ptol     = 1e-7,
    .ftol     = 1e-7,
    .max_iter = 500,
    .verbose  = true,
  };

  spdlog::info("Solving...");
  [[maybe_unused]] auto result = solve(cal, wrt(x), callback, opts);

  callback(x);

  return EXIT_SUCCESS;
}
