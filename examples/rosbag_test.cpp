// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <ranges>

#include <cxxopts.hpp>
#include <open3d/visualization/utility/DrawGeometry.h>
#include <smooth/calib/visualizer.hpp>
// #include <smooth/spline/fit.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/calibrator.hpp"
#include "smooth/calib/config.hpp"
#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/solver/solver.hpp"
#include "smooth/calib/utils.hpp"

using namespace smooth;
using namespace smooth::calib;

// void plot_timeseries(const TypedTimeSeries<SE3d> & tts)
// {
//   const auto t_S0           = tts[0].t_S;
//   const auto time_transform = [&](const auto & sample) {
//     return std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t_S0).count();
//   };
//   const auto pose_transform = [&](const auto & sample) { return sample.y; };
//   auto ts                   = tts | std::views::transform(time_transform);
//   auto xs                   = tts | std::views::transform(pose_transform);
//   auto spline               = fit_spline(ts, xs, spline_specs::PiecewiseLinear<SE3d>{});
//   auto spline_geometry      = create_pose_trajectory_geometry(spline, spline.t_min(), spline.t_max());
//   open3d::visualization::DrawGeometries(spline_geometry);
// }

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

  Visualizer viz{
    map_values(problem.sensors),
    problem.residuals,
    Visualizer::Config{
      .num_traj_pts      = 200,
      .wait_for_keypress = true,
    },
  };

  Calibrator cal{problem.residuals, identity_motion};

  auto x0 = cal.get_x0();
  auto x  = x0;

  auto callback = [&](const auto & x_cur) {
    spdlog::info("In callback...");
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

  // // find SE3 dataset
  // auto it = std::find_if(problem.datasets.begin(), problem.datasets.end(), [](const auto & item) {
  //   return std::holds_alternative<TypedTimeSeries<SE3d>>(item.second);
  // });
  // plot_timeseries(std::get<TypedTimeSeries<SE3d>>(it->second));

  return EXIT_SUCCESS;
}
