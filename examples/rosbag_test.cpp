// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <algorithm>
#include <chrono>

#include <fmt/format.h>
#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/data/rosbag_source.hpp>
#include <smooth/calib/problem.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/optim.hpp>
#include <smooth/spline/bspline.hpp>

using namespace smooth;
using namespace smooth::calib;

int main(int argc, char ** argv)
{
  if (argc != 2) {
    fmt::print(stderr, "Usage: rosbag_test BAG_DIRECTORY\n");
    return 1;
  }

  RosbagSource::AddDefaultReaders();
  const RosbagSource source({
    .filename = argv[1],
    .datasets = {{.name = "odom", .topic = "/odom", .reader = "odom"}},
  });
  const auto data   = source.read();
  const auto & odom = std::get<TypedTimeSeries<SE3d>>(data.at("odom"));
  const auto time   = [&](const auto & sample) {
    return std::chrono::duration<double>(sample.t_S - odom.front().t_S).count();
  };

  TypedTimeSeries<SE3d> training, held_out;
  for (std::size_t i = 0; i < odom.size(); ++i) {
    (i % 2 == 0 || i + 1 == odom.size() ? training : held_out).push_back(odom[i]);
  }

  // Initialize the cubic control poses from training data only.
  constexpr double dt   = 0.5;
  const double duration = time(odom.back());
  const int intervals   = static_cast<int>(duration / dt) + 1;
  if (training.size() < static_cast<std::size_t>(intervals + 3)) {
    fmt::print(stderr, "Too few odometry poses for a cubic spline with 0.5 s knot spacing\n");
    return 1;
  }
  const auto interpolate = fit_spline(training);
  std::vector<std::shared_ptr<const Expr<SE3d>>> knots;
  for (int i = 0; i < intervals + 3; ++i) {
    const double t = std::clamp((i - 1) * dt, 0., duration);
    knots.push_back(Var<SE3d>::Create(interpolate(t)));
  }

  const auto trajectory = SplineTraj<SE3d, 3>::CreateFromExpr(0., dt, knots);
  std::vector<std::shared_ptr<Residual>> residuals;
  for (const auto & sample : training) {
    residuals.push_back(
      std::make_shared<PriorResidual<SE3d>>(trajectory->x_const(time(sample)), sample.y, Mat6d::Identity()));
  }
  Problem problem(residuals);
  auto x            = problem.x0();
  const auto report = [&](const char * stage) {
    const auto values = problem.value_map(x);
    std::vector<SE3d> poses;
    for (const auto & knot : knots) { poses.push_back(values.at(knot.get()).get<SE3d>()); }
    const BSpline<3, SE3d> spline(0., dt, poses);
    Vec2d squared_error = Vec2d::Zero();
    for (const auto & sample : held_out) {
      const SE3d error = sample.y.inverse() * spline(time(sample));
      squared_error.x() += error.r3().squaredNorm();
      squared_error.y() += error.so3().log().squaredNorm();
    }
    const Vec2d rmse = (squared_error / static_cast<double>(held_out.size())).cwiseSqrt();
    fmt::print("{} held-out RMSE: {:.6f} m, {:.6f} rad\n", stage, rmse.x(), rmse.y());
  };

  fmt::print("{:.3f} s of odometry, {} training poses, {} held out\n", duration, training.size(), held_out.size());
  report("Initial");
  const auto result = minimize<diff::Type::Analytic>(problem, wrt(x), MinimizeOptions{.max_iter = 50});
  report("Fitted");
  fmt::print("{} iterations, {:.3f} s solve time\n", result.iter, std::chrono::duration<double>(result.time).count());
  return result.status == SolveResult::Status::MaxIters ? 1 : 0;
}
