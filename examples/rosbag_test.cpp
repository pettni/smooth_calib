// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>
#include <string_view>

#include <fmt/format.h>
#include <smooth/calib/algebra/trajs/constant.hpp>
#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/data/rosbag_source.hpp>
#include <smooth/calib/data/transforms/subsample.hpp>
#include <smooth/calib/problem.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/optim.hpp>
#include <smooth/spline/bspline.hpp>

using namespace smooth;
using namespace smooth::calib;

int main(int argc, char ** argv)
{
  const bool check_imu   = argc == 5 && std::string_view(argv[2]) == "--imu";
  const bool check_lidar = argc == 4 && std::string_view(argv[2]) == "--smoothbot-lidar";
  if (argc != 2 && !check_imu && !check_lidar) {
    fmt::print(stderr, "Usage: rosbag_test BAG_DIRECTORY [--imu HEIGHT_M YAW_RAD | --smoothbot-lidar POINTS]\n");
    return 1;
  }

  RosbagSource::AddDefaultReaders();
  RosbagSource::Config config{
    .filename = argv[1],
    .datasets = {{.name = "odom", .topic = "/odom", .reader = "odom"}},
  };
  if (check_imu) {
    config.datasets.push_back({.name = "rate", .topic = "/imu", .reader = "imu_rate"});
    config.datasets.push_back({.name = "force", .topic = "/imu", .reader = "imu_accel"});
  }
  if (check_lidar) {
    config.datasets.push_back({.name = "lidar", .topic = "/lidar", .reader = "pcl"});
    config.t_len = std::chrono::seconds(5);
  }
  const auto data   = RosbagSource(config).read();
  const auto & odom = std::get<TypedTimeSeries<SE3d>>(data.at("odom"));
  auto origin       = odom.front().t_S;
  if (check_lidar) {
    const auto & cloud = std::get<TypedTimeSeries<Vec3d>>(data.at("lidar"));
    if (cloud.empty()) { throw std::runtime_error("No finite lidar points"); }
    origin = std::min(origin, cloud.front().t_S);
  }
  const auto time = [&](const auto & sample) { return std::chrono::duration<double>(sample.t_S - origin).count(); };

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
    const double t = std::clamp((i - 1) * dt, time(odom.front()), duration) - time(odom.front());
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
  const auto report = [&](const char * stage, const auto & controls, const ValueMap & values) {
    std::vector<SE3d> poses;
    for (const auto & knot : controls) { poses.push_back(values.at(knot.get()).template get<SE3d>()); }
    const BSpline<3, SE3d> spline(0., dt, poses);
    Vec2d squared_error = Vec2d::Zero();
    for (const auto & sample : held_out) {
      const SE3d error = sample.y.inverse() * spline(time(sample));
      squared_error.x() += error.r3().squaredNorm();
      squared_error.y() += error.so3().log().squaredNorm();
    }
    const Vec2d rmse = (squared_error / static_cast<double>(held_out.size())).cwiseSqrt();
    fmt::print("{} held-out RMSE: {:.6f} m, {:.6f} rad\n", stage, rmse.x(), rmse.y());
    return spline;
  };

  fmt::print(
    "{:.3f} s of odometry, {} training poses, {} held out\n",
    duration - time(odom.front()),
    training.size(),
    held_out.size());
  report("Initial", knots, problem.value_map(x));
  const auto result = minimize<diff::Type::Analytic>(problem, wrt(x), MinimizeOptions{.max_iter = 50});
  const auto fitted = report("Fitted", knots, problem.value_map(x));
  fmt::print("{} iterations, {:.3f} s solve time\n", result.iter, std::chrono::duration<double>(result.time).count());
  bool converged = result.status != SolveResult::Status::MaxIters;
  if (check_lidar) {
    const auto sampled = Subsample({.k = std::stoul(argv[3])}).apply(data.at("lidar"));
    const SE3d P_BL(SO3d::rot_z(-1.5707), Vec3d{0., 0.4, 2.});
    std::vector<NdtResidual::StampedPoint> points;
    for (const auto & sample : std::get<TypedTimeSeries<Vec3d>>(sampled)) {
      if (time(sample) <= duration) { points.push_back({time(sample), P_BL * sample.y}); }
    }
    if (points.size() < NdtResidual::Settings{}.num_nns) {
      throw std::runtime_error("Too few lidar points for an NDT neighborhood");
    }
    fmt::print("{} lidar points in the fit interval\n", points.size());

    for (double drift : {0., 0.25}) {
      std::vector<std::shared_ptr<const Expr<SE3d>>> controls;
      for (const auto & pose : fitted.ctrl_pts()) {
        SE3d initial   = pose;
        const double t = (static_cast<double>(controls.size()) - 1.) * dt;
        initial.r3().x() += drift * t / duration;
        controls.push_back(Var<SE3d>::Create(initial));
      }
      const auto body   = SplineTraj<SE3d, 3>::CreateFromExpr(0., dt, controls);
      const auto lidar  = std::make_shared<Lidar>("lidar", ConstantTraj<double>::CreateFromVal(0.), body);
      const auto ndt    = std::make_shared<NdtResidual>(lidar, points);
      const auto anchor = std::make_shared<PriorResidual<SE3d>>(body->x_const(0.), fitted(0.), Mat6d::Identity());
      Problem alignment(std::vector<std::shared_ptr<Residual>>{ndt, anchor});
      auto state = alignment.x0();
      fmt::print("Drift {:.2f} m, initial NDT norm {:.6f}\n", drift, alignment(state).head(ndt->dof()).norm());
      report("Before lidar", controls, alignment.value_map(state));
      const auto solve = minimize<diff::Type::Analytic>(alignment, wrt(state), MinimizeOptions{.max_iter = 50});
      converged &= solve.status != SolveResult::Status::MaxIters;
      fmt::print(
        "Final NDT norm {:.6f}, {} iterations, {:.3f} s\n",
        alignment(state).head(ndt->dof()).norm(),
        solve.iter,
        std::chrono::duration<double>(solve.time).count());
      report("After lidar", controls, alignment.value_map(state));
    }
  }
  if (check_imu) {
    const auto & rate  = std::get<TypedTimeSeries<Vec3d>>(data.at("rate"));
    const auto & force = std::get<TypedTimeSeries<Vec3d>>(data.at("force"));
    const auto compare = [&](const char * label, const SE3d & P_BI) {
      // A fixed mount transforms both the body twist and its derivative by the same adjoint.
      const Mat6d Ad_IB = P_BI.inverse().Ad();
      Vec2d sum         = Vec2d::Zero();
      std::size_t count = 0;
      for (std::size_t i = 0; i < rate.size(); ++i) {
        const double t = time(rate[i]);
        if (t < 0. || t > duration) { continue; }
        Vec6d v_B, a_B;
        const SE3d P_WI   = fitted(t, v_B, a_B) * P_BI;
        const Vec6d v_I   = Ad_IB * v_B;
        const Vec6d a_I   = Ad_IB * a_B;
        const Vec3d omega = v_I.tail<3>();
        const Vec3d f     = a_I.head<3>() + omega.cross(v_I.head<3>()) + P_WI.so3().inverse() * Vec3d{0., 0., 9.81};
        sum.x() += (omega - rate[i].y).squaredNorm();
        sum.y() += (f - force[i].y).squaredNorm();
        ++count;
      }
      if (count == 0) { throw std::runtime_error("No IMU samples overlap odometry"); }
      const Vec2d rmse = (sum / static_cast<double>(count)).cwiseSqrt();
      fmt::print("{} IMU RMSE ({} samples): {:.6f} rad/s, {:.6f} m/s²\n", label, count, rmse.x(), rmse.y());
    };
    compare("Identity", SE3d::Identity());
    compare("Mounted", SE3d(SO3d::rot_z(std::stod(argv[4])), Vec3d{0., 0., std::stod(argv[3])}));
  }
  return converged ? 0 : 1;
}
