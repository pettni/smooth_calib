// Copyright (C) 2027 Petter Nilsson. MIT License.

#include "prefix_replay.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <fmt/format.h>
#include <smooth/calib/data/rosbag_source.hpp>
#include <smooth/spline/bspline.hpp>

int main(int argc, char ** argv)
{
  using namespace replay;
  if (argc != 2) {
    fmt::print(stderr, "Usage: prefix_replay BAG_DIRECTORY\n");
    return 1;
  }

  RosbagSource::AddDefaultReaders();
  const RosbagSource::Config config{
    .filename = argv[1], .datasets = {{.name = "odom", .topic = "/odom", .reader = "odom"}}};
  auto data   = RosbagSource(config).read();
  auto & odom = std::get<TypedTimeSeries<SE3d>>(data.at("odom"));
  if (odom.empty()) { throw std::runtime_error("Missing odometry"); }
  std::ranges::sort(odom, {}, [](const auto & s) { return s.t_S; });
  const auto time = [&](const auto & s) { return std::chrono::duration<double>(s.t_S - odom.front().t_S).count(); };

  PrefixReplay stream;
  constexpr std::size_t lag = 4;
  PrefixReplay bounded(lag);
  std::vector<Measurement> training;
  std::size_t i     = 0;
  std::size_t spans = 0;
  for (double end = dt; end <= time(odom.back()); end += dt) {
    const auto offset = training.size();
    std::vector<Measurement> held;
    for (; i < odom.size() && time(odom[i]) < end; ++i) {
      if (i && odom[i].t_S == odom[i - 1].t_S) { throw std::runtime_error("Duplicate odometry timestamp"); }
      (i % 2 == 0 ? training : held).push_back({time(odom[i]), odom[i].y});
    }

    const auto start     = std::chrono::steady_clock::now();
    const auto fit       = stream.append(std::span(training).subspan(offset));
    const double ms      = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    const auto latest    = std::span(training).subspan(offset);
    const auto lag_start = std::chrono::steady_clock::now();
    const auto recent    = bounded.append(latest);
    const double lag_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - lag_start).count();
    const auto reference = batch(training, stream.initial());
    double discrepancy   = 0.;
    for (std::size_t j = 0; j < fit.controls.size(); ++j) {
      const double delta = (fit.controls[j].inverse() * reference.controls.at(j)).log().norm();
      if (!(delta < 1e-6)) { throw std::runtime_error("Prefix control disagrees with batch"); }
      discrepancy = std::max(discrepancy, delta);
    }
    if (!(std::abs(fit.norm - reference.norm) < 1e-8)) { throw std::runtime_error("Prefix cost disagrees with batch"); }

    const BSpline<3, SE3d> trajectory(0., dt, fit.controls);
    const BSpline<3, SE3d> window(std::max(0., end - lag * dt), dt, recent.controls);
    Vec2d difference = Vec2d::Zero();
    Vec2d error      = Vec2d::Zero();
    for (const auto & s : held) {
      const SE3d delta = trajectory(s.time).inverse() * window(s.time);
      difference += Vec2d{delta.r3().squaredNorm(), delta.so3().log().squaredNorm()};
      const SE3d e = s.pose.inverse() * trajectory(s.time);
      error += Vec2d{e.r3().squaredNorm(), e.so3().log().squaredNorm()};
    }
    error      = (error / static_cast<double>(held.size())).cwiseSqrt();
    difference = (difference / static_cast<double>(held.size())).cwiseSqrt();
    fmt::print(
      "{:.1f} s, {} training poses, {:.2f} ms, max control delta {:.2e}, latest span held-out RMSE {:.6f} m {:.6f} "
      "rad, 2 s window {:.2f} ms, RMS change {:.3e} m {:.3e} rad\n",
      end,
      training.size(),
      ms,
      discrepancy,
      error.x(),
      error.y(),
      lag_ms,
      difference.x(),
      difference.y());
    ++spans;
  }
  if (!spans) { throw std::runtime_error("Need one complete half-second span"); }
}
