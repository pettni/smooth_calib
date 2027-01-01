// Copyright (C) 2027 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/spline/bspline.hpp>

#include "../examples/prefix_replay.hpp"

using namespace replay;

TEST(PrefixReplay, MatchesIndependentBatchAcrossKnotBoundaries)
{
  PrefixReplay stream;
  std::vector<Measurement> prefix;
  std::vector<SE3d> previous;
  const auto truth = [](double t) {
    return SE3d(SO3d::rot_z(0.4 * t * t), Vec3d{2 * t, t * t, 0.1 * std::sin(3 * t)});
  };
  for (int i = 0; i < 4; ++i) {
    const auto offset = prefix.size();
    const int count   = 7 + i;
    for (int j = 0; j < count; ++j) {
      const double t = dt * (i + static_cast<double>(j) / count);
      prefix.push_back({t, truth(t)});
    }

    const Fit fit = stream.append(std::span(prefix).subspan(offset));
    ASSERT_EQ(fit.controls.size(), static_cast<std::size_t>(i) + 4);
    for (std::size_t k = 0; k < previous.size(); ++k) {
      EXPECT_LT((stream.initial().at(k).inverse() * previous[k]).log().norm(), 1e-12);
    }
    previous          = fit.controls;
    const double held = dt * (i + 0.53);
    const BSpline<3, SE3d> spline(0., dt, fit.controls);
    EXPECT_LT((truth(held).inverse() * spline(held)).log().norm(), 0.01);
    const Fit reference = batch(prefix, stream.initial());
    EXPECT_NEAR(fit.norm, reference.norm, 1e-9);
    for (std::size_t k = 0; k < fit.controls.size(); ++k) {
      EXPECT_LT((fit.controls[k].inverse() * reference.controls[k]).log().norm(), 1e-7);
    }
  }
}

TEST(PrefixReplay, RejectsIncompleteOrMisplacedSpans)
{
  PrefixReplay stream;
  std::vector<Measurement> samples;
  for (double t : {0., 0.1, 0.2, dt}) { samples.push_back({t, SE3d::Identity()}); }
  EXPECT_THROW(stream.append(std::span(samples).first(3)), std::invalid_argument);
  EXPECT_THROW(stream.append(samples), std::invalid_argument);
  samples.back().time = 0.2;
  EXPECT_THROW(stream.append(samples), std::invalid_argument);
  samples.back().time = 0.3;
  EXPECT_NO_THROW(stream.append(samples));
  EXPECT_THROW(stream.append(samples), std::invalid_argument);
}

TEST(PrefixReplay, BoundedWindowTracksCurvedMotion)
{
  PrefixReplay full;
  PrefixReplay recent(2);
  for (int i = 0; i < 14; ++i) {
    std::vector<Measurement> samples;
    for (int j = 0; j < 8; ++j) {
      double t = dt * (i + j / 8.);
      samples.push_back({t, SE3d(SO3d::rot_z(.1 * t), Vec3d{t, .3 * std::sin(t), .01 * std::cos(t)})});
    }
    auto a = full.append(samples), b = recent.append(samples);
    ASSERT_LE(b.controls.size(), 5u);
    BSpline<3, SE3d> all(0., dt, a.controls), window(std::max(0., (i - 1) * dt), dt, b.controls);
    for (double t : {std::max(0., (i - 1) * dt) + .31 * dt, (i + .91) * dt}) {
      EXPECT_LT((all(t).inverse() * window(t)).log().norm(), 1e-4);
    }
    for (const auto & s : samples) { EXPECT_LT((all(s.time).inverse() * window(s.time)).log().norm(), 1e-4); }
  }
}
