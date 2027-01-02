// Copyright (C) 2027 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/problem.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/optim.hpp>

namespace replay {

using namespace smooth;
using namespace smooth::calib;

inline constexpr double dt = 0.5;

struct Measurement
{
  double time;
  SE3d pose;
};

using Knots   = std::vector<std::shared_ptr<Var<SE3d>>>;
using Factors = std::vector<std::shared_ptr<Residual>>;

struct Fit
{
  std::vector<SE3d> controls;
  double norm;
};

inline Fit solve(const Knots & knots, const Factors & factors, bool block)
{
  Problem problem(factors);
  auto x = problem.x0();
  const MinimizeOptions options{.max_iter = 50};
  const auto result = block ? minimize(block_objective(problem), wrt(x), options)
                            : minimize<diff::Type::Analytic>(problem, wrt(x), options);
  if (result.status == SolveResult::Status::MaxIters) { throw std::runtime_error("Iteration limit reached"); }

  const auto values = problem.value_map(x);
  Fit fit{{}, problem(x).stableNorm()};
  for (const auto & knot : knots) { fit.controls.push_back(values.at(knot.get()).get<SE3d>()); }
  return fit;
}

/// Each update adds one half-open span. Adjacent spans share three control poses.
class PrefixReplay
{
public:
  PrefixReplay() = default;
  PrefixReplay(const PrefixReplay &) = delete;
  PrefixReplay & operator=(const PrefixReplay &) = delete;

  Fit append(std::span<const Measurement> samples)
  {
    const double start = static_cast<double>(m_spans) * dt;
    if (samples.size() < 4) { throw std::invalid_argument("Expected at least four training poses per span"); }
    double previous = -1.;
    for (const auto & sample : samples) {
      if (!(sample.time >= start && sample.time < start + dt && sample.time > previous)) {
        throw std::invalid_argument("Expected increasing timestamps within the next span");
      }
      previous = sample.time;
    }

    auto knots   = m_knots;
    auto factors = m_factors;
    std::vector<SE3d> initial;
    if (knots.empty()) {
      const auto & a    = samples.front();
      const auto & b    = samples.back();
      const Vec6d twist = (a.pose.inverse() * b.pose).log() / (b.time - a.time);
      for (int j = -1; j <= 2; ++j) {
        knots.push_back(Var<SE3d>::Create(a.pose * SE3d::exp((j * dt - a.time) * twist)));
      }
    } else {
      const auto & a = knots[knots.size() - 2]->prior_val();
      const auto & b = knots.back()->prior_val();
      knots.push_back(Var<SE3d>::Create(b * (a.inverse() * b)));
    }

    const std::vector<std::shared_ptr<const Expr<SE3d>>> local(knots.end() - 4, knots.end());
    const auto span = SplineTraj<SE3d, 3>::CreateFromExpr(start, dt, local);
    for (const auto & s : samples) {
      factors.push_back(std::make_shared<PriorResidual<SE3d>>(span->x_const(s.time), s.pose, Mat6d::Identity()));
    }

    for (const auto & knot : knots) { initial.push_back(knot->prior_val()); }
    auto fit = solve(knots, factors, true);
    // Free variables supply initial guesses only. Measurement targets remain unchanged.
    for (std::size_t i = 0; i < knots.size(); ++i) { knots[i]->prior_val() = fit.controls[i]; }
    m_initial = std::move(initial);
    m_knots   = std::move(knots);
    m_factors = std::move(factors);
    ++m_spans;
    return fit;
  }

  const std::vector<SE3d> & initial() const { return m_initial; }

private:
  std::size_t m_spans{};
  Knots m_knots;
  Factors m_factors;
  std::vector<SE3d> m_initial;
};

/// Rebuild a single full-length spline and solve with the sparse analytic Jacobian.
inline Fit batch(std::span<const Measurement> prefix, const std::vector<SE3d> & initial)
{
  Knots knots;
  for (const auto & pose : initial) { knots.push_back(Var<SE3d>::Create(pose)); }
  const std::vector<std::shared_ptr<const Expr<SE3d>>> controls(knots.begin(), knots.end());
  const auto trajectory = SplineTraj<SE3d, 3>::CreateFromExpr(0., dt, controls);
  Factors factors;
  for (const auto & s : prefix) {
    factors.push_back(std::make_shared<PriorResidual<SE3d>>(trajectory->x_const(s.time), s.pose, Mat6d::Identity()));
  }
  return solve(knots, factors, false);
}

}  // namespace replay
