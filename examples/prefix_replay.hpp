// Copyright (C) 2027 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/factor_window.hpp>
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

/// Each update adds one half-open span. Adjacent spans share three control poses.
class PrefixReplay
{
public:
  explicit PrefixReplay(std::size_t limit = 0) : m_limit(limit), m_window(limit) {}
  PrefixReplay(const PrefixReplay &)             = delete;
  PrefixReplay & operator=(const PrefixReplay &) = delete;

  Fit append(std::span<const Measurement> samples)
  {
    const double start = static_cast<double>(m_spans) * dt;
    if (samples.size() < 4) { throw std::invalid_argument("Expected at least four training poses per span"); }
    double previous_time = -1.;
    for (const auto & sample : samples) {
      if (!(sample.time >= start && sample.time < start + dt && sample.time > previous_time)) {
        throw std::invalid_argument("Expected increasing timestamps within the next span");
      }
      previous_time = sample.time;
    }

    auto knots = m_knots;
    if (m_limit && m_spans >= m_limit) { knots.erase(knots.begin()); }
    FactorGroup group;
    const auto & previous = m_window.values();
    const auto estimate   = [&](const auto & knot) -> const SE3d & {
      return previous.at(knot.get()).template get<SE3d>();
    };
    std::vector<SE3d> initial;
    if (knots.empty()) {
      const auto & a    = samples.front();
      const auto & b    = samples.back();
      const Vec6d twist = (a.pose.inverse() * b.pose).log() / (b.time - a.time);
      for (int j = -1; j <= 2; ++j) {
        knots.push_back(Var<SE3d>::Create(a.pose * SE3d::exp((j * dt - a.time) * twist)));
      }
    } else {
      const auto & a = estimate(knots[knots.size() - 2]);
      const auto & b = estimate(knots.back());
      knots.push_back(Var<SE3d>::Create(b * (a.inverse() * b)));
    }

    const std::vector<std::shared_ptr<const Expr<SE3d>>> local(knots.end() - 4, knots.end());
    const auto span = SplineTraj<SE3d, 3>::CreateFromExpr(start, dt, local);
    for (const auto & s : samples) {
      group.factors.push_back(std::make_shared<PriorResidual<SE3d>>(span->x_const(s.time), s.pose, Mat6d::Identity()));
    }

    for (auto it = knots.end() - 4; it != knots.end(); ++it) { group.variables.emplace_back(*it); }
    for (const auto & knot : knots) {
      initial.push_back(previous.contains(knot.get()) ? estimate(knot) : knot->prior_val());
    }
    Fit fit;
    fit.controls.reserve(knots.size());
    fit.norm = m_window.append(std::move(group));
    for (const auto & knot : knots) { fit.controls.push_back(m_window.values().at(knot.get()).get<SE3d>()); }
    m_initial = std::move(initial);
    m_knots   = std::move(knots);
    ++m_spans;
    return fit;
  }

  const std::vector<SE3d> & initial() const { return m_initial; }

private:
  std::size_t m_spans{};
  Knots m_knots;
  std::size_t m_limit;
  FactorWindow m_window;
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
  Problem problem(factors);
  auto x            = problem.x0();
  const auto result = minimize<diff::Type::Analytic>(problem, wrt(x), MinimizeOptions{.max_iter = 50});
  if (result.status == SolveResult::Status::MaxIters) { throw std::runtime_error("Batch iteration limit reached"); }
  const auto values = problem.value_map(x);
  Fit fit{{}, problem(x).stableNorm()};
  for (const auto & knot : knots) { fit.controls.push_back(values.at(knot.get()).get<SE3d>()); }
  return fit;
}

}  // namespace replay
