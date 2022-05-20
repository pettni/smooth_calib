// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <Eigen/Sparse>
#include <fmt/chrono.h>
#include <fmt/format.h>
#include <smooth/diff.hpp>

#include <chrono>
#include <memory>

#include "../math.hpp"
#include "trust_region_solver.hpp"
#include "trust_region_strategy.hpp"

namespace smooth::calib {

struct SolveOptions
{
  /// strategy
  StrategyType strat;
  /// relative parameter tolerance for convergence
  double ptol{1e-6};
  /// relative function tolerance for convergence
  double ftol{1e-6};
  /// maximum number of iterations
  std::size_t max_iter{1000};
  /// print solver status to stdout
  bool verbose{0};
};

struct SolveResult
{
  enum class Status { Ftol, Ptol, MaxIters } status;
  unsigned iter;
  std::chrono::nanoseconds time;
};

SolveResult solve(auto && f, auto && x, const SolveOptions & opts = {})
{
  static constexpr auto D                   = diff::Type::Analytic;
  auto strat                                = strategy_factory(opts.strat);
  std::optional<SolveResult::Status> status = {};
  const auto t0                             = std::chrono::high_resolution_clock::now();
  auto iter                                 = 0u;

  for (; iter < opts.max_iter && !status.has_value(); ++iter) {
    // evaluate residuals and jacobian
    const auto [r, J] = diff::dr<1, D>(f, x);

    if (opts.verbose && iter == 0) {
      fmt::print("{0:x^100s}\n{1:x^100s}\n{0:x^100s}\n", "", "   NLS SOLVER   ");
      fmt::print("Optimizing {} residuals in {} degrees of freedom\n", J.rows(), J.cols());
    }

    // diagonal scaling parameters
    static constexpr auto clamper = [](double el) { return std::clamp(el, 1e-6, 1e32); };
    const Eigen::VectorXd d       = colwise_norm(J).unaryExpr(clamper);

    // trust region step
    const double Delta      = strat->get_delta();
    const auto [dx, lambda] = solve_trust_region(J, d, r, Delta);
    const auto xp           = wrt_rplus(x, dx);

    // actual to relative reduction
    const double r_n      = r.stableNorm();
    const double actu_red = 1. - fpow<2>(std::apply(f, xp).stableNorm() / r_n);
    const double pred_red = 1. - fpow<2>((r + J * dx).stableNorm() / r_n);
    const double rho      = actu_red / pred_red;

    // update trust region
    const bool take_step = strat->step_and_update(rho);

    if (opts.verbose) {
      if (iter % 25 == 0) {
        fmt::print(
          "{:<6s}{:^10s}{:^12s}{:^12s}{:^12s}{:^12s}{:^12s}{:^12s}{:^6s}\n",
          "ITER",
          "TIME",
          "∥r∥",
          "d∥r∥",
          "Δ",
          "ρ",
          "∥D dx∥",
          "∥D∥",
          "STEP");
      }
      const auto time = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::high_resolution_clock::now() - t0);
      fmt::print(
        "{:<6}{:>10}{:^12.4e}{:^12.4e}{:^12.4e}{:^12.4e}{:^12.4e}{:^12.4e}{:^5c}\n",
        iter,
        time,
        r_n,
        actu_red,
        Delta,
        rho,
        d.cwiseProduct(dx).stableNorm(),
        d.norm(),
        char(take_step ? 'Y' : ' '));
    }

    // step
    if (r_n == 0 || pred_red <= 0 || take_step) {
      x = xp;
      if (std::abs(actu_red) < opts.ftol && pred_red < opts.ftol && rho <= 2.) {
        status = SolveResult::Status::Ftol;
      } else if (d.cwiseProduct(dx).stableNorm() < opts.ptol * static_cast<double>(dx.size())) {
        status = SolveResult::Status::Ptol;
      }
    }
  }

  return {
    .status = status.value_or(SolveResult::Status::MaxIters),
    .iter   = iter,
    .time   = std::chrono::high_resolution_clock::now() - t0,
  };
}

}  // namespace smooth::calib
