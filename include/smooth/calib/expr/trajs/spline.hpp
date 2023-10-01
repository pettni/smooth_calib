// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "../traj.hpp"

namespace smooth::calib {

// Forward declaration
template<LieGroup X, std::size_t K, std::size_t Order>
class SplineExpr;

/**
 * @brief A Lie group Product between Trajectories.
 */
template<LieGroup X, std::size_t K>
class SplineTraj : public Traj<X>, public std::enable_shared_from_this<SplineTraj<X, K>>
{
public:
  /**
   * @brief Create spline trajectory with specified number of knots.
   *
   * @param t0 spline start time
   * @param dt distance between spline knots
   * @param vars spline knots
   */
  static std::shared_ptr<SplineTraj>
  CreateFromExpr(double t0, double dt, const std::vector<std::shared_ptr<const Expr<X>>> & vars);

  /**
   * @brief Create spline trajectory with specified number of knots (rvalue version).
   *
   * @param t0 spline start time
   * @param dt distance between spline knots
   * @param vars spline knots
   */
  static std::shared_ptr<SplineTraj>
  CreateFromExpr(double t0, double dt, std::vector<std::shared_ptr<const Expr<X>>> && vars);

  /**
   * @brief Create spline trajectory with specified number of knots.
   *
   * Creates variables with prior value Identity and stdev [1, ..., 1]
   *
   * @param t0 spline start time
   * @param dt distance between spline knots
   * @param n_knots number of knots to create
   */
  static std::shared_ptr<SplineTraj> CreateFromKnots(double t0, double dt, std::size_t n_knots);

  /**
   * @brief Create spline trajectory with specified time interval.
   *
   * Creates variables with prior value Identity and stdev [1, ..., 1]
   *
   * @param t0 spline start time
   * @param t1 spline end time
   * @param dt distance between spline knots
   */
  static std::shared_ptr<SplineTraj> CreateFromInterval(double t0, double t1, double dt);

  /**
   * @brief Number of knots in spline.
   */
  std::size_t n_knots() const;

  /**
   * @brief Access knots.
   */
  const std::vector<std::shared_ptr<const Expr<X>>> & knots() const;

  /// Overrides
  Eigen::Index dof() const override;
  std::pair<double, double> tlim() const override;
  std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>> t) const override;
  std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>> t) const override;
  std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>> t) const override;
  std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>> t) const override;

private:
  // Hidden constructor so that it can only be constructed via factories.
  SplineTraj(double t0, double dt, std::vector<std::shared_ptr<const Expr<X>>> && vars);

  /// @brief Normalized spline evaluation time
  std::pair<std::size_t, double> get_istar_u(double t) const;

  double m_tmin{}, m_dt{};
  std::vector<std::shared_ptr<const Expr<X>>> m_knots;  // must own the knots
  std::vector<const ExprBase *> m_knots_ptrs;           // ptr for faster evaluation

  friend class SplineExpr<X, K, 0>;
  friend class SplineExpr<X, K, 1>;
  friend class SplineExpr<X, K, 2>;
  friend class SplineExpr<X, K, 3>;
};

}  // namespace smooth::calib

#include "detail/spline_impl.hpp"
