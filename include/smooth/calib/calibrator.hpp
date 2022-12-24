// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include <Eigen/Sparse>
#include <smooth/manifolds/variant.hpp>
#include <smooth/manifolds/vector.hpp>

#include "residuals/residual.hpp"
#include "spline_var.hpp"
#include "types.hpp"
#include "variable_manager.hpp"

namespace smooth::calib {

/**
 * @breif Create a single SplineVar and use it for all KinematicResidual's.
 */
std::shared_ptr<SplineVar<SE3d, 3>> create_and_set_trajectory_var(
  const std::vector<std::shared_ptr<Residual>> & residuals,
  double dt                                        = 1.,
  const std::function<SE3d(double)> & motion_prior = identity_motion,
  bool fix_initial_translation                     = false,
  bool fix_initial_orientation                     = false);

/**
 * @brief Calibration of sensors and extra variables.
 */
class Calibrator final
{
public:
  /**
   * @brief Calibrator settings.
   */
  struct Config
  {
    /// @brief Factory returning default-constructed Config.
    static Config Default() { return Config{}; }
  };

  /**
   * @brief Construct calibrator from residuals.
   *
   * @param residuals all residuals to calibrate.
   * @param config settings
   */
  Calibrator(const std::vector<std::shared_ptr<const Residual>> & residuals, const Config & config = Config::Default());

  /**
   * @brief Construct calibrator from residuals (non-const residuals).
   *
   * @param residuals all residuals to calibrate.
   * @param config settings
   */
  Calibrator(const std::vector<std::shared_ptr<Residual>> & residuals, const Config & config = Config::Default());

  /**
   * @brief Destructor.
   */
  ~Calibrator();

  /**
   * @brief Get initial optimization variable initial condition.
   */
  std::vector<RedVarVariant> get_x0() const;

  /**
   * @brief Evaluate calibration residual r(x).
   *
   * @note Non-const because internal variable information is updated.
   *
   * @note The optimization objective is not necessarily 1/2 r'r. For robust
   * loss functions, r(x) and J(x) are re-scaled to align with loss derivatives, so
   * that regular least squares algorithms can be applied for the robustified problem.
   */
  Eigen::VectorXd operator()(const std::vector<RedVarVariant> & x);

  /**
   * @brief Evaluate calibration Jacobian J(x).
   *
   * @note Non-const because internal variable information is updated.
   *
   * @note Not necessarily the Jacobian of the optimization objective. For robust
   * loss functions, r(x) and J(x) are re-scaled to align with loss derivatives, so
   * that regular least squares algorithms can be applied for the robustified problem.
   */
  Eigen::SparseMatrix<double, Eigen::RowMajor> jacobian(const std::vector<RedVarVariant> & x);

  /**
   * @brief Evaluate total loss.
   *
   * Equal to 0.5 r'r unless non-standard losses are defined.
   *
   * @note Non-const because internal variable information is updated.
   */
  double loss(const std::vector<RedVarVariant> & x);

  /**
   * @brief Access variable value.
   */
  VarVariant get_var_value(const VarBase * var, const std::vector<RedVarVariant> & x) const;

  /**
   * @brief Access variable manager.
   */
  const VariableManager & vm() const;

  /**
   * @brief Access variable manager (mutable).
   */
  VariableManager & vm();

private:
  // problem data
  Eigen::Index m_nres;
  std::vector<std::shared_ptr<const Residual>> m_residuals{};

  // variable manager
  VariableManager m_vm;
};

}  // namespace smooth::calib
