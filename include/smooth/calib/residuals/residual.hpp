// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include "../data/data_source.hpp"
#include "../losses/loss.hpp"
#include "../sensors/sensor.hpp"
#include "../variable_manager.hpp"

namespace open3d::geometry {
class Geometry3D;  // forward-declaration
}

namespace smooth::calib {

/**
 * @brief A residual is a function
 *  h : X -> R^{n_y},
 * where X is the set of all optimization variables.
 */
class Residual
{
public:
  struct Config
  {
    using DataMap   = std::unordered_map<std::string, Dataset>;
    using SensorMap = std::unordered_map<std::string, std::shared_ptr<Sensor>>;

    virtual ~Config() = default;

    /**
     * @brief Create residuals from data and sensors.
     *
     * @param t0 base time. Residuals for a data sample with time t are created with relative time stamp tau = t - t0.
     * @param data available datasets.
     * @param sensors available sensors.
     *
     * @note Implementations of this function may create additional variables pertaining to the residuals themselves.
     */
    virtual std::vector<std::shared_ptr<Residual>>
    create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const = 0;
  };

  /**
   * @brief Non-zero block of the jacobian of a residual w.r.t. a variable block.
   */
  struct JacobianBlock
  {
    /// @brief Variable x_i.
    const VarBase * var;
    /// @brief Derivative of residual w.r.t. xi: \f$ \mathrm{d}^r r_{x_i} \f$ of size n_y x dof(xi)
    Eigen::MatrixXd J;
    /// @brief Start row of block. Leave as 0 if derivative is w.r.t all elements in the residual.
    Eigen::Index row0 = 0;
  };

  virtual ~Residual();

  /**
   * @brief Number of residuals.
   */
  virtual Eigen::Index n_y() const = 0;

  /**
   * @brief Smallest and largest time that Residual needs kinematics information.
   *
   * Returns {inf, -inf} if kinematics information is not needed.
   */
  virtual std::pair<double, double> t_lim() const;

  /**
   * @brief Report all variables that are required to calculate Residual.
   *
   * It is the responsability of the optimizer to add all of those variables to the VariableManager
   * before calling operator() or Jblocks().
   */
  virtual std::vector<const VarBase *> variables() const;

  /**
   * @brief Residual value r(x).
   *
   * All variables registered in variables() are available in vm.
   */
  virtual Eigen::VectorXd operator()(const VariableManager & vm) const = 0;

  /**
   * @brief Residual Jacobian blocks dr_x.
   *
   * This function should return d (r)_xi for all variables xi that were reported in variables().
   */
  virtual std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const = 0;

  /**
   * @brief Set loss function.
   *
   * @param rho loss function (nullptr corresponds to square loss).
   *
   * rho defines a function \f$ \rho(x) \f$ s.t. the loss is
   * \f[
   *   l(x) = (1/2) \rho \left( r^T(x) r(x) \right)
   * \f]
   */
  void set_loss(std::unique_ptr<Loss> && rho = nullptr);

  /**
   * @brief Set loss scaling.
   *
   * Scales the loss s.t.
   * \f[
   *   l(x) = (1/2) a^2 \rho \left( r^T(x) r(x) / a^2 \right)
   * \f]
   *
   * A larger value of alpha expands the inlier region where the loss is square.
   */
  void set_loss_scaling(const double alpha = 1);

  /**
   * Residual loss value.
   */
  double loss(const VariableManager & vm) const;

  /**
   * @brief Loss-compensated residual value.
   *
   * r_comp(x) = sqrt(drho) / (1 - alpha) * r(x).
   */
  Eigen::VectorXd r_comp(const VariableManager & vm) const;

  /**
   * @brief Loss-compensated Jacobian blocks.
   *
   * J_comp(x) = sqrt(drho) ( I - alpha * rr' / ||r||^2 ) J.
   */
  std::vector<JacobianBlock> Jblocks_comp(const VariableManager & vm) const;

  /**
   * @brief Return geometry.
   *
   * Returns nullptr if residual does not have visualization geometry.
   */
  virtual std::shared_ptr<open3d::geometry::Geometry3D> get_geometry() const;

  /**
   * @brief Update geometry.
   *
   * @param vm variable manager
   */
  virtual void update_geometry(const VariableManager & vm) const;

protected:
  Residual();

private:
  /**
   * @brief Calculate {alpha, sqrt(drho)} associated with effective squared error.
   *
   * The robustified loss is
   * \f[
   *  l(x) = (1/2) \rho \left( r(x)^T r(x) \right).
   * \f]
   *
   * We want to find \f$ \tilde r \f$ and \f$ \tilde J \f$ s.t.
   * \f[
   *   l(x) \approx \left\| \tilde r + \tilde J x \right\|^2,
   * \f]
   * because then we can apply regular least squares methods to the adjusted
   * residual and jacobian \f$ (\tilde r, \tilde J) \f$.
   *
   * It can be shown that
   * \f[
   *   \tilde r = \sqrt{\rho'}{1 - \alpha} r,  \\
   *   \tilde J = \sqrt(\rho') \left( I - \alpha \frac{r'r}{\| r \|^2} \right) J,
   * \f]
   * where \f$ \alpha \f$ solves
   * \f[
   *  \alpha^2 - 2 \alpha - 2 \frac{\rho''}{\rho'} \| r \|^2,
   * \f]
   * satisfies the desired properties.
   *
   * There are two kinds of updates involved:
   *  - \f$ \sqrt{\rho} \f$ is a re-weighting of the residual.
   *  - \f$ -\alpha \frac{r'r}{\|r\|^2} \f$ is a rank-1 Jacobian update.
   */
  std::pair<double, double> loss_alpha(const double x) const;

  std::unique_ptr<Loss> m_loss{};
  double m_loss_scaling{1.};
};

}  // namespace smooth::calib
