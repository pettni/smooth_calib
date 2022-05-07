#pragma once

#include <Eigen/Core>
#include <smooth/se3.hpp>
#include <smooth/so3.hpp>

#include <memory>
#include <span>
#include <variant>

namespace smooth::calib {

/**
 * @brief Variable information
 */
template<typename T>
struct VarPrior
{
  /// @brief Variable prior value.
  T prior_val;
  /// @brief Variable prior standard deviation.
  Tangent<T> prior_std;
};

using SE3VarPrior = VarPrior<SO3d>;
using SO3VarPrior = VarPrior<SO3d>;
using RnVarPrior  = VarPrior<Eigen::VectorXd>;

using VarPriorVariant = std::variant<std::monostate, SE3VarPrior, SO3VarPrior, RnVarPrior>;

/**
 * @brief Variable information
 */
template<typename T>
struct Var
{
  /// @brief Variable idx
  std::size_t id;
  /// @brief Variable prior information
  VarPrior<T> prior;
};

using SE3Var = Var<SO3d>;
using SO3Var = Var<SO3d>;
using RnVar  = Var<Eigen::VectorXd>;

using VarVariant = std::variant<std::monostate, SE3Var, SO3Var, RnVar>;

class Residual;
class ResidualGroup;
class Sensor;

class VariableManager
{
public:
  /**
   * @brief Range of spline coefficients that define spline value at time t.
   */
  std::span<SE3Var> get_spline_vars(double t) const;

  /**
   * @brief Get sensor extrinsics.
   */
  const SE3Var & get_sensor_extr_pose_var(const Sensor * sens) const;

  /**
   * @brief Get sensor extrinsics.
   */
  const RnVar & get_sensor_extr_time_var(const Sensor * sens) const;

  /**
   * @brief Get sensor intrinsics.
   */
  const RnVar & get_sensor_intr_var(const Sensor * sens) const;

  /**
   * @brief Get residual extra vars for specific residual.
   */
  const VarVariant & get_group_var(const ResidualGroup * resg) const;

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
