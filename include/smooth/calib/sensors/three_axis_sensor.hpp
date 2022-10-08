// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"

namespace smooth::calib {

/**
 * @brief Sensor that measures a quantity along three axis with a noise model for bias, scaling, and
 * cross-sensitivity.
 *
 * This is a base class that is not intended for direct usage.
 */
class ThreeAxisSensor : public Sensor
{
public:
  struct IntrinsicsVariableConfig : public VarBase::Config
  {
    /// @brief Bias variable.
    RnVariableConfig<3> bias{};
    /// @brief Scaling variable.
    RnVariableConfig<3> scaling{};
    /// @brief Cross sensitivity variable.
    RnVariableConfig<6> cross_sensitivity{};

    std::shared_ptr<VarBase> create_variable() const override;
  };

  /**
   * @brief Bias part of intrinsic calibration (mutable).
   */
  static auto Bias(MaybeConstRn auto & intr) -> MaybeConstRnRef<decltype(intr), 3>
  {
    return intr.template segment<3>(0);
  }

  /**
   * @brief Scaling part of intrinsic calibration (mutable).
   */
  static auto Scaling(MaybeConstRn auto & intr) -> MaybeConstRnRef<decltype(intr), 3>
  {
    return intr.template segment<3>(3);
  }

  /**
   * @brief Cross-sensitivity part of intrinsic calibration (mutable).
   */
  static auto CrossSensitivity(MaybeConstRn auto & intr) -> MaybeConstRnRef<decltype(intr), 6>
  {
    return intr.template segment<6>(6);
  }

  /**
   * @brief Cross-sensitivity matrix from intrinsic calibration.
   */
  template<typename T>
  static Eigen::Matrix3<T> CrossSensitivityMatrix(const Eigen::VectorX<T> & intr)
  {
    const auto cs = CrossSensitivity(intr);
    return Eigen::Matrix3<T>{
      {T(1.), cs(0), cs(1)},
      {cs(2), T(1.), cs(3)},
      {cs(4), cs(5), T(1.)},
    };
  }

  /**
   * @brief Access intrinsic prior value bias part.
   */
  Eigen::Ref<Eigen::Vector3d> bias_prior_val();

  /**
   * @brief Access scaling prior value scaling part.
   */
  Eigen::Ref<Eigen::Vector3d> scaling_prior_val();

  /**
   * @brief Access scaling prior value cross sensitivity part.
   */
  Eigen::Ref<Eigen::Vector<double, 6>> cross_sensitivity_prior_val();

  /**
   * @brief Access intrinsic prior std bias part.
   */
  Eigen::Ref<Eigen::Vector3d> bias_prior_std();

  /**
   * @brief Access scaling prior std scaling part.
   */
  Eigen::Ref<Eigen::Vector3d> scaling_prior_std();

  /**
   * @brief Access scaling prior std cross sensitivity part.
   */
  Eigen::Ref<Eigen::Vector<double, 6>> cross_sensitivity_prior_std();

protected:
  /// @brief Constructor.
  ThreeAxisSensor(std::string name);
};

}  // namespace smooth::calib
