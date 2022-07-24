// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <variant>

#include <smooth/se3.hpp>

#include "types.hpp"

namespace smooth::calib {

/**
 * @brief Variable base class to use VarBase * as unique Var identifier.
 */
class VarBase
{
public:
  /// @brief Destructor
  virtual ~VarBase() = default;

  /// @brief Variable degrees of freedom.
  virtual Eigen::Index dof() const = 0;

  /// @brief Get variable prior value.
  virtual VarVariant prior_val_variant() const = 0;

  /// @brief Get variable prior standard deviation.
  virtual const Eigen::VectorXd & prior_std() const = 0;

  /// @brief Get variable prior standard deviation (mutable).
  virtual Eigen::VectorXd & prior_std() = 0;

protected:
  VarBase() = default;
};

/**
 * @brief Variable type.
 */
template<LieGroup X>
class Var : public VarBase
{
public:
  /**
   * @brief Constructor.
   *
   * @param prior_val variable prior value.
   * @param prior_std variable prior standard deviation.
   *
   * A negative standard deviation entry means that the corresponding degree of freedom will not be
   * optimized.
   */
  Var(const X & prior_val, const Eigen::VectorXd & prior_std)
      : m_prior_val(prior_val), m_prior_std(prior_std)
  {
    if (::smooth::dof(m_prior_val) != ::smooth::dof(prior_std)) {
      throw std::runtime_error("Invalid variable dimension: dof(val) != dof(std)");
    }
  }

  /**
   * @brief Get variable prior value.
   */
  const X & prior_val() const { return m_prior_val; }

  /**
   * @brief Get variable prior value (mutable).
   */
  X & prior_val() { return m_prior_val; }

  Eigen::Index dof() const override { return ::smooth::dof(m_prior_val); }
  VarVariant prior_val_variant() const override { return m_prior_val; }
  const Eigen::VectorXd & prior_std() const override { return m_prior_std; }
  Eigen::VectorXd & prior_std() override { return m_prior_std; }

private:
  X m_prior_val;
  Eigen::VectorXd m_prior_std;
};

}  // namespace smooth::calib
