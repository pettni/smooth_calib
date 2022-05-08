#pragma once

#include <smooth/se3.hpp>

#include <variant>

#include "types.hpp"

namespace smooth::calib {

using VarVariant = std::variant<std::monostate, double, VecX, SE3d>;

/**
 * @brief Variable base class to use VarBase * as unique Var identifier.
 */
class VarBase
{
public:
  virtual ~VarBase() = default;

  virtual Eigen::Index dof() const = 0;

  template<typename T>
  T prior_val_t() const
  {
    return std::get<T>(this->prior_val_variant());
  }

  virtual VarVariant prior_val_variant() const = 0;

  virtual Eigen::VectorXd & prior_std()             = 0;
  virtual const Eigen::VectorXd & prior_std() const = 0;

protected:
  VarBase() = default;
};

/**
 * @brief Variables
 */
template<typename T>
class Var : public VarBase
{
public:
  Var(const T & prior_val, const Eigen::VectorXd & prior_std)
      : m_prior_val(prior_val), m_prior_std(prior_std)
  {}

  const T & prior_val() const { return m_prior_val; }
  T & prior_val() { return m_prior_val; }

  Eigen::VectorXd & prior_std() override { return m_prior_std; }
  const Eigen::VectorXd & prior_std() const override { return m_prior_std; }

  Eigen::Index dof() const override { return ::smooth::dof(m_prior_val); }

  VarVariant prior_val_variant() const override { return m_prior_val; }

private:
  T m_prior_val;
  Eigen::VectorXd m_prior_std;
};

}  // namespace smooth::calib
