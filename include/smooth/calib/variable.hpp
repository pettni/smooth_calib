#pragma once

#include <smooth/se3.hpp>

#include <variant>

namespace smooth::calib {

/**
 * @brief Variable base class to use VarBase * as unique Var identifier.
 */
class VarBase
{
protected:
  VarBase();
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

  const Eigen::VectorXd & prior_std() const { return m_prior_std; }
  Eigen::VectorXd & prior_std() { return m_prior_std; }

private:
  T m_prior_val;
  Eigen::VectorXd m_prior_std;
};

}  // namespace smooth::calib
