// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <span>
#include <unordered_map>

#include "types.hpp"
#include "variable.hpp"

namespace smooth::calib {

/**
 * @brief Variable manageement object.
 *
 * Used by Residual objects to get variable values for evaluateion.
 */
class VariableManager
{
public:
  /**
   * @brief Constructor.
   */
  VariableManager(double kin_dt);

  /**
   * @brief Update t bounds.
   */
  void update_tlim(double t0, double t1);

  /**
   * @brief Insert variable into manager.
   */
  void insert(const VarBase * var) { m_var_val.insert({var, var->prior_val_variant()}); }

  /**
   * @brief Range of spline coefficients that define spline value at time t_B.
   */
  std::tuple<double, std::vector<const VarBase *>> get_kin(double t_B) const;

  /**
   * @brief Get value of optimization variable.
   */
  template<typename T>
  const T & get_val(const VarBase * var) const
  {
    check(var);
    return std::get<T>(m_var_val.at(var));
  }

  /**
   * @brief Get value of optimization variable (mutable).
   */
  template<typename T>
  T & get_val(const VarBase * var)
  {
    check(var);
    return std::get<T>(m_var_val.at(var));
  }

  /**
   * @brief Get value of optimization variable.
   */
  const VarVariant & get_val_variant(const VarBase * var) const
  {
    check(var);
    return m_var_val.at(var);
  }

  /**
   * @brief Get value of optimization variable (mutable).
   */
  VarVariant & get_val_variant(const VarBase * var)
  {
    check(var);
    return m_var_val.at(var);
  }

  /**
   * @brief Access kinematics variables.
   */
  const std::vector<Var<SE3d>> & kin_vars() const { return m_kin_vars; }

  /**
   * @brief Access spline charracteristics.
   */
  std::pair<double, double> t0_and_dt() const { return {m_kin_t0, m_kin_dt}; }

private:
  void check(const VarBase * var) const
  {
    if (!m_var_val.contains(var)) {
      std::stringstream ss;
      ss << "Variable " << var << " not in manager";
      throw std::runtime_error(ss.str());
    }
  }

  double m_kin_t0;
  double m_kin_dt;
  std::vector<Var<SE3d>> m_kin_vars;
  std::unordered_map<const VarBase *, VarVariant> m_var_val;
};

}  // namespace smooth::calib
