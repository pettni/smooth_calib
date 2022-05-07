#pragma once

#include <memory>
#include <span>
#include <unordered_map>

#include "types.hpp"
#include "variable.hpp"

namespace smooth::calib {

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
   * @brief Insert a variable.
   */
  template<typename T>
  void insert(const Var<T> & var, T val)
  {
    m_var_val.insert({&var, val});
  }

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
    return std::get<T>(m_var_val.at(var));
  }

private:
  double m_kin_t0;
  double m_kin_dt;
  std::vector<Var<SE3d>> m_kin_var;
  std::unordered_map<const VarBase *, std::variant<double, VecX, SE3d>> m_var_val;
};

}  // namespace smooth::calib
