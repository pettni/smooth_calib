// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <unordered_map>
#include <vector>

#include "variables/variable.hpp"

namespace smooth::calib {

/**
 * @brief Variable manageement object.
 *
 * Used by Residual objects to get variable values for evaluation.
 *
 * The VariableManager owns kinematic variables, and keeps track of pointers to other variables. It
 * also keeps track of current values for all variables.
 */
class VariableManager
{
public:
  /**
   * @brief Constructor.
   *
   * @param config settings
   */
  VariableManager();

  /**
   * @brief Add variable to manager to make it accessible to residuals.
   *
   * @note Does nothing if variable pointer already inserted.
   */
  void insert(const VarBase * var);

  /**
   * @brief Build variable index.
   *
   * @warn Must be called after inserting all variables, and before calling the methods below.
   */
  void build_index();

  /**
   * @brief Sum of degrees of freedom of variable vector.
   *
   * This function is called from optimizer.
   */
  Eigen::Index n_dofs() const;

  /**
   * @brief Get variable vector with initial (prior) variable values.
   *
   * This function is called from optimizer.
   */
  std::vector<RedVarVariant> get_x0() const;

  /**
   * @brief Get vector index of variable.
   *
   * This function is called from optimizer.
   */
  std::size_t var_idx(const VarBase * var) const;

  /**
   * @brief Get starting dof of variable.
   *
   * This function is called from optimizer.
   */
  Eigen::Index var_beg(const VarBase * var) const;

  /**
   * @brief Get active indices of variable.
   *
   * This function is called from optimizer.
   */
  Eigen::VectorXi var_I(const VarBase * var) const;

  /**
   * @brief Update variable values from variable vector.
   *
   * This function is called from optimizer.
   */
  void update_x(const std::vector<RedVarVariant> & x);

  /**
   * @brief Return true if variable is managed.
   */
  bool has_variable(const VarBase * var) const;

  /**
   * @brief Get value of optimization variable.
   *
   * This function is called from Residuals.
   */
  const VarVariant & get_val_variant(const VarBase * var) const;

  /**
   * @brief Get value of optimization variable (mutable).
   *
   * This function is called from Residuals.
   */
  VarVariant & get_val_variant(const VarBase * var);

  /**
   * @brief Get value of optimization variable (non-mutable).
   *
   * This function is called from Residuals.
   */
  template<typename T>
  const T & get_val(const VarBase * var) const
  {
    return std::get<T>(m_varvalues.at(var));
  }

  /**
   * @brief Get value of optimization variable (mutable).
   *
   * This function is called from Residuals.
   */
  template<typename T>
  T & get_val(const VarBase * var)
  {
    return std::get<T>(m_varvalues.at(var));
  }

  /**
   * @brief Access internal variable value map.
   */
  const std::unordered_map<const VarBase *, VarVariant> & get_var_values() const;

private:
  struct VarInfo
  {
    /// @brief Active dof's
    Eigen::VectorXi I{};
    /// @brief Start dof index
    Eigen::Index beg{};
    /// @brief Index in variable vector
    std::size_t x_pos{};
  };

  // variable index properties
  bool m_updated_index{false};
  std::size_t m_nvars{};
  Eigen::Index m_ndofs{};
  std::unordered_map<const VarBase *, VarInfo> m_varindex{};

  std::unordered_map<const VarBase *, VarVariant> m_varvalues{};
};

}  // namespace smooth::calib
