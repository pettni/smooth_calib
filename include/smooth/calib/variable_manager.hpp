// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <optional>
#include <unordered_map>
#include <vector>

#include "definitions.hpp"
#include "types.hpp"
#include "variable.hpp"

namespace smooth::calib {

inline constexpr auto identity_motion = [](double) -> SE3d { return SE3d::Identity(); };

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
  struct Config
  {
    /// @brief Spacing between spline knots.
    double kin_dt{1};
    /// @brief Fix first spline knot translation to origin.
    bool fix_initial_translation{false};
    /// @brief Fix first spline knot orientation to Identity.
    bool fix_initial_orientation{false};

    /// @brief Factory returning default-constructed Config.
    static Config Default() { return Config{}; }
  };

  using MaybeTangent   = std::optional<Eigen::Ref<Tangent<SE3d>>>;
  using SplineDer      = Eigen::Matrix<double, 6, 6 * (kSplDeg + 1)>;
  using MaybeSplineDer = std::optional<Eigen::Ref<SplineDer>>;

  /**
   * @brief Constructor.
   *
   * @param config settings
   */
  VariableManager(const Config & config = Config::Default());

  /**
   * @brief Create spline variables.
   *
   * @param t0, t1 motion time interval
   * @param motion_prior function (R -> SE(3)) defining initial guess for motion
   */
  void create_spline_vars(double t0, double t1, const std::function<SE3d(double)> & motion_prior = identity_motion);

  /**
   * @brief Set spline variables from knots. Primarily for testing.
   *
   * @param knots spline knot points.
   * @param t0 time point for first knot.
   *
   * The time delta between knots is given by Config::kin_dt.
   */
  void set_spline_vars(const std::vector<SE3d> & knots, const double t0);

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
   * @brief Minimal spline time.
   */
  double t_min() const;

  /**
   * @brief Maximal spline time.
   */
  double t_max() const;

  /**
   * @brief Evaluate kinematics at time instant.
   *
   * This function is called from Residuals.
   *
   * @param[in] t_B time on global (robot) clock.
   * @param[out] v_B body velocity.
   * @param[out] a_B body acceleration.
   * @param[out] j_B body jerk.
   *
   * @return {P_WB, xs_var} world body pose and pointers to variables that define the spline at t_B.
   */
  std::pair<SE3d, std::vector<const VarBase *>>
  P_WB(double t_B, MaybeTangent v_B = {}, MaybeTangent a_B = {}, MaybeTangent j_B = {}) const;

  /**
   * @brief Evaluate derivative of kinematics w.r.t. variables at time instant.
   *
   * This function is called from Residuals.
   *
   * @param[in] t_B time on global (robot) clock.
   * @param[out] dv_B_dxs derivative of body velocity w.r.t. xs.
   * @param[out] da_B_dxs derivative of body acceleration w.r.t. xs.
   *
   * @return {dP_WB_dxs, xs_var} derivative of world body pose and pointers to variables that define
   * the spline at t_B.
   */
  std::pair<SplineDer, std::vector<const VarBase *>>
  dP_WB_dxs(double t_B, MaybeSplineDer dv_B_dxs = {}, MaybeSplineDer da_B_dxs = {}) const;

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
    return std::get<T>(m_varindex.at(var).value);
  }

  /**
   * @brief Get value of optimization variable (mutable).
   *
   * This function is called from Residuals.
   */
  template<typename T>
  T & get_val(const VarBase * var)
  {
    return std::get<T>(m_varindex.at(var).value);
  }

  /**
   * @brief Number of knots.
   */
  std::size_t n_knots() const;

  /**
   * @brief Get knot by knot index.
   */
  const SE3d & knot(std::size_t i) const;

  /**
   * @brief Get knot by knot index (mutable).
   */
  SE3d & knot(std::size_t i);

private:
  struct VarInfo
  {
    /// @brief Current value
    VarVariant value;
    /// @brief Active dof's
    Eigen::VectorXi I{};
    /// @brief Start dof index
    Eigen::Index beg{};
    /// @brief Index in variable vector
    std::size_t x_pos{};
  };

  // Range of spline coefficients that define spline value at time t_B.
  std::tuple<double, std::vector<const VarBase *>> get_kin(double t_B) const;

  Config m_config;

  std::vector<Var<SE3d>> m_kin_vars;
  double m_kin_t0;

  // variable index properties
  bool m_updated_index{false};
  std::size_t m_nvars{};
  Eigen::Index m_ndofs{};
  std::unordered_map<const VarBase *, VarInfo> m_varindex{};
};

}  // namespace smooth::calib
