#ifndef CALIBRATOR_IMPL_HPP_
#define CALIBRATOR_IMPL_HPP_

#include "smooth/calib/calibrate.hpp"
#include "smooth/polynomial/basis.hpp"

#include "types.hpp"

#include <unordered_map>

namespace smooth::calib {

struct Calibrator::Impl
{
  struct VarInfo
  {
    /// @brief Value of full variable
    FullVariant val{};
    /// @brief Active dof's
    Eigen::VectorXi I{};
    /// @brief Start index in jacobian vector
    Eigen::Index beg{0};
    /// @brief Position in appropriate Manifoldvector x
    std::size_t x_pos;
    /// @brief Reduced variable type
    enum class PTypes { Rn, SO3, SE3 } x_type;
    /// @brief Degrees of freedom of reduced variable
    inline Eigen::Index dof() const { return I.size(); }
  };

  struct ResidualInfo
  {
    Eigen::Index beg{0};
    Eigen::Index dof{0};
  };

  struct OtherData
  {
    Tangent<SE3d> v_B;
    Tangent<SE3d> a_B;
    TangentMap<SE3d> Ad_SB;
    Eigen::MatrixXd dP_WB_dcoef;
    Eigen::MatrixXd dv_B_dcoef;
    Eigen::MatrixXd da_B_dcoef;
  };

  /// @brief information for all variables
  std::vector<VarInfo> m_vars;

  /// @brief residual information
  std::unordered_map<const Sample *, ResidualInfo> m_residuals;

  /// @brief spline start and end times
  double m_spline_tmin, m_spline_tmax;

  /// @brief total number of reduced vars of different types
  std::size_t m_n_rn, m_n_se3, m_n_so3;
  /// @brief total number of reduced variable dofs
  Eigen::Index m_n_var;
  /// @brief total number of residuals dofs
  Eigen::Index m_m_res;

  /// @brief indices in vars of spline coefficient variables
  std::unordered_map<std::size_t, std::size_t> m_varidx_spline;
  /// @brief indices in vars of extrinsic time variables
  std::unordered_map<const Sensor *, std::size_t> m_varidx_extr_t;
  /// @brief indices in vars of extrinsic pose variables
  std::unordered_map<const Sensor *, std::size_t> m_varidx_extr_p;
  /// @brief indices in vars of intrinsic variables
  std::unordered_map<const Sensor *, std::size_t> m_varidx_intr;
  /// @brief indices in vars of measurement variables
  std::unordered_map<const Measurement *, std::size_t> m_varidx_meas;

  /// @brief Update internal data for variable bookkeeping.
  void update_varinfo(const std::vector<Sample> & samples);

  /// @brief Update internal (full) variable values from optimization variable.
  void fill_variables(const Variables & x);

  /// @brief Get evaluation data for a sample.
  std::pair<EvalData, OtherData> get_data(const Sample & sample, bool calc_other = false);
};

}  // namespace smooth::calib

#endif
