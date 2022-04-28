#ifndef CALIBRATOR_IMPL_HPP_
#define CALIBRATOR_IMPL_HPP_

#include "smooth/calib/calibrate.hpp"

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

  /// @brief information for all variables
  std::vector<VarInfo> vars;

  /// @brief residual information
  std::unordered_map<const Sample *, ResidualInfo> residuals;

  /// @brief total number of reduced vars of different types
  std::size_t n_rn, n_se3, n_so3;
  /// @brief total number of reduced variable dofs
  Eigen::Index n_var;
  /// @brief total number of residuals dofs
  Eigen::Index m_res;

  /// @brief indices in vars of spline coefficient variables
  std::unordered_map<std::size_t, std::size_t> varidx_spline;
  /// @brief indices in vars of extrinsic time variables
  std::unordered_map<const Sensor *, std::size_t> varidx_extr_t;
  /// @brief indices in vars of extrinsic pose variables
  std::unordered_map<const Sensor *, std::size_t> varidx_extr_p;
  /// @brief indices in vars of intrinsic variables
  std::unordered_map<const Sensor *, std::size_t> varidx_intr;
  /// @brief indices in vars of measurement variables
  std::unordered_map<const Measurement *, std::size_t> varidx_meas;

  /// @brief Update internal data for variable bookkeeping.
  void update_varinfo(const std::vector<Sample> & samples);

  /// @brief Update internal (full) variable values from optimization variable.
  void fill_variables(const Variables & x);
};

}  // namespace smooth::calib

#endif
