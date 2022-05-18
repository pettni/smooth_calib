// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/residual.hpp"

namespace smooth::calib {

constexpr double inf = std::numeric_limits<double>::infinity();

Residual::Residual() = default;

Residual::~Residual() = default;

std::pair<double, double> Residual::t_lim() const { return {inf, -inf}; }

std::vector<const VarBase *> Residual::variables() const { return {}; }

/**
 * @brief alpha value for compensated robust NLS
 *
 * @note Input arguments must be strictly positive
 * @note Output is strictly negative
 *
 * ~Stolen~ borrowed from
 * https://github.com/ceres-solver/ceres-solver/blob/master/internal/ceres/corrector.cc
 */
inline const auto f_alpha = [](double sq_norm, double drho, double d2rho) -> double {
  if (sq_norm <= 0 || drho <= 0 || d2rho <= 0) {
    throw std::runtime_error("Negative number in f_alpha");
  }
  const double D     = 1. + 2. * sq_norm * d2rho / drho;  // > 1
  const double alpha = 1. - sqrt(D);                      // < 0
  return alpha;
};

Eigen::VectorXd Residual::loss_robust(const VariableManager & vm) const
{
  const Eigen::VectorXd r = this->operator()(vm);

  const double sq_norm = r.squaredNorm();

  const double drho  = 1;
  const double d2rho = std::max(0, 0);

  if (sq_norm == 0 || d2rho <= 0) {
    // r_new = sqrt(rho') r
    return sqrt(drho) * r;
  } else {
    // r_new = sqrt(rho') / (1 - alpha) * r
    const double alpha  = f_alpha(sq_norm, drho, d2rho);
    const double factor = sqrt(drho) / (1. - alpha);
    return factor * r;
  }
}

std::vector<Residual::JacobianBlock> Residual::Jblocks_robust(const VariableManager & vm) const
{
  const Eigen::VectorXd r      = operator()(vm);
  std::vector<JacobianBlock> J = Jblocks(vm);
  const double sq_norm         = r.squaredNorm();

  const double drho  = 0;
  const double d2rho = 0;

  const double sqrt_drho = sqrt(drho);

  if (sq_norm == 0 || d2rho <= 0) {
    // J' = sqrt(rho') * J
    for (auto & block : J) { block.J *= sqrt_drho; }
  } else {
    // J' = sqrt(rho') * (I - alpha r r' / r^2) J
    const double alpha        = f_alpha(sq_norm, drho, d2rho);
    const double alpha_sqnorm = alpha / sq_norm;
    for (auto & block : J) {
      for (auto col = 0; col < block.J.cols(); ++col) {
        const double tmp = alpha_sqnorm * r.transpose() * block.J.col(col);
        block.J.col(col) -= tmp * r;
      }
      block.J *= sqrt_drho;
    }
  }

  return J;
}

}  // namespace smooth::calib
