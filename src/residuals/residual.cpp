// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/residual.hpp"

#include "smooth/calib/math/statistics.hpp"
#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

constexpr double inf = std::numeric_limits<double>::infinity();

Residual::Residual() = default;

Residual::~Residual() = default;

std::pair<double, double> Residual::t_lim() const { return {inf, -inf}; }

std::vector<const VarBase *> Residual::variables() const { return {}; }

void Residual::set_loss(std::unique_ptr<Loss> && rho) { m_loss = std::move(rho); }

void Residual::set_loss_scaling(const double alpha) { m_loss_scaling = alpha; }

std::pair<double, double> Residual::loss_alpha(const double x) const
{
  double drho = 1., d2rho = 0.;  // no-loss values

  if (m_loss) { std::tie(drho, d2rho) = m_loss->derivatives(x / fpow<2>(m_loss_scaling)); }
  d2rho /= fpow<2>(m_loss_scaling);

  if (x < 0 || drho <= 0) { throw std::runtime_error("Negative number in loss_alpha"); }

  // if (d2rho < 0) {
  // This follows Ceres, but is stupid since we never apply curvature correction:
  //  - Inlier : d2rho = 0, so alpha = 0
  //  - Outlier: d2rho < 0, and we set alpha = 0
  // return {0., std::sqrt(drho)};
  // }

  static constexpr double k_eps = std::numeric_limits<double>::epsilon();
  const double D                = std::max(k_eps, 1. + 2. * x * d2rho / drho);
  const double alpha            = 1. - sqrt(D);

  return {alpha, std::sqrt(drho)};
}

double Residual::loss(const VariableManager & vm) const
{
  const Eigen::VectorXd r = operator()(vm);
  const double s2         = fpow<2>(m_loss_scaling);
  const double z          = r.squaredNorm() / s2;
  if (m_loss) { return 0.5 * s2 * m_loss->operator()(z); }
  return 0.5 * s2 * z;
}

Eigen::VectorXd Residual::r_comp(const VariableManager & vm) const
{
  const Eigen::VectorXd r       = operator()(vm);
  const double sq_norm          = r.squaredNorm();
  const auto [alpha, sqrt_drho] = loss_alpha(sq_norm);

  // rtilde = sqrt(rho') / (1 - alpha) * r
  const double factor = sqrt_drho / (1. - alpha);
  return factor * r;
}

std::vector<Residual::JacobianBlock> Residual::Jblocks_comp(const VariableManager & vm) const
{
  const Eigen::VectorXd r       = operator()(vm);
  const double sq_norm          = r.squaredNorm();
  const auto [alpha, sqrt_drho] = loss_alpha(sq_norm);

  // Jtilde = sqrt(rho') * (I - alpha r r' / r^2) J
  std::vector<JacobianBlock> J = Jblocks(vm);
  if (sq_norm > 0) {
    const double alpha_sqnorm = alpha / sq_norm;
    for (auto & block : J) {
      const auto row0  = block.row0;
      const auto nrows = block.J.rows();
      for (auto col = 0; col < block.J.cols(); ++col) {
        const double tmp = alpha_sqnorm * r.segment(row0, nrows).transpose() * block.J.col(col);
        block.J.col(col) -= tmp * r.segment(row0, nrows);
      }
    }
  }
  for (auto & block : J) { block.J *= sqrt_drho; }

  return J;
}

std::shared_ptr<open3d::geometry::Geometry3D> Residual::get_geometry() const { return nullptr; }

void Residual::update_geometry(const VariableManager &) const {}

}  // namespace smooth::calib
