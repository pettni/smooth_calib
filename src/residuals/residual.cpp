// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/residual.hpp"

#include <ezconfig/factory.hpp>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/math/statistics.hpp"
#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

Residual::Residual() = default;

std::vector<std::unique_ptr<Residual>> Residual::Create(const YAML::Node & yaml, const FactoryArg & args)
{
  return EZ_GENERAL_FACTORY_INSTANCE(true, Residual, const YAML::Node &, const FactoryArg &)
    .create(yaml.Tag(), yaml, args);
}

void Residual::set_loss_function(std::shared_ptr<Loss> && rho, bool is_coefwise)
{
  m_loss          = std::move(rho);
  m_loss_coefwise = is_coefwise;
}

void Residual::set_loss_function(const std::shared_ptr<Loss> & rho, bool is_coefwise)
{
  m_loss          = rho;
  m_loss_coefwise = is_coefwise;
}

double Residual::loss(const VecXd & r) const
{
  const auto f_applyloss = [this](double z) {
    if (m_loss) { z = m_loss->operator()(z); }
    return z;
  };

  if (m_loss_coefwise) {
    return 0.5 * r.cwiseAbs2().unaryExpr(f_applyloss).sum();
  } else {
    return 0.5 * f_applyloss(r.squaredNorm());
  }
}

void Residual::loss_update(VecXd & r, MaybeRef<ExprDerivative> dr_das) const
{
  if (!m_loss) { return; }

  // multiplier for r
  const auto f_multiplier = [this](const double z) -> double {
    const auto [alpha, sqrt_drho] = m_loss->alpha(z);
    const double factor           = sqrt_drho / (1. - alpha);
    return factor;
  };

  if (m_loss_coefwise) {
    // apply loss to each row

    // update J
    for (auto row = 0u; row < r.size(); ++row) {
      const double r2               = r(row) * r(row);
      const auto [alpha, sqrt_drho] = m_loss->alpha(r2);

      // update J
      for (auto & [_, dr_da] : dr_das.value().get()) {
        if (std::holds_alternative<PartialExprDerivative::DenseData>(dr_da.m_data)) {
          auto & dr_da_dense = std::get<PartialExprDerivative::DenseData>(dr_da.m_data);
          dr_da_dense.row(row) *= sqrt_drho * (1. - alpha);
        } else {
          auto & dr_da_sp = std::get<PartialExprDerivative::SparseData>(dr_da.m_data);
          if (dr_da_sp.rows[row].has_value()) { dr_da_sp.rows[row].value() *= sqrt_drho * (1. - alpha); }
        }
      }

      // update r
      r(row) *= f_multiplier(r2);
    }

    // update r
  } else {
    // apply loss to full jacobian

    const double sq_norm          = r.squaredNorm();
    const auto [alpha, sqrt_drho] = m_loss->alpha(sq_norm);

    // update J
    if (sq_norm > 0) {
      const double alpha_sqnorm = alpha / sq_norm;
      for (auto & [_, dr_da] : dr_das.value().get()) {
        if (!std::holds_alternative<PartialExprDerivative::DenseData>(dr_da.m_data)) {
          throw std::runtime_error("Sparse derivative only supports coefficient-wise loss");
        }
        auto & dr_da_dense = std::get<PartialExprDerivative::DenseData>(dr_da.m_data);
        for (auto col = 0; col < dr_da_dense.cols(); ++col) {
          const double tmp = alpha_sqnorm * r.transpose() * dr_da_dense.col(col);
          dr_da_dense.col(col) -= tmp * r;
        }
        dr_da_dense *= sqrt_drho;
      }
    }

    // update r
    r *= f_multiplier(r.squaredNorm());
  }
}

std::shared_ptr<open3d::geometry::Geometry3D> Residual::get_geometry() const { return nullptr; }

void Residual::update_geometry(const ValueMap & /* ys */) const {}

}  // namespace smooth::calib

EZ_GENERAL_FACTORY_DEFINE(
  true, smooth::calib::Residual, const YAML::Node &, const smooth::calib::Residual::FactoryArg &);
