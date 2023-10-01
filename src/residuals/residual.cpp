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

// double Residual::loss(const VariableManager & vm) const
// {
//   const Eigen::VectorXd r = operator()(vm);
//
//   const auto f_applyloss = [this](double z) {
//     if (m_loss) { z = m_loss->operator()(z); }
//     return z;
//   };
//
//   if (m_loss_coefwise) {
//     return 0.5 * r.cwiseAbs2().unaryExpr(f_applyloss).sum();
//   } else {
//     return 0.5 * f_applyloss(r.squaredNorm());
//   }
// }
//
// Eigen::VectorXd Residual::r_comp(const VariableManager & vm) const
// {
//   if (!m_loss) { return operator()(vm); }
//
//   Eigen::VectorXd r = operator()(vm);
//
//   // rtilde = sqrt(rho') / (1 - alpha) * r
//
//   const auto f_multiplier = [this](const double z) -> double {
//     const auto [alpha, sqrt_drho] = m_loss->alpha(z);
//     const double factor           = sqrt_drho / (1. - alpha);
//     return factor;
//   };
//
//   if (m_loss_coefwise) {
//     r.applyOnTheLeft(r.cwiseAbs2().unaryExpr(f_multiplier).asDiagonal());
//   } else {
//     r *= f_multiplier(r.squaredNorm());
//   }
//   return r;
// }
//
// std::vector<Residual::JacobianBlock> Residual::Jblocks_comp(const VariableManager & vm) const
// {
//   if (!m_loss) { return Jblocks(vm); }
//
//   std::vector<JacobianBlock> J = Jblocks(vm);
//   const Eigen::VectorXd r      = operator()(vm);
//
//   // Jtilde = sqrt(rho') * (I - alpha r r' / r^2) J
//
//   const auto f_multiplier = [this](const double z) -> double {
//     const auto [alpha, sqrt_drho] = m_loss->alpha(z);
//     const double factor           = sqrt_drho * (1. - alpha);
//     return factor;
//   };
//
//   if (m_loss_coefwise) {
//     const Eigen::VectorXd factors = r.cwiseAbs2().unaryExpr(f_multiplier);
//     for (auto & block : J) {
//       const auto row0  = block.row0;
//       const auto nrows = block.J.rows();
//       block.J.applyOnTheLeft(factors.segment(row0, nrows).asDiagonal());
//     }
//   } else {
//     const double sq_norm          = r.squaredNorm();
//     const auto [alpha, sqrt_drho] = m_loss->alpha(sq_norm);
//
//     if (sq_norm > 0) {
//       const double alpha_sqnorm = alpha / sq_norm;
//       for (auto & block : J) {
//         const auto row0  = block.row0;
//         const auto nrows = block.J.rows();
//         for (auto col = 0; col < block.J.cols(); ++col) {
//           const double tmp = alpha_sqnorm * r.segment(row0, nrows).transpose() * block.J.col(col);
//           block.J.col(col) -= tmp * r.segment(row0, nrows);
//         }
//       }
//     }
//     for (auto & block : J) { block.J *= sqrt_drho; }
//   }
//   return J;
// }

std::shared_ptr<open3d::geometry::Geometry3D> Residual::get_geometry() const { return nullptr; }

void Residual::update_geometry(const ValueMap & /* ys */) const {}

}  // namespace smooth::calib

EZ_GENERAL_FACTORY_DEFINE(
  true, smooth::calib::Residual, const YAML::Node &, const smooth::calib::Residual::FactoryArg &);
