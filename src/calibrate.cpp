// smooth_calib: Sensor Calibration for Mobile Robots
// https://github.com/pettni/smooth
//
// Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//
// Copyright (c) 2021 Petter Nilsson
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "smooth/calib/calibrate.hpp"

#include <Eigen/Sparse>
#include <smooth/spline/cumulative_spline.hpp>

#include "calibrator_impl.hpp"
#include "types.hpp"
#include "utils.hpp"

namespace smooth::calib {

Calibrator::Calibrator() : m_pimpl(std::make_unique<Impl>()) {}

Calibrator::Calibrator(const std::vector<Sample> & samples)
    : m_samples(samples), m_pimpl(std::make_unique<Impl>())
{}

Calibrator::~Calibrator() = default;

void Calibrator::add_sample(const Sample & sample) { m_samples.push_back(sample); }

Calibrator::Variables Calibrator::get_x0()
{
  m_pimpl->update_varinfo(m_samples);

  ManifoldVector<SE3d> var_se3(m_pimpl->n_se3);
  ManifoldVector<SO3d> var_so3(m_pimpl->n_so3);
  ManifoldVector<VecXd> var_rn(m_pimpl->n_rn);

  for (auto & var : m_pimpl->vars) {
    const auto var_red = full_to_red(var.val, var.I);
    std::visit(
      overloaded{
        [&](const VecXd & x) { var_rn[var.x_pos] = x; },
        [&](const SO3d & x) { var_so3[var.x_pos] = x; },
        [&](const SE3d & x) { var_se3[var.x_pos] = x; },
        [](std::monostate) { throw std::runtime_error("Invalid variant"); },
      },
      var_red);
  }

  return std::make_tuple(var_rn, var_so3, var_se3);
}

VecXd Calibrator::operator()(const Variables & x) const
{
  m_pimpl->fill_variables(x);

  VecXd r(m_pimpl->m_res);

  for (const auto & sample : m_samples) {
    const Eigen::Index sample_row0 = m_pimpl->residuals[&sample].beg;
    const Eigen::Index sample_dof  = m_pimpl->residuals[&sample].dof;

    const auto & measurement = sample.measurement;
    const auto & sens_ptr    = sample.sensor.get();
    const auto & meas_ptr    = measurement.get();

    const SE3d var_P_BS = std::get<SE3d>(m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].val);
    const double var_t_BS =
      std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_extr_t[sens_ptr]].val).x();

    const auto Ad_SB                  = var_P_BS.inverse().Ad();
    [[maybe_unused]] const double t_B = var_t_BS + sample.t_S;

    // TODO: evaluate spline at t_B
    const SE3d P_WB         = SE3d::Identity();
    const Tangent<SE3d> v_B = Tangent<SE3d>::Zero();
    const Tangent<SE3d> a_B = Tangent<SE3d>::Zero();

    const EvalData data{
      .kin =
        {
          .t_S  = sample.t_S,
          .P_WS = P_WB * var_P_BS,
          .v_S  = Ad_SB * v_B,
          .a_S  = Ad_SB * a_B,
        },
      .intr = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_intr[sens_ptr]].val),
      .meas = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_meas[meas_ptr]].val),
    };

    r.segment(sample_row0, sample_dof) = sample.sqrt_inv * (measurement->h(data) - sample.y);
  }

  return r;
}

Eigen::SparseMatrix<double, Eigen::RowMajor> Calibrator::J(const Variables & x) const
{
  m_pimpl->fill_variables(x);

  // rowmajor to preserve zero count
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(m_pimpl->m_res, m_pimpl->n_var);

  for (const auto & sample : m_samples) {
    [[maybe_unused]] const Eigen::Index sample_row0 = m_pimpl->residuals[&sample].beg;
    const Eigen::Index sample_dof                   = m_pimpl->residuals[&sample].dof;

    const auto & measurement = sample.measurement;
    const auto & sens_ptr    = sample.sensor.get();
    const auto & meas_ptr    = measurement.get();

    const SE3d var_P_BS = std::get<SE3d>(m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].val);
    const double var_t_BS =
      std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_extr_t[sens_ptr]].val).x();

    const auto Ad_SB                  = var_P_BS.inverse().Ad();
    [[maybe_unused]] const double t_B = var_t_BS + sample.t_S;

    // TODO: figure spline indices from t_B
    // TODO: grab correct spline variables
    // TODO: evaluate spline at t_B

    const SE3d P_WB         = SE3d::Identity();
    const Tangent<SE3d> v_B = Tangent<SE3d>::Zero();
    const Tangent<SE3d> a_B = Tangent<SE3d>::Zero();

    const EvalData data{
      .kin =
        {
          .t_S  = sample.t_S,
          .P_WS = P_WB * var_P_BS,
          .v_S  = Ad_SB * v_B,
          .a_S  = Ad_SB * a_B,
        },
      .intr = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_intr[sens_ptr]].val),
      .meas = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_meas[meas_ptr]].val),
    };

    // DERIVATIVES

    // evaluate measurement derivatives
    const std::optional<Eigen::MatrixXd> dh_dP_WS   = measurement->dh_dPS(data);
    const std::optional<Eigen::MatrixXd> dh_dv_S    = measurement->dh_dvS(data);
    const std::optional<Eigen::MatrixXd> dh_da_S    = measurement->dh_daS(data);
    const std::optional<Eigen::MatrixXd> dh_d_intr  = measurement->dh_dintr(data);
    const std::optional<Eigen::MatrixXd> dh_d_local = measurement->dh_dmeas(data);

    std::optional<Eigen::MatrixXd> dh_dP_BS{};
    std::optional<Eigen::MatrixXd> dh_dP_WB{};
    std::optional<Eigen::MatrixXd> dh_dv_B{};
    std::optional<Eigen::MatrixXd> dh_da_B{};

    if (dh_dP_WS.has_value()) {
      // P_WS = P_WB * P_BS
      // <==> dh_dP_BS = dh_dP_WS,
      //      dh_dP_WB = dh_dP_WS * Ad_SB
      dh_dP_BS = dh_dP_BS.value_or(Eigen::MatrixXd::Zero(sample_dof, 6)) + dh_dP_WS.value();
      dh_dP_WB = dh_dP_WS.value() * Ad_SB;
    }

    if (dh_dv_S.has_value()) {
      // v_S = Ad_SB * v_B
      // d (Ad_X b)_X = -ad_(Ad_X b) * Ad_X
      dh_dP_BS = dh_dP_BS.value_or(Eigen::MatrixXd::Zero(sample_dof, 6))
               + dh_dv_S.value() * (-ad<SE3d>(Ad_SB * v_B) * Ad_SB) * (-var_P_BS.Ad());
      dh_dv_B = dh_dv_S.value() * Ad_SB;
    }

    if (dh_da_S.has_value()) {
      // a_S = Ad_SB * a_B
      dh_dP_BS = dh_dP_BS.value_or(Eigen::MatrixXd::Zero(sample_dof, 6))
               + dh_da_S.value() * (-ad<SE3d>(Ad_SB * a_B) * Ad_SB) * (-var_P_BS.Ad());
      dh_da_B = dh_da_S.value() * Ad_SB;
    }

    /// ADD KINEMATICS DERIVATIVES

    if (dh_dP_WB.has_value()) {
      [[maybe_unused]] Eigen::Index col0 = m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].beg;
      // dh_dP_WB is a function of t_BS and the coefficients

      // TODO get derivative w.r.t. t_BS and coefficients and add sqrt_inv * block
    }

    if (dh_dv_B.has_value()) {
      // dh_dv_B is a function of t_BS and the coefficients

      // TODO get derivative w.r.t. t_BS and coefficients and add sqrt_inv * block
    }

    if (dh_da_B.has_value()) {
      // dh_da_B is a function of t_BS and the coefficients

      // TODO get derivative w.r.t. t_BS and coefficients and add sqrt_inv * block
    }

    /// ADD EXSTRINSIC DERIVATIVES

    if (dh_dP_BS.has_value()) {
      [[maybe_unused]] Eigen::Index col0 = m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].beg;

      // TODO need something to only add active rows...

      // TODO block_add(J, row0, col0, dh_dP_BS.value())
    }

    /// ADD INTRINSIC DERIVATIVES

    if (dh_d_intr.has_value()) {
      [[maybe_unused]] Eigen::Index col0 = m_pimpl->vars[m_pimpl->varidx_intr[sens_ptr]].beg;

      // TODO need something to only add active rows...

      // add_block(J, row0, col0, sqrt_inv * dh_d_intr.value());
    }

    if (dh_d_local.has_value()) {
      [[maybe_unused]] Eigen::Index col0 = m_pimpl->vars[m_pimpl->varidx_meas[meas_ptr]].beg;

      // TODO need something to only add active rows...

      // add_block(J, row0, col0, sqrt_inv * dh_d_local.value());
    }
  }

  return J;
}

}  // namespace smooth::calib
