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

#include <exception>
#include <iostream>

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

  ManifoldVector<SE3d> var_se3(m_pimpl->m_n_se3);
  ManifoldVector<SO3d> var_so3(m_pimpl->m_n_so3);
  ManifoldVector<VecXd> var_rn(m_pimpl->m_n_rn);

  for (auto & var : m_pimpl->m_vars) {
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

  VecXd r = VecXd::Zero(m_pimpl->m_m_res);

  for (const auto & sample : m_samples) {
    const auto sample_row0    = m_pimpl->m_residuals[&sample].beg;
    const auto sample_dof     = m_pimpl->m_residuals[&sample].dof;
    const auto & meas         = sample.measurement;
    const auto [data, unused] = m_pimpl->get_data(sample);
    const auto yhat           = meas->h(data);
    r.segment(sample_row0, sample_dof) = sample.sqrt_inv * (yhat - sample.y);
  }

  return r;
}

Eigen::SparseMatrix<double, Eigen::RowMajor> Calibrator::J(const Variables & x) const
{
  m_pimpl->fill_variables(x);

  // rowmajor to preserve zero count
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(m_pimpl->m_m_res, m_pimpl->m_n_var);

  for (const auto & sample : m_samples) {
    const Eigen::Index sample_row0 = m_pimpl->m_residuals[&sample].beg;
    const Eigen::Index sample_dof  = m_pimpl->m_residuals[&sample].dof;
    const auto & meas              = sample.measurement;
    const auto & sens_ptr          = sample.sensor.get();
    const auto & meas_ptr          = meas.get();

    const auto [data, extra] = m_pimpl->get_data(sample);

    // DERIVATIVES

    // evaluate measurement derivatives
    const std::optional<MatXd> dh_dP_WS = meas->dh_dPS(data);
    const std::optional<MatXd> dh_dv_S  = meas->dh_dvS(data);
    const std::optional<MatXd> dh_da_S  = meas->dh_daS(data);
    const std::optional<MatXd> dh_dintr = meas->dh_dintr(data);
    const std::optional<MatXd> dh_dmeas = meas->dh_dmeas(data);

    std::optional<MatXd> dh_dP_BS{};
    std::optional<MatXd> dh_dP_WB{};
    std::optional<MatXd> dh_dv_B{};
    std::optional<MatXd> dh_da_B{};

    if (dh_dP_WS.has_value()) {
      // P_WS = P_WB * P_BS
      // <==> dh_dP_BS = dh_dP_WS,
      //      dh_dP_WB = dh_dP_WS * Ad_SB
      dh_dP_BS = dh_dP_BS.value_or(MatXd::Zero(sample_dof, 6)) + *dh_dP_WS;
      dh_dP_WB = *dh_dP_WS * extra.Ad_SB;
    }

    if (dh_dv_S.has_value()) {
      // v_S = Ad_SB * v_B
      // d (Ad_X b)_X = -ad_(Ad_X b) * Ad_X,
      // ==> d (Ad_{P_SB} v_B)_{P_SB} = -ad_{Ad_{P_SB} v_B} Ad_{P_SB} = -ad_{v_S} Ad_{P_SB}
      // ==> d (Ad_{P_SB} v_B)_{P_BS} = -ad_{v_S} Ad_{P_SB} * (-Ad_{P_BS}) = ad_{v_S}      [inverse]
      dh_dP_BS = dh_dP_BS.value_or(MatXd::Zero(sample_dof, 6)) + *dh_dv_S * ad<SE3d>(data.kin.v_S);
      dh_dv_B  = *dh_dv_S * extra.Ad_SB;
    }

    if (dh_da_S.has_value()) {
      // a_S = Ad_SB * a_B
      dh_dP_BS = dh_dP_BS.value_or(MatXd::Zero(sample_dof, 6)) + *dh_da_S * ad<SE3d>(data.kin.a_S);
      dh_da_B  = *dh_da_S * extra.Ad_SB;
    }

    /// ADD KINEMATICS DERIVATIVES

    const auto col0_coef = m_pimpl->m_vars[extra.istar].beg;
    const auto col0_t_BS = m_pimpl->m_vars[m_pimpl->m_varidx_extr_t.at(sens_ptr)].beg;
    const auto & I_t_BS  = m_pimpl->m_vars[m_pimpl->m_varidx_extr_t.at(sens_ptr)].I;

    if (dh_dP_WB.has_value()) {
      // P_WB = spline(t_B) = spline(t_BS + t_S)
      //  ==>  dP_WB_dt_BS = spline'(t_BS + t_S) = spline'(t_B) = v_B

      const MatXd dh_dcoef = *dh_dP_WB * extra.dP_WB_dcoef;
      const MatXd dh_dt_BS = *dh_dP_WB * extra.v_B;

      block_add(J, sample_row0, col0_coef, sample.sqrt_inv * dh_dcoef);
      block_add(J, sample_row0, col0_t_BS, sample.sqrt_inv * dh_dt_BS(Eigen::all, I_t_BS));
    }

    if (dh_dv_B.has_value()) {
      const MatXd dh_dcoef = *dh_dv_B * extra.dv_B_dcoef;
      const MatXd dh_dt_BS = *dh_dv_B * extra.a_B;

      block_add(J, sample_row0, col0_coef, sample.sqrt_inv * dh_dcoef);
      block_add(J, sample_row0, col0_t_BS, sample.sqrt_inv * dh_dt_BS(Eigen::all, I_t_BS));
    }

    if (dh_da_B.has_value()) {
      const MatXd dh_dcoef = *dh_da_B * extra.da_B_dcoef;
      block_add(J, sample_row0, col0_coef, sample.sqrt_inv * dh_dcoef);

      // TODO don't have snap..
      // const MatXd dh_t_BS  = *dh_da_B * extra.j_B;  // TODO don't have snap..
      // block_add(J, sample_row0, col0_t_BS, dh_dt_BS(Eigen::all, I_t_BS));
    }

    /// ADD EXSTRINSIC DERIVATIVES

    if (dh_dP_BS.has_value()) {
      const auto & col0 = m_pimpl->m_vars[m_pimpl->m_varidx_extr_p.at(sens_ptr)].beg;
      const auto & I    = m_pimpl->m_vars[m_pimpl->m_varidx_extr_p.at(sens_ptr)].I;

      block_add(J, sample_row0, col0, sample.sqrt_inv * dh_dP_BS.value()(Eigen::all, I));
    }

    /// ADD INTRINSIC DERIVATIVES

    if (dh_dintr.has_value()) {
      const auto & col0 = m_pimpl->m_vars[m_pimpl->m_varidx_intr.at(sens_ptr)].beg;
      const auto & I    = m_pimpl->m_vars[m_pimpl->m_varidx_intr.at(sens_ptr)].I;

      block_add(J, sample_row0, col0, sample.sqrt_inv * dh_dintr.value()(Eigen::all, I));
    }

    /// ADD MEASUREMENT DERIVATIVES

    if (dh_dmeas.has_value()) {
      const auto & col0 = m_pimpl->m_vars[m_pimpl->m_varidx_meas.at(meas_ptr)].beg;
      const auto & I    = m_pimpl->m_vars[m_pimpl->m_varidx_meas.at(meas_ptr)].I;

      block_add(J, sample_row0, col0, sample.sqrt_inv * dh_dmeas.value()(Eigen::all, I));
    }
  }

  return J;
}

}  // namespace smooth::calib
