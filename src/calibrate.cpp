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

#include <ranges>

namespace smooth::calib {

static constexpr int kSplineDeg        = 5;
static constexpr double kSplineDt      = 0.1;
static constexpr double kSplineTMargin = 0.2;

struct VarInfo
{
  Eigen::Index beg{0};
  Eigen::Index dof{1};
};

void calibrate(
  const std::vector<std::shared_ptr<Sensor>> & sensors,
  const std::vector<std::shared_ptr<Measurement>> & measurements,
  const std::vector<Sample> & samples)
{
  // INTRODUCE ALL BLOCKS

  Eigen::Index beg = 0;  // start index of next variable

  auto [tmin, tmax] = std::ranges::minmax(
    samples | std::views::transform([](const Sample & sample) { return sample.t_S; }));
  tmin -= kSplineTMargin;
  tmax += kSplineTMargin;

  ///////////////////////////
  //// VARIABLE ORDERING ////
  ///////////////////////////

  // 1. spline coefficients:      n_knots         SE(3)
  // 2. sensor extrinsic pose:    n_sensors       SE(3)
  // 3. sensor extrinsic time:    n_sensors          R1
  // 4. sensor intrinsics:        n_sensors          Rn
  // 5. sample locals:            n_samples          Rn

  // SPLINE BASIS
  const auto n_knots = kSplineDeg + (tmax + kSplineDt - tmin) / kSplineDt;
  beg += n_knots * 6;

  // SENSOR EXTRINSICS
  std::unordered_map<const Sensor *, VarInfo> vars_time_extr;
  for (auto & sensor : sensors) {
    const Eigen::Index dof       = sensor->var_t_BS_std > 0;
    vars_time_extr[sensor.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }
  std::unordered_map<const Sensor *, VarInfo> vars_pose_extr;
  for (auto & sensor : sensors) {
    const Eigen::Index dof       = (sensor->var_P_BS_std.array() > 0).count();
    vars_pose_extr[sensor.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }

  // SENSOR INTRINSICS
  std::unordered_map<const Sensor *, VarInfo> vars_sensor;
  for (auto & sensor : sensors) {
    const Eigen::Index dof    = (sensor->var_intr_std.array() > 0).count();
    vars_sensor[sensor.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }

  // MEASUREMENT VARIABLES
  std::unordered_map<const Measurement *, VarInfo> vars_measurement;
  for (const auto & measurement : measurements) {
    const Eigen::Index dof              = (measurement->var_meas_std.array() > 0).count();
    vars_measurement[measurement.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }

  const auto n_var = beg;  // total variables degrees of freedom

  ///////////////////////////
  //// RESIDUAL ORDERING ////
  ///////////////////////////

  beg = 0;

  std::unordered_map<const Sample *, VarInfo> residuals;
  for (const auto & sample : samples) {
    residuals[&sample] = VarInfo{.beg = beg, .dof = sample.measurement->n_res()};
    beg += sample.measurement->n_res();
  }

  const auto n_res = beg;  // total number of residuals

  ////////////////////////////
  //// EVALUATE RESIDUALS ////
  ////////////////////////////

  Eigen::VectorXd r(n_res);
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(n_res, n_var);  // rowmajor to preserve zero count

  for (const auto & sample : samples) {

    const auto m_sample = residuals[&sample].dof;

    const auto P_BS  = sample.sensor->var_P_BS_prior;
    const auto Ad_SB = P_BS.inverse().Ad();

    const double t_B = sample.sensor->var_t_BS_prior + sample.t_S;

    // TODO: evaluate spline at t_B
    const SE3d P_WB         = SE3d::Identity();
    const Tangent<SE3d> v_B = Tangent<SE3d>::Zero();
    const Tangent<SE3d> a_B = Tangent<SE3d>::Zero();

    const EvalData data{
      .kin =
        {
          .P_WS = P_WB * P_BS,
          .v_S  = Ad_SB * v_B,
          .a_S  = Ad_SB * a_B,
        },
      .intr = sample.sensor->var_intr_prior,
      .meas = sample.measurement->var_meas_prior,
    };

    // VALUE

    r.segment(residuals[&sample].beg, residuals[&sample].dof) =
      sample.sqrt_inv * (sample.measurement->h(data) - sample.y);

    // DERIVATIVES

    const int row0 = residuals[&sample].beg;

    // movement derivatives
    const auto dh_dP_WS = sample.measurement->dh_dPS(data);
    const auto dh_dv_S  = sample.measurement->dh_dvS(data);
    const auto dh_da_S  = sample.measurement->dh_daS(data);

    std::optional<Eigen::MatrixXd> dh_dP_BS{};
    std::optional<Eigen::MatrixXd> dh_dP_WB{};
    std::optional<Eigen::MatrixXd> dh_dv_B{};
    std::optional<Eigen::MatrixXd> dh_da_B{};

    if (dh_dP_WS.has_value()) {
      // P_WS = P_WB * P_BS
      // <==> dh_dP_BS = dh_dP_WS,
      //      dh_dP_WB = dh_dP_WS * Ad_SB
      dh_dP_BS = dh_dP_BS.value_or(Eigen::MatrixXd::Zero(m_sample, 6)) + dh_dP_WS.value();
      dh_dP_WB = dh_dP_WS.value() * Ad_SB;
    }

    if (dh_dv_S.has_value()) {
      // v_S = Ad_SB * v_B
      // d (Ad_X b)_X = -ad_(Ad_X b) * Ad_X
      dh_dP_BS = dh_dP_BS.value_or(Eigen::MatrixXd::Zero(m_sample, 6))
               + dh_dv_S.value() * (-ad<SE3d>(Ad_SB * v_B) * Ad_SB) * (-P_BS.Ad());
      dh_dv_B = dh_dv_S.value() * Ad_SB;
    }

    if (dh_da_S.has_value()) {
      // a_S = Ad_SB * a_B
      dh_dP_BS = dh_dP_BS.value_or(Eigen::MatrixXd::Zero(m_sample, 6))
               + dh_da_S.value() * (-ad<SE3d>(Ad_SB * a_B) * Ad_SB) * (-P_BS.Ad());
      dh_da_B = dh_da_S.value() * Ad_SB;
    }

    if (dh_dP_BS.has_value()) {
      int col0 = vars_pose_extr[sample.sensor.get()].beg;

      // TODO need something to only add active rows...

      // TODO block_add(J, row0, col0, dh_dP_BS.value())
    }

    if (dh_dP_WB.has_value()) {
      int col0 = vars_pose_extr[sample.sensor.get()].beg;
      // TODO get derivative w.r.t. coefficients and add sqrt_inv * block
    }

    if (dh_dv_B.has_value()) {
      // TODO get derivative w.r.t. coefficients and add sqrt_inv * block
    }

    if (dh_da_B.has_value()) {
      // TODO get derivative w.r.t. coefficients and add sqrt_inv * block
    }

    // intrinsics derivatives
    const auto dh_d_intr = sample.measurement->dh_dintr(data);
    if (dh_d_intr.has_value()) {
      Eigen::Index col0 = vars_sensor[sample.sensor.get()].beg;

      // TODO need something to only add active rows...
      // add_block(J, row0, col0, sqrt_inv * dh_d_intr.value());
    }

    // local derivatives
    const auto dh_d_local = sample.measurement->dh_dmeas(data);
    if (dh_d_local.has_value()) {
      Eigen::Index col0 = vars_measurement[sample.measurement.get()].beg;

      // TODO need something to only add active rows...
      // add_block(J, row0, col0, sqrt_inv * dh_d_local.value());
    }
  }

  // std::cout << "Residuals " << r.transpose() << std::endl;
}

}  // namespace smooth::calib
