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
#include <set>
#include <variant>

namespace smooth::calib {

static constexpr int kSplineDeg        = 5;
static constexpr double kSplineDt      = 0.1;
static constexpr double kSplineTMargin = 0.2;

struct VarInfo
{
  Eigen::Index beg{0};
  Eigen::VectorXi I{};
  std::variant<Eigen::VectorXd, SE3d> var_full{};
  std::variant<std::monostate, Eigen::VectorXd, SO3d, SE3d> var_red{};

  int dof() const { return I.size(); }
};

struct ResidualInfo
{
  Eigen::Index beg{0};
  Eigen::Index dof{0};
};

/// full: SE3, Rn
/// redu: SE3, SO3, Rn

template<typename Derived>
Eigen::VectorXi get_idx(const Eigen::MatrixBase<Derived> & C)
{
  Eigen::VectorXi I = Eigen::VectorXi::LinSpaced(C.size(), 0, C.size() - 1);
  I.conservativeResize(
    std::stable_partition(I.data(), I.data() + I.size(), [&C](int i) { return C(i) > 0; })
    - I.data());
  return I;
}

inline void full_to_red(VarInfo & vi)
{
  if (std::holds_alternative<SE3d>(vi.var_full)) {
    const auto & var_full = std::get<SE3d>(vi.var_full);
    if (vi.dof() == 6) {
      vi.var_red = var_full;
    } else if (vi.dof() == 0) {
      vi.var_red = Eigen::VectorXd{{}};
    } else if (vi.I == Eigen::VectorXi{{0, 1, 2}}) {
      vi.var_red = var_full.r3();
    } else if (vi.I == Eigen::VectorXi{{3, 4, 5}}) {
      vi.var_red = var_full.so3();
    }
  } else if (std::holds_alternative<Eigen::VectorXd>(vi.var_full)) {
    const auto & var_full = std::get<Eigen::VectorXd>(vi.var_full);
    vi.var_red            = Eigen::VectorXd(vi.dof());
    auto & var_red        = std::get<Eigen::VectorXd>(vi.var_red);
    for (auto i = 0u; i < vi.dof(); ++i) { var_red(i) = var_full(vi.I(i)); }
  }
}

inline void red_to_full(VarInfo & vi)
{
  if (std::holds_alternative<SE3d>(vi.var_full)) {
    auto & var_full = std::get<SE3d>(vi.var_full);
    if (vi.dof() == 6) {
      vi.var_full = std::get<SE3d>(vi.var_red);
    } else if (vi.dof() == 0) {
      // do nothing
    } else if (vi.I == Eigen::VectorXi{{0, 1, 2}}) {
      auto & var_red = std::get<Eigen::VectorXd>(vi.var_red);
      var_full.r3()  = var_red;
    } else if (vi.I == Eigen::VectorXi{{3, 4, 5}}) {
      auto & var_red = std::get<SO3d>(vi.var_red);
      var_full.so3() = var_red;
    } else {
      throw std::runtime_error("Invalid param of SE3");
    }
  } else if (std::holds_alternative<Eigen::VectorXd>(vi.var_full)) {
    auto & var_full      = std::get<Eigen::VectorXd>(vi.var_full);
    const auto & var_red = std::get<Eigen::VectorXd>(vi.var_red);
    for (auto i = 0u; i < vi.dof(); ++i) { var_full(vi.I(i)) = var_red(i); }
  }
}

void calibrate(const std::vector<Sample> & samples)
{
  // INTRODUCE ALL BLOCKS

  Eigen::Index beg = 0;  // start index of next variable

  auto [tmin, tmax] = std::ranges::minmax(
    samples | std::views::transform([](const Sample & sample) { return sample.t_S; }));
  tmin -= kSplineTMargin;
  tmax += kSplineTMargin;

  std::set<std::shared_ptr<const Sensor>> sensors;
  std::set<std::shared_ptr<const Measurement>> measurements;

  for (const auto & sample : samples) {
    sensors.insert(sample.sensor);
    measurements.insert(sample.measurement);
  }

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

  // information for all variables
  std::vector<VarInfo> variables;

  // SPLINE COEFFICIENTS
  for (auto i = 0u; i < n_knots; ++i) {
    VarInfo vi{
      .beg      = beg,
      .I        = Eigen::VectorXi{{0, 1, 2, 3, 4, 5}},
      .var_full = SE3d::Identity(),
    };
    beg += vi.dof();
    variables.push_back(vi);
  }

  // SENSOR EXTRINSICS
  std::unordered_map<const Sensor *, std::size_t> varidx_extr_t;
  for (auto & sensor : sensors) {
    VarInfo vi{
      .beg      = beg,
      .I        = get_idx(Eigen::VectorXd{{sensor->var_t_BS_std}}),
      .var_full = Eigen::VectorXd{{sensor->var_t_BS_prior}},
    };
    beg += vi.dof();
    variables.push_back(vi);
    varidx_extr_t[sensor.get()] = variables.size() - 1;
  }
  std::unordered_map<const Sensor *, std::size_t> varidx_extr_p;
  for (auto & sensor : sensors) {
    VarInfo vi{
      .beg      = beg,
      .I        = get_idx(sensor->var_P_BS_std),
      .var_full = sensor->var_P_BS_prior,
    };
    beg += vi.dof();
    variables.push_back(vi);
    varidx_extr_p[sensor.get()] = variables.size() - 1;
  }

  // SENSOR INTRINSICS
  std::unordered_map<const Sensor *, std::size_t> varidx_intr;
  for (auto & sensor : sensors) {
    VarInfo vi{
      .beg      = beg,
      .I        = get_idx(sensor->var_intr_std),
      .var_full = sensor->var_intr_prior,
    };
    beg += vi.dof();
    variables.push_back(vi);
    varidx_intr[sensor.get()] = variables.size() - 1;
  }

  // MEASUREMENT VARIABLES
  std::unordered_map<const Measurement *, std::size_t> varidx_meas;
  for (const auto & measurement : measurements) {
    VarInfo vi{
      .beg      = beg,
      .I        = get_idx(measurement->var_meas_std),
      .var_full = measurement->var_meas_prior,
    };

    beg += vi.dof();
    variables.push_back(vi);
    varidx_meas[measurement.get()] = variables.size() - 1;
  }

  const auto n_var = beg;  // total variables degrees of freedom

  ///////////////////////////
  //// RESIDUAL ORDERING ////
  ///////////////////////////

  beg = 0;

  std::unordered_map<const Sample *, ResidualInfo> residuals;
  for (const auto & sample : samples) {
    residuals[&sample] = ResidualInfo{.beg = beg, .dof = sample.measurement->n_res()};
    beg += sample.measurement->n_res();
  }

  const auto n_res = beg;  // total number of residuals

  ////////////////////////////////
  //// FILL IN FULL VARIABLES ////
  ////////////////////////////////

  ////////////////////////////
  //// EVALUATE RESIDUALS ////
  ////////////////////////////

  Eigen::VectorXd r(n_res);
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(n_res, n_var);  // rowmajor to preserve zero count

  for (const auto & sample : samples) {
    const Eigen::Index sample_row0 = residuals[&sample].beg;
    const Eigen::Index sample_dof  = residuals[&sample].dof;

    const auto & measurement = sample.measurement;
    const auto & sens_ptr    = sample.sensor.get();
    const auto & meas_ptr    = measurement.get();

    const SE3d var_P_BS = std::get<SE3d>(variables[varidx_extr_p[sens_ptr]].var_full);
    const double var_t_BS =
      std::get<Eigen::VectorXd>(variables[varidx_extr_t[sens_ptr]].var_full).x();

    const auto Ad_SB = var_P_BS.inverse().Ad();
    const double t_B = var_t_BS + sample.t_S;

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
      .intr = std::get<Eigen::VectorXd>(variables[varidx_intr[sens_ptr]].var_full),
      .meas = std::get<Eigen::VectorXd>(variables[varidx_meas[meas_ptr]].var_full),
    };

    // VALUE

    r.segment(sample_row0, sample_dof) = sample.sqrt_inv * (measurement->h(data) - sample.y);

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
      int col0 = variables[varidx_extr_p[sens_ptr]].beg;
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
      Eigen::Index col0 = variables[varidx_extr_p[sens_ptr]].beg;

      // TODO need something to only add active rows...

      // TODO block_add(J, row0, col0, dh_dP_BS.value())
    }

    /// ADD INTRINSIC DERIVATIVES

    if (dh_d_intr.has_value()) {
      Eigen::Index col0 = variables[varidx_intr[sens_ptr]].beg;

      // TODO need something to only add active rows...

      // add_block(J, row0, col0, sqrt_inv * dh_d_intr.value());
    }

    if (dh_d_local.has_value()) {
      Eigen::Index col0 = variables[varidx_meas[meas_ptr]].beg;

      // TODO need something to only add active rows...

      // add_block(J, row0, col0, sqrt_inv * dh_d_local.value());
    }
  }

  // std::cout << "Residuals " << r.transpose() << std::endl;
}

}  // namespace smooth::calib
