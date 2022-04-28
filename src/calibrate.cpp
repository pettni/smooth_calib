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
#include <unordered_map>
#include <unordered_set>
#include <variant>

namespace smooth::calib {

using VecXd = Eigen::VectorXd;

template<class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};

static constexpr int kSplineDeg        = 5;
static constexpr double kSplineDt      = 0.1;
static constexpr double kSplineTMargin = 0.2;

template<typename Derived>
Eigen::VectorXi get_idx(const Eigen::MatrixBase<Derived> & C)
{
  Eigen::VectorXi I = Eigen::VectorXi::LinSpaced(C.size(), 0, C.size() - 1);
  I.conservativeResize(
    std::stable_partition(I.data(), I.data() + I.size(), [&C](int i) { return C(i) > 0; })
    - I.data());
  return I;
}

struct Calibrator::Impl
{
  struct VarInfo
  {
    /// @brief Start index in jacobian vector
    Eigen::Index beg{0};
    /// @brief Active dof's
    Eigen::VectorXi I{};
    /// @brief Position in appropriate Variables Manifoldvector
    std::size_t x_pos;

    /// @brief Value of full variable
    std::variant<std::monostate, VecXd, SE3d> var_full{};
    /// @brief Value of reduced variable
    std::variant<std::monostate, VecXd, SO3d, SE3d> var_red{};

    /// @brief Degrees of freedom of reduced variable
    int dof() const { return I.size(); }
  };

  struct ResidualInfo
  {
    Eigen::Index beg{0};
    Eigen::Index dof{0};
  };

  // problem data
  std::vector<Sample> samples{};
  std::unordered_set<std::shared_ptr<const Sensor>> sensors{};
  std::unordered_set<std::shared_ptr<const Measurement>> measurements{};

  // variable information
  std::vector<VarInfo> vars;  // all variable blocks in order

  // residual information
  std::unordered_map<const Sample *, ResidualInfo> residuals;

  // total number of vars of different types
  std::size_t n_rn, n_se3, n_so3;
  // total number of variable dofs
  Eigen::Index n_var;
  // total number of residuals dofs
  Eigen::Index m_res;

  // indices of extrinsic time vars
  std::unordered_map<const Sensor *, std::size_t> varidx_extr_t;
  // indices of extrinsic pose vars
  std::unordered_map<const Sensor *, std::size_t> varidx_extr_p;
  // indices of intrinsic vars
  std::unordered_map<const Sensor *, std::size_t> varidx_intr;
  // indices of measurement vars
  std::unordered_map<const Measurement *, std::size_t> varidx_meas;

  void update_varinfo();

  static void full_to_red(VarInfo &);
  static void red_to_full(VarInfo &);
};

void Calibrator::Impl::full_to_red(VarInfo & vi)
{
  std::visit(
    overloaded{
      [&](const SE3d & v) {
        if (vi.dof() == 6) {
          vi.var_red = v;
        } else if (vi.dof() == 0) {
          vi.var_red = VecXd{{}};
        } else if (vi.I == Eigen::VectorXi{{0, 1, 2}}) {
          vi.var_red = v.r3();
        } else if (vi.I == Eigen::VectorXi{{3, 4, 5}}) {
          vi.var_red = v.so3();
        } else {
          throw std::runtime_error("Invalid param of SE3");
        }
      },
      [&](const VecXd & x) {
        VecXd var_red(vi.dof());
        for (auto i = 0u; i < vi.dof(); ++i) { var_red(i) = x(vi.I(i)); }
        vi.var_red = std::move(var_red);
      },
      [](std::monostate) { throw std::runtime_error("Invalid variant"); },
    },
    vi.var_full);
}

void Calibrator::Impl::red_to_full(VarInfo & vi)
{
  std::visit(
    overloaded{
      [&](SE3d & x) {
        if (vi.dof() == 6) {
          x = std::get<SE3d>(vi.var_red);
        } else if (vi.dof() == 0) {
          // do nothing
        } else if (vi.I == Eigen::VectorXi{{0, 1, 2}}) {
          x.r3() = std::get<VecXd>(vi.var_red);
        } else if (vi.I == Eigen::VectorXi{{3, 4, 5}}) {
          x.so3() = std::get<SO3d>(vi.var_red);
        } else {
          throw std::runtime_error("Invalid param of SE3");
        }
      },
      [&](VecXd & x) {
        const auto & var_red = std::get<VecXd>(vi.var_red);
        for (auto i = 0u; i < vi.dof(); ++i) { x(vi.I(i)) = var_red(i); }
      },
      [](std::monostate) { throw std::runtime_error("Invalid variant"); },
    },
    vi.var_full);
}

Calibrator::Calibrator() : m_pimpl(std::make_unique<Impl>()) {}

Calibrator::Calibrator(const std::vector<Sample> & samples) : m_pimpl(std::make_unique<Impl>())
{
  m_pimpl->samples = samples;

  for (const auto & sample : samples) {
    m_pimpl->sensors.insert(sample.sensor);
    m_pimpl->measurements.insert(sample.measurement);
  }
}

Calibrator::~Calibrator() = default;

void Calibrator::add_sample(const Sample & sample)
{
  m_pimpl->samples.push_back(sample);
  m_pimpl->sensors.insert(sample.sensor);
  m_pimpl->measurements.insert(sample.measurement);
}

Calibrator::Variables Calibrator::get_x0()
{
  m_pimpl->update_varinfo();

  ManifoldVector<SE3d> var_se3(m_pimpl->n_se3);
  ManifoldVector<SO3d> var_so3(m_pimpl->n_so3);
  ManifoldVector<VecXd> var_rn(m_pimpl->n_rn);

  for (auto & var : m_pimpl->vars) {
    std::visit(
      overloaded{
        [&](const VecXd & x) { var_rn[var.x_pos] = x; },
        [&](const SO3d & x) { var_so3[var.x_pos] = x; },
        [&](const SE3d & x) { var_se3[var.x_pos] = x; },
        [](std::monostate) { throw std::runtime_error("Invalid variant"); },
      },
      var.var_red);
  }

  return std::make_tuple(var_rn, var_so3, var_se3);
}

void Calibrator::Impl::update_varinfo()
{
  vars.clear();
  varidx_extr_t.clear();
  varidx_extr_p.clear();
  varidx_intr.clear();
  varidx_meas.clear();

  residuals.clear();

  //////////////////////////////
  //// DEFINE ALL VARIABLES ////
  //////////////////////////////

  // 1. spline coefficients:      n_knots         SE(3)
  // 2. sensor extrinsic pose:    n_sensors       SE(3)
  // 3. sensor extrinsic time:    n_sensors          R1
  // 4. sensor intrinsics:        n_sensors          Rn
  // 5. sample locals:            n_samples          Rn

  // SPLINE COEFFICIENTS

  auto [tmin, tmax] = std::ranges::minmax(
    samples | std::views::transform([](const Sample & sample) { return sample.t_S; }));
  tmin -= kSplineTMargin;
  tmax += kSplineTMargin;

  const auto n_knots = kSplineDeg + (tmax + kSplineDt - tmin) / kSplineDt;

  for (auto i = 0u; i < n_knots; ++i) {
    vars.push_back({
      .beg      = n_var,
      .I        = Eigen::VectorXi{{0, 1, 2, 3, 4, 5}},
      .var_full = SE3d::Identity(),
    });
  }

  // SENSOR EXTRINSICS

  for (auto & sensor : sensors) {
    vars.push_back({
      .beg      = n_var,
      .I        = get_idx(VecXd{{sensor->var_t_BS_std}}),
      .var_full = VecXd{{sensor->var_t_BS_prior}},
    });
    varidx_extr_t[sensor.get()] = vars.size() - 1;

    vars.push_back({
      .beg      = n_var,
      .I        = get_idx(sensor->var_P_BS_std),
      .var_full = sensor->var_P_BS_prior,
    });
    varidx_extr_p[sensor.get()] = vars.size() - 1;
  }

  // SENSOR INTRINSICS

  for (auto & sensor : sensors) {
    vars.push_back({
      .beg      = n_var,
      .I        = get_idx(sensor->var_intr_std),
      .var_full = sensor->var_intr_prior,
    });
    varidx_intr[sensor.get()] = vars.size() - 1;
  }

  // MEASUREMENTS

  for (const auto & measurement : measurements) {
    vars.push_back({
      .beg      = n_var,
      .I        = get_idx(measurement->var_meas_std),
      .var_full = measurement->var_meas_prior,
    });
    varidx_meas[measurement.get()] = vars.size() - 1;
  }

  ///////////////////////////////////////////
  //// SORT VARIABLES INTO REDUCED TYPES ////
  ///////////////////////////////////////////

  n_se3 = 0;
  n_so3 = 0;
  n_rn  = 0;

  Eigen::Index dof_se3 = 0;
  Eigen::Index dof_so3 = 0;
  Eigen::Index dof_rn  = 0;

  for (auto & var : vars) {
    // calculate reduced value
    Impl::full_to_red(var);

    // store position of reduced value in Variable vectors
    std::visit(
      overloaded{
        [&](const VecXd & x) {
          var.x_pos = n_rn;
          var.beg   = dof_rn;
          ++n_rn;
          dof_rn += var.dof();
        },
        [&](const SO3d & x) {
          var.x_pos = n_so3;
          var.beg   = dof_so3;
          ++n_so3;
          dof_so3 += var.dof();
        },
        [&](const SE3d & x) {
          var.x_pos = n_se3;
          var.beg   = dof_se3;
          ++n_se3;
          dof_se3 += var.dof();
        },
        [](std::monostate) { throw std::runtime_error("Invalid variant"); },
      },
      var.var_red);
  }

  // increment starting indices
  for (auto & var : vars) {
    std::visit(
      overloaded{
        [&](const VecXd & x) { /* nothing */ },
        [&](const SO3d & x) { var.beg += dof_rn; },
        [&](const SE3d & x) { var.beg += dof_rn + dof_so3; },
        [](std::monostate) { throw std::runtime_error("Invalid variant"); },
      },
      var.var_red);
  }

  n_var = dof_rn + dof_so3 + dof_se3;

  ///////////////////////////
  //// RESIDUAL ORDERING ////
  ///////////////////////////

  m_res = 0;

  for (const auto & sample : samples) {
    residuals[&sample] = Impl::ResidualInfo{
      .beg = m_res,
      .dof = sample.measurement->n_y(),
    };
    m_res += sample.measurement->n_y();
  }
}

VecXd Calibrator::operator()(const Variables & vars) const
{
  ////////////////////////////////
  //// FILL IN FULL VARIABLES ////
  ////////////////////////////////

  for (auto & var : m_pimpl->vars) {
    // copy reduced variable
    if (std::holds_alternative<VecXd>(var.var_red)) {
      if (std::get<VecXd>(var.var_red).size() != std::get<0>(vars)[var.x_pos].size()) {
        throw std::runtime_error("Unexpected size of variable");
      }
      var.var_red = std::get<0>(vars)[var.x_pos];
    } else if (std::holds_alternative<SO3d>(var.var_red)) {
      var.var_red = std::get<1>(vars)[var.x_pos];
    } else if (std::holds_alternative<SE3d>(var.var_red)) {
      var.var_red = std::get<2>(vars)[var.x_pos];
    }

    // fill in full variable
    Impl::red_to_full(var);
  }

  ////////////////////////////
  //// EVALUATE RESIDUALS ////
  ////////////////////////////

  VecXd r(m_pimpl->m_res);
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(
    m_pimpl->m_res, m_pimpl->n_var);  // rowmajor to preserve zero count

  for (const auto & sample : m_pimpl->samples) {
    const Eigen::Index sample_row0 = m_pimpl->residuals[&sample].beg;
    const Eigen::Index sample_dof  = m_pimpl->residuals[&sample].dof;

    const auto & measurement = sample.measurement;
    const auto & sens_ptr    = sample.sensor.get();
    const auto & meas_ptr    = measurement.get();

    const SE3d var_P_BS = std::get<SE3d>(m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].var_full);
    const double var_t_BS =
      std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_extr_t[sens_ptr]].var_full).x();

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
      .intr = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_intr[sens_ptr]].var_full),
      .meas = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_meas[meas_ptr]].var_full),
    };

    r.segment(sample_row0, sample_dof) = sample.sqrt_inv * (measurement->h(data) - sample.y);
  }

  return r;
}

VecXd Calibrator::J(const Variables & vars) const
{
  ////////////////////////////////
  //// FILL IN FULL VARIABLES ////
  ////////////////////////////////

  for (auto & var : m_pimpl->vars) {
    // copy reduced variable
    if (std::holds_alternative<VecXd>(var.var_red)) {
      if (std::get<VecXd>(var.var_red).size() != std::get<0>(vars)[var.x_pos].size()) {
        throw std::runtime_error("Unexpected size of variable");
      }
      var.var_red = std::get<0>(vars)[var.x_pos];
    } else if (std::holds_alternative<SO3d>(var.var_red)) {
      var.var_red = std::get<1>(vars)[var.x_pos];
    } else if (std::holds_alternative<SE3d>(var.var_red)) {
      var.var_red = std::get<2>(vars)[var.x_pos];
    }

    // fill in full variable
    Impl::red_to_full(var);
  }

  ////////////////////////////
  //// EVALUATE RESIDUALS ////
  ////////////////////////////

  VecXd r(m_pimpl->m_res);
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(
    m_pimpl->m_res, m_pimpl->n_var);  // rowmajor to preserve zero count

  for (const auto & sample : m_pimpl->samples) {
    const Eigen::Index sample_row0 = m_pimpl->residuals[&sample].beg;
    const Eigen::Index sample_dof  = m_pimpl->residuals[&sample].dof;

    const auto & measurement = sample.measurement;
    const auto & sens_ptr    = sample.sensor.get();
    const auto & meas_ptr    = measurement.get();

    const SE3d var_P_BS = std::get<SE3d>(m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].var_full);
    const double var_t_BS =
      std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_extr_t[sens_ptr]].var_full).x();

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
      .intr = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_intr[sens_ptr]].var_full),
      .meas = std::get<VecXd>(m_pimpl->vars[m_pimpl->varidx_meas[meas_ptr]].var_full),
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
      int col0 = m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].beg;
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
      Eigen::Index col0 = m_pimpl->vars[m_pimpl->varidx_extr_p[sens_ptr]].beg;

      // TODO need something to only add active rows...

      // TODO block_add(J, row0, col0, dh_dP_BS.value())
    }

    /// ADD INTRINSIC DERIVATIVES

    if (dh_d_intr.has_value()) {
      Eigen::Index col0 = m_pimpl->vars[m_pimpl->varidx_intr[sens_ptr]].beg;

      // TODO need something to only add active rows...

      // add_block(J, row0, col0, sqrt_inv * dh_d_intr.value());
    }

    if (dh_d_local.has_value()) {
      Eigen::Index col0 = m_pimpl->vars[m_pimpl->varidx_meas[meas_ptr]].beg;

      // TODO need something to only add active rows...

      // add_block(J, row0, col0, sqrt_inv * dh_d_local.value());
    }
  }

  return J;
}

}  // namespace smooth::calib
