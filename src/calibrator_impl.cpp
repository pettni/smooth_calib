#include "calibrator_impl.hpp"

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>
#include <smooth/spline/cumulative_spline.hpp>

#include <iostream>
#include <unordered_set>

#include "utils.hpp"

namespace smooth::calib {

static constexpr double kSplineTMargin = 0.2;

void Calibrator::Impl::update_varinfo(const std::vector<Sample> & samples)
{
  if (samples.empty()) { throw std::runtime_error("No samples provided"); }

  m_vars.clear();
  m_varidx_extr_t.clear();
  m_varidx_extr_p.clear();
  m_varidx_intr.clear();
  m_varidx_meas.clear();

  m_residuals.clear();

  /////////////////////////////////////////
  //// UNIQUE SENSORS AND MEASUREMENTS ////
  /////////////////////////////////////////

  std::unordered_set<std::shared_ptr<const Sensor>> sensors;
  std::unordered_set<std::shared_ptr<const Measurement>> measurements;
  for (const auto & sample : samples) {
    if (sample.sensor == nullptr || sample.measurement == nullptr) {
      throw std::runtime_error("Sample without sensor or measurement encountered");
    }
    sensors.insert(sample.sensor);
    measurements.insert(sample.measurement);
  }

  std::cout << "Analyzing " << samples.size() << " samples" << std::endl;

  //////////////////////////////
  //// DEFINE ALL VARIABLES ////
  //////////////////////////////

  // SPLINE COEFFICIENTS

  const auto [tmin, tmax] =
    std::ranges::minmax(std::views::transform(samples, [](const Sample & x) { return x.t_S; }));

  static_assert(std::is_same_v<decltype(tmin), const double>);
  static_assert(std::is_same_v<decltype(tmax), const double>);

  m_spline_tmin = tmin - kSplineTMargin;
  m_spline_tmax = tmax + kSplineTMargin;

  const auto n_knots = kSplineDeg + (m_spline_tmax + kSplineDt - m_spline_tmin) / kSplineDt;

  for (auto i = 0u; i < n_knots; ++i) {
    m_vars.push_back({
      .val    = SE3d::Identity(),
      .I      = Eigen::VectorXi{{0, 1, 2, 3, 4, 5}},
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    m_varidx_spline[i] = m_vars.size() - 1;
  }

  // SENSOR EXTRINSICS

  for (auto & sensor : sensors) {
    m_vars.push_back({
      .val    = VecXd{{sensor->var_t_BS_prior}},
      .I      = idx_of_positives(VecXd{{sensor->var_t_BS_std}}),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    m_varidx_extr_t[sensor.get()] = m_vars.size() - 1;

    m_vars.push_back({
      .val    = sensor->var_P_BS_prior,
      .I      = idx_of_positives(sensor->var_P_BS_std),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    m_varidx_extr_p[sensor.get()] = m_vars.size() - 1;
  }

  // SENSOR INTRINSICS

  for (auto & sensor : sensors) {
    m_vars.push_back({
      .val    = sensor->var_intr_prior,
      .I      = idx_of_positives(sensor->var_intr_std),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    m_varidx_intr[sensor.get()] = m_vars.size() - 1;
  }

  // MEASUREMENTS

  for (const auto & measurement : measurements) {
    m_vars.push_back({
      .val    = measurement->var_meas_prior,
      .I      = idx_of_positives(measurement->var_meas_std),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    m_varidx_meas[measurement.get()] = m_vars.size() - 1;
  }

  ///////////////////////////////////////////
  //// SORT VARIABLES INTO REDUCED TYPES ////
  ///////////////////////////////////////////

  m_n_se3 = 0;
  m_n_so3 = 0;
  m_n_rn  = 0;

  Eigen::Index dof_se3 = 0;
  Eigen::Index dof_so3 = 0;
  Eigen::Index dof_rn  = 0;

  for (auto & var : m_vars) {
    // calculate reduced value
    const auto redu_val = full_to_red(var.val, var.I);

    // store position of reduced value in Variable vectors
    std::visit(
      overloaded{
        [&](const VecXd &) {
          var.x_pos  = m_n_rn;
          var.beg    = dof_rn;
          var.x_type = VarInfo::PTypes::Rn;
          ++m_n_rn;
          dof_rn += var.dof();
        },
        [&](const SO3d &) {
          var.x_pos  = m_n_so3;
          var.beg    = dof_so3;
          var.x_type = VarInfo::PTypes::SO3;
          ++m_n_so3;
          dof_so3 += var.dof();
        },
        [&](const SE3d &) {
          var.x_pos  = m_n_se3;
          var.beg    = dof_se3;
          var.x_type = VarInfo::PTypes::SE3;
          ++m_n_se3;
          dof_se3 += var.dof();
        },
        [](std::monostate) { throw std::runtime_error("Invalid variant"); },
      },
      redu_val);
  }

  // increment starting indices
  for (auto & var : m_vars) {
    switch (var.x_type) {
    case VarInfo::PTypes::Rn: {
      // do nothing
      break;
    }
    case VarInfo::PTypes::SO3: {
      var.beg += dof_rn;
      break;
    }
    case VarInfo::PTypes::SE3: {
      var.beg += dof_rn + dof_so3;
      break;
    }
    };
  }

  m_n_var = dof_rn + dof_so3 + dof_se3;

  ///////////////////////////
  //// RESIDUAL ORDERING ////
  ///////////////////////////

  m_m_res = 0;

  for (const auto & sample : samples) {
    m_residuals[&sample] = Impl::ResidualInfo{
      .beg = m_m_res,
      .dof = sample.measurement->n_y(),
    };
    m_m_res += sample.measurement->n_y();
  }
}

void Calibrator::Impl::fill_variables(const Variables & x)
{
  for (auto & var : m_vars) {
    switch (var.x_type) {
    case Impl::VarInfo::PTypes::Rn: {
      red_to_full(var.val, std::get<0>(x)[var.x_pos], var.I);
      break;
    }
    case Impl::VarInfo::PTypes::SO3: {
      red_to_full(var.val, std::get<1>(x)[var.x_pos], var.I);
      break;
    }
    case Impl::VarInfo::PTypes::SE3: {
      red_to_full(var.val, std::get<2>(x)[var.x_pos], var.I);
      break;
    }
    };
  }
}

static constexpr auto cum_basis_pre =
  polynomial_cumulative_basis<PolynomialBasis::Bspline, kSplineDeg, double>();

inline static const Eigen::Map<
  const Eigen::Matrix<double, kSplineDeg + 1, kSplineDeg + 1, Eigen::RowMajor>>
  cum_basis =
    Eigen::Map<const Eigen::Matrix<double, kSplineDeg + 1, kSplineDeg + 1, Eigen::RowMajor>>(
      cum_basis_pre[0].data());

std::pair<EvalData, Calibrator::Impl::OtherData> Calibrator::Impl::get_data(const Sample & sample)
{
  const auto & measurement = sample.measurement;
  const auto & sens_ptr    = sample.sensor.get();
  const auto & meas_ptr    = measurement.get();

  const SE3d var_P_BS   = std::get<SE3d>(m_vars[m_varidx_extr_p.at(sens_ptr)].val);
  const double var_t_BS = std::get<VecXd>(m_vars[m_varidx_extr_t.at(sens_ptr)].val).x();

  const auto Ad_SB = var_P_BS.inverse().Ad();
  const double t_B = var_t_BS + sample.t_S;

  if (t_B < m_spline_tmin || t_B >= m_spline_tmax) {
    throw std::out_of_range("Spline index out of range");
  }

  const auto istar = static_cast<std::size_t>((t_B - m_spline_tmin) / kSplineDt);
  const double u   = (t_B - m_spline_tmin - static_cast<double>(istar) * kSplineDt) / kSplineDt;

  ManifoldVector<SE3d> spline_coefs(kSplineDeg + 1);
  for (std::size_t i = istar; i < istar + kSplineDeg + 1; ++i) {
    const auto varidx = m_varidx_spline.at(i);
    if (varidx >= m_vars.size()) { throw std::out_of_range("Var idx out of bounds"); }
    spline_coefs[i - istar] = std::get<SE3d>(m_vars[varidx].val);
  }

  Tangent<SE3d> v_B, a_B;
  Eigen::Matrix<double, 6, (kSplineDeg + 1) * 6> dP_WB_dcoef;
  const SE3d P_WB = cspline_eval<kSplineDeg>(spline_coefs, cum_basis, u, v_B, a_B, dP_WB_dcoef);

  const auto f_diff1 = [&]<typename T>(const ManifoldVector<SE3<T>> & x) {
    Tangent<SE3<T>> ret;
    cspline_eval<kSplineDeg>(x, cum_basis.template cast<T>(), T(u), ret);
    return ret;
  };

  const auto f_diff2 = [&]<typename T>(const ManifoldVector<SE3<T>> & x) {
    Tangent<SE3<T>> unused, ret;
    cspline_eval<kSplineDeg>(x, cum_basis.template cast<T>(), T(u), unused, ret);
    return ret;
  };

  const auto [unused1, dv_B_dcoef] = diff::dr<1, diff::Type::Autodiff>(f_diff1, wrt(spline_coefs));
  const auto [unused2, da_B_dcoef] = diff::dr<1, diff::Type::Autodiff>(f_diff2, wrt(spline_coefs));

  // TODO need derivatives of v_B, a_B w.r.t. spline_coefs (ONLY AD IS FEASIBLE)

  return std::make_pair(
    EvalData{
      .kin =
        {
          .t_S  = sample.t_S,
          .P_WS = P_WB * var_P_BS,
          .v_S  = Ad_SB * v_B,
          .a_S  = Ad_SB * a_B,
        },
      .intr = std::get<VecXd>(m_vars[m_varidx_intr.at(sens_ptr)].val),
      .meas = std::get<VecXd>(m_vars[m_varidx_meas.at(meas_ptr)].val),
    },
    OtherData{
      .istar       = istar,
      .v_B         = v_B,
      .a_B         = a_B,
      .Ad_SB       = Ad_SB,
      .dP_WB_dcoef = dP_WB_dcoef,
      .dv_B_dcoef  = dv_B_dcoef,
      .da_B_dcoef  = da_B_dcoef,
    });
}

}  // namespace smooth::calib
