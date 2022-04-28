#include "calibrator_impl.hpp"

#include <unordered_set>

#include "utils.hpp"

namespace smooth::calib {

static constexpr int kSplineDeg        = 5;
static constexpr double kSplineDt      = 0.1;
static constexpr double kSplineTMargin = 0.2;

void Calibrator::Impl::update_varinfo(const std::vector<Sample> & samples)
{
  vars.clear();
  varidx_extr_t.clear();
  varidx_extr_p.clear();
  varidx_intr.clear();
  varidx_meas.clear();

  residuals.clear();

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

  //////////////////////////////
  //// DEFINE ALL VARIABLES ////
  //////////////////////////////

  // SPLINE COEFFICIENTS

  auto [tmin, tmax] =
    std::ranges::minmax(std::views::transform(samples, [](const Sample & x) { return x.t_S; }));

  static_assert(std::is_same_v<decltype(tmin), double>);
  static_assert(std::is_same_v<decltype(tmax), double>);

  tmin -= kSplineTMargin;
  tmax += kSplineTMargin;

  const auto n_knots = kSplineDeg + (tmax + kSplineDt - tmin) / kSplineDt;

  for (auto i = 0u; i < n_knots; ++i) {
    vars.push_back({
      .val    = SE3d::Identity(),
      .I      = Eigen::VectorXi{{0, 1, 2, 3, 4, 5}},
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    varidx_spline[i] = vars.size() - 1;
  }

  // SENSOR EXTRINSICS

  for (auto & sensor : sensors) {
    vars.push_back({
      .val    = VecXd{{sensor->var_t_BS_prior}},
      .I      = idx_of_positives(VecXd{{sensor->var_t_BS_std}}),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    varidx_extr_t[sensor.get()] = vars.size() - 1;

    vars.push_back({
      .val    = sensor->var_P_BS_prior,
      .I      = idx_of_positives(sensor->var_P_BS_std),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    varidx_extr_p[sensor.get()] = vars.size() - 1;
  }

  // SENSOR INTRINSICS

  for (auto & sensor : sensors) {
    vars.push_back({
      .val    = sensor->var_intr_prior,
      .I      = idx_of_positives(sensor->var_intr_std),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
    });
    varidx_intr[sensor.get()] = vars.size() - 1;
  }

  // MEASUREMENTS

  for (const auto & measurement : measurements) {
    vars.push_back({
      .val    = measurement->var_meas_prior,
      .I      = idx_of_positives(measurement->var_meas_std),
      .beg    = -1,                   // specified below
      .x_pos  = 0,                    // specified below
      .x_type = VarInfo::PTypes::Rn,  // specified below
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
    const auto redu_val = full_to_red(var.val, var.I);

    // store position of reduced value in Variable vectors
    std::visit(
      overloaded{
        [&](const VecXd &) {
          var.x_pos  = n_rn;
          var.beg    = dof_rn;
          var.x_type = VarInfo::PTypes::Rn;
          ++n_rn;
          dof_rn += var.dof();
        },
        [&](const SO3d &) {
          var.x_pos  = n_so3;
          var.beg    = dof_so3;
          var.x_type = VarInfo::PTypes::SO3;
          ++n_so3;
          dof_so3 += var.dof();
        },
        [&](const SE3d &) {
          var.x_pos  = n_se3;
          var.beg    = dof_se3;
          var.x_type = VarInfo::PTypes::SE3;
          ++n_se3;
          dof_se3 += var.dof();
        },
        [](std::monostate) { throw std::runtime_error("Invalid variant"); },
      },
      redu_val);
  }

  // increment starting indices
  for (auto & var : vars) {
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

void Calibrator::Impl::fill_variables(const Variables & x)
{
  for (auto & var : vars) {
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

}  // namespace smooth::calib
