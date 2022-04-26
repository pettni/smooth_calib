#include "smooth/calib/calibrate.hpp"

#include <Eigen/Sparse>
#include <smooth/internal/utils.hpp>
#include <smooth/spline/cumulative_spline.hpp>

#include <iostream>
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

  double tmin{std::numeric_limits<double>::max()};
  double tmax{std::numeric_limits<double>::lowest()};
  for (const auto & sample : samples) {
    const auto [tmin_cand, tmax_cand] = std::ranges::minmax(sample.times);
    tmin                              = std::min(tmin_cand, tmin);
    tmax                              = std::max(tmax_cand, tmax);
  }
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
    const Eigen::Index dof              = (measurement->var_local_std.array() > 0).count();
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

    const auto P_BS  = sample.sensor->var_P_BS;
    const auto Ad_SB = P_BS.inverse().Ad();

    // fill up spatial variables
    std::vector<Spatial> vars(sample.times.size());
    for (const auto & t_S : sample.times) {
      const double t_B = sample.sensor->var_t_BS + t_S;

      // TODO: evaluate spline at t_B
      const SE3d P_WB         = SE3d::Identity();
      const Tangent<SE3d> v_B = Tangent<SE3d>::Zero();
      const Tangent<SE3d> a_B = Tangent<SE3d>::Zero();

      const SE3d P_WS         = P_WB * P_BS;
      const Tangent<SE3d> v_S = Ad_SB * v_B;
      const Tangent<SE3d> a_S = Ad_SB * a_B;

      vars.push_back(Spatial{
        .t    = t_S,
        .pose = P_WS,
        .vel  = v_S,
        .acc  = a_S,
      });
    }

    // VALUE

    r.segment(residuals[&sample].beg, residuals[&sample].dof) =
      sample.sqrt_inv * (sample.measurement->h(*sample.sensor, vars) - sample.result);

    // DERIVATIVES

    for (const auto & [i, t_S] : utils::zip(std::views::iota(0u), sample.times)) {
      const int row0 = residuals[&sample].beg;

      const auto P_WB = vars[i].pose;
      const auto v_B  = vars[i].vel;
      const auto a_B  = vars[i].acc;

      // movement derivatives
      const auto dh_dP_WS = sample.measurement->dh_dPS(*sample.sensor, vars, i);
      const auto dh_dv_S  = sample.measurement->dh_dvS(*sample.sensor, vars, i);
      const auto dh_da_S  = sample.measurement->dh_daS(*sample.sensor, vars, i);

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
    }

    // intrinsics derivatives
    const auto dh_d_intr = sample.measurement->dh_dintr(*sample.sensor, vars);
    if (dh_d_intr.has_value()) {
      Eigen::Index col0 = vars_sensor[sample.sensor.get()].beg;

      // TODO need something to only add active rows...
      // add_block(J, row0, col0, sqrt_inv * dh_d_intr.value());
    }

    // local derivatives
    const auto dh_d_local = sample.measurement->dh_dlocal(*sample.sensor, vars);
    if (dh_d_local.has_value()) {
      Eigen::Index col0 = vars_measurement[sample.measurement.get()].beg;

      // TODO need something to only add active rows...
      // add_block(J, row0, col0, sqrt_inv * dh_d_local.value());
    }
  }

  std::cout << "Residuals " << r.transpose() << std::endl;
}

}  // namespace smooth::calib
