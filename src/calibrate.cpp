#include "smooth/calib/calibrate.hpp"

#include <Eigen/Sparse>
#include <smooth/internal/utils.hpp>
#include <smooth/spline/bspline.hpp>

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
  const std::vector<std::unique_ptr<Sample>> & samples)
{
  // INTRODUCE ALL BLOCKS

  Eigen::Index beg = 0;  // start index of next variable

  double tmin{std::numeric_limits<double>::max()};
  double tmax{std::numeric_limits<double>::lowest()};
  for (const auto & sample : samples) {
    const auto [tmin_cand, tmax_cand] = std::ranges::minmax(sample->times);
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
    const Eigen::Index dof       = 1;
    vars_time_extr[sensor.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }
  std::unordered_map<const Sensor *, VarInfo> vars_pose_extr;
  for (auto & sensor : sensors) {
    const Eigen::Index dof       = 6;
    vars_time_extr[sensor.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }

  // SENSOR INTRINSICS
  std::unordered_map<const Sensor *, VarInfo> vars_sensor;
  for (auto & sensor : sensors) {
    const Eigen::Index dof    = (sensor->var_intr_std.array() > 0).count();
    vars_sensor[sensor.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }

  // SAMPLE VARIABLES
  std::unordered_map<const Sample *, VarInfo> vars_sample;
  for (const auto & sample : samples) {
    const Eigen::Index dof    = (sample->var_local_std.array() > 0).count();
    vars_sample[sample.get()] = VarInfo{.beg = beg, .dof = dof};
    beg += dof;
  }

  const auto n_var = beg;  // total variables degrees of freedom

  ///////////////////////////
  //// RESIDUAL ORDERING ////
  ///////////////////////////

  beg = 0;

  std::unordered_map<const Sample *, VarInfo> residuals;
  for (const auto & sample : samples) {
    residuals[sample.get()] = VarInfo{.beg = beg, .dof = sample->n_res()};
    beg += sample->n_res();
  }

  const auto n_res = beg;  // total number of residuals

  ////////////////////////////
  //// EVALUATE RESIDUALS ////
  ////////////////////////////

  Eigen::VectorXd r(n_res);
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(n_res, n_var);  // rowmajor to preserve zero count

  for (const auto & sample : samples) {

    // fill up variables
    std::vector<Movement> vars(sample->times.size());
    for (const auto & t_S : sample->times) {
      const double t_B = sample->sensor()->var_t_BS + t_S;

      // TODO: evaluate spline at t_B
      const SE3d P_WB         = SE3d::Identity();
      const Tangent<SE3d> v_B = Tangent<SE3d>::Zero();
      const Tangent<SE3d> a_B = Tangent<SE3d>::Zero();

      const SE3d P_WS         = P_WB * sample->sensor()->var_P_BS;
      const Tangent<SE3d> v_S = sample->sensor()->var_P_BS.inverse().Ad() * v_B;
      const Tangent<SE3d> a_S = sample->sensor()->var_P_BS.inverse().Ad() * a_B;

      vars.push_back(Movement{.pose = P_WS, .vel = v_S, .acc = a_S});
    }

    // VALUE

    r.segment(residuals[sample.get()].beg, residuals[sample.get()].dof) = sample->h(vars);

    // DERIVATIVES

    for (const auto & [i, t_S] : utils::zip(std::views::iota(0u), sample->times)) {
      // movement derivatives
      const auto dh_dP_WS = sample->dh_dPS(vars, i);
      const auto dh_dv_S  = sample->dh_dvS(vars, i);
      const auto dh_da_S  = sample->dh_daS(vars, i);

      if (dh_dP_WS.has_value()) {
        // HAVE: dh_dP_WS
        // WANT: dh_dP_WB and dh_dP_BS
        // P_WS = P_WB * P_BS

        // P_WB depends on spline coeffieicnts in known manner..

        // add blocks...
      }

      if (dh_dv_S.has_value()) {
        // HAVE: dh_dv_S
        // WANT: dh_dv_B, dh_dP_BS
        // v_B = P_BS.Ad() * v_S

        // dh_dv_B depends on spline coefficients in complicated manner..

        // add blocks...
      }

      if (dh_da_S.has_value()) {
        // HAVE: dh_da_S
        // WANT: dh_da_B, dh_dP_BS
        // a_B = P_BS.Ad() * a_S

        // dh_da_B depends on spline coefficients in complicated manner..

        // add blocks...
      }
    }

    // intrinsics derivatives
    const auto dh_d_intr = sample->dh_dintr(vars);
    if (dh_d_intr.has_value()) {
      Eigen::Index row = residuals[sample.get()].beg;
      Eigen::Index col = vars_sensor[sample->sensor().get()].beg;

      // TODO need something to only add active rows...

      // add_block(J, row, col, dh_d_intr.value());
    }

    // local derivatives
    const auto dh_d_local = sample->dh_dlocal(vars);
    if (dh_d_local.has_value()) {
      Eigen::Index row = residuals[sample.get()].beg;
      Eigen::Index col = vars_sample[sample.get()].beg;

      // TODO need something to only add active rows...

      // add_block(J, row, col, dh_d_local.value());
    }
  }
}

}  // namespace smooth::calib
