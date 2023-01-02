// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/measurements/measurement.hpp"

#include <random>
#include <ranges>

#include <fmt/format.h>

#include "../../common.hpp"

namespace smooth::calib {

Measurement::Measurement(
  std::shared_ptr<const Sensor> sensor,
  double t_S,
  const VecXd & y,
  const MatXd & sqrt_inf,
  std::shared_ptr<const Var<VecXd>> extravar)
    : KinematicResidual(), m_sensor(std::move(sensor)), m_t_S(t_S), m_y(y), m_sqrt_inf(sqrt_inf),
      m_extravar(std::move(extravar))
{
  if (m_y.size() != m_sqrt_inf.cols() || m_y.size() != m_sqrt_inf.rows()) {
    throw std::invalid_argument(
      fmt::format("got y of size {} and sqrt_inf of size {}x{}", m_y.size(), m_sqrt_inf.rows(), m_sqrt_inf.rows()));
  }
}

Measurement::~Measurement() = default;

Eigen::Index Measurement::n_y() const { return static_cast<Eigen::Index>(m_y.size()); }

std::pair<double, double> Measurement::t_lim() const { return std::make_pair(m_t_S, m_t_S); }

std::vector<const VarBase *> Measurement::variables_nonkinematic() const
{
  std::vector<const VarBase *> ret{m_sensor->t_BS().get(), m_sensor->P_BS().get(), m_sensor->intr().get()};
  if (m_extravar != nullptr) { ret.push_back(m_extravar.get()); }
  return ret;
}

VecXd Measurement::operator()(const VariableManager & vm) const
{
  const auto & var_P_BS = vm.get_val<SE3d>(m_sensor->P_BS().get());
  const auto & var_t_BS = vm.get_val<double>(m_sensor->t_BS().get());
  const auto & var_intr = vm.get_val<VecXd>(m_sensor->intr().get());

  const auto Ad_SB = var_P_BS.inverse().Ad();

  const auto [P_WB, v_B, a_B] = m_trajectory->operator()<2>(vm.get_var_values(), var_t_BS + m_t_S);

  const EvalData data{
    .kin =
      {
        .t_S  = m_t_S,
        .P_WS = P_WB * var_P_BS,
        .v_S  = Ad_SB * v_B,
        .a_S  = Ad_SB * a_B,
      },
    .intr  = var_intr,
    .extra = m_extravar ? vm.get_val<VecXd>(m_extravar.get()) : VecXd::Zero(0),
  };

  return m_sqrt_inf * (this->h(data) - m_y);
}

std::vector<Residual::JacobianBlock> Measurement::Jblocks(const VariableManager & vm) const
{
  const auto & var_P_BS = vm.get_val<SE3d>(m_sensor->P_BS().get());
  const auto & var_t_BS = vm.get_val<double>(m_sensor->t_BS().get());
  const auto & var_intr = vm.get_val<VecXd>(m_sensor->intr().get());

  const auto Ad_SB = var_P_BS.inverse().Ad();

  const auto [P_WB, v_B, a_B, j_B] = m_trajectory->operator()<3>(vm.get_var_values(), var_t_BS + m_t_S);

  const auto xs_var = m_trajectory->underlying_vars(var_t_BS + m_t_S);
  const auto xs_dof = static_cast<Eigen::Index>(m_trajectory->underlying_dofs(var_t_BS + m_t_S));
  const auto [dP_WB_dxs, dv_B_dxs, da_B_dxs] = m_trajectory->dx_dxs<2>(vm.get_var_values(), var_t_BS + m_t_S);

  const EvalData data{
    .kin =
      {
        .t_S  = m_t_S,
        .P_WS = P_WB * var_P_BS,
        .v_S  = Ad_SB * v_B,
        .a_S  = Ad_SB * a_B,
      },
    .intr  = var_intr,
    .extra = m_extravar ? vm.get_val<VecXd>(m_extravar.get()) : VecXd::Zero(0),
  };

  const auto dh_dP_WS  = this->dh_dPS(data);
  const auto dh_dv_S   = this->dh_dvS(data);
  const auto dh_da_S   = this->dh_daS(data);
  const auto dh_dintr  = this->dh_dintr(data);
  const auto dh_dextra = this->dh_dextra(data);

  std::optional<MatXd> dh_dP_BS{};
  std::optional<MatXd> dh_dP_WB{};
  std::optional<MatXd> dh_dv_B{};
  std::optional<MatXd> dh_da_B{};

  const Eigen::Index ny = static_cast<Eigen::Index>(n_y());

  if (dh_dP_WS.has_value()) {
    // P_WS = P_WB * P_BS
    // <==> dh_dP_BS = dh_dP_WS,
    //      dh_dP_WB = dh_dP_WS * Ad_SB
    dh_dP_BS = dh_dP_BS.value_or(MatXd::Zero(ny, 6)) + *dh_dP_WS;
    dh_dP_WB = *dh_dP_WS * Ad_SB;
  }

  if (dh_dv_S.has_value()) {
    // v_S = Ad_SB * v_B
    // d (Ad_X b)_X = -ad_(Ad_X b) * Ad_X,
    // ==> d (Ad_{P_SB} v_B)_{P_SB} = -ad_{Ad_{P_SB} v_B} Ad_{P_SB} = -ad_{v_S} Ad_{P_SB}
    // ==> d (Ad_{P_SB} v_B)_{P_BS} = -ad_{v_S} Ad_{P_SB} * (-Ad_{P_BS}) = ad_{v_S}      [inverse]
    dh_dP_BS = dh_dP_BS.value_or(MatXd::Zero(ny, 6)) + *dh_dv_S * ad<SE3d>(data.kin.v_S);
    dh_dv_B  = *dh_dv_S * Ad_SB;
  }

  if (dh_da_S.has_value()) {
    // a_S = Ad_SB * a_B
    dh_dP_BS = dh_dP_BS.value_or(MatXd::Zero(ny, 6)) + *dh_da_S * ad<SE3d>(data.kin.a_S);
    dh_da_B  = *dh_da_S * Ad_SB;
  }

  /// ADD KINEMATICS DERIVATIVES

  std::optional<MatXd> dh_dxs{};
  std::optional<MatXd> dh_dt_BS{};

  if (dh_dP_WB.has_value()) {
    dh_dxs   = dh_dxs.value_or(MatXd::Zero(ny, xs_dof)) + *dh_dP_WB * dP_WB_dxs;
    dh_dt_BS = dh_dt_BS.value_or(MatXd::Zero(ny, 1)) + *dh_dP_WB * v_B;
  }

  if (dh_dv_B.has_value()) {
    dh_dxs   = dh_dxs.value_or(MatXd::Zero(ny, xs_dof)) + *dh_dv_B * dv_B_dxs;
    dh_dt_BS = dh_dt_BS.value_or(MatXd::Zero(ny, 1)) + *dh_dv_B * a_B;
  }

  if (dh_da_B.has_value()) {
    dh_dxs   = dh_dxs.value_or(MatXd::Zero(ny, xs_dof)) + *dh_da_B * da_B_dxs;
    dh_dt_BS = dh_dt_BS.value_or(MatXd::Zero(ny, 1)) + *dh_da_B * j_B;
  }

  std::vector<Residual::JacobianBlock> res;

  if (dh_dxs.has_value()) {
    // TODO: should be in TrajectoryVar base class
    Eigen::Index dof = 0u;
    for (auto i = 0u; i < xs_var.size(); ++i) {
      const auto dof_i = xs_var.at(i)->dof();
      res.push_back(JacobianBlock{
        .var = xs_var.at(i),
        .J   = m_sqrt_inf * dh_dxs->middleCols(dof, dof_i),
      });
      dof += dof_i;
    }
  }

  if (dh_dt_BS.has_value()) {
    res.push_back(JacobianBlock{.var = m_sensor->t_BS().get(), .J = m_sqrt_inf * *dh_dt_BS});
  }

  /// ADD EXSTRINSIC DERIVATIVES

  if (dh_dP_BS.has_value()) {
    res.push_back(JacobianBlock{.var = m_sensor->P_BS().get(), .J = m_sqrt_inf * dh_dP_BS.value()});
  }

  /// ADD INTRINSIC DERIVATIVES

  if (dh_dintr.has_value()) {
    res.push_back(JacobianBlock{.var = m_sensor->intr().get(), .J = m_sqrt_inf * dh_dintr.value()});
  }

  /// ADD EXTRA DERIVATIVES

  if (dh_dextra.has_value()) {
    res.push_back(JacobianBlock{.var = m_extravar.get(), .J = m_sqrt_inf * dh_dextra.value()});
  }

  return res;
}

std::optional<MatXd> Measurement::dh_dPS(const EvalData &) const { return {}; }

std::optional<MatXd> Measurement::dh_dvS(const EvalData &) const { return {}; }

std::optional<MatXd> Measurement::dh_daS(const EvalData &) const { return {}; }

std::optional<MatXd> Measurement::dh_dintr(const EvalData &) const { return {}; }

std::optional<MatXd> Measurement::dh_dextra(const EvalData &) const { return {}; }

void Measurement::sample_inplace(
  const EvalData::Kinematics & kin, const VecXd & std, std::default_random_engine & eng, const VecXd & std_store)
{
  if (n_y() != static_cast<Eigen::Index>(std.size())) { throw std::runtime_error("Invalid noise size"); }

  EvalData data{
    .kin   = kin,
    .intr  = m_sensor->intr()->prior_val(),
    .extra = m_extravar ? m_extravar->prior_val() : Eigen::VectorXd::Zero(0),
  };

  static std::normal_distribution<> dist;

  const Eigen::VectorXd noise =
    std.asDiagonal() * Eigen::VectorXd(std.size()).unaryExpr([&](auto) { return dist(eng); });

  m_t_S      = kin.t_S;
  m_y        = h(data) + noise;
  m_sqrt_inf = std_store.cwiseMax(1e-10).cwiseInverse().asDiagonal();
}

void Measurement::sample_inplace(const EvalData::Kinematics & kin, const VecXd & std, std::default_random_engine & eng)
{
  sample_inplace(kin, std, eng, std);
}

}  // namespace smooth::calib
