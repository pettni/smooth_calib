#include "smooth/calib/simple_measurement.hpp"

#include <smooth/spline/cumulative_spline.hpp>

#include <ranges>

namespace smooth::calib {

SimpleMeasurement::SimpleMeasurement(
  std::shared_ptr<const Sensor> sensor,
  double t_S,
  const VecX & y,
  const MatX & sqrt_inf,
  std::shared_ptr<const Var<VecX>> extravar)
    : Residual(), m_sensor(sensor), m_t_S(t_S), m_y(y), m_sqrt_inf(sqrt_inf), m_extravar(extravar)
{
  if (m_y.size() != m_sqrt_inf.size()) {
    throw std::invalid_argument("y and sqrt_inf must have same size");
  }
}

SimpleMeasurement::~SimpleMeasurement() = default;

int SimpleMeasurement::n_y() const { return static_cast<int>(m_y.size()); }

std::optional<std::pair<double, double>> SimpleMeasurement::t_lim() const
{
  return std::make_pair(m_t_S, m_t_S);
}

std::vector<const VarBase *> SimpleMeasurement::variables() const
{
  std::vector<const VarBase *> ret{
    &m_sensor->t_BS(),
    &m_sensor->P_BS(),
    &m_sensor->intr(),
  };
  if (m_extravar != nullptr) { ret.push_back(m_extravar.get()); }
  return ret;
}

static constexpr auto cum_basis_pre =
  polynomial_cumulative_basis<PolynomialBasis::Bspline, kSplineDeg, double>();

inline static const Eigen::Map<
  const Eigen::Matrix<double, kSplineDeg + 1, kSplineDeg + 1, Eigen::RowMajor>>
  cum_basis =
    Eigen::Map<const Eigen::Matrix<double, kSplineDeg + 1, kSplineDeg + 1, Eigen::RowMajor>>(
      cum_basis_pre[0].data());

VecX SimpleMeasurement::operator()(const VariableManager & vm) const
{
  const auto & var_P_BS = vm.get_val<SE3d>(&m_sensor->P_BS());
  const auto & var_t_BS = vm.get_val<double>(&m_sensor->t_BS());
  const auto & var_intr = vm.get_val<VecX>(&m_sensor->intr());

  const auto Ad_SB = var_P_BS.inverse().Ad();
  const double t_B = var_t_BS + m_t_S;

  const auto [u, xs_var] = vm.get_kin(t_B);
  const auto getvar = [&vm](const VarBase * ptr) -> const SE3d & { return vm.get_val<SE3d>(ptr); };
  const auto xs     = std::views::transform(xs_var, getvar);

  Tangent<SE3d> v_B, a_B;
  const SE3d P_WB = cspline_eval_gs<kSplineDeg>(xs, cum_basis, u, v_B, a_B);

  EvalData data{
    .kin =
      {
        .t_S  = m_t_S,
        .P_WS = P_WB * var_P_BS,
        .v_S  = Ad_SB * v_B,
        .a_S  = Ad_SB * a_B,
      },
    .intr  = var_intr,
    .extra = m_extravar ? vm.get_val<VecX>(m_extravar.get()) : VecX::Zero(0),
  };

  return m_sqrt_inf * (this->h(data) - m_y);
}

std::vector<Residual::JacobianBlock> SimpleMeasurement::Jblocks(const VariableManager & vm) const
{
  const auto & var_P_BS = vm.get_val<SE3d>(&m_sensor->P_BS());
  const auto & var_t_BS = vm.get_val<double>(&m_sensor->t_BS());
  const auto & var_intr = vm.get_val<VecX>(&m_sensor->intr());

  VecX var_extra = VecX::Zero(0);
  if (m_extravar != nullptr) { var_extra = vm.get_val<VecX>(m_extravar.get()); }

  const auto Ad_SB = var_P_BS.inverse().Ad();
  const double t_B = var_t_BS + m_t_S;

  const auto [u, xs_var] = vm.get_kin(t_B);
  const auto getvar = [&vm](const VarBase * ptr) -> const SE3d & { return vm.get_val<SE3d>(ptr); };
  const auto xs     = std::views::transform(xs_var, getvar);

  Tangent<SE3d> v_B, a_B;
  const SE3d P_WB = cspline_eval_gs<kSplineDeg>(xs, cum_basis, u, v_B, a_B);

  EvalData data{
    .kin =
      {
        .t_S  = m_t_S,
        .P_WS = P_WB * var_P_BS,
        .v_S  = Ad_SB * v_B,
        .a_S  = Ad_SB * a_B,
      },
    .intr  = var_intr,
    .extra = var_extra,
  };

  SplineJacobian<SE3d, kSplineDeg> dv_B_dxs, da_B_dxs;
  const auto dP_WB_dxs = cspline_eval_dg_dgs<kSplineDeg>(xs, cum_basis, u, dv_B_dxs, da_B_dxs);

  const auto dh_dP_WS  = this->dh_dPS(data);
  const auto dh_dv_S   = this->dh_dvS(data);
  const auto dh_da_S   = this->dh_daS(data);
  const auto dh_dintr  = this->dh_dintr(data);
  const auto dh_dextra = this->dh_dextra(data);

  std::optional<Eigen::MatrixXd> dh_dP_BS{};
  std::optional<Eigen::MatrixXd> dh_dP_WB{};
  std::optional<Eigen::MatrixXd> dh_dv_B{};
  std::optional<Eigen::MatrixXd> dh_da_B{};

  if (dh_dP_WS.has_value()) {
    // P_WS = P_WB * P_BS
    // <==> dh_dP_BS = dh_dP_WS,
    //      dh_dP_WB = dh_dP_WS * Ad_SB
    dh_dP_BS = dh_dP_BS.value_or(Eigen::MatrixXd::Zero(n_y(), 6)) + *dh_dP_WS;
    dh_dP_WB = *dh_dP_WS * Ad_SB;
  }

  if (dh_dv_S.has_value()) {
    // v_S = Ad_SB * v_B
    // d (Ad_X b)_X = -ad_(Ad_X b) * Ad_X,
    // ==> d (Ad_{P_SB} v_B)_{P_SB} = -ad_{Ad_{P_SB} v_B} Ad_{P_SB} = -ad_{v_S} Ad_{P_SB}
    // ==> d (Ad_{P_SB} v_B)_{P_BS} = -ad_{v_S} Ad_{P_SB} * (-Ad_{P_BS}) = ad_{v_S}      [inverse]
    dh_dP_BS =
      dh_dP_BS.value_or(Eigen::MatrixXd::Zero(n_y(), 6)) + *dh_dv_S * ad<SE3d>(data.kin.v_S);
    dh_dv_B = *dh_dv_S * Ad_SB;
  }

  if (dh_da_S.has_value()) {
    // a_S = Ad_SB * a_B
    dh_dP_BS =
      dh_dP_BS.value_or(Eigen::MatrixXd::Zero(n_y(), 6)) + *dh_da_S * ad<SE3d>(data.kin.a_S);
    dh_da_B = *dh_da_S * Ad_SB;
  }

  std::vector<Residual::JacobianBlock> res;

  /// ADD KINEMATICS DERIVATIVES

  if (dh_dP_WB.has_value()) {
    // P_WB = spline(t_B) = spline(t_BS + t_S)
    //  ==>  dP_WB_dt_BS = spline'(t_BS + t_S) = spline'(t_B) = v_B
    const Eigen::MatrixXd dh_dxs   = *dh_dP_WB * dP_WB_dxs;
    const Eigen::MatrixXd dh_dt_BS = *dh_dP_WB * v_B;

    for (auto i = 0u; i < xs.size(); ++i) {
      res.push_back(JacobianBlock{
        .var = xs_var[i],
        .J   = m_sqrt_inf * dh_dxs.middleCols<6>(6 * i),
      });
    }
    res.push_back(JacobianBlock{
      .var = &m_sensor->t_BS(),
      .J   = m_sqrt_inf * dh_dt_BS,
    });
  }

  if (dh_dv_B.has_value()) {
    const Eigen::MatrixXd dh_dxs   = *dh_dv_B * dv_B_dxs;
    const Eigen::MatrixXd dh_dt_BS = *dh_dv_B * a_B;

    for (auto i = 0u; i < xs.size(); ++i) {
      res.push_back(JacobianBlock{
        .var = xs_var[i],
        .J   = m_sqrt_inf * dh_dxs.middleCols<6>(6 * i),
      });
    }
    res.push_back(JacobianBlock{
      .var = &m_sensor->t_BS(),
      .J   = m_sqrt_inf * dh_dt_BS,
    });
  }

  if (dh_da_B.has_value()) {
    const Eigen::MatrixXd dh_dxs = *dh_da_B * da_B_dxs;
    for (auto i = 0u; i < xs.size(); ++i) {
      res.push_back(JacobianBlock{
        .var = xs_var[i],
        .J   = m_sqrt_inf * dh_dxs.middleCols<6>(6 * i),
      });
    }

    // TODO don't have snap..
    // const Eigen::MatrixXd dh_t_BS  = *dh_da_B * s_B;
    // res.push_back(JacobianBlock{.idx = var_t_BS.id, .J = dh_dt_BS});
  }

  /// ADD EXSTRINSIC DERIVATIVES

  if (dh_dP_BS.has_value()) {
    res.push_back(JacobianBlock{
      .var = &m_sensor->P_BS(),
      .J   = m_sqrt_inf * dh_dP_BS.value(),
    });
  }

  /// ADD INTRINSIC DERIVATIVES

  if (dh_dintr.has_value()) {
    res.push_back(JacobianBlock{
      .var = &m_sensor->intr(),
      .J   = m_sqrt_inf * dh_dintr.value(),
    });
  }

  /// ADD EXTRA DERIVATIVES

  if (dh_dextra.has_value()) {
    res.push_back(JacobianBlock{
      .var = m_extravar.get(),
      .J   = m_sqrt_inf * dh_dextra.value(),
    });
  }

  return res;
}

std::optional<MatX> SimpleMeasurement::dh_dPS(const EvalData &) const { return {}; }

std::optional<MatX> SimpleMeasurement::dh_dvS(const EvalData &) const { return {}; }

std::optional<MatX> SimpleMeasurement::dh_daS(const EvalData &) const { return {}; }

std::optional<MatX> SimpleMeasurement::dh_dintr(const EvalData &) const { return {}; }

std::optional<MatX> SimpleMeasurement::dh_dextra(const EvalData &) const { return {}; }

void SimpleMeasurement::sample_inplace(const EvalData::Kinematics & kin, const VecX & std)
{
  if (n_y() != std.size()) { throw std::runtime_error("Invalid noise size"); }

  EvalData data{
    .kin   = kin,
    .intr  = m_sensor->intr().prior_val(),
    .extra = m_extravar ? m_extravar->prior_val() : Eigen::VectorXd::Zero(0),
  };

  static std::mt19937 gen{std::random_device{}()};
  static std::normal_distribution<> dist;

  const Eigen::VectorXd noise =
    std.asDiagonal() * Eigen::VectorXd(std.size()).unaryExpr([&](auto) { return dist(gen); });

  m_t_S      = kin.t_S;
  m_y        = h(data) + noise;
  m_sqrt_inf = std.cwiseMax(1e-10).cwiseInverse().asDiagonal();
}

}  // namespace smooth::calib
