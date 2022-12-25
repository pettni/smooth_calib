// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/ndt_residual.hpp"

#include <ranges>

#include <fmt/format.h>
#include <open3d/geometry/KDTreeFlann.h>
#include <open3d/geometry/PointCloud.h>
#include <smooth/detail/utils.hpp>
#include <spdlog/spdlog.h>

#include "../common.hpp"
#include "smooth/calib/math/statistics.hpp"
#include "smooth/calib/math/utils.hpp"

using namespace std::views;

namespace smooth::calib {

using Vec3d = Eigen::Vector3d;
using Vec3i = Eigen::Vector3<Eigen::Index>;

struct DerivTuple
{
  Eigen::Matrix<double, 3, 1> dp_dt_BS;
  Eigen::Matrix<double, 3, 6> dp_dP_BS;
  Eigen::Matrix<double, 3, 6 * (kSplDeg + 1)> dp_dxs;
  std::vector<const VarBase *> xs_var;
};

std::vector<std::shared_ptr<Residual>> NdtResidual::Config::create_residuals(
  const std::chrono::nanoseconds t0, const DataMap & datasets, const SensorMap & sensors) const
{
  auto sensor_obj          = std::dynamic_pointer_cast<const Lidar>(sensors.at(sensor));
  const auto & dataset_obj = std::get<TypedTimeSeries<Vec3d>>(datasets.at(dataset));

  std::vector<NdtResidual::StampedPoint> pcl;

  for (const auto & sample : dataset_obj) {
    const double t_dbl = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t0).count();
    pcl.push_back(NdtResidual::StampedPoint{t_dbl, sample.y});
  }

  return {std::make_shared<NdtResidual>(sensor_obj, pcl, settings)};
}

NdtResidual::NdtResidual(
  std::shared_ptr<const Lidar> sensor,
  const std::vector<StampedPoint> & pcl_dynamic,
  const std::vector<Eigen::Vector3d> & pcl_static,
  const Settings & settings)
    : KinematicResidual(), m_settings(settings), m_sensor(sensor), m_pcl_dynamic(pcl_dynamic), m_pcl_static(pcl_static)
{
  std::ranges::sort(m_pcl_dynamic, {}, &StampedPoint::t_S);

  if (m_pcl_dynamic.size() < 2) { throw std::runtime_error("Pointcloud size less than 2"); }

  for (const auto & pt : m_pcl_dynamic) {
    if (!pt.p_S.array().isFinite().all()) {
      throw std::invalid_argument(
        fmt::format("NdtResidual points must be finite, got [{}, {}, {}]", pt.p_S.x(), pt.p_S.y(), pt.p_S.z()));
    }
  }

  const auto [pmin, pmax]  = std::ranges::minmax_element(m_pcl_dynamic, {}, &StampedPoint::t_S);
  std::tie(m_tmin, m_tmax) = {pmin->t_S, pmax->t_S};

  // create geometry
  auto sta_range = pcl_static;
  auto dyn_range = m_pcl_dynamic | transform([](const StampedPoint & pt) -> Eigen::Vector3d { return pt.p_S; });

  std::vector<Eigen::Vector3d> pcl;
  std::copy(std::ranges::begin(dyn_range), std::ranges::end(dyn_range), std::back_inserter(pcl));
  std::copy(std::ranges::begin(sta_range), std::ranges::end(sta_range), std::back_inserter(pcl));

  auto geometry = std::make_shared<open3d::geometry::PointCloud>(pcl);
  geometry->PaintUniformColor({0., 0., 0.});
  for (auto i = 0u; i < m_pcl_dynamic.size(); ++i) { geometry->colors_.at(i) = {0., 1., 0.}; }
  m_geometry = geometry;

  spdlog::trace("Created NDT residual with {} points", m_pcl_dynamic.size());
}

NdtResidual::NdtResidual(
  std::shared_ptr<const Lidar> sensor, const std::vector<StampedPoint> & pcl_dynamic, const Settings & settings)
    : NdtResidual(sensor, pcl_dynamic, {}, settings)
{}

Eigen::Index NdtResidual::n_y() const
{
  return static_cast<Eigen::Index>(1 + m_pcl_dynamic.size() / m_settings.pt_separation);
}

std::pair<double, double> NdtResidual::t_lim() const { return {m_tmin, m_tmax}; }

std::vector<const VarBase *> NdtResidual::variables_nonkinematic() const
{
  return {m_sensor->P_BS().get(), m_sensor->t_BS().get()};
}

Eigen::VectorXd NdtResidual::operator()(const VariableManager & vm) const
{
  using namespace std::ranges;

  const auto lam_sm_idx = m_settings.use_second_eigenvalue ? 1 : 0;

  Eigen::VectorXd r = Eigen::VectorXd::Zero(n_y());

  const auto visitor = [&](auto row, range auto ps_dyn, range auto, range auto ps_stat) {
    // can this be avoided?
    std::vector<Vec3d> ps;
    std::copy(begin(ps_dyn), end(ps_dyn), std::back_inserter(ps));
    std::copy(begin(ps_stat), end(ps_stat), std::back_inserter(ps));

    const auto [n, mu, S] = covariance(ps);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(S);
    const double lam_sm = solver.eigenvalues()(lam_sm_idx);
    const double lam_lg = solver.eigenvalues()(2);

    if (lam_sm >= 0 && lam_lg > 0) { r(row) = lam_sm / lam_lg; }
  };

  iterate(vm, visitor);

  const double scaling = calculate_scaling();
  return scaling * r;
}

std::vector<Residual::JacobianBlock> NdtResidual::Jblocks(const VariableManager & vm) const
{
  using namespace std::ranges;

  const auto lam_sm_idx = m_settings.use_second_eigenvalue ? 1 : 0;

  std::vector<JacobianBlock> blocks;

  const auto visitor = [&](auto row, range auto ps_dyn, range auto dps_dyn, range auto ps_stat) {
    // can this be avoided?
    std::vector<Vec3d> ps;
    std::copy(begin(ps_dyn), end(ps_dyn), std::back_inserter(ps));
    std::copy(begin(ps_stat), end(ps_stat), std::back_inserter(ps));

    const auto [lam_sm, dlam_sm_dps] = dlambda_dps(ps, lam_sm_idx);
    const auto [lam_lg, dlam_lg_dps] = dlambda_dps(ps, 2);

    if (lam_sm >= 0 && lam_lg > 0) {
      for (const auto & [dlam_sm_dp, dlam_lg_dp, dp] : utils::zip(dlam_sm_dps, dlam_lg_dps, dps_dyn)) {
        const Eigen::Matrix<double, 1, 3> dr_dp = (dlam_sm_dp * lam_lg - dlam_lg_dp * lam_sm) / (lam_lg * lam_lg);

        const Eigen::Matrix<double, 1, 1> dr_dt_BS               = dr_dp * dp.dp_dt_BS;
        const Eigen::Matrix<double, 1, 6> dr_dP_BS               = dr_dp * dp.dp_dP_BS;
        const Eigen::Matrix<double, 1, 6 * (kSplDeg + 1)> dr_dxs = dr_dp * dp.dp_dxs;

        blocks.push_back({.var = m_sensor->P_BS().get(), .J = dr_dP_BS, .row0 = row});
        blocks.push_back({.var = m_sensor->t_BS().get(), .J = dr_dt_BS, .row0 = row});
        for (auto i = 0u; i < kSplDeg + 1; ++i) {
          blocks.push_back({.var = dp.xs_var[i], .J = dr_dxs.middleCols<6>(i * 6), .row0 = row});
        }
      }
    }
  };

  iterate(vm, visitor);

  const double scaling = calculate_scaling();
  for (auto & block : blocks) { block.J *= scaling; }
  return blocks;
}

std::shared_ptr<open3d::geometry::Geometry3D> NdtResidual::get_geometry() const { return m_geometry; }

void NdtResidual::update_geometry(const VariableManager & vm) const
{
  auto pointcloud = std::dynamic_pointer_cast<open3d::geometry::PointCloud>(m_geometry);

  const auto P_BS = vm.get_val<SE3d>(m_sensor->P_BS().get());
  const auto t_BS = vm.get_val<double>(m_sensor->t_BS().get());

  if (m_pcl_static.size() + m_pcl_dynamic.size() != pointcloud->points_.size()) {
    throw std::runtime_error("NdtResidual::update_geometry: Pointcloud size disagreement");
  }
  for (auto i = 0u; i < m_pcl_dynamic.size(); ++i) {
    const SE3d P_WB        = m_trajectory->operator()(vm, t_BS + m_pcl_dynamic[i].t_S);
    const Vec3d p_A        = P_WB * P_BS * m_pcl_dynamic[i].p_S;
    pointcloud->points_[i] = p_A;
  }
}

double NdtResidual::calculate_scaling() const
{
  const std::size_t num_residuals = m_pcl_dynamic.size() / m_settings.pt_separation;
  return 1. / static_cast<double>(num_residuals);
}

struct PointCloudAdaptor
{
  const std::vector<Vec3d> & pts;

  inline size_t kdtree_get_point_count() const { return pts.size(); }

  inline double kdtree_get_pt(const size_t idx, const size_t dim) const
  {
    return pts.at(idx)(static_cast<Eigen::Index>(dim));
  }

  template<class BBOX>
  bool kdtree_get_bbox(BBOX & /* bb */) const
  {
    return false;
  }
};

void NdtResidual::iterate(const VariableManager & vm, auto && visitor) const
{
  const auto P_BS = vm.get_val<SE3d>(m_sensor->P_BS().get());
  const auto t_BS = vm.get_val<double>(m_sensor->t_BS().get());

  const auto pcl_transformer = [&](const NdtResidual::StampedPoint & x) -> Vec3d {
    const SE3d P_WB = m_trajectory->operator()(vm, t_BS + x.t_S);
    const SE3d P_WS = P_WB * P_BS;
    return P_WS * x.p_S;
  };

  const auto pcl_transformer_deriv = [&](const NdtResidual::StampedPoint & x) -> DerivTuple {
    Tangent<SE3d> v_B;
    const auto P_WB   = m_trajectory->operator()(vm, t_BS + x.t_S, v_B);
    const auto xs_var = m_trajectory->atomic_var_ptrs(t_BS + x.t_S);

    const SE3d P_WS                            = P_WB * P_BS;
    const Eigen::Matrix<double, 3, 6> dp_dP_WS = P_WS.dr_action(x.p_S);

    const Eigen::Matrix<double, 3, 6> dp_dP_WB = dp_dP_WS * Ad(P_BS.inverse());

    // w.r.t t_BS
    const Eigen::Matrix<double, 3, 1> dp_dt_BS = dp_dP_WB * v_B;

    // w.r.t. P_BS
    const Eigen::Matrix<double, 3, 6> dp_dP_BS = dp_dP_WS;

    // w.r.t. xs
    const auto dP_WB_dxs                                     = m_trajectory->dx_dxs(vm, t_BS + x.t_S);
    const Eigen::Matrix<double, 3, 6 * (kSplDeg + 1)> dp_dxs = dp_dP_WB * dP_WB_dxs;

    return DerivTuple{
      .dp_dt_BS = dp_dt_BS,
      .dp_dP_BS = dp_dP_BS,
      .dp_dxs   = dp_dxs,
      .xs_var   = std::vector(xs_var.begin(), xs_var.end()),
    };
  };

  auto pcl_dyn_W_range = m_pcl_dynamic | transform(pcl_transformer);
  const std::vector<Vec3d> pcl_dyn_W{std::ranges::begin(pcl_dyn_W_range), std::ranges::end(pcl_dyn_W_range)};

  const auto pcl_static_size = m_pcl_static.size();
  const auto pcl_size        = m_settings.bipartite ? pcl_static_size : pcl_static_size + m_pcl_dynamic.size();

  Eigen::MatrixXd matrix_data(3, pcl_size);
  Eigen::Index insert_col = 0;
  for (const auto & x : m_pcl_static) { matrix_data.col(insert_col++) = x; }
  if (!m_settings.bipartite) {
    for (const auto & x : pcl_dyn_W) { matrix_data.col(insert_col++) = x; }
  }

  open3d::geometry::KDTreeFlann kd_tree(matrix_data);

  std::vector<int> ret_index(m_settings.num_nns);
  std::vector<double> ret_sqdist(m_settings.num_nns);

  auto cntr = 0;

  for (std::size_t i = 0u; i < m_pcl_dynamic.size(); i += std::max<std::size_t>(1, m_settings.pt_separation)) {
    kd_tree.SearchKNN(pcl_dyn_W.at(i), static_cast<int>(m_settings.num_nns), ret_index, ret_sqdist);

    const auto sta_idx_filter = [pcl_static_size](std::size_t idx) { return idx < pcl_static_size; };
    const auto dyn_idx_filter = [pcl_static_size](std::size_t idx) { return idx >= pcl_static_size; };

    const auto sta_get = [this](std::size_t idx) { return m_pcl_static.at(idx); };
    const auto dyn_get = [this, pcl_static_size](std::size_t idx) { return m_pcl_dynamic.at(idx - pcl_static_size); };

    auto static_point_view  = ret_index | filter(sta_idx_filter) | transform(sta_get);
    auto dynamic_point_view = ret_index | filter(dyn_idx_filter) | transform(dyn_get);

    visitor(
      cntr,
      dynamic_point_view | transform(pcl_transformer),
      dynamic_point_view | transform(pcl_transformer_deriv),
      static_point_view);

    ++cntr;
  }
}

}  // namespace smooth::calib
