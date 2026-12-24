// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/ndt_residual.hpp"

#include <ranges>

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <fmt/format.h>
#include <open3d/geometry/KDTreeFlann.h>
#include <open3d/geometry/PointCloud.h>
#include <smooth/detail/utils.hpp>
#include <spdlog/spdlog.h>

#include "smooth/calib/algebra/trajs/constant_impl.hpp"
#include "smooth/calib/math/statistics.hpp"
#include "smooth/calib/math/utils.hpp"

using namespace std::views;

namespace smooth::calib {

NdtResidual::NdtResidual(
  std::shared_ptr<const Lidar> lidar,
  const std::vector<StampedPoint> & pcl_dynamic,
  const std::vector<Eigen::Vector3d> & pcl_static,
  const Settings & settings)
    : Residual(), m_settings(settings), m_pcl_dynamic(pcl_dynamic), m_pcl_static(pcl_static)
{
  if (m_settings.pt_separation < 1) { throw std::invalid_argument("pt_separation must be >= 1"); }
  if (m_settings.bipartite && (m_settings.num_nns < 3 || pcl_static.size() < 3)) {
    throw std::invalid_argument("Bipartite plane fitting requires at least three static neighbors");
  }
  if (m_settings.bipartite && m_settings.use_second_eigenvalue) {
    throw std::invalid_argument("Bipartite plane fitting does not support use_second_eigenvalue");
  }

  std::ranges::sort(m_pcl_dynamic, {}, &StampedPoint::t_S);

  if (m_pcl_dynamic.size() < 2) { throw std::runtime_error("Pointcloud size less than 2"); }

  for (const auto & pt : m_pcl_dynamic) {
    if (!pt.p_S.array().isFinite().all()) {
      throw std::invalid_argument(
        fmt::format("NdtResidual points must be finite, got [{}, {}, {}]", pt.p_S.x(), pt.p_S.y(), pt.p_S.z()));
    }
  }

  // extract variables for all dynamic points and register them
  for (const auto & pt : pcl_dynamic) {
    if (!m_P_WSs.contains(pt.t_S)) {
      auto expr = lidar->P_WS(pt.t_S);
      register_static_dep(expr);
      m_P_WSs[pt.t_S] = std::move(expr);
    }
  }

  // create geometry
  auto sta_range = pcl_static;
  auto dyn_range = m_pcl_dynamic | transform([](const StampedPoint & pt) -> Eigen::Vector3d { return pt.p_S; });

  std::vector<Eigen::Vector3d> pcl;
  std::copy(std::ranges::begin(dyn_range), std::ranges::end(dyn_range), std::back_inserter(pcl));
  std::copy(std::ranges::begin(sta_range), std::ranges::end(sta_range), std::back_inserter(pcl));

  auto geometry = std::make_shared<open3d::geometry::PointCloud>(pcl);
  geometry->PaintUniformColor({0., 0., 0.});
  for (auto i = 0u; i < m_pcl_dynamic.size(); ++i) { geometry->colors_.at(i) = {0., 1., 0.}; }
  m_geometry = std::move(geometry);

  spdlog::trace("Created NDT residual with {} points", m_pcl_dynamic.size());
}

NdtResidual::NdtResidual(
  std::shared_ptr<const Lidar> sensor, const std::vector<StampedPoint> & pcl_dynamic, const Settings & settings)
    : NdtResidual(sensor, pcl_dynamic, {}, settings)
{}

std::vector<std::unique_ptr<Residual>>
NdtResidual::Create(const NdtResidual::Config & config, const Residual::FactoryArg & args)
{
  const auto & dataset_var = args.data.at(config.dataset);
  const auto & sensor_ptr  = args.sensors.at(config.lidar);

  const auto typed_dataset    = std::get<TypedTimeSeries<Vec3d>>(dataset_var);
  const auto typed_sensor_ptr = std::dynamic_pointer_cast<const Lidar>(sensor_ptr);

  std::vector<StampedPoint> pcl;
  for (const auto & sample : typed_dataset) {
    const auto t_rel = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - args.t_ref).count();
    pcl.push_back(StampedPoint{
      .t_S = t_rel,
      .p_S = sample.y,
    });
  }

  std::vector<std::unique_ptr<Residual>> ret(1);
  ret[0] = std::make_unique<NdtResidual>(typed_sensor_ptr, pcl, config.settings);
  return ret;
}

Eigen::Index NdtResidual::dof() const
{
  return static_cast<Eigen::Index>(1 + (m_pcl_dynamic.size() - 1) / m_settings.pt_separation);
}

std::shared_ptr<open3d::geometry::Geometry3D> NdtResidual::get_geometry() const { return m_geometry; }

void NdtResidual::update_geometry(const ValueMap & ys) const
{
  auto pointcloud = std::dynamic_pointer_cast<open3d::geometry::PointCloud>(m_geometry);

  if (m_pcl_static.size() + m_pcl_dynamic.size() != pointcloud->points_.size()) {
    throw std::runtime_error("NdtResidual::update_geometry: Pointcloud size disagreement");
  }
  for (auto i = 0u; i < m_pcl_dynamic.size(); ++i) {
    const auto & expr      = m_P_WSs.at(m_pcl_dynamic[i].t_S);
    const SE3d & P_WS      = ys.at(expr.get()).get<SE3d>();
    pointcloud->points_[i] = P_WS * m_pcl_dynamic[i].p_S;
  }
}

void NdtResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto lam_sm_idx = m_settings.use_second_eigenvalue ? 1 : 0;

  // set residual and derivatives to zero
  x.setZero(dof());
  if (dx_das.has_value()) { dx_das->get().set_zero(); }

  // number of points in kdtree
  const auto n_sta = m_pcl_static.size();
  const auto n_tot = m_settings.bipartite ? n_sta : n_sta + m_pcl_dynamic.size();

  // transform all point clouds
  std::vector<Eigen::Vector3d> pcl_W_dyn(m_pcl_dynamic.size());
  for (auto i = 0u; i < m_pcl_dynamic.size(); ++i) {
    const double t_S  = m_pcl_dynamic[i].t_S;
    const auto & P_WS = ys.at(m_P_WSs.at(t_S).get()).get<SE3d>();
    pcl_W_dyn[i]      = P_WS * m_pcl_dynamic[i].p_S;
  }

  // build matrix for kd tree input
  Eigen::MatrixXd matrix_data(3, n_tot);
  Eigen::Index insert_col = 0;
  for (const auto & pt_W : m_pcl_static) { matrix_data.col(insert_col++) = pt_W; }
  if (!m_settings.bipartite) {
    for (auto i = 0u; i < m_pcl_dynamic.size(); ++i) { matrix_data.col(insert_col++) = pcl_W_dyn[i]; }
  }

  // create kd tree
  open3d::geometry::KDTreeFlann kd_tree(matrix_data);
  open3d::geometry::KDTreeSearchParamKNN kd_search(static_cast<int>(m_settings.num_nns));

  // iterate over query points
  std::vector<int> ret_index(m_settings.num_nns);
  std::vector<double> ret_sqdist(m_settings.num_nns);

  std::vector<std::size_t> idx_sta, idx_dyn;
  idx_sta.reserve(m_settings.num_nns);
  idx_dyn.reserve(m_settings.num_nns);

  Eigen::Index x_idx = 0;
  for (std::size_t i = 0u; i < m_pcl_dynamic.size(); i += m_settings.pt_separation, ++x_idx) {
    // NN neighbor around i:th dynamic point
    kd_tree.Search(pcl_W_dyn[i], kd_search, ret_index, ret_sqdist);

    // separate static and dynamic NN points
    idx_sta.clear();
    idx_dyn.clear();
    for (auto k_int : ret_index) {
      const auto k = static_cast<std::size_t>(k_int);
      if (k < n_sta) {
        idx_sta.push_back(k);
      } else {
        idx_dyn.push_back(k - n_sta);
      }
    }

    // ranges that contain selected NN points
    auto pts_sta = idx_sta | transform([this](std::size_t k) { return m_pcl_static[k]; });
    auto pts_dyn = idx_dyn | transform([&](std::size_t k) { return pcl_W_dyn[k]; });

    // covariance of the NN points
    const auto [n, mu, S] = covariance(pts_dyn, pts_sta);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(S);
    const double lam_sm = solver.eigenvalues()(lam_sm_idx);
    const double lam_lg = solver.eigenvalues()(2);

    if (m_settings.bipartite) {
      // A repeated smallest eigenvalue leaves the plane normal undetermined.
      if (solver.eigenvalues()(1) - lam_sm <= Eigen::NumTraits<double>::dummy_precision() * lam_lg) {
        continue;
      }

      Vec3d normal = solver.eigenvectors().col(0);
      Eigen::Index dominant;
      normal.cwiseAbs().maxCoeff(&dominant);
      if (normal(dominant) < 0) { normal = -normal; }
      x(x_idx) = normal.dot(pcl_W_dyn[i] - mu);

      if (dx_das.has_value()) {
        const auto & pt   = m_pcl_dynamic[i];
        const auto & expr = m_P_WSs.at(pt.t_S);
        const auto & P_WS = ys.at(expr.get()).get<SE3d>();
        dys_das->get().add_with_chain_rule_row(
          dx_das->get(), expr.get(), x_idx, P_WS.dr_action(pt.p_S).transpose() * normal);
      }
    } else if (lam_sm >= 0 && lam_lg > 0) {
      // residual value
      x(x_idx) = lam_sm / lam_lg;

      // derivatives
      if (dx_das.has_value()) {
        assert(dys_das.has_value());
        // derivatives of eigenvalues w.r..t dynamic pts
        // TODO compute directly using formulas in dlambda_dps
        const auto [_, dlam_sm_dps_dyn]  = dlambda_dps(pts_dyn, pts_sta, lam_sm_idx);
        const auto [__, dlam_lg_dps_dyn] = dlambda_dps(pts_dyn, pts_sta, 2);

        for (auto j = 0u; j < idx_dyn.size(); ++j) {
          const auto & t_S  = m_pcl_dynamic[idx_dyn[j]].t_S;
          const auto & p_S  = m_pcl_dynamic[idx_dyn[j]].p_S;
          const auto & expr = m_P_WSs.at(t_S);
          const auto & P_WS = ys.at(expr.get()).get<SE3d>();

          const auto & dlam_sm_dp                 = dlam_sm_dps_dyn[j];
          const auto & dlam_lg_dp                 = dlam_lg_dps_dyn[j];
          const Eigen::Matrix<double, 1, 3> dr_dp = (dlam_sm_dp * lam_lg - dlam_lg_dp * lam_sm) / (lam_lg * lam_lg);

          const Eigen::Matrix<double, 3, 6> dp_dP_WS = P_WS.dr_action(p_S);
          const Eigen::Matrix<double, 1, 6> dr_dP_WS = dr_dp * dp_dP_WS;

          dys_das->get().add_with_chain_rule_row(dx_das->get(), expr.get(), x_idx, dr_dP_WS);
        }
      }
    }
  }
}

}  // namespace smooth::calib

BOOST_HANA_ADAPT_STRUCT(smooth::calib::NdtResidual::Settings, num_nns, pt_separation, use_second_eigenvalue, bipartite);

CALIB_RESIDUAL_REGISTER("!ndt", smooth::calib::NdtResidual);
