// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/ndt_residual.hpp"

#include <ranges>

#include <fmt/format.h>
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

std::vector<std::shared_ptr<Residual>> NdtResidual::Config::create_residuals(
  const std::chrono::nanoseconds t0, const DataMap & datasets, const SensorMap & sensors) const
{
  auto sensor_obj          = std::dynamic_pointer_cast<const Lidar>(sensors.at(sensor));
  const auto & dataset_obj = std::get<TypedTimeSeries<Vec3d>>(datasets.at(dataset));

  std::vector<NdtResidual::Point> pcl;

  for (const auto & sample : dataset_obj) {
    const double t_dbl = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t0).count();
    pcl.push_back(NdtResidual::Point{t_dbl, sample.y});
  }

  return {std::make_shared<NdtResidual>(sensor_obj, pcl, discretization)};
}

/**
 * @brief Multiindex to index.
 *
 * @param ijk multi-index (i, j, k) where i: 0...I-1,  j: 0...J-1,  k: 0...K-1
 * @param IJK grid size (I, J, K).
 *
 * @return index.
 */
std::size_t midx_to_idx(const Vec3i & ijk, const Vec3i & IJK)
{
  if (ijk.minCoeff() < 0 || (ijk.array() >= IJK.array()).any()) {
    throw std::runtime_error(fmt::format(
      "midx_to_idx: ijk=[{}, {}, {}] outside of bounds [{}, {}, {}]",
      ijk.x(),
      ijk.y(),
      ijk.z(),
      IJK.x(),
      IJK.y(),
      IJK.z()));
  }
  return static_cast<std::size_t>(IJK.y() * IJK.z() * ijk.x() + IJK.z() * ijk.y() + ijk.z());
}

/**
 * @brief Point to multi-index.
 *
 * @param pt point (x, y, z).
 * @param IJK grid size (I, J, K).
 *
 * @return multiindex ijk if pt is within bounds, nullopt otherwise.
 */
std::optional<Vec3i> world_to_midx(const Vec3d & pt, const Vec3i & IJK, double res)
{
  const Vec3d origin = (-res / 2) * IJK.cast<double>();

  if ((pt - origin).minCoeff() < 0) { return {}; }
  Vec3i ijk = ((pt - origin) / res).cast<Eigen::Index>();
  if (ijk.x() >= IJK.x() || ijk.y() >= IJK.y() || ijk.z() >= IJK.z()) { return {}; }
  return ijk;
}

NdtResidual::NdtResidual(
  std::shared_ptr<const Lidar> sensor, const std::vector<Point> & pointcloud, const Discretization & discretization)
    : m_sensor(sensor), m_pcl(pointcloud), m_discretization(discretization)
{
  std::ranges::sort(m_pcl, {}, &Point::t_S);

  if (m_pcl.size() < 2) { throw std::runtime_error("Pointcloud size less than 2"); }

  for (const auto & pt : m_pcl) {
    if (!pt.p_S.array().isFinite().all()) {
      throw std::invalid_argument(
        fmt::format("NdtResidual points must be finite, got [{}, {}, {}]", pt.p_S.x(), pt.p_S.y(), pt.p_S.z()));
    }
  }

  const auto [pmin, pmax]  = std::ranges::minmax_element(m_pcl, {}, &Point::t_S);
  std::tie(m_tmin, m_tmax) = {pmin->t_S, pmax->t_S};

  if (m_discretization.Nx <= 1 || m_discretization.Ny <= 1 || m_discretization.Nz <= 1) {
    throw std::invalid_argument("At least two buckets along each dimension needed");
  }

  // create geometry
  auto pt_range = m_pcl | transform([](const Point & pt) -> Eigen::Vector3d { return pt.p_S; });
  m_geometry    = std::make_shared<open3d::geometry::PointCloud>(
    std::vector<Eigen::Vector3d>{std::ranges::begin(pt_range), std::ranges::end(pt_range)});

  spdlog::trace("Created NDT residual with {} points", m_pcl.size());
}

Eigen::Index NdtResidual::n_y() const
{
  if (m_discretization.single) {
    return 1;
  } else {
    return (m_discretization.Nx - 1u) * (m_discretization.Ny - 1u) * (m_discretization.Nz - 1u);
  }
}

Eigen::Index NdtResidual::n_buckets() const { return m_discretization.Nx * m_discretization.Ny * m_discretization.Nz; }

std::pair<double, double> NdtResidual::t_lim() const { return {m_tmin, m_tmax}; }

std::vector<const VarBase *> NdtResidual::variables() const { return {m_sensor->P_BS().get(), m_sensor->t_BS().get()}; }

std::vector<std::vector<NdtResidual::TransformedPoint>> NdtResidual::bucketize(const VariableManager & vm) const
{
  const Vec3i IJK{m_discretization.Nx, m_discretization.Ny, m_discretization.Nz};

  const auto P_BS = vm.get_val<SE3d>(m_sensor->P_BS().get());
  const auto t_BS = vm.get_val<double>(m_sensor->t_BS().get());

  // TRANSFORM POINTS AND ASSIGN TO BUCKETS

  std::vector<std::vector<TransformedPoint>> buckets(static_cast<std::size_t>(n_buckets()));

  // analysis frame A = P_WB0.inverse()
  const auto [P_WB0, xs0_var] = vm.P_WB(t_BS + m_pcl[0].t_S);

  // TODO: optimize by remembering last t_S and only update P_WB if t_S updated
  for (auto i = 0u; i < m_pcl.size(); ++i) {
    const auto [P_WB, xs_var] = vm.P_WB(t_BS + m_pcl[i].t_S);
    const Vec3d p_A           = P_WB0.inverse() * P_WB * P_BS * m_pcl[i].p_S;
    const auto midx           = world_to_midx(p_A, IJK, m_discretization.delta);
    if (midx.has_value()) {
      const auto idx = midx_to_idx(*midx, IJK);
      buckets[idx].push_back({.idx = i, .p_A = p_A});
    }
  }

  return buckets;
}

Eigen::VectorXd NdtResidual::operator()(const VariableManager & vm) const
{
  const double scaling = 1. / (m_discretization.delta * static_cast<double>(n_buckets()));

  const Vec3i IJK{m_discretization.Nx, m_discretization.Ny, m_discretization.Nz};

  const auto buckets = bucketize(vm);

  // Compute density in each 2x2x2 bucket cluster. residual is lowest eigenvalue

  Eigen::VectorXd r = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(n_y()));

  for (auto nx = 0u; nx + 1 < m_discretization.Nx; ++nx) {
    for (auto ny = 0u; ny + 1 < m_discretization.Ny; ++ny) {
      for (auto nz = 0u; nz + 1 < m_discretization.Nz; ++nz) {
        const auto row0     = static_cast<Eigen::Index>(midx_to_idx({nx, ny, nz}, IJK - Vec3i::Ones()));
        const auto bcluster = {
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 1}, IJK)]),
        };
        if (std::ranges::size(bcluster) <= 3) { continue; }  // three points or fewer gives a smallest eigenvalue = 0

        const auto point_view = bcluster | join | transform(&TransformedPoint::p_A);
        const auto [n, mu, S] = covariance(point_view);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(S);

        if (m_discretization.single) {
          r(0) += scaling * std::max(0., solver.eigenvalues().x());
        } else {
          r(static_cast<Eigen::Index>(row0)) = scaling * std::max(0., solver.eigenvalues().x());
        }
      }
    }
  }

  return r;
}

std::vector<Residual::JacobianBlock> NdtResidual::Jblocks(const VariableManager & vm) const
{
  using RVec6d = Eigen::RowVector<double, 6>;

  const double scaling = 1. / (m_discretization.delta * static_cast<double>(n_buckets()));

  const Vec3i IJK{m_discretization.Nx, m_discretization.Ny, m_discretization.Nz};

  const auto buckets = bucketize(vm);

  const auto P_BS = vm.get_val<SE3d>(m_sensor->P_BS().get());
  const auto t_BS = vm.get_val<double>(m_sensor->t_BS().get());

  // analysis frame A = P_WB0.inverse() (does not affect derivatives)
  const auto [P_WB0, xs0_var] = vm.P_WB(t_BS + m_pcl[0].t_S);

  std::vector<JacobianBlock> blocks;

  for (auto nx = 0u; nx + 1 < m_discretization.Nx; ++nx) {
    for (auto ny = 0u; ny + 1 < m_discretization.Ny; ++ny) {
      for (auto nz = 0u; nz + 1 < m_discretization.Nz; ++nz) {
        const Eigen::Index row0 =
          m_discretization.single ? 0 : static_cast<Eigen::Index>(midx_to_idx({nx, ny, nz}, IJK - Vec3i::Ones()));

        const auto bcluster = {
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 1}, IJK)]),
        };
        if (std::ranges::size(bcluster) <= 3) { continue; }  // three points or fewer gives a smallest eigenvalue = 0

        const auto point_view = bcluster | join | transform(&TransformedPoint::p_A);
        const auto idx_view   = bcluster | join | transform(&TransformedPoint::idx);

        const auto [l, dl_dps] = dlambda_dps(point_view);
        if (l < 0) { continue; }

        Eigen::RowVector<double, 1> dr_dt_BS = Eigen::RowVector<double, 1>::Zero();
        RVec6d dr_dP_BS                      = RVec6d::Zero();
        std::unordered_map<const VarBase *, RVec6d> dr_dxs;

        // TODO: optimize by remembering last t_S and only update P_WB and dP_WB_dxs if t_S updated
        for (const auto & [dl_dp, idx] : utils::zip(dl_dps, idx_view)) {
          const auto & [t_S, p_S] = m_pcl[static_cast<std::size_t>(idx)];

          // calculate derivatives for this point
          Tangent<SE3d> v_B;
          const auto [P_WB, xs_var]      = vm.P_WB(t_BS + t_S, v_B);
          const auto [dP_WB_dxs, unused] = vm.dP_WB_dxs(t_BS + t_S);

          const RVec6d dr_dP_AS = dl_dp * (P_WB0.inverse() * P_WB * P_BS).dr_action(p_S);
          const RVec6d dr_dP_WB = dr_dP_AS * Ad(P_BS.inverse());

          // update cumulative derivatives
          dr_dt_BS += dr_dP_WB * v_B;
          dr_dP_BS += dr_dP_AS;
          for (auto j = 0u; j < kSplDeg + 1; ++j) {
            if (dr_dxs.contains(xs_var[j])) {
              dr_dxs.at(xs_var[j]) += dr_dP_WB * dP_WB_dxs.middleCols<6>(j * 6);
            } else {
              dr_dxs.insert({xs_var[j], dr_dP_WB * dP_WB_dxs.middleCols<6>(j * 6)});
            }
          }
        }

        blocks.push_back({.var = m_sensor->P_BS().get(), .J = scaling * dr_dP_BS, .row0 = row0});
        blocks.push_back({.var = m_sensor->t_BS().get(), .J = scaling * dr_dt_BS, .row0 = row0});
        for (const auto & [var, block] : dr_dxs) { blocks.push_back({.var = var, .J = scaling * block, .row0 = row0}); }
      }
    }
  }

  return blocks;
}

std::shared_ptr<open3d::geometry::Geometry3D> NdtResidual::get_geometry() const { return m_geometry; }

void NdtResidual::update_geometry(const VariableManager & vm) const
{
  auto pointcloud = std::dynamic_pointer_cast<open3d::geometry::PointCloud>(m_geometry);

  const auto P_BS = vm.get_val<SE3d>(m_sensor->P_BS().get());
  const auto t_BS = vm.get_val<double>(m_sensor->t_BS().get());

  if (m_pcl.size() != pointcloud->points_.size()) {
    throw std::runtime_error("NdtResidual::update_geometry: Pointcloud size disagreement");
  }

  for (auto i = 0u; i < m_pcl.size(); ++i) {
    const auto [P_WB, xs_var] = vm.P_WB(t_BS + m_pcl[i].t_S);
    const Vec3d p_A           = P_WB * P_BS * m_pcl[i].p_S;
    pointcloud->points_[i]    = p_A;
  }
}

}  // namespace smooth::calib
