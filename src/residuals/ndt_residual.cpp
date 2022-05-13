// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/ndt_residual.hpp"

#include <smooth/detail/utils.hpp>
#include <smooth/spline/cumulative_spline.hpp>

#include <ranges>

#include "smooth/calib/math.hpp"

#include "../common.hpp"

using namespace std::views;

namespace smooth::calib {

using Vec3d = Eigen::Vector3d;
using Vec3i = Eigen::Vector3i;

constexpr auto kRes = 0.5;  // cell size
constexpr auto kNx  = 4;    // number of cells in x
constexpr auto kNy  = 4;    // number of cells in y
constexpr auto kNz  = 4;    // number of cells in z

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
  if (ijk.minCoeff() < 0 || (IJK - ijk).minCoeff() < 0) {
    throw std::runtime_error("midx_to_idx: ijk outside of bounds");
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
std::optional<Vec3i> world_to_midx(const Vec3d & pt, const Vec3i & IJK)
{
  const Vec3d origin{-kRes * IJK.x() / 2, -kRes * IJK.y() / 2, -kRes * IJK.z() / 2};

  if ((pt - origin).minCoeff() < 0) { return {}; }
  auto ijk = ((pt - origin) / kRes).cast<int>();
  if (ijk.x() >= IJK.x() || ijk.y() >= IJK.y() || ijk.z() >= IJK.z()) { return {}; }
  return ijk;
}

NdtResidual::NdtResidual(std::shared_ptr<const Lidar> sensor, const std::vector<Point> & pointcloud)
    : m_sensor(sensor), m_pcl(pointcloud)
{
  std::ranges::sort(m_pcl, {}, &Point::t_S);

  if (m_pcl.size() < 2) { throw std::runtime_error("Pointcloud size less than 2"); }
  const auto [pmin, pmax]  = std::ranges::minmax_element(m_pcl, {}, &Point::t_S);
  std::tie(m_tmin, m_tmax) = {pmin->t_S, pmax->t_S};
}

int NdtResidual::n_y() const { return (kNx - 1) * (kNy - 1) * (kNz - 1); }

std::size_t NdtResidual::n_buckets() const { return kNx * kNy * kNz; }

std::pair<double, double> NdtResidual::t_lim() const { return {m_tmin, m_tmax}; }

std::vector<const VarBase *> NdtResidual::variables() const
{
  return {&m_sensor->P_BS(), &m_sensor->t_BS()};
}

std::vector<std::vector<NdtResidual::TransformedPoint>>
NdtResidual::bucketize(const VariableManager & vm) const
{
  const Vec3i IJK{kNx, kNy, kNz};

  const auto P_BS = vm.get_val<SE3d>(&m_sensor->P_BS());
  const auto t_BS = vm.get_val<double>(&m_sensor->t_BS());

  const auto Fvar = [&vm](const VarBase * ptr) -> const SE3d & { return vm.get_val<SE3d>(ptr); };

  // TRANSFORM POINTS AND ASSIGN TO BUCKETS

  std::vector<std::vector<TransformedPoint>> buckets(n_buckets());

  // analysis frame A = P_WB0.inverse()
  const auto [u0, xs0_var] = vm.get_kin(t_BS + m_pcl[0].t_S);
  const SE3d P_WB0         = cspline_eval_gs<kSplDeg>(xs0_var | transform(Fvar), Bt, u0);

  for (auto i = 0u; i < m_pcl.size(); ++i) {
    const auto [u, xs_var] = vm.get_kin(t_BS + m_pcl[i].t_S);
    const SE3d P_WB        = cspline_eval_gs<kSplDeg>(xs_var | transform(Fvar), Bt, u);
    const Vec3d p_A        = P_WB0.inverse() * P_WB * P_BS * m_pcl[i].p_S;
    const auto midx        = world_to_midx(p_A, IJK);
    if (midx.has_value()) {
      const auto idx = midx_to_idx(*midx, IJK);
      buckets[idx].push_back({.idx = i, .p_A = p_A});
    }
  }

  return buckets;
}

Eigen::VectorXd NdtResidual::operator()(const VariableManager & vm) const
{
  const Vec3i IJK{kNx, kNy, kNz};

  const auto buckets = bucketize(vm);

  // Compute density in each 2x2x2 bucket cluster. residual is lowest eigenvalue

  Eigen::VectorXd r = Eigen::VectorXd::Zero((kNx - 1) * (kNy - 1) * (kNz - 1));

  for (auto nx = 0; nx + 1 < kNx; ++nx) {
    for (auto ny = 0; ny + 1 < kNy; ++ny) {
      for (auto nz = 0; nz + 1 < kNz; ++nz) {
        const auto row0 = static_cast<Eigen::Index>(midx_to_idx({nx, ny, nz}, IJK - Vec3i::Ones()));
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
        const auto npts = std::ranges::size(bcluster);
        if (npts <= 3) { continue; }  // three points or fewer gives a smallest eigenvalue = 0
        const auto point_view = bcluster | join | transform(&TransformedPoint::p_A);
        const auto [n, mu, S] = covariance(point_view);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(S);
        r(static_cast<Eigen::Index>(row0)) = std::max(0., solver.eigenvalues().x());
      }
    }
  }

  return r;
}

std::vector<Residual::JacobianBlock> NdtResidual::Jblocks(const VariableManager & vm) const
{
  using RVec6d = Eigen::RowVector<double, 6>;

  const Vec3i IJK{kNx, kNy, kNz};

  const auto buckets = bucketize(vm);

  const auto P_BS = vm.get_val<SE3d>(&m_sensor->P_BS());
  const auto t_BS = vm.get_val<double>(&m_sensor->t_BS());

  const auto Fvar = [&vm](const VarBase * ptr) -> const SE3d & { return vm.get_val<SE3d>(ptr); };

  // analysis frame A = P_WB0.inverse() (does not affect derivatives)
  const auto [u0, xs0_var] = vm.get_kin(t_BS + m_pcl.front().t_S);
  const SE3d P_WB0         = cspline_eval_gs<kSplDeg>(xs0_var | transform(Fvar), Bt, u0);

  std::vector<JacobianBlock> blocks;

  for (auto nx = 0; nx + 1 < kNx; ++nx) {
    for (auto ny = 0; ny + 1 < kNy; ++ny) {
      for (auto nz = 0; nz + 1 < kNz; ++nz) {
        const auto row0 = static_cast<Eigen::Index>(midx_to_idx({nx, ny, nz}, IJK - Vec3i::Ones()));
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
        const auto npts = std::ranges::size(bcluster);
        if (npts <= 3) { continue; }

        const auto point_view = bcluster | join | transform(&TransformedPoint::p_A);
        const auto idx_view   = bcluster | join | transform(&TransformedPoint::idx);

        const auto [l, dl_dps] = dlambda_dps(point_view);
        if (l < 0) { continue; }

        Eigen::RowVector<double, 1> dr_dt_BS = Eigen::RowVector<double, 1>::Zero();
        RVec6d dr_dP_BS                      = RVec6d::Zero();
        std::unordered_map<const VarBase *, RVec6d> dr_dxs;

        for (const auto & [dl_dp, idx] : utils::zip(dl_dps, idx_view)) {
          const auto & [t_S, p_S] = m_pcl[idx];

          // calculate derivatives for this point
          const auto [u, xs_var] = vm.get_kin(t_BS + t_S);
          Tangent<SE3d> dP_WB_dt_BS;
          const SE3d P_WB = cspline_eval_gs<kSplDeg>(xs_var | transform(Fvar), Bt, u, dP_WB_dt_BS);
          dP_WB_dt_BS /= std::get<1>(vm.t0_and_dt());
          const auto dP_WB_dxs = cspline_eval_dg_dgs<kSplDeg>(xs_var | transform(Fvar), Bt, u);

          const RVec6d dr_dP_AS = dl_dp * dXp_dX(P_WB0.inverse() * P_WB * P_BS, p_S);
          const RVec6d dr_dP_WB = dr_dP_AS * Ad(P_BS.inverse());

          // update cumulative derivatives
          dr_dt_BS += dr_dP_WB * dP_WB_dt_BS;
          dr_dP_BS += dr_dP_AS;
          for (auto j = 0u; j < kSplDeg + 1; ++j) {
            if (dr_dxs.contains(xs_var[j])) {
              dr_dxs.at(xs_var[j]) += dr_dP_WB * dP_WB_dxs.middleCols<6>(j * 6);
            } else {
              dr_dxs.insert({xs_var[j], dr_dP_WB * dP_WB_dxs.middleCols<6>(j * 6)});
            }
          }
        }

        blocks.push_back({.var = &m_sensor->P_BS(), .J = dr_dP_BS, .row0 = row0});
        blocks.push_back({.var = &m_sensor->t_BS(), .J = dr_dt_BS, .row0 = row0});
        for (const auto & [var, block] : dr_dxs) {
          blocks.push_back({.var = var, .J = block, .row0 = row0});
        }
      }
    }
  }
  return blocks;
}

}  // namespace smooth::calib
