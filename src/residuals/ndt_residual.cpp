// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/ndt_residual.hpp"

#include <Eigen/Eigenvalues>
#include <smooth/spline/cumulative_spline.hpp>

#include <ranges>

#include "smooth/calib/math.hpp"

#include "../common.hpp"

using namespace std::views;

namespace smooth::calib {

using Mat3d = Eigen::Matrix3d;
using Vec3d = Eigen::Vector3d;
using Vec3i = Eigen::Vector3i;

constexpr auto kRes = 0.5;  // cell size
constexpr auto kNx  = 10;   // number of cells in x
constexpr auto kNy  = 10;   // number of cells in y
constexpr auto kNz  = 10;   // number of cells in z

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
  return {
    &m_sensor->P_BS(),
    &m_sensor->t_BS(),
  };
}

std::vector<std::vector<NdtResidual::TransformedPoint>>
NdtResidual::bucketize(const VariableManager & vm) const
{
  Vec3d origin{-kRes * kNx / 2, -kRes * kNy / 2, -kRes * kNz / 2};

  const Vec3i IJK{kNx, kNy, kNz};

  const auto P_BS = vm.get_val<SE3d>(&m_sensor->P_BS());
  const auto t_BS = vm.get_val<double>(&m_sensor->t_BS());

  const auto getvar = [&vm](const VarBase * ptr) -> const SE3d & { return vm.get_val<SE3d>(ptr); };

  // TRANSFORM POINTS AND ASSIGN TO BUCKETS

  std::vector<std::vector<TransformedPoint>> buckets(n_buckets());

  std::optional<smooth::SE3d> P_AW;  // NDT frame (use first body pose)

  for (auto i = 0u; i < m_pcl.size(); ++i) {
    const double t_S = m_pcl[i].t_S;
    const double t_B = t_BS + t_S;  // t_BS

    const auto [u, xs_var] = vm.get_kin(t_B);
    const auto xs          = transform(xs_var, getvar);
    const SE3d P_WB        = cspline_eval_gs<kSplineDeg>(xs, cum_basis, u);  // P_WB, t_BS

    if (P_AW.has_value()) { P_AW = P_WB.inverse(); }

    const Vec3d p_A = *P_AW * P_WB * P_BS * m_pcl[i].p_S;  // P_WB0, P_WBi, t_BS, P_BS

    const auto midx = world_to_midx(p_A, IJK);
    if (midx.has_value()) {
      const auto idx = midx_to_idx(*midx, IJK);
      buckets[idx].push_back(TransformedPoint{
        .idx = i,
        .t_B = t_B,
        .p_A = p_A,  // P_WB0, P_WBi, t_BS, P_BS
      });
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
        const auto bucket_cluster = {
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 1}, IJK)]),
        };
        const auto npts = std::ranges::size(bucket_cluster);
        if (npts > 3) {  // three points or fewer gives a smallest eigenvalue = 0
          const auto point_view = bucket_cluster | join | transform(&TransformedPoint::p_A);
          const auto [n, mu, S] = covariance(point_view);
          Eigen::SelfAdjointEigenSolver<Mat3d> solver(S);
          const auto r_idx                    = midx_to_idx({nx, ny, nz}, IJK - Vec3i::Ones());
          r(static_cast<Eigen::Index>(r_idx)) = std::max(0., solver.eigenvalues().x());
        }
      }
    }
  }

  return r;
}

std::vector<Residual::JacobianBlock> NdtResidual::Jblocks(const VariableManager & vm) const
{
  const Vec3i IJK{kNx, kNy, kNz};
  const auto buckets = bucketize(vm);

  for (auto nx = 0; nx + 1 < kNx; ++nx) {
    for (auto ny = 0; ny + 1 < kNy; ++ny) {
      for (auto nz = 0; nz + 1 < kNz; ++nz) {
        const auto bucket_cluster = {
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 0}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 0, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 0, ny + 1, nz + 1}, IJK)]),
          all(buckets[midx_to_idx({nx + 1, ny + 1, nz + 1}, IJK)]),
        };
        const auto npts = std::ranges::size(bucket_cluster);
        if (npts > 3) {  // three points or fewer gives a smallest eigenvalue = 0
          const auto point_view = bucket_cluster | join | transform(&TransformedPoint::p_A);
          [[maybe_unused]] const auto [l, dldp] = dlambda_dps(point_view);

          // need:
          //  dl/dWB0coefs = dl/dp * dp/dWB0coefs
          //  dl/dWBicoefs = dl/dp * dp/dWBicoefs
          //  dl/dtBS = dl/dp * dp/dtBS
          //  dl/dPBS = dl/dp * dp/dPBS
          //
          //  p = P_WB0^{-1} * P_WBi * P_BS * p_S
          //
          // note: d (P x)_P = [R -R hat(p)]
          //
          //  dp_dWB0coefs = ?
          //  dp_dWBicoefs = ?
          //  dp_dtBS = ?
          //  dp_dPBS = ?
        }
      }
    }
  }

  return {};
}

}  // namespace smooth::calib
