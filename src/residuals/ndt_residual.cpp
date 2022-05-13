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
  const Vec3i IJK{kNx, kNy, kNz};

  const Vec3d origin{-kRes * kNx / 2, -kRes * kNy / 2, -kRes * kNz / 2};

  const auto P_BS = vm.get_val<SE3d>(&m_sensor->P_BS());
  const auto t_BS = vm.get_val<double>(&m_sensor->t_BS());

  const auto getvar = [&vm](const VarBase * ptr) -> const SE3d & { return vm.get_val<SE3d>(ptr); };

  // TRANSFORM POINTS AND ASSIGN TO BUCKETS

  std::vector<std::vector<TransformedPoint>> buckets(n_buckets());

  // analysis frame A = P_WB0.inverse()
  const double t_S0        = m_pcl[0].t_S;
  const double t_B0        = t_BS + t_S0;  // t_BS
  const auto [u0, xs0_var] = vm.get_kin(t_B0);
  const SE3d P_WB0 =
    cspline_eval_gs<kSplineDeg>(xs0_var | transform(getvar), cum_basis, u0).inverse();

  for (auto i = 0u; i < m_pcl.size(); ++i) {
    const double t_S = m_pcl[i].t_S;
    const double t_B = t_BS + t_S;  // t_BS

    const auto [u, xs_var] = vm.get_kin(t_B);
    const SE3d P_WB        = cspline_eval_gs<kSplineDeg>(xs_var | transform(getvar), cum_basis, u);

    const Vec3d p_A = P_WB0.inverse() * P_WB * P_BS * m_pcl[i].p_S;  // P_WB0, P_WBi, t_BS, P_BS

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
        if (npts <= 3) {  // three points or fewer gives a smallest eigenvalue = 0
          continue;
        }
        const auto point_view = bucket_cluster | join | transform(&TransformedPoint::p_A);
        const auto [n, mu, S] = covariance(point_view);
        Eigen::SelfAdjointEigenSolver<Mat3d> solver(S);
        const auto r_idx                    = midx_to_idx({nx, ny, nz}, IJK - Vec3i::Ones());
        r(static_cast<Eigen::Index>(r_idx)) = std::max(0., solver.eigenvalues().x());
      }
    }
  }

  return r;
}

std::vector<Residual::JacobianBlock> NdtResidual::Jblocks(const VariableManager & vm) const
{
  using Mat11 = Eigen::Matrix<double, 1, 1>;
  using Mat16 = Eigen::Matrix<double, 1, 6>;
  using Mat36 = Eigen::Matrix<double, 3, 6>;
  using Mat31 = Eigen::Matrix<double, 3, 1>;

  using Mat3k = Eigen::Matrix<double, 3, 6 * (kSplineDeg + 1)>;

  const Vec3i IJK{kNx, kNy, kNz};

  const auto buckets = bucketize(vm);

  const auto P_BS = vm.get_val<SE3d>(&m_sensor->P_BS());
  const auto t_BS = vm.get_val<double>(&m_sensor->t_BS());

  const auto getvar = [&vm](const VarBase * ptr) -> const SE3d & { return vm.get_val<SE3d>(ptr); };

  // analysis frame A
  const double t_S0        = m_pcl[0].t_S;
  const double t_B0        = t_BS + t_S0;  // t_BS
  const auto [u0, xs0_var] = vm.get_kin(t_B0);
  const SE3d P_WB0 = cspline_eval_gs<kSplineDeg>(xs0_var | transform(getvar), cum_basis, u0);
  const auto dP_WB0_dxs0 =
    cspline_eval_dg_dgs<kSplineDeg>(xs0_var | transform(getvar), cum_basis, u0);

  for (auto nx = 0; nx + 1 < kNx; ++nx) {
    for (auto ny = 0; ny + 1 < kNy; ++ny) {
      for (auto nz = 0; nz + 1 < kNz; ++nz) {

        std::unordered_map<const VarBase *, Mat16> dr_dxs;
        Mat16 dr_dP_BS = Mat16::Zero();
        Mat11 dr_dt_BS = Mat11::Zero();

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
        if (npts <= 3) {  // three points or fewer gives a smallest eigenvalue = 0
          continue;
        }
        const auto point_view = bucket_cluster | join | transform(&TransformedPoint::p_A);
        const auto [l, dl_dp] = dlambda_dps(point_view);

        for (auto i = 0u; const auto & p_A : bucket_cluster | join) {
          const double t_S = m_pcl[p_A.idx].t_S;
          const double t_B = t_BS + t_S;

          const auto [u, xs_var] = vm.get_kin(t_B);
          Tangent<SE3d> dP_WB_dt_BS;
          const SE3d P_WB =
            cspline_eval_gs<kSplineDeg>(xs_var | transform(getvar), cum_basis, u, dP_WB_dt_BS);
          const auto dP_WB_dxs =
            cspline_eval_dg_dgs<kSplineDeg>(xs_var | transform(getvar), cum_basis, u);

          SE3d P_B0S = P_WB0.inverse() * P_WB * P_BS;

          Mat36 dp_dP_B0S;
          dp_dP_B0S.leftCols<3>()  = P_B0S.so3().matrix();
          dp_dP_B0S.rightCols<3>() = -P_B0S.so3().matrix() * SO3d::hat(P_B0S.r3());

          const Mat36 dp_dP_BS = dp_dP_B0S;
          const Mat36 dp_dP_WB = dp_dP_B0S * Ad(P_BS.inverse());
          const Mat3k dp_dxs0  = dp_dP_B0S * Ad((P_WB * P_BS).inverse()) * -Ad(P_WB0) * dP_WB0_dxs0;

          const Mat31 dp_dt_BS = dp_dP_WB * dP_WB_dt_BS;
          const Mat3k dp_dxs   = dp_dP_WB * dP_WB_dxs;

          dr_dt_BS += dl_dp[i] * dp_dt_BS;
          dr_dP_BS += dl_dp[i] * dp_dP_BS;

          for (auto j = 0u; const auto & var : xs0_var) {
            if (dr_dxs.contains(var)) {
              dr_dxs.at(var) += dl_dp[i] * dp_dxs0.middleCols<6>(j * 6);
            } else {
              dr_dxs[var] = dl_dp[i] * dp_dxs0.middleCols<6>(j * 6);
            }
            ++j;
          }

          for (auto j = 0u; const auto & var : xs_var) {
            if (dr_dxs.contains(var)) {
              dr_dxs.at(var) += dl_dp[i] * dp_dxs.middleCols<6>(j * 6);
            } else {
              dr_dxs[var] = dl_dp[i] * dp_dxs.middleCols<6>(j * 6);
            }
            ++j;
          }

          ++i;
        }
      }
    }
  }
  return {};
}

}  // namespace smooth::calib
