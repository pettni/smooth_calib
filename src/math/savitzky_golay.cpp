// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/math/savitzky_golay.hpp"

#include <Eigen/Core>
#include <Eigen/QR>

namespace smooth::calib {

std::tuple<std::vector<double>, std::vector<double>, std::vector<double>>
savitzky_golay(std::span<const double> t_in, std::span<const double> x_in, unsigned k, unsigned n)
{
  const auto N_in = std::min(t_in.size(), x_in.size());

  const auto N_out = N_in - 2 * n;

  if (N_out <= 0) { return {{}, {}, {}}; }

  std::vector<double> t_out(N_out), x_out(N_out), dx_out(N_out);

  Eigen::MatrixX<double> A(2 * n + 1, k + 1);
  A.col(0).setOnes();
  Eigen::VectorX<double> z(k + 1);

  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> QR;

  for (auto j = 0u; j + 2 * n < N_in; ++j) {
    const auto t_ival = t_in.subspan(j, 2 * n + 1);
    const auto x_ival = x_in.subspan(j, 2 * n + 1);

    // time middle point and extent
    const auto tj        = t_ival[n];
    const double textent = t_ival.back() - t_ival.front();

    // form system matrix
    if (k > 0) { A.col(1) = (Eigen::Map<const Eigen::VectorXd>(t_ival.data(), 2 * n + 1).array() - tj) / textent; }
    for (auto i = 2u; i < k + 1; ++i) { A.col(i) = A.col(1).array() * A.col(i - 1).array(); }

    // solve system
    Eigen::Map<const Eigen::VectorXd> b(x_ival.data(), 2 * n + 1);
    QR.compute(A);
    z = QR.solve(b);

    t_out[j] = tj;
    x_out[j] = z(0);
    if (z.size() > 1) {
      dx_out[j] = z(1) / textent;
    } else {
      dx_out[j] = 0.;
    }
  }

  return {t_out, x_out, dx_out};
}

std::tuple<std::vector<double>, std::vector<double>>
savitzky_golay(std::span<const double> x_in, unsigned k, unsigned n)
{
  const auto N_in = x_in.size();

  const auto N_out = N_in - 2 * n;

  if (N_out <= 0) { return {{}, {}}; }

  std::vector<double> x_out(N_out), dx_out(N_out);

  const double t_extent = 2 * n + 1;

  Eigen::MatrixX<double> A(2 * n + 1, k + 1);
  A.col(0).setOnes();
  if (k > 0) {
    for (auto i = 0u; i < 2 * n + 1; ++i) { A(i, 1) = (static_cast<double>(i) - n) / t_extent; }
  }
  for (auto i = 2u; i < k + 1; ++i) { A.col(i) = A.col(1).array() * A.col(i - 1).array(); }
  const auto qr = A.colPivHouseholderQr();

  Eigen::VectorX<double> z(k + 1);

  for (auto j = 0u; j + 2 * n < N_in; ++j) {
    const auto x_ival = x_in.subspan(j, 2 * n + 1);
    Eigen::Map<const Eigen::VectorXd> b(x_ival.data(), 2 * n + 1);
    z        = qr.solve(b);
    x_out[j] = z(0);
    if (z.size() > 1) {
      dx_out[j] = z(1) / t_extent;
    } else {
      dx_out[j] = 0.;
    }
  }

  return {x_out, dx_out};
}

}  // namespace smooth::calib
