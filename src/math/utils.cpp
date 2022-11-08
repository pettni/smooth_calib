// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

Eigen::VectorXd colwise_norm(const Eigen::SparseMatrix<double> & M)
{
  Eigen::VectorXd ret = Eigen::VectorXd::Zero(M.cols());

  for (auto i = 0; i < M.outerSize(); ++i) {
    for (Eigen::InnerIterator it(M, i); it; ++it) { ret(it.col()) += fpow<2>(it.value()); }
  }

  return ret.cwiseSqrt();
}

}  // namespace smooth::calib
