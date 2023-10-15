// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <ranges>
#include <variant>

#include <Eigen/Sparse>
#include <smooth/se3.hpp>

#include "smooth/calib/types.hpp"

namespace smooth::calib {

template<typename Derived>
Eigen::VectorXi idx_of_positives(const Eigen::MatrixBase<Derived> & C)
{
  Eigen::VectorXi I = Eigen::VectorXi::LinSpaced(C.size(), 0, static_cast<int>(C.size()) - 1);
  I.conservativeResize(
    std::stable_partition(I.data(), I.data() + I.size(), [&C](int i) { return C(i) > 0; }) - I.data());
  return I;
}

/**
 * @brief Add block into a sparse matrix.
 *
 * After this function the output variable dest is s.t.
 *
 * dest[row0 + r, col0 + c] += scale * source[r, c]
 *
 * @param dest destination
 * @param row0 starting row for block
 * @param col0 starting column for block
 * @param source block values
 * @param scale scaling parameter
 * @param upper_only only add into upper triangular part
 *
 * @note Values are accessed with coeffRef().
 */
template<typename Source, int Options>
  requires(std::is_base_of_v<Eigen::EigenBase<Source>, Source>)
inline void block_add(
  Eigen::SparseMatrix<double, Options> & dest,
  Eigen::Index row0,
  Eigen::Index col0,
  const Source & source,
  double scale      = 1,
  double upper_only = false)
{
  for (auto c = 0; c < source.outerSize(); ++c) {
    for (Eigen::InnerIterator it(source, c); it; ++it) {
      if (!upper_only || row0 + it.row() <= col0 + it.col()) {
        dest.coeffRef(row0 + it.row(), col0 + it.col()) += scale * it.value();
      }
    }
  }
}

template<typename T>
inline std::vector<std::shared_ptr<const T>> to_const_vector(const std::vector<std::shared_ptr<T>> & x)
{
  auto r = std::views::transform(x, [](const std::shared_ptr<T> y) -> std::shared_ptr<const T> { return y; });
  return std::vector<std::ranges::range_value_t<decltype(r)>>{
    std::ranges::begin(x),
    std::ranges::end(x),
  };
}

}  // namespace smooth::calib
