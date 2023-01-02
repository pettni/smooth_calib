// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <ranges>
#include <variant>

#include <Eigen/Sparse>
#include <smooth/se3.hpp>

#include "smooth/calib/types.hpp"
#include "smooth/calib/variables/variable.hpp"

namespace smooth::calib {

/// @brief Helper type for std::visit
template<class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};

template<typename Derived>
Eigen::VectorXi idx_of_positives(const Eigen::MatrixBase<Derived> & C)
{
  Eigen::VectorXi I = Eigen::VectorXi::LinSpaced(C.size(), 0, static_cast<int>(C.size()) - 1);
  I.conservativeResize(
    std::stable_partition(I.data(), I.data() + I.size(), [&C](int i) { return C(i) > 0; }) - I.data());
  return I;
}

inline RedVarVariant full_to_red(const VarVariant & full_val, const Eigen::VectorXi & I)
{
  const auto dof = I.size();

  return std::visit(
    overloaded{
      [&](const SE3d & x) -> RedVarVariant {
        if (dof == 6) {
          return x;
        } else if (dof == 0) {
          return VecXd{{}};
        } else if (I == Eigen::VectorXi{{0, 1, 2}}) {
          return x.r3();
        } else if (I == Eigen::VectorXi{{3, 4, 5}}) {
          return x.so3();
        } else {
          throw std::runtime_error("Invalid param of SE3");
        }
      },
      [&](const SE_3_3d & x) -> RedVarVariant {
        if (dof == x.dof()) {
          return x;
        } else {
          throw std::runtime_error("Can not reduce SE_3(3)");
        }
      },
      [&](const RnType auto & x) -> RedVarVariant {
        VecXd var_red(dof);
        for (auto i = 0u; i < dof; ++i) { var_red(i) = x(I(i)); }
        return var_red;
      },
      [&](const double & x) -> RedVarVariant {
        VecXd var_red(dof);
        if (I.size() == 1) { var_red(0) = x; }
        return var_red;
      },
    },
    full_val);
}

inline void red_to_full(VarVariant & full_val, const RedVarVariant & redu_val, const Eigen::VectorXi & I)
{
  const auto dof = I.size();

  std::visit(
    overloaded{
      [&](SE3d & x) {
        if (dof == 6) {
          x = std::get<SE3d>(redu_val);
        } else if (dof == 0) {
          // do nothing
        } else if (I == Eigen::VectorXi{{0, 1, 2}}) {
          x.r3() = std::get<VecXd>(redu_val);
        } else if (I == Eigen::VectorXi{{3, 4, 5}}) {
          x.so3() = std::get<SO3d>(redu_val);
        } else {
          throw std::runtime_error("Invalid param of SE3");
        }
      },
      [&](SE_3_3d & x) {
        if (dof == x.dof()) {
          x = std::get<SE_3_3d>(redu_val);
        } else {
          throw std::runtime_error("Can not reduce SE_3(3)");
        }
      },
      [&](RnType auto & x) {
        const auto & var_red = std::get<VecXd>(redu_val);
        for (auto i = 0u; i < dof; ++i) { x(I(i)) = var_red(i); }
      },
      [&](double & x) {
        const auto & var_red = std::get<VecXd>(redu_val);
        if (I.size() == 1) { x = var_red(0); }
      },
    },
    full_val);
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
