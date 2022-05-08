// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Type definitions.
 */

#pragma once

#include <Eigen/Core>
#include <smooth/se3.hpp>

#include <variant>

namespace smooth::calib {

/// @brief Vector
using VecX = Eigen::VectorXd;
/// @brief Matrix
using MatX = Eigen::MatrixXd;
/// @brief Allowed variables
using VarVariant = std::variant<std::monostate, double, VecX, SE3d>;
/// @brief Spline degree
static constexpr int kSplineDeg = 3;

template<typename T>
struct is_rn
{
  static constexpr bool value = false;
};

template<typename T>
struct is_rn<Eigen::VectorX<T>>
{
  static constexpr bool value = true;
};

template<typename S>
concept Rn = is_rn<S>::value;

template<typename S>
concept MaybeConstRn = is_rn<std::remove_const_t<S>>::value;

template<typename T, typename S>
using copy_const = std::conditional_t<std::is_const_v<std::remove_reference_t<T>>, const S, S>;

template<typename T, int Size>
using MaybeConstRnRef =
  Eigen::Ref<copy_const<T, Eigen::Vector<typename std::decay_t<T>::Scalar, Size>>>;

}  // namespace smooth::calib
