// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Type definitions.
 */

#pragma once

#include <variant>

#include <Eigen/Core>
#include <smooth/se3.hpp>
#include <smooth/se_k_3.hpp>

namespace smooth::calib {

/// @brief Vector
using VecXd = Eigen::VectorXd;
/// @brief Matrix
using MatXd = Eigen::MatrixXd;
/// @brief 3-Vector
using Vec2d = Eigen::Vector2d;
/// @brief 3-Vector
using Vec3d = Eigen::Vector3d;
/// @brief 4-Vector
using Vec4d = Eigen::Vector4d;
/// @brief 6-Vector
using Vec5d = Eigen::Vector<double, 5>;
/// @brief 6-Vector
using Vec6d = Eigen::Vector<double, 6>;
/// @brief 2x2-matrix
using Mat2d = Eigen::Matrix2d;
/// @brief 3x3-matrix
using Mat3d = Eigen::Matrix3d;
/// @brief 6x6-matrix
using Mat6d = Eigen::Matrix<double, 6, 6>;
/// @brief 6xsomething -matrix
using Mat6xd = Eigen::Matrix<double, 6, -1>;
/// @brief SE_3(3)
using SE_3_3d = SE_K_3<double, 3>;

/// @brief Allowed variables
using VarVariant = std::variant<double, VecXd, Vec2d, Vec3d, SE3d, SE_3_3d>;
/// @brief Allowed reduced variables
using RedVarVariant = std::variant<VecXd, SO3d, SE3d, SE_3_3d>;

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
using MaybeConstRnRef = Eigen::Ref<copy_const<T, Eigen::Vector<typename std::decay_t<T>::Scalar, Size>>>;

template<typename T, bool = std::is_enum_v<T>>
struct is_scoped_enum : std::false_type
{};

template<typename T>
struct is_scoped_enum<T, true> : std::bool_constant<!std::is_convertible_v<T, std::underlying_type_t<T>>>
{};

}  // namespace smooth::calib
