// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Pose and rotation alignment via SVD..
 */

#pragma once

#include <ranges>
#include <span>

#include <Eigen/Core>

namespace smooth::calib {

/**
 * @brief Find rotation that aligns point pairs.
 *
 * Calculates the rotation matrix R that minimizes
 * \f[
 *  \sum_i \left\| w_i (R x_i - y_i) \right\|^2.
 * \f]
 *
 * The rotation is s.t. \f[ y_i \approx R x_i \f].
 *
 * @param xs Eigen-like points in d dimensions.
 * @param ys Eigen-like points in d dimensions, same length as xs.
 * @param ws weigts.
 *
 * @return rotation matrix R
 */
auto rotation_align_points(
  std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys, std::ranges::range auto && ws);

/**
 * @brief As rotation_align_points() but with unit weights.
 */
auto rotation_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys);

/**
 * @brief Find pose that aligns point pairs.
 *
 * Calculates the pose (R, t) that minimizes
 * \f[
 *  \sum_i \left\| w_i (R x_i + t - y_i) \right\|^2.
 * \f]
 *
 * The pose is s.t. \f[ y_i \approx R x_i + t \f].
 *
 * @param xs Eigen-like points in d dimensions.
 * @param ys Eigen-like points in d dimensions, same length as xs.
 * @param ws weigts.
 *
 * @return {R, t}
 */
auto pose_align_points(
  std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys, std::ranges::range auto && ws);

/**
 * @brief As pose_align_points() but with unit weights.
 */
auto pose_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys);

}  // namespace smooth::calib

#include "detail/pose_align_impl.hpp"
