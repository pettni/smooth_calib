#pragma once

#include <optional>

#include <smooth/lie_groups.hpp>

namespace smooth::calib {

class ExprBase;

struct MaybeMatrixXd
{
  Eigen::MatrixXd operator+=(Eigen::Ref<const Eigen::MatrixXd> m)
  {
    val = val.value_or(Eigen::MatrixXd::Zero(m.rows(), m.cols())) + m;
    return *val;
  }

  std::optional<Eigen::MatrixXd> val;
};

struct Block
{
  MaybeMatrixXd dx_dz;
  MaybeMatrixXd dv_dz;
  MaybeMatrixXd da_dz;
};

template<LieGroup X>
struct Value
{
  using Blocks = std::unordered_map<const ExprBase *, Block>;

  /// @brief Value
  X x{};
  /// @brief First time derivative
  std::optional<Tangent<X>> v{};
  /// @brief Second time derivative
  std::optional<Tangent<X>> a{};
  /// @brief Third time derivative
  std::optional<Tangent<X>> j{};
  /// @brief Derivatives of x, v, a w.r.t. other expressions
  std::optional<Blocks> der;

  /**
   * @brief Initialize a value with given order.
   */
  static Value init(int order, bool derivatives = false)
  {
    return Value{
      .x   = {},
      .v   = order >= 1 ? std::optional{Tangent<X>{}} : std::nullopt,
      .a   = order >= 2 ? std::optional{Tangent<X>{}} : std::nullopt,
      .j   = order >= 3 ? std::optional{Tangent<X>{}} : std::nullopt,
      .der = derivatives ? std::optional{Blocks{}} : std::nullopt,
    };
  }

  /**
   * @brief Get time derivative order.
   */
  int order() const
  {
    if (j.has_value()) { return 3; }
    if (a.has_value()) { return 2; }
    if (v.has_value()) { return 1; }
    return 0;
  }

  bool derivatives() const { return der.has_value(); }
};

}  // namespace smooth::calib
