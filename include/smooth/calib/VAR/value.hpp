#pragma once

#include <optional>

#include <smooth/lie_groups.hpp>

namespace smooth::calib {

class ExprBase;

template<LieGroup X>
struct Value
{
  X x{};
  std::optional<Tangent<X>> v{};
  std::optional<Tangent<X>> a{};
  std::optional<Tangent<X>> j{};

  /**
   * TODO: need new type here
   *
   * Specify differentiation order?
   *
   * By default holds zero matrix of given size.
   *
   * Plus operation. If it's not there it will be inserted, otherwise added to.
   */
  struct Block
  {
    Eigen::Matrix<double, -1, -1> dx_dz;
    Eigen::Matrix<double, -1, -1> dv_dz;
    Eigen::Matrix<double, -1, -1> da_dz;
  };
  using Blocks = std::unordered_map<const ExprBase *, Block>;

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
