#pragma once

#include <smooth/concepts/lie_group.hpp>

#include "value.hpp"

namespace smooth::calib {

class VarManager;

/// @brief Expression abstract base class
class ExprBase
{
public:
  virtual ~ExprBase() = default;
};

/// @brief Expression
template<LieGroup X>
class Expr : public ExprBase
{
public:
  /// @brief Evaluation helper
  Value<X> operator()(const VarManager & vm, double t, int vorder = 0, int dorder = 0) const
  {
    auto val = Value<X>::init(vorder, dorder);
    this->eval(vm, t, val);
    return val;
  }

  /**
   * @brief Evaluate expression.
   */
  virtual void eval(const VarManager & vm, double t, Value<X> & val) const = 0;
};

}  // namespace smooth::calib
