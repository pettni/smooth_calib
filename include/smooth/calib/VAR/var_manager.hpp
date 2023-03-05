#pragma once

#include <any>
#include <memory>

#include "expr.hpp"

namespace smooth::calib::detail {

struct VarManagerKey
{
  const ExprBase * expr;
  double t;
  int vorder;
  int dorder;

  auto operator<=>(const VarManagerKey &) const = default;
};

}  // namespace smooth::calib::detail

template<>
struct std::hash<smooth::calib::detail::VarManagerKey>
{
  std::size_t operator()(const smooth::calib::detail::VarManagerKey & key) const noexcept
  {
    std::size_t h1 = std::hash<decltype(key.expr)>{}(key.expr);
    std::size_t h2 = std::hash<decltype(key.t)>{}(key.t);
    std::size_t h3 = std::hash<decltype(key.vorder)>{}(key.vorder);
    std::size_t h4 = std::hash<decltype(key.dorder)>{}(key.dorder);

    const auto mux1 = h1 ^ (h2 << 1);
    const auto mux2 = mux1 ^ (h3 << 1);
    const auto mux3 = mux2 ^ (h4 << 1);
    return mux3;
  }
};

namespace smooth::calib {

template<LieGroup>
class Var;

class VarManager
{
public:
  /// @brief Constructor.
  VarManager() = default;

  /**
   * @brief Insert a new atomic value.
   */
  template<LieGroup X>
  void add_value(const X & x, const Var<X> & var)
  {
    m_data.insert({{detail::VarManagerKey{&var, 0., 0, 0}}, Value<X>{.x = x}});
  }

  /**
   * @brief Return a requested value.
   *
   * It is guaranteed that the returned value has at least the requested vorder and the dorder.
   */
  template<LieGroup X>
  const Value<X> & get(const ExprBase * expr, double t, int vorder, int dorder) const
  {
    const detail::VarManagerKey key{expr, t, vorder, dorder};

    // return value if we have it, otherwise calculate it
    auto it = m_data.find(key);
    if (it != m_data.end()) { return std::any_cast<const Value<X> &>(it->second); }
    throw std::runtime_error("key not found");

    // insert new value and evaluate
    auto [it_isert, success] = m_data.insert({key, Value<X>::init(vorder, dorder)});
    if (!success) { throw std::runtime_error("Could not insert new value"); }

    auto * expr_x = reinterpret_cast<const Expr<X> *>(expr);
    expr_x->eval(*this, t, std::any_cast<Value<X> &>(it_isert->second));
    return std::any_cast<const Value<X> &>(it_isert->second);
  }

private:
  mutable std::unordered_map<detail::VarManagerKey, std::any> m_data;
};

}  // namespace smooth::calib
