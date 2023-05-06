#include <memory>

#include "expr.hpp"
#include "var_manager.hpp"

namespace smooth::calib {

/// @brief A variable is an atomic expression
template<LieGroup X>
class Var : public Expr<X>
{
public:
  // TODO: add prior
  Var() {}

  void eval(const VarManager & vm, double, Value<X> & val) const override
  {
    throw std::runtime_error("Can not evaluate atomic variable Var().");
  }
};

/// @brief Lie Group composition expression X∘Y.
template<LieGroup X>
class Product : public Expr<X>
{
public:
  Product(std::shared_ptr<Expr<X>> lhs, std::shared_ptr<Expr<X>> rhs) : m_lhs(std::move(lhs)), m_rhs(std::move(rhs)) {}

  void eval(const VarManager & vm, double t, Value<X> & val) const override
  {
    const auto & val1 = vm.get<X>(m_lhs.get(), t, val.order(), val.derivatives());
    const auto & val2 = vm.get<X>(m_rhs.get(), t, val.order(), val.derivatives());
    val.x             = composition(val1.x, val2.x);

    if (val.order() == 0) { return; }

    const TangentMap<X> Ad_x2_inv = Ad(inverse(val2.x));

    if (val.v.has_value()) { val.v = *val2.v + Ad_x2_inv * *val1.v; }
    if (val.a.has_value()) { val.a = *val2.a + Ad_x2_inv * *val1.a + ad<X>(Ad_x2_inv * *val1.a) * *val2.a; }
    if (val.j.has_value()) {
      val.j = *val2.j + Ad_x2_inv * *val1.j;
      val.j->noalias() += 2 * ad<X>(Ad_x2_inv * *val1.a) * *val2.v;
      val.j->noalias() += ad<X>(Ad_x2_inv * *val1.v) * *val2.a;
      val.j->noalias() -= ad<X>(*val2.v) * ad<X>(Ad_x2_inv * *val1.v) * *val2.v;
      // alternative formula: val->j.noalias() += ad<X>(ad<X>(Ad_x2_inv * *val1.v) * *val2.v) * *val2.v;
    }

    if (val.derivatives()) {
      // lhs
      for (const auto & [zptr, block] : *val1.der) {
        (*val.der)[zptr].add_dx_dz ( Ad_x2_inv * block.dx_dz);
        (*val.der)[zptr].add_dv_dz ( Ad_x2_inv * block.dv_dz);
        (*val.der)[zptr].add_da_dz ( Ad_x2_inv * (block.da_dz - ad<X>(Ad(val2.x) * *val2.v) * block.dv_dz));
      }

      // TODO: must must fix case when both lhs and rhs share underlying coeffs

      // rhs
      for (const auto & [zptr, block] : *val2.der) {
        val.der->add_dx_dz(zptr, *block.dx_dz);

        // (*val.der)[zptr].dv_dz = block.dv_dz + ad<X>(Ad_x2_inv * *val1.v) + block.dv_dz;
        //
        // (*val.der)[zptr].da_dz = block.da_dz;
        // (*val.der)[zptr].da_dz += ad<X>(Ad_x2_inv * *val1.v) * block.dv_dz;
        // (*val.der)[zptr].da_dz +=
        //   (ad<X>(Ad_x2_inv * *val1.a) - ad<X>(*val2.v) * ad<X>(Ad_x2_inv * *val1.v)) * block.dx_dz;
      }
    }
  }

private:
  std::shared_ptr<Expr<X>> m_lhs{}, m_rhs{};
};

// template<LieGroup X>
//   requires(Dof<X> > 0)
// class Spline : public Expr<X>
// {
// public:
//   using typename Expr<X>::Value;
//   using typename Expr<X>::Derivative;
//   using typename Expr<X>::ValueMap;
//   using typename Expr<X>::DerivativeMap;
//
//   Spline(std::shared_ptr<Expr<double>> clock) : m_clock(std::move(clock))
//   {
//     ExprBase::register_subexpr(0, {m_clock.get(), 0});
//     ExprBase::register_subexpr(1, {m_clock.get(), 1});
//     ExprBase::register_subexpr(2, {m_clock.get(), 2});
//   }
//
//   Eigen::Index dof() const override { return Dof<X>; }
//   std::size_t max_order() const override { return 2; };
//
//   void update(double, Value & val, const ValueMap & vm) const override
//   {
//     const auto & tval = vm(m_clock.get());
//     // this does not work, because there is one time expression for each residual..
//     // calculate indices...
//   }
//   void update(double, Derivative & x_der, const ValueMap & vm, const DerivativeMap &) const override
//   {
//     const auto & tval = vm(m_clock.get());
//     // calculate indices...
//   }
//
// private:
//   std::shared_ptr<Expr<double>> m_clock;
// };

}  // namespace smooth::calib
