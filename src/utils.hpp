#ifndef UTILS_HPP_
#define UTILS_HPP_

#include "types.hpp"

namespace smooth::calib {

template<typename Derived>
Eigen::VectorXi idx_of_positives(const Eigen::MatrixBase<Derived> & C)
{
  Eigen::VectorXi I = Eigen::VectorXi::LinSpaced(C.size(), 0, static_cast<int>(C.size()) - 1);
  I.conservativeResize(
    std::stable_partition(I.data(), I.data() + I.size(), [&C](int i) { return C(i) > 0; })
    - I.data());
  return I;
}

inline ReduVariant full_to_red(const FullVariant & full_val, const Eigen::VectorXi & I)
{
  const auto dof = I.size();

  return std::visit(
    overloaded{
      [&](const SE3d & x) -> ReduVariant {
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
      [&](const VecXd & x) -> ReduVariant {
        VecXd var_red(dof);
        for (auto i = 0u; i < dof; ++i) { var_red(i) = x(I(i)); }
        return var_red;
      },
      [](std::monostate) -> ReduVariant { throw std::runtime_error("Invalid variant"); },
    },
    full_val);
}

inline void
red_to_full(FullVariant & full_val, const ReduVariant & redu_val, const Eigen::VectorXi & I)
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
      [&](VecXd & x) {
        const auto & var_red = std::get<VecXd>(redu_val);
        for (auto i = 0u; i < dof; ++i) { x(I(i)) = var_red(i); }
      },
      [](std::monostate) { throw std::runtime_error("Invalid variant"); },
    },
    full_val);
}

}  // namespace smooth::calib

#endif  // UTILS_HPP_
