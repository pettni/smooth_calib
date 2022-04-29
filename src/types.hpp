#ifndef TYPES_HPP_
#define TYPES_HPP_

#include <Eigen/Dense>
#include <smooth/se3.hpp>
#include <smooth/so3.hpp>

#include <variant>

namespace smooth::calib {

using VecXd = Eigen::VectorXd;
using MatXd = Eigen::MatrixXd;

using FullVariant = std::variant<std::monostate, VecXd, SE3d>;

using ReduVariant = std::variant<std::monostate, VecXd, SO3d, SE3d>;

/// @brief Helper type for std::visit
template<class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};

}  // namespace smooth::calib

#endif  // TYPES_HPP_
