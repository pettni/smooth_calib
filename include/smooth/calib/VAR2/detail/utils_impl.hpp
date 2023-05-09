#pragma once

#include <fmt/format.h>

#include "../utils.hpp"

namespace smooth::calib {

void product_rule(Der & dx_dzs, std::ranges::range auto && dx_dys, const DerivativeMap & dys_dzs)
{
  // zero all existing derivatives (if any)
  for (auto & [zptr, dx_dz] : dx_dzs) { dx_dz.setZero(); }

  // add upp all output derivatives
  for (const auto & [yptr, dx_dy] : dx_dys) {
    const auto ydof = dx_dy.cols();
    for (const auto & [zptr, dy_dz] : dys_dzs.at(yptr)) {
      if (ydof != dy_dz.rows()) {
        throw std::runtime_error(fmt::format("Product rule: dimension mismatch: {}!={}", ydof, dy_dz.rows()));
      }
      if (dx_dzs.contains(zptr)) {
        auto & dx_dz = dx_dzs.at(zptr);
        if (dx_dy.rows() != dx_dz.rows()) {
          throw std::runtime_error(fmt::format("Product rule: dimension mismatch: {}!={}", dx_dy.rows(), dx_dz.rows()));
        }
        if (dy_dz.cols() != dx_dz.cols()) {
          throw std::runtime_error(fmt::format("Product rule: dimension mismatch: {}!={}", dy_dz.cols(), dx_dz.cols()));
        }
        dx_dz += dx_dy * dy_dz;
      } else {
        dx_dzs[zptr] = dx_dy * dy_dz;
      }
    }
  }
}

}  // namespace smooth::calib
