// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "expr.hpp"

namespace smooth::calib {

/**
 * @brief Compute derivative from product rule.
 *
 * @param[out] dx_dz dx/dzs...
 * @param[in] dx_dys Derivative of x w.r.t. ys... Range on form {{y0ptr, dx_dy0}, {y1ptr, dx_dy1}, ...}
 * @param[in] dys_dzs Derivatives of ys w.r.t.  zs...
 *
 * It is assumed that dy_dz[y_ptr] exists for all keys y_ptr in dx_dy.
 */
void product_rule(Der & dx_dzs, std::ranges::range auto && dx_dys, const DerivativeMap & dys_dzs);

}  // namespace smooth::calib

#include "detail/utils_impl.hpp"
