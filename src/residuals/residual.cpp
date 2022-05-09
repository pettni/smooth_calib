// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/residual.hpp"

namespace smooth::calib {

constexpr double inf = std::numeric_limits<double>::infinity();

Residual::Residual() = default;

Residual::~Residual() = default;

std::pair<double, double> Residual::t_lim() const { return {inf, -inf}; }

std::vector<const VarBase *> Residual::variables() const { return {}; }

}  // namespace smooth::calib
