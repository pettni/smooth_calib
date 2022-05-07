#include "smooth/calib/residual.hpp"

namespace smooth::calib {

Residual::Residual() = default;

Residual::~Residual() = default;

std::optional<std::pair<double, double>> Residual::t_lim() const { return {}; }

std::vector<const VarBase *> Residual::variables() const { return {}; }

}  // namespace smooth::calib
