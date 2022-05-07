#include "smooth/calib/residual_group.hpp"

namespace smooth::calib {

ResidualGroup::ResidualGroup() = default;

ResidualGroup::~ResidualGroup() = default;

VarPriorVariant ResidualGroup::var() const { return std::monostate{}; }

}  // namespace smooth::calib
