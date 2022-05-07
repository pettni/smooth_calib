#include "smooth/calib/residual.hpp"

namespace smooth::calib {

Residual::Residual(int n_y) : m_n_y(n_y) {}

Residual::~Residual() = default;

int Residual::n_y() const { return m_n_y; }

VarPriorVariant Residual::var() const { return std::monostate{}; }

}  // namespace smooth::calib
