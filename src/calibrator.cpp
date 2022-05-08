// smooth_calib: Sensor Calibration for Mobile Robots
// https://github.com/pettni/smooth
//
// Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//
// Copyright (c) 2021 Petter Nilsson
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "smooth/calib/calibrator.hpp"

#include <ranges>
#include <unordered_set>

#include "utils.hpp"

namespace smooth::calib {

struct Calibrator::Impl
{
  struct VarInfo
  {
    /// @brief Active dof's
    Eigen::VectorXi I{};
    /// @brief Reduced variable type
    enum class PTypes { Rn, SO3, SE3 } x_type;
    /// @brief Start index in jacobian vector
    Eigen::Index beg{0};
    /// @brief Position in appropriate Manifoldvector x
    std::size_t x_pos;
    /// @brief Degrees of freedom of reduced variable
    inline Eigen::Index dof() const { return I.size(); }
  };

  Eigen::Index n_res;
  Eigen::Index n_var;

  std::size_t n_rn, n_so3, n_se3;

  std::unordered_map<const VarBase *, VarInfo> var_info;
};

Calibrator::Calibrator() : m_vm(0.5), m_impl(std::make_unique<Impl>()) {}

Calibrator::Calibrator(const std::vector<std::shared_ptr<Residual>> & residuals)
    : m_residuals(residuals), m_vm(0.5), m_impl(std::make_unique<Impl>())
{
  /// CREATE SPLINE VARIABLES

  // find min and max
  const auto get_tmin = [](const auto & x) { return x->t_lim().first; };
  const auto get_tmax = [](const auto & x) { return x->t_lim().second; };
  const auto tmin     = std::ranges::min(std::views::transform(m_residuals, get_tmin));
  const auto tmax     = std::ranges::max(std::views::transform(m_residuals, get_tmax));

  m_vm.update_tlim(tmin, tmax);  // creates spline variables in variable manager

  /// CREATE REGULAR VARIABLES

  std::size_t n_rn{0}, n_so3{0}, n_se3{0};
  Eigen::Index dof_rn{0}, dof_so3{0}, dof_se3{0};

  // define varinfo for spline variables
  for (const auto & var : m_vm.kin_vars()) {
    m_impl->var_info.insert({
      &var,
      {
        .I      = Eigen::VectorXi{{0, 1, 2, 3, 4, 5}},
        .x_type = Impl::VarInfo::PTypes::SE3,
        .beg    = dof_se3,
        .x_pos  = n_se3++,
      },
    });
    dof_se3 += 6;
  }

  // define varinfo for regular variables
  for (const auto & res : m_residuals) {
    for (auto var : res->variables()) {
      if (!m_impl->var_info.contains(var)) {
        const auto I        = idx_of_positives(var->prior_std());
        const auto redu_val = full_to_red(var->prior_val_variant(), I);

        Eigen::Index beg;
        std::size_t x_pos;
        Impl::VarInfo::PTypes x_type;

        std::visit(
          overloaded{
            [&](const VecX &) {
              x_type = Impl::VarInfo::PTypes::Rn;
              beg    = dof_rn;
              x_pos  = n_rn++;

              dof_rn += I.size();
            },
            [&](const SO3d &) {
              x_type = Impl::VarInfo::PTypes::SO3;
              beg    = dof_so3;
              x_pos  = n_so3++;

              dof_so3 += I.size();
            },
            [&](const SE3d &) {
              x_type = Impl::VarInfo::PTypes::SE3;
              beg    = dof_se3;
              x_pos  = n_se3++;

              dof_se3 += I.size();
            },
            [](std::monostate) { throw std::runtime_error("Variable not initialized."); },
          },
          redu_val);

        m_impl->var_info.insert({
          var,
          {
            .I      = idx_of_positives(var->prior_std()),
            .x_type = x_type,
            .beg    = beg,
            .x_pos  = x_pos,
          },
        });
      }
    }
  }

  m_impl->n_rn  = n_rn;
  m_impl->n_so3 = n_so3;
  m_impl->n_se3 = n_se3;

  // must update beg with stuff before
  for (auto & [var, info] : m_impl->var_info) {
    switch (info.x_type) {
    case Impl::VarInfo::PTypes::Rn: {
      // do nothing
      break;
    }
    case Impl::VarInfo::PTypes::SO3: {
      info.beg += dof_rn;
      break;
    }
    case Impl::VarInfo::PTypes::SE3: {
      info.beg += dof_rn + dof_so3;
      break;
    }
    };
  }

  /// TOTAL NUMBER OF RESIDUALS AND VARIABLES DOF

  const auto get_ny = [](auto sum, const auto & r) { return sum + r->n_y(); };
  m_impl->n_res     = std::accumulate(m_residuals.begin(), m_residuals.end(), 0, get_ny);
  m_impl->n_var     = dof_rn + dof_so3 + dof_se3;

  // ADD ALL VARIABLES TO THE MANAGER.

  // the spline variables are already there, but this is not an issue for correctness
  for (const auto & [var, info] : m_impl->var_info) { m_vm.insert(var); }
}

Calibrator::~Calibrator() = default;

std::tuple<ManifoldVector<Eigen::VectorXd>, ManifoldVector<SO3d>, ManifoldVector<SE3d>>
Calibrator::get_x0() const
{
  ManifoldVector<SE3d> var_se3(m_impl->n_se3);
  ManifoldVector<SO3d> var_so3(m_impl->n_so3);
  ManifoldVector<VecX> var_rn(m_impl->n_rn);

  for (auto & [var, info] : m_impl->var_info) {
    const auto & full_val = m_vm.get_val_variant(var);
    const auto var_red    = full_to_red(full_val, info.I);
    const auto x_pos      = info.x_pos;
    std::visit(
      overloaded{
        [&](const VecX & x) { var_rn[x_pos] = x; },
        [&](const SO3d & x) { var_so3[x_pos] = x; },
        [&](const SE3d & x) { var_se3[x_pos] = x; },
        [](std::monostate) { throw std::runtime_error("Invalid variant"); },
      },
      var_red);
  }

  return std::make_tuple(var_rn, var_so3, var_se3);
}

VecX Calibrator::operator()(
  const ManifoldVector<Eigen::VectorXd> & x_rn,
  const ManifoldVector<SO3d> & x_so3,
  const ManifoldVector<SE3d> & x_se3)
{
  update_variables(x_rn, x_so3, x_se3);

  VecX r = VecX::Zero(m_impl->n_res);

  for (Eigen::Index row = 0u; const auto & residual : m_residuals) {
    const auto ny      = residual->n_y();
    r.segment(row, ny) = (*residual)(m_vm);
    row += ny;
  }

  return r;
}

Eigen::SparseMatrix<double, Eigen::RowMajor> Calibrator::J(
  const ManifoldVector<Eigen::VectorXd> & x_rn,
  const ManifoldVector<SO3d> & x_so3,
  const ManifoldVector<SE3d> & x_se3)
{
  update_variables(x_rn, x_so3, x_se3);

  Eigen::SparseMatrix<double, Eigen::RowMajor> J(m_impl->n_res, m_impl->n_var);

  for (Eigen::Index row = 0; const auto & residual : m_residuals) {
    const auto ny = residual->n_y();
    for (const auto & block : residual->Jblocks(m_vm)) {
      const auto vinf = m_impl->var_info.at(block.var);
      block_add(J, row, vinf.beg, block.J(Eigen::all, vinf.I));
    }
    row += ny;
  }

  return J;
}

void Calibrator::update_variables(
  const ManifoldVector<Eigen::VectorXd> & x_rn,
  const ManifoldVector<SO3d> & x_so3,
  const ManifoldVector<SE3d> & x_se3)
{
  for (auto & [var, info] : m_impl->var_info) {
    auto & full_val = m_vm.get_val_variant(var);
    switch (info.x_type) {
    case Impl::VarInfo::PTypes::Rn: {
      red_to_full(full_val, x_rn[info.x_pos], info.I);
      break;
    }
    case Impl::VarInfo::PTypes::SO3: {
      red_to_full(full_val, x_so3[info.x_pos], info.I);
      break;
    }
    case Impl::VarInfo::PTypes::SE3: {
      red_to_full(full_val, x_se3[info.x_pos], info.I);
      break;
    }
    };
  }
}

}  // namespace smooth::calib
