// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/transforms/smoothen.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/enum.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>

#include "smooth/calib/math/savitzky_golay.hpp"

/// @brief Helper type for std::visit
template<class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};

namespace smooth::calib {

Smoothen::Smoothen(const Smoothen::Config & config) : m_config(config) {}

Smoothen::~Smoothen() = default;

template<typename SampleDataType>
TypedTimeSeries<SampleDataType> smoothen(const TypedTimeSeries<SampleDataType> & in, unsigned k, unsigned n)
{
  const auto num_in = in.size();

  if (num_in < 2 * n) { return {}; }

  const std::size_t num_out = num_in - 2 * n;

  const auto num_dof = in.front().y.size();
  const auto t0      = in.front().t_S;

  TypedTimeSeries<SampleDataType> out(num_out);
  for (auto i = 0u; i < num_out; ++i) {
    out[i].t_S = in[i + n].t_S;
    out[i].y.setZero(num_dof);
  }

  std::vector<double> ts(num_in);
  std::vector<double> xs(num_in);
  for (auto i = 0u; i < num_in; ++i) {
    ts[i] = std::chrono::duration_cast<std::chrono::duration<double>>(in[i].t_S - t0).count();
  }

  for (auto dof = 0u; dof < num_dof; ++dof) {
    for (auto i = 0u; i < num_in; ++i) { xs[i] = in[i].y(dof); }
    const auto [t_sm, x_sm, dx_sm] = savitzky_golay(ts, xs, k, n);
    for (auto i = 0u; i < num_out; ++i) { out[i].y(dof) = x_sm[i]; }
  }

  return out;
}

Dataset Smoothen::apply(const Dataset & dataset) const
{
  Dataset ret;

  std::visit(
    overloaded{
      [&](const auto & x) { ret = smoothen(x, m_config.k, m_config.n); },
      [](const TypedTimeSeries<SE3d> &) { throw std::runtime_error("Not supported"); },
      [](const std::vector<TypedSampleWithId<Vec2d>> &) { throw std::runtime_error("Not supported"); }},
    dataset);

  return ret;
}

}  // namespace smooth::calib

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Smoothen::Config, k, n);

EZ_YAML_REGISTER(smooth::calib::Transform, "!smoothen", smooth::calib::Smoothen, smooth::calib::Smoothen::Config);
