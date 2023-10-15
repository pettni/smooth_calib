// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/transforms/subsample.hpp"

#include <iostream>
#include <variant>

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/enum.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>

namespace smooth::calib {

Subsample::Subsample(const Subsample::Config & config) : m_config(config) {}

Subsample::~Subsample() = default;

Dataset Subsample::apply(const Dataset & dataset) const
{
  Dataset result = dataset;

  if (m_config.type == Config::Type::DT) {
    if (!m_config.dt.has_value() || m_config.k.has_value()) {
      throw std::invalid_argument("Subsample: type DT requires dt (and not k) to be set");
    }

    const auto visitor = [this](auto & x) {
      std::chrono::nanoseconds t_last{std::numeric_limits<std::chrono::nanoseconds::rep>::min()};

      auto it1 = std::begin(x);
      auto it2 = std::begin(x);

      while (it2 < std::end(x)) {
        if (it2->t_S > t_last + m_config.dt.value()) {
          t_last = it2->t_S;
          std::swap(*it1, *it2);
          ++it1;
          ++it2;
        } else {
          ++it2;
        }
      }

      x.erase(it1, std::end(x));
    };

    std::visit(visitor, result);

  } else if (m_config.type == Config::Type::DK) {
    if (m_config.dt.has_value() || !m_config.k.has_value()) {
      throw std::invalid_argument("Subsample: type DK requires k (and not dt) to be set");
    }
    auto dk = m_config.k.value();

    const auto visitor = [dk](auto & x) {
      auto it1 = std::begin(x);
      auto it2 = std::begin(x);

      while (it2 < std::end(x)) {
        std::swap(*it1, *it2);
        ++it1;
        std::advance(it2, dk);
      }

      x.erase(it1, x.end());
    };

    if (dk > 1) { std::visit(visitor, result); }

  } else if (m_config.type == Config::Type::TOTAL) {
    if (m_config.dt.has_value() || !m_config.k.has_value()) {
      throw std::invalid_argument("Subsample: type TOTAL requires k (and not dt) to be set");
    }

    if (m_config.k.value() < 2) { throw std::invalid_argument("Subsample: type TOTAL requires k >= 1"); }

    const std::size_t N = std::visit([](const auto & x) { return x.size(); }, result);
    const double dk     = static_cast<double>(N - 1) / static_cast<double>(m_config.k.value() - 1);

    const auto visitor = [dk, N](auto & x) {
      auto it1 = std::begin(x);
      for (double i2d = 0.;; i2d += dk) {
        const std::size_t i2 = static_cast<std::size_t>(std::lround(i2d));
        if (i2 >= N) { break; }
        std::swap(*it1, x[i2]);
        ++it1;
      }

      x.erase(it1, x.end());
    };

    if (dk > 1) { std::visit(visitor, result); }
  }

  return result;
}

}  // namespace smooth::calib

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Subsample::Config, type, dt, k);

EZ_YAML_REGISTER(smooth::calib::Transform, "!subsample", smooth::calib::Subsample, smooth::calib::Subsample::Config);
