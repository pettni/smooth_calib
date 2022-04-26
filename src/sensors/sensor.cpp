// smooth_calib: Robot Sensor Calibration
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

#include "smooth/calib/sensors/sensor.hpp"

#include <random>

namespace smooth::calib {

Sensor::~Sensor() = default;

Sensor::Sensor(std::string name, int n_int) : m_name(std::move(name))
{
  var_intr.setZero(n_int);
  var_intr_std.setOnes(n_int);
}

Measurement::Measurement(int n_extra)
{
  var_local.setZero(n_extra);
  var_local_std.setOnes(n_extra);
}

Measurement::~Measurement() = default;

std::optional<Eigen::MatrixXd>
Measurement::dh_dPS(const Sensor &, const std::vector<Spatial> &, int) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd>
Measurement::dh_dvS(const Sensor &, const std::vector<Spatial> &, int) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd>
Measurement::dh_daS(const Sensor &, const std::vector<Spatial> &, int) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd>
Measurement::dh_dintr(const Sensor &, const std::vector<Spatial> &) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd>
Measurement::dh_dlocal(const Sensor &, const std::vector<Spatial> &) const
{
  return std::nullopt;
}

Sample sample_sensor(
  const std::shared_ptr<const Sensor> & sensor,
  const std::shared_ptr<const Measurement> & measurement,
  const std::vector<Spatial> & spatial,
  const Eigen::VectorXd & std)
{
  if (std.size() != measurement->n_res()) {
    throw std::invalid_argument("sample_sensor: std wrong size");
  }

  auto r = spatial | std::views::transform([](const auto & x) { return x.t; });
  std::vector times(std::ranges::begin(r), std::ranges::end(r));

  static std::mt19937 gen{std::random_device{}()};
  static std::normal_distribution<> dist;

  // noise-free measurement
  Eigen::VectorXd result = measurement->h(*sensor, spatial);
  // add noise
  result += Eigen::VectorXd(result.size()).unaryExpr([&](auto) { return dist(gen); });

  return Sample{
    .sensor      = sensor,
    .measurement = measurement,
    .times       = times,
    .result      = result,
    .sqrt_inv    = std.cwiseMax(1e-10).cwiseInverse().asDiagonal(),
  };
}

}  // namespace smooth::calib
