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

#ifndef SMOOTH__CALIB__GYRO_HPP_
#define SMOOTH__CALIB__GYRO_HPP_

#include <memory>

#include "sample.hpp"
#include "sensor.hpp"

namespace smooth::calib {

class Gyro : public Sensor
{
  Gyro(std::string name);
};

class GyroSample : public Sample
{
public:
  GyroSample(std::shared_ptr<const Gyro> sensor, double t_S, const Eigen::Vector3d & vrot_S);

  int n_res() const override;

  Eigen::VectorXd h(const SampleVars & vars) const override;

  Eigen::MatrixXd sqrt_inf() const override;

  std::optional<Eigen::MatrixXd> dh_dvS(const SampleVars & vars, int n) const override;

  std::optional<Eigen::MatrixXd> dh_dintr(const SampleVars & vars) const override;

private:
  double m_time;
  Eigen::Vector3d m_vrot_S;
};

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__GYRO_HPP_
