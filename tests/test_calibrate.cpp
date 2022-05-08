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

#include <gtest/gtest.h>

#include <smooth/diff.hpp>
#include <smooth/spline/bspline.hpp>

#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/measurements/acceleration.hpp>
#include <smooth/calib/measurements/landmark_pixel.hpp>
#include <smooth/calib/measurements/rate.hpp>

using namespace smooth::calib;

TEST(Calibrate, SplineData)
{
  std::vector<smooth::SE3d> pp{smooth::SE3d::Identity()};

  for (auto i = 0u; i < 10; ++i) {
    pp.push_back(pp.back() + 0.3 * Eigen::Vector<double, 6>::Random());
  }

  smooth::BSpline<5, smooth::SE3d> spline(0, 0.1, pp);

  auto s1 = std::make_shared<Accelerometer>();
  auto s2 = std::make_shared<Gyro>();
  auto s3 = std::make_shared<Camera>();
  s1->t_BS()->prior_std().setConstant(-1);
  s2->t_BS()->prior_std().setConstant(-1);
  s3->t_BS()->prior_std().setConstant(-1);

  auto lm = std::make_shared<Var<VecX>>(VecX{{1, 2, 3}}, VecX::Ones(3));

  smooth::SE3d P_BS1(smooth::SO3d::Identity(), Eigen::Vector3d{1, 0, 0.5});
  smooth::SE3d P_BS2(smooth::SO3d::rot_x(0.5), Eigen::Vector3d{0, 0.2, 0});
  smooth::SE3d P_BS3(smooth::SO3d::rot_y(-0.5), Eigen::Vector3d{0.2, 0, 0});

  std::vector<std::shared_ptr<const Residual>> residuals;

  for (auto t_B = spline.t_min(); t_B < spline.t_max(); t_B += 0.1) {
    smooth::Tangent<smooth::SE3d> vel_B, acc_B;
    const auto P_WB = spline(t_B, vel_B, acc_B);

    const auto kin_s1 = Measurement::EvalData::Kinematics{
      .t_S  = t_B,
      .P_WS = P_WB * P_BS1,
      .v_S  = P_BS1.inverse().Ad() * vel_B,
      .a_S  = P_BS1.inverse().Ad() * acc_B,
    };

    const auto kin_s2 = Measurement::EvalData::Kinematics{
      .t_S  = t_B,
      .P_WS = P_WB * P_BS2,
      .v_S  = P_BS2.inverse().Ad() * vel_B,
      .a_S  = P_BS2.inverse().Ad() * acc_B,
    };

    auto m1 = std::make_shared<Acceleration>(s1);
    auto m2 = std::make_shared<Rate>(s2);

    m1->sample_inplace(kin_s1, Eigen::VectorXd::Constant(3, 0.1));
    m2->sample_inplace(kin_s2, Eigen::VectorXd::Constant(3, 0.1));

    residuals.push_back(m1);
    residuals.push_back(m2);
  }

  for (auto t_B = spline.t_min(); t_B < spline.t_max(); t_B += 2) {
    smooth::Tangent<smooth::SE3d> vel_B, acc_B;
    const auto P_WB = spline(t_B, vel_B, acc_B);

    const auto kin_s3 = Measurement::EvalData::Kinematics{
      .t_S  = t_B,
      .P_WS = P_WB * P_BS3,
      .v_S  = P_BS3.inverse().Ad() * vel_B,
      .a_S  = P_BS3.inverse().Ad() * acc_B,
    };

    auto m3 = std::make_shared<LandMarkPixel>(s3, lm);
    m3->sample_inplace(kin_s3, Eigen::VectorXd::Constant(2, 0.1));

    residuals.push_back(m3);
  }

  Calibrator cal(residuals);

  auto [v_rn, v_so3, v_se3] = cal.get_x0();
  for (auto & x : v_se3) { x.setRandom(); }
  for (auto & x : v_so3) { x.setRandom(); }
  for (auto & x : v_rn) { x.setRandom(); }

  const auto J_ana = cal.J(v_rn, v_so3, v_se3);

  const auto [unused, J_num] =
    smooth::diff::dr<1, smooth::diff::Type::Numerical>(cal, smooth::wrt(v_rn, v_so3, v_se3));

  ASSERT_TRUE(Eigen::MatrixXd(J_ana).isApprox(J_num, 1e-6));
}
