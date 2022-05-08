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

#pragma once

#include "../sensor.hpp"

namespace smooth::calib {

class Camera : public Sensor
{
public:
  Camera(std::string name);

  /// @brief Extract x focal length from intrinsics vector.
  static auto & Fx(MaybeConstRn auto & intr) { return intr(0); }
  /// @brief Extract y focal length from intrinsics vector.
  static auto & Fy(MaybeConstRn auto & intr) { return intr(1); }
  /// @brief Extract x pixel offset from intrinsics vector.
  static auto & Cx(MaybeConstRn auto & intr) { return intr(2); }
  /// @brief Extract y pixel offset from intrinsics vector.
  static auto & Cy(MaybeConstRn auto & intr) { return intr(3); }
  /// @brief Extract distortion vector from intrinsics vector.
  static auto Distortion(MaybeConstRn auto & intr) -> MaybeConstRnRef<decltype(intr), 5>
  {
    return intr.template segment<5>(4);
  }
};

}  // namespace smooth::calib
