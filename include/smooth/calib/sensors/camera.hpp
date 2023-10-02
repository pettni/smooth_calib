// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"
#include "smooth/calib/algebra/exprs/expr.hpp"

namespace smooth::calib {

class Camera : public Sensor
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      (Sensor::Config, base),
      /// @brief Name of a Vec4 expression representing [fx, fy, cx, cy]
      (std::string, camera_matrix),
      /// @brief Name of a Vec5 expression representing a plump bob model.
      (std::string, distortion));
  };

  using Sensor::Sensor;

  Camera(const Config & config, const FactoryArg & args);

public:
  // fx, fy, cx, cy
  std::shared_ptr<Expr<Vec4d>> camera_matrix_;
  // plump bob model
  std::shared_ptr<Expr<Vec5d>> distortion_;
};

}  // namespace smooth::calib
