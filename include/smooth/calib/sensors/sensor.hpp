// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <open3d/geometry/Geometry3D.h>

#include "../types.hpp"
#include "../variable.hpp"

namespace smooth::calib {

/**
 * @brief A sensor has a position, clock offset, and intrinsic parameters.
 *
 * This is a base class that is not intended for direct usage.
 */
class Sensor
{
public:
  /// @brief Destructor.
  virtual ~Sensor();

  /// @brief Get sensor name.
  const std::string & name() const;

  //!@{
  //! Getters.
  const std::shared_ptr<Var<double>> & t_BS() const;
  const std::shared_ptr<Var<SE3d>> & P_BS() const;
  const std::shared_ptr<Var<VecXd>> & intr() const;
  //!@}

  //!@{
  //! Setters.
  void set_t_BS(std::shared_ptr<Var<double>> var);
  void set_P_BS(std::shared_ptr<Var<SE3d>> var);
  void set_intr(std::shared_ptr<Var<VecXd>> var);
  //!@}

protected:
  /**
   * @brief Constructor.
   *
   * @param name sensor identifier
   * @param n_intr Number of intrinsic calibration parameters.
   *
   * On construction new variables are created. They can be replaced by calling the mutable
   * accessors to share variables between sensors. An IMU can for example be represented as a
   * collocated accelerometer and gyro that share the same optimization variables.
   */
  Sensor(std::string name, int n_intr);

private:
  std::string m_name{};
  std::shared_ptr<Var<double>> m_t_BS{};
  std::shared_ptr<Var<SE3d>> m_P_BS{};
  std::shared_ptr<Var<VecXd>> m_intr{};
};

}  // namespace smooth::calib
