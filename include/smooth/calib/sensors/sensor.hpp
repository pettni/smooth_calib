// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <optional>

#include "../types.hpp"
#include "../variables/variable.hpp"

namespace smooth::calib {

/**
 * @brief A sensor has a position, clock offset, and intrinsic parameters.
 *
 * This is a base class that is not intended for direct usage.
 */
class Sensor
{
public:
  class Config
  {
  public:
    using VariableMap = std::unordered_map<std::string, std::shared_ptr<VarBase>>;

    virtual ~Config();

    virtual std::shared_ptr<Sensor>
    create_sensor(const std::unordered_map<std::string, std::shared_ptr<VarBase>> & vars) const = 0;

  protected:
    static void set_frame_var(std::shared_ptr<Sensor> & sensor, const std::string & var_name, const VariableMap & vars);

    static void set_clock_var(
      std::shared_ptr<Sensor> & sensor, const std::optional<std::string> & var_name, const VariableMap & vars);

    static void set_intr_var(std::shared_ptr<Sensor> & sensor, const std::string & var_name, const VariableMap & vars);
  };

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

  std::string description() const;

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
