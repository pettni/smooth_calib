// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include <boost/hana/define_struct.hpp>
#include <ezconfig/yaml_fwd.hpp>
#include <ezconfig/yaml_types/hana_fwd.hpp>
#include <ezconfig/yaml_types/stl_fwd.hpp>

#include "smooth/calib/algebra/trajs/traj.hpp"
#include "smooth/calib/types.hpp"

namespace smooth::calib {

/**
 * @brief A sensor has a position, clock offset, and intrinsic parameters.
 *
 * This is a base class that is not intended for direct usage.
 */
class Sensor
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Sensor name
      (std::string, name),
      /// @brief Name of a SE3 Trajectory.
      (std::string, P_WS),
      /// @brief Name of a scalar Trajectory modeling the sensor clock offset. If not provided a zero offset is used.
      (std::optional<std::string>, t_WS));
  };

  struct FactoryArg
  {
    const std::unordered_map<std::string, std::shared_ptr<ExprBase>> & exprs;
    const std::unordered_map<std::string, std::shared_ptr<TrajBase>> & trajs;
  };

  /// @brief Create a sensor using the global registry.
  static std::shared_ptr<Sensor> Create(const YAML::Node & yaml, const FactoryArg & args);

  /// @brief Constructor.
  Sensor();

  /// @brief Constructor.
  Sensor(std::string name, std::shared_ptr<Traj<double>> t_WS = nullptr, std::shared_ptr<Traj<SE3d>> P_WS = nullptr);

  /// @brief Constructor from config and trajectory map.
  Sensor(const Config & config, const FactoryArg & args);

  /// @brief Destructor.
  virtual ~Sensor();

  /// @brief Sensor description.
  std::string description() const;

  /// @brief Get expression for world time at sensor time.
  std::shared_ptr<const Expr<double>> t_W(double t_S) const;

  /// @brief Get expression for sensor pose at measurement time.
  std::shared_ptr<const Expr<SE3d>> P_WS(double t_S) const;

  /// @brief Get expression for sensor velocity at measurement time.
  std::shared_ptr<const Expr<Vec6d>> v_S(double t_S) const;

  /// @brief Get expression for sensor acceleration at measurement time.
  std::shared_ptr<const Expr<Vec6d>> a_S(double t_S) const;

public:
  /// @brief Sensor name.
  std::string name_{};

  /**
   * @brief Sensor time offset w.r.t. wall (reference) clock.
   *
   * @note For technical reasons the dependent variable for this trajectory is t_S (rather than t_W).
   * That is, reference time is t_W = t_WS(t_S) + t_S. Typically this is a variable (not a trajectory)
   * in which case it does not matter.
   */
  std::shared_ptr<Traj<double>> t_WS_{};

  /// @brief Sensor pose in world (reference) frame.
  std::shared_ptr<Traj<SE3d>> P_WS_{};

protected:
};

}  // namespace smooth::calib

/// @brief Declare a global factory for Sensor.
EZ_FACTORY_DECLARE(smooth::calib::Sensor, const YAML::Node &, const smooth::calib::Sensor::FactoryArg &);

/// @brief Macro to register a Sensor derived class with the global factory.
#define CALIB_SENSOR_REGISTER(tag, Derived)                                    \
  EZ_FACTORY_REGISTER(                                                         \
    tag,                                                                       \
    [](const YAML::Node & y, const smooth::calib::Sensor::FactoryArg & args) { \
      return std::make_unique<Derived>(y.as<Derived::Config>(), args);         \
    },                                                                         \
    smooth::calib::Sensor,                                                     \
    const YAML::Node &,                                                        \
    const smooth::calib::Sensor::FactoryArg &);
