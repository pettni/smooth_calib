#pragma once

#include <memory>

#include "types.hpp"
#include "variable.hpp"

namespace smooth::calib {

/**
 * @brief A sensor has a position, clock offset, and intrinsic parameters.
 */
class Sensor
{
public:
  /**
   * @brief Constructor.
   *
   * @param name sensor identifier
   * @param n_intr Number of intrinsic calibration parameters.
   */
  Sensor(std::string name, int n_intr);

  /// @brief Destructor
  virtual ~Sensor();

  /// @brief Get sensor name
  const std::string & name() const;

  //!@{
  //! Non-mutable accessor.
  const Var<double> & t_BS() const;
  const Var<SE3d> & P_BS() const;
  const Var<VecX> & intr() const;
  //!@}

  //!@{
  //! Mutable accessor
  Var<double> & t_BS();
  Var<SE3d> & P_BS();
  Var<VecX> & intr();
  //!@}

private:
  std::string m_name;
  Var<double> m_t_BS;
  Var<SE3d> m_P_BS;
  Var<VecX> m_intr;
};

}  // namespace smooth::calib
