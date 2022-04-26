#ifndef SMOOTH__CALIB__CALIBRATE_HPP_
#define SMOOTH__CALIB__CALIBRATE_HPP_

#include <memory>
#include <vector>

#include "sensors/sensor.hpp"

namespace smooth::calib {

/**
 * @brief A Sample represents a measurement associated with a particular sensor.
 *
 * @param sensors sensors to calibrate.
 * @param samples measurement samples.
 *
 * @note Every sample in samples must be associated with a sensor in sensors.
 */
void calibrate(
  const std::vector<std::shared_ptr<Sensor>> & sensors,
  const std::vector<std::shared_ptr<Measurement>> & measurements,
  const std::vector<Sample> & samples);

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__CALIBRATE_HPP_
