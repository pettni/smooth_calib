#ifndef SMOOTH__CALIB__CALIBRATE_HPP_
#define SMOOTH__CALIB__CALIBRATE_HPP_

#include <memory>
#include <vector>

#include "sensors/sample.hpp"

namespace smooth::calib {

/**
 * @brief A Sample represents a measurement associated with a particular sensor.
 */
void calibrate(const std::vector<std::unique_ptr<Sample>> & samples);

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__CALIBRATE_HPP_
