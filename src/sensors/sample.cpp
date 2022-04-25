#include "smooth/calib/sensors/sample.hpp"

namespace smooth::calib {

Sample::Sample(
  std::shared_ptr<const Sensor> sensor, const std::vector<double> & times_in, int n_extra)
    : m_sensor(std::move(sensor)), times(times_in)
{
  var_local.setZero(n_extra);
  var_local_std.setOnes(n_extra);
}

Sample::~Sample() = default;

std::optional<Eigen::MatrixXd> Sample::dh_dPS(const SampleVars &, int) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd> Sample::dh_dvS(const SampleVars &, int) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd> Sample::dh_daS(const SampleVars &, int) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd> Sample::dh_dintr(const SampleVars &) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd> Sample::dh_dlocal(const SampleVars &) const { return std::nullopt; }

}  // namespace smooth::calib
