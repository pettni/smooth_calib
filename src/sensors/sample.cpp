#include "smooth/calib/sensors/sample.hpp"

namespace smooth::calib {

Sample::Sample(std::shared_ptr<const Sensor> m_sensor, const std::vector<double> & times)
    : m_sensor(std::move(m_sensor)), m_times(times)
{}

Sample::~Sample() = default;

int Sample::n_extra() const { return 0; }

int Sample::n_times() const { return m_times.size(); }

const std::vector<double> & Sample::times() const { return m_times; }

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

std::optional<Eigen::MatrixXd> Sample::dh_dintrinsics(const SampleVars &) const
{
  return std::nullopt;
}

std::optional<Eigen::MatrixXd> Sample::dh_dextra(const SampleVars &) const { return std::nullopt; }

}  // namespace smooth::calib
