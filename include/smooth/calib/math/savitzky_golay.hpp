// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <span>
#include <vector>

namespace smooth::calib {

/**
 * @brief Savitsky-Golay filtering of a signal sampled at irregular time points.
 *
 * @param t_in signal sample points.
 * @param x_in signal sample values.
 * @param k polynomial degree.
 * @param n number of datapoints to fit. @return (t_out, x_out).
 *
 * @return {t_out, x_out, dx_out}
 *
 * @note The two inequalities x_in.size() >= 2 * n + 1 > k must be satisfied
 *
 * The smoothened at t_k is obtained by fitting a polynomial
 * \f[
 *   p(t) = Σ_{i=0}^k c_i b_i(t),
 * \f]
 * to the input data points (t_{k-n}, x_{k-n}), ..., (t_{k+n}, x_{k+n}).
 */
std::tuple<std::vector<double>, std::vector<double>, std::vector<double>>
savitzky_golay(std::span<const double> t_in, std::span<const double> x_in, unsigned k, unsigned n);

/**
 * @brief Savitsky-Golay filtering of a signal sampled with a constant sample rate.
 *
 * This is faster than the irregularly sampled version.
 *
 * @param x_in signal sample values.
 * @param k polynomial degree.
 * @param n number of datapoints to fit. @return (t_out, x_out).
 *
 * @return {x_out, dx_out}, each of length x_in.size() - 2 * n.
 *
 * @note The two inequalities x_in.size() >= 2 * n + 1 > k must be satisfied
 *
 * The derivative dx_out is with respect to index. If x_in is obtained from sampling every 'h' s, the time derivative is
 * dx/dt = dx_out / h
 */
std::tuple<std::vector<double>, std::vector<double>>
savitzky_golay(std::span<const double> x_in, unsigned k, unsigned n);

}  // namespace smooth::calib
