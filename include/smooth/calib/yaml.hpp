// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Utilities for converting to and from YAML.
 *
 * @note Template implementations are in detail/yaml_impl.hpp, include that
 * file to compile templates that are not included in the library.
 */

#pragma once

#include <filesystem>
#include <optional>
#include <variant>
#include <vector>

#include <Eigen/Core>
#include <boost/hana/concept/struct.hpp>

#include "ext/magic_enum/magic_enum.hpp"

namespace smooth {
template<typename Scalar>
class SE3;
}

namespace YAML {

// forward declarations
template<typename T>
struct convert;

class Node;

/**
 * @brief Decode std::optional<> from yaml
 *
 * A yaml "null" value is mapped to std::nullopt.
 */
template<typename T>
struct convert<std::optional<T>>
{
  static bool decode(const Node & yaml, std::optional<T> & obj);
};

/**
 * @brief Type trait for std::variant<> yaml decoding
 *
 * Specializations should define a member "value" that maps
 * yaml tags to type instantiations.
 *
 * Example:
 * @code
 * using MyVariant = std::variant<double, string, int>;
 * // Specialize type trait for MyVariant type
 * template<>
 * struct YAML::variant_type_names<MyVariant>
 * {
 *   inline static const std::unordered_map<std::string, MyVariant> value{
 *     {"!double", double{}},
 *     {"!string", std::string{}},
 *     {"!int", int{}},
 *   };
 * };
 * @endcode
 */
template<typename T>
struct variant_type_names;

/**
 * @brief Decode std::variant<> from yaml.
 *
 * variant_type_names must be specialized for the <std::variant<Ts...>>, and the
 * yaml must contain a tag that matches a key in variant_type_names<std::variant<Ts...>>.
 */
template<typename... Ts>
struct convert<std::variant<Ts...>>
{
  static bool decode(const Node & yaml, std::variant<Ts...> & obj);
};

/**
 * @brief Decode an enumeration from yaml.
 *
 * The yaml representation is a string.
 */
template<typename T>
  requires magic_enum::is_scoped_enum_v<T>
struct convert<T>
{
  static bool decode(const Node & yaml, T & obj);
};

/**
 * @brief Decode a std::vector<T> from yaml.
 */
template<typename T>
struct convert<std::vector<T>>
{
  static bool decode(const Node & yaml, std::vector<T> & obj);
};

/**
 * @brief Decode a std::unordered_map<string, T> from yaml.
 */
template<typename T>
struct convert<std::unordered_map<std::string, T>>
{
  static bool decode(const Node & yaml, std::unordered_map<std::string, T> & obj);
};

/**
 * @brief Decode a boost::hana struct from yaml.
 */
template<typename T>
  requires(boost::hana::Struct<T>::value)
struct convert<T>
{
  static bool decode(const Node & yaml, T & t);
};

/**
 * @brief Decode a fixed-size Eigen vector from yaml.
 *
 * The YAML representation is a list, e.g. [1, 2, 3].
 */
template<int N>
struct convert<Eigen::Vector<double, N>>
{
  static bool decode(const Node & yaml, Eigen::Vector<double, N> & obj);
};

/**
 * @brief Decode a variable-size Eigen vector from yaml.
 *
 * The YAML representation is a list, e.g. [1, 2, 3].
 */
template<>
struct convert<Eigen::VectorXd>
{
  static bool decode(const Node & yaml, Eigen::VectorXd & obj);
};

/**
 * @brief Decode a Eigen quaternion from yaml.
 *
 * The YAML representation is a map with keys qw, qx, qy, qz.
 */
template<>
struct convert<Eigen::Quaternion<double, 0>>
{
  static bool decode(const Node & yaml, Eigen::Quaternion<double, 0> & obj);
};

/**
 * @brief Decode a path from yaml.
 */
template<>
struct convert<std::filesystem::path>
{
  static bool decode(const Node & yaml, std::filesystem::path & obj);
};

/**
 * @brief Decode a chrono type from yaml.
 *
 * The yaml representation is e.g. "40ms" or "100us". The supported suffixes are
 * - h: hours
 * - m: minutes
 * - s: seconds
 * - ms: milliseconds
 * - us: microseconds
 * - ns: nanoseconds
 */
template<intmax_t Num, intmax_t Den>
struct convert<std::chrono::duration<int64_t, std::ratio<Num, Den>>>
{
  static bool decode(const Node & yaml, std::chrono::duration<int64_t, std::ratio<Num, Den>> & obj);
};

/**
 * @brief Decode a smooth SE3d from yaml.
 *
 * The YAML representation is a map with keys x, y, z qw, qx, qy, qz.
 */
template<>
struct convert<smooth::SE3<double>>
{
  static bool decode(const Node & yaml, smooth::SE3<double> & obj);
};

}  // namespace YAML
