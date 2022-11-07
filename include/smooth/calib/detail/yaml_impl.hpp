// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <Eigen/Core>
#include <boost/hana/at_key.hpp>
#include <boost/hana/for_each.hpp>
#include <boost/hana/keys.hpp>
#include <fmt/format.h>
#include <magic_enum/magic_enum.hpp>
#include <yaml-cpp/exceptions.h>
#include <yaml-cpp/yaml.h>

#include "../yaml.hpp"

namespace YAML {

template<typename T>
bool convert<std::optional<T>>::decode(const Node & yaml, std::optional<T> & obj)
{
  if (yaml.IsNull()) {
    obj = std::nullopt;
  } else {
    obj = yaml.as<T>();
  }
  return true;
}

template<typename T>
  requires(smooth::calib::is_scoped_enum<T>::value)
bool convert<T>::decode(const Node & yaml, T & obj)
{
  auto maybe_val = magic_enum::enum_cast<T>(yaml.as<std::string>());
  if (maybe_val.has_value()) {
    obj = maybe_val.value();
    return true;
  }
  return false;
}

template<typename... Ts>
bool convert<std::variant<Ts...>>::decode(const Node & yaml, std::variant<Ts...> & obj)
{
  const auto & type_names = variant_type_names<std::variant<Ts...>>::value;

  if (type_names.contains(yaml.Tag())) {
    std::visit([&]<typename T>(const T &) { obj = yaml.template as<T>(); }, type_names.at(yaml.Tag()));
    return true;
  }

  throw YAML::ParserException{
    yaml.Mark(),
    fmt::format("Tag {} not found in variant_type_names<>", yaml.Tag()),
  };
}

template<typename T>
bool convert<std::vector<T>>::decode(const Node & yaml, std::vector<T> & obj)
{
  obj.clear();
  for (const auto & node : yaml) { obj.push_back(node.as<T>()); }
  return true;
}

template<typename T>
bool convert<std::unordered_map<std::string, T>>::decode(const Node & yaml, std::unordered_map<std::string, T> & obj)
{
  obj.clear();
  for (const auto & node : yaml) {
    const auto key = node.first.as<std::string>();
    if (obj.contains(key)) { throw YAML::ParserException(yaml.Mark(), fmt::format("Double key {} in map", key)); }
    obj[node.first.as<std::string>()] = node.second.as<T>();
  }
  return true;
}

template<typename T>
  requires(boost::hana::Struct<T>::value)
bool convert<T>::decode(const Node & yaml, T & t)
{
  boost::hana::for_each(boost::hana::keys(t), [&](auto key) {
    using ValT                  = std::decay_t<decltype(boost::hana::at_key(t, key))>;
    char const * key_c          = boost::hana::to<char const *>(key);
    boost::hana::at_key(t, key) = yaml[key_c].template as<ValT>();
  });

  return true;
}

template<int N>
bool convert<Eigen::Vector<double, N>>::decode(const Node & yaml, Eigen::Vector<double, N> & obj)
{
  const auto data = yaml.as<std::vector<double>>();
  if (data.size() != N) {
    throw YAML::ParserException{
      yaml.Mark(),
      fmt::format("Invalid size of numeric yaml vector: expected {} but got {}", N, data.size()),
    };
  }
  obj = Eigen::Map<const Eigen::Vector<double, N>>(data.data());
  return true;
}

template<intmax_t Num, intmax_t Den>
bool convert<std::chrono::duration<int64_t, std::ratio<Num, Den>>>::decode(
  const Node & yaml, std::chrono::duration<int64_t, std::ratio<Num, Den>> & obj)
{
  using RetType  = std::chrono::duration<int64_t, std::ratio<Num, Den>>;
  const auto str = yaml.as<std::string>();
  if (str.ends_with("ms")) {
    obj = std::chrono::duration_cast<RetType>(std::chrono::milliseconds(std::stoi(str.substr(0, str.size() - 2))));
  } else if (str.ends_with("us")) {
    obj = std::chrono::duration_cast<RetType>(std::chrono::microseconds(std::stoi(str.substr(0, str.size() - 2))));
  } else if (str.ends_with("ns")) {
    obj = std::chrono::duration_cast<RetType>(std::chrono::nanoseconds(std::stoi(str.substr(0, str.size() - 2))));
  } else if (str.ends_with("s")) {
    obj = std::chrono::duration_cast<RetType>(std::chrono::seconds(std::stoi(str.substr(0, str.size() - 1))));
  } else if (str.ends_with("m")) {
    obj = std::chrono::duration_cast<RetType>(std::chrono::minutes(std::stoi(str.substr(0, str.size() - 1))));
  } else if (str.ends_with("h")) {
    obj = std::chrono::duration_cast<RetType>(std::chrono::hours(std::stoi(str.substr(0, str.size() - 1))));
  } else {
    throw YAML::ParserException{
      yaml.Mark(),
      fmt::format("Could not detect suffix in {}, expected s, ms, us, or ns", str),
    };
  }

  return true;
}

}  // namespace YAML
