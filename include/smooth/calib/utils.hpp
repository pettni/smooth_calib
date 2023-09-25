// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <ranges>
#include <unordered_map>
#include <vector>

namespace smooth::calib {

template<typename Key, typename Value>
std::vector<Value> map_values(const std::unordered_map<Key, Value> & map)
{
  auto r = map | std::views::transform([](const auto & x) { return x.second; });
  return std::vector<Value>{std::ranges::begin(r), std::ranges::end(r)};
}

auto to_vector(std::ranges::range auto && r) -> std::vector<std::ranges::range_value_t<std::decay_t<decltype(r)>>>
{
  return std::vector(std::ranges::begin(r), std::ranges::end(r));
}

}  // namespace smooth::calib
