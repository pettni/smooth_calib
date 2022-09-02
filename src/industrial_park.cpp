// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/industrial_park.hpp"

#include <ranges>

#include <fmt/format.h>

namespace smooth::calib::detail {

void add_tag(const std::string & tag, std::size_t num, std::unordered_map<std::string, std::size_t> & map)
{
  if (tag.size() < 2 || tag[0] != '!') {
    throw std::invalid_argument("Tag must start with '!' and have at least one additional character");
  }
  if (map.contains(tag)) { throw std::invalid_argument(fmt::format("Duplicate factory tag {} added", tag)); }

  map[tag] = num;
}

std::size_t tag_index(const std::string & tag, const std::unordered_map<std::string, std::size_t> & map)
{
  if (!map.contains(tag)) {
    const auto factory_tags = map | std::views::transform([](const auto x) { return fmt::format("'{}'", x.first); });
    throw std::runtime_error(fmt::format("Unknown tag '{}'. Known tags: {}", tag, fmt::join(factory_tags, ", ")));
  }
  return map.at(tag);
}

}  // namespace smooth::calib::detail
