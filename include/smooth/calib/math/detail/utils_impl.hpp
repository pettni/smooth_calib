// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../utils.hpp"

namespace smooth::calib {

template<std::size_t e>
auto fpow(auto x) -> decltype(x)
{
  const auto f_helper = [&x]<std::size_t... Idx>(std::index_sequence<Idx...>)->decltype(x)
  {
    return (decltype(x)(1) * ... * (static_cast<void>(Idx), x));
  };
  return f_helper(std::make_index_sequence<e>{});
}

}  // namespace smooth::calib
