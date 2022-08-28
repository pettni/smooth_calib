// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <rcutils/types/uint8_array.h>
#include <rmw/ret_types.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#include <rosidl_typesupport_cpp/identifier.hpp>

#include "../rosbag_source.hpp"

namespace smooth::calib {

/// @brief Type erasure base class for extractors
class WrappedExtractorBase
{
public:
  virtual ~WrappedExtractorBase() = default;

  virtual void set_msg(const rcutils_uint8_array_s & msg_s, const rosidl_message_type_support_t * typesupp) = 0;

  virtual TimeSeries extract() const = 0;
  virtual std::string frame() const  = 0;
};

struct RosbagSource::Impl
{
  /// @brief Types of extractors.
  std::unordered_map<std::string, SensorData::Type> types;
  /// @brief Extractor objects.
  std::unordered_map<std::string, std::unique_ptr<WrappedExtractorBase>> extractors;
};

template<RosbagExtractor Extractor>
class WrappedExtractor : public WrappedExtractorBase
{
public:
  WrappedExtractor(Extractor && extractor) : m_extractor{std::forward<Extractor>(extractor)}, m_msg{} {}

  void set_msg(const rcutils_uint8_array_t & msg_s, const rosidl_message_type_support_t * typesupp) override
  {
    if (rmw_deserialize(&msg_s, typesupp, &m_msg) != RMW_RET_OK) { throw std::runtime_error("Deserialization failed"); }
  }

  TimeSeries extract() const override { return m_extractor(m_msg); }

  std::string frame() const override { return m_extractor.frame(m_msg); }

private:
  Extractor m_extractor;
  typename Extractor::MsgType m_msg{};
};

template<RosbagExtractor Extractor>
void RosbagSource::add_extractor(const std::string & name, Extractor && extractor)
{
  if (m_impl->extractors.contains(name)) { throw std::runtime_error("Extractor names must be distinct"); }

  m_impl->types[name]      = extractor.type();
  m_impl->extractors[name] = std::make_unique<WrappedExtractor<Extractor>>(std::forward<Extractor>(extractor));
}

}  // namespace smooth::calib
