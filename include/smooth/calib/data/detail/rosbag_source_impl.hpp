// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../rosbag_source.hpp"

// forward-declarations
struct rcutils_uint8_array_s;
struct rosidl_message_type_support_t;

namespace smooth::calib {

/// @brief Type erasure base class for extractors
class WrappedExtractorBase
{
public:
  virtual ~WrappedExtractorBase() = default;

  void set_msg(const rcutils_uint8_array_s & msg_s, const rosidl_message_type_support_t * typesupp);

  virtual void * msg_ptr()          = 0;
  virtual Dataset extract() const   = 0;
  virtual std::string frame() const = 0;
};

template<RosbagExtractor Extractor>
class WrappedExtractor : public WrappedExtractorBase
{
public:
  WrappedExtractor(Extractor && extractor) : m_extractor{std::forward<Extractor>(extractor)}, m_msg{} {}

  void * msg_ptr() override { return &m_msg; }
  Dataset extract() const override { return m_extractor(m_msg); }
  std::string frame() const override { return m_extractor.frame(m_msg); }

private:
  Extractor m_extractor;
  typename Extractor::MsgType m_msg{};
};

template<RosbagExtractor Extractor>
void RosbagSource::add_extractor(const std::string & name, Extractor && extractor)
{
  if (m_extractors.contains(name)) { throw std::runtime_error("Extractor names must be distinct"); }
  m_extractors[name] = std::make_unique<WrappedExtractor<Extractor>>(std::forward<Extractor>(extractor));
}

}  // namespace smooth::calib
