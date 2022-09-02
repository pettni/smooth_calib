// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../rosbag_source.hpp"

// forward-declarations
struct rcutils_uint8_array_s;
struct rosidl_message_type_support_t;

namespace smooth::calib {

/// @brief Type erasure base class for topic readers
class WrappedTopicReaderBase
{
public:
  virtual ~WrappedTopicReaderBase() = default;

  void set_msg(const rcutils_uint8_array_s & msg_s, const rosidl_message_type_support_t * typesupp);

  virtual void * msg_ptr()          = 0;
  virtual Dataset extract() const   = 0;
  virtual std::string frame() const = 0;
};

template<RosbagTopicReader Reader>
class WrappedTopicReader : public WrappedTopicReaderBase
{
public:
  WrappedTopicReader(Reader && reader) : m_extractor{std::forward<Reader>(reader)}, m_msg{} {}

  void * msg_ptr() override { return &m_msg; }
  Dataset extract() const override { return m_extractor(m_msg); }
  std::string frame() const override { return m_extractor.frame(m_msg); }

private:
  Reader m_extractor;
  typename Reader::MsgType m_msg{};
};

template<RosbagTopicReader Reader>
void RosbagSource::add_extractor(const std::string & name, Reader && reader)
{
  if (m_extractors.contains(name)) { throw std::runtime_error("Reader names must be distinct"); }
  m_extractors[name] = std::make_unique<WrappedTopicReader<Reader>>(std::forward<Reader>(reader));
}

}  // namespace smooth::calib
