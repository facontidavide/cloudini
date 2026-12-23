/*
 * Copyright 2025 Davide Faconti
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cloudini_plugin/cloudini_subscriber_plugin.hpp"

#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "cloudini_lib/cloudini.hpp"

namespace cloudini_point_cloud_transport {

namespace {
// The publisher writes the elements of an array (count > 1) as separate fields: join them again
std::vector<sensor_msgs::msg::PointField> joinArrayFields(const std::vector<sensor_msgs::msg::PointField>& msg_fields) {
  std::vector<Cloudini::PointField> fields;
  for (const auto& msg_field : msg_fields) {
    if (msg_field.count > 1) {
      return msg_fields;  // written by an encoder that did not separate them
    }
    Cloudini::PointField field;
    field.name = msg_field.name;
    field.offset = msg_field.offset;
    field.type = static_cast<Cloudini::FieldType>(msg_field.datatype);
    fields.push_back(field);
  }
  const auto counts = Cloudini::JoinArrayFields(fields);
  std::vector<sensor_msgs::msg::PointField> result(fields.size());
  for (size_t i = 0; i < fields.size(); ++i) {
    result[i].name = fields[i].name;
    result[i].offset = fields[i].offset;
    result[i].datatype = static_cast<uint8_t>(fields[i].type);
    result[i].count = counts[i];
  }
  return result;
}
}  // namespace

CloudiniSubscriber::CloudiniSubscriber() : decoder_(std::make_shared<Cloudini::PointcloudDecoder>()) {
  // Constructor implementation
}

// point_cloud_transport logs the error of the result; an exception would leave the subscription callback and
// end the process
CloudiniSubscriber::DecodeResult CloudiniSubscriber::decodeTyped(
    const point_cloud_interfaces::msg::CompressedPointCloud2& msg) const try {
  // An empty cloud has no payload, not even the Cloudini header (see convertPointCloud2ToCompressedCloud)
  if (msg.compressed_data.empty() && (msg.width == 0 || msg.height == 0)) {
    auto empty = std::make_shared<sensor_msgs::msg::PointCloud2>();
    empty->header = msg.header;
    empty->height = msg.height;
    empty->width = msg.width;
    empty->fields = joinArrayFields(msg.fields);
    empty->is_bigendian = false;
    empty->point_step = msg.point_step;
    empty->row_step = msg.row_step;
    empty->is_dense = msg.is_dense;
    return empty;
  }

  Cloudini::ConstBufferView input(msg.compressed_data.data(), msg.compressed_data.size());
  auto info = Cloudini::DecodeHeader(input);

  //----------- header sanity check -------------------
  if (msg.width != info.width || msg.height != info.height) {
    throw std::runtime_error("CloudiniSubscriber: wrong point cloud dimensions");
  }
  if (msg.point_step != info.point_step) {
    throw std::runtime_error("CloudiniSubscriber: wrong point step");
  }

  if (msg.fields.size() != info.fields.size()) {
    throw std::runtime_error("CloudiniSubscriber: wrong fields count");
  }

  for (size_t i = 0; i < msg.fields.size(); ++i) {
    const auto& msg_field = msg.fields[i];
    const auto& info_field = info.fields[i];
    if (msg_field.name != info_field.name) {
      throw std::runtime_error("CloudiniSubscriber: wrong field name");
    }
    if (msg_field.offset != info_field.offset) {
      throw std::runtime_error("CloudiniSubscriber: wrong field offset");
    }
    if (msg_field.datatype != static_cast<uint8_t>(info_field.type)) {
      throw std::runtime_error("CloudiniSubscriber: wrong field type");
    }
  }

  //----------- actual decoding -------------------
  auto result = std::make_shared<sensor_msgs::msg::PointCloud2>();

  result->header = msg.header;
  result->height = info.height;
  result->width = info.width;
  result->fields = joinArrayFields(msg.fields);
  result->is_bigendian = false;
  result->point_step = msg.point_step;
  result->row_step = msg.row_step;
  result->is_dense = msg.is_dense;

  // prepare buffer for decompression
  result->data.resize(msg.point_step * msg.width * msg.height);
  Cloudini::BufferView output(result->data.data(), result->data.size());

  decoder_->decode(info, input, output);

  return result;
} catch (const std::exception& e) {
  return tl::make_unexpected(std::string(e.what()));
}

}  // namespace cloudini_point_cloud_transport
