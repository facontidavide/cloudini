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

#include "cloudini_plugin/cloudini_publisher_plugin.hpp"

#include <cmath>
#include <exception>
#include <string>
#include <vector>

#include "cloudini_ros/conversion_utils.hpp"

namespace cloudini_point_cloud_transport {

namespace {
constexpr const char* kResolutionError = "cloudini_resolution must be a positive number";

bool validResolution(double resolution) {
  // the codec stores it as a float
  return std::isfinite(static_cast<float>(resolution)) && static_cast<float>(resolution) > 0.0F;
}

bool validVersion(int64_t version) {
  return version >= Cloudini::kMinEncodingVersion && version <= Cloudini::kEncodingVersion;
}

std::string versionError() {
  return "cloudini_encoding_version must be " + std::to_string(Cloudini::kMinEncodingVersion) + " to " +
         std::to_string(Cloudini::kEncodingVersion);
}

constexpr const char* kLidarModelError = "cloudini_lidar_model must be 0, 1 or 2";

bool validLidarModel(int64_t level) {
  return level >= 0 && level <= 2;
}
}  // namespace

CloudiniPublisher::CloudiniPublisher() {}

void CloudiniPublisher::declareParameters(const std::string& base_topic) {
  rcl_interfaces::msg::ParameterDescriptor encode_resolution_descriptor;
  encode_resolution_descriptor.name = "cloudini_resolution";
  encode_resolution_descriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  encode_resolution_descriptor.description = "resolution of floating points fields (XYZ) in meters";

  declareParam<double>(encode_resolution_descriptor.name, resolution_, encode_resolution_descriptor);

  rcl_interfaces::msg::ParameterDescriptor encoding_version_descriptor;
  encoding_version_descriptor.name = "cloudini_encoding_version";
  encoding_version_descriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  encoding_version_descriptor.description =
      "Cloudini wire version: 6 (default) or 5 (larger, for decoders from 1.3.1 and earlier)";
  declareParam<int64_t>(encoding_version_descriptor.name, encoding_version_, encoding_version_descriptor);

  rcl_interfaces::msg::ParameterDescriptor lidar_model_descriptor;
  lidar_model_descriptor.name = "cloudini_lidar_model";
  lidar_model_descriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  lidar_model_descriptor.description =
      "Lidar model for spinning lidars (organized clouds or a field 'ring'): 0 off (default), 1 on, 2 also takes "
      "the distances from an integer field 'range'. Smaller messages, slower to encode; writes wire version 7, "
      "which needs subscribers newer than 1.5.1. Used with cloudini_encoding_version 6";
  declareParam<int64_t>(lidar_model_descriptor.name, lidar_model_, lidar_model_descriptor);
  // declareParam drops the descriptor, so a range in it would not be enforced: check the values here
  double resolution = resolution_;
  getParam<double>(encode_resolution_descriptor.name, resolution);
  if (!validResolution(resolution)) {
    RCLCPP_ERROR(getLogger(), "%s (got %f), using %f", kResolutionError, resolution, resolution_);
  }
  int64_t encoding_version = encoding_version_;
  getParam<int64_t>(encoding_version_descriptor.name, encoding_version);
  if (!validVersion(encoding_version)) {
    RCLCPP_ERROR(
        getLogger(), "%s (got %ld), using %ld", versionError().c_str(), static_cast<long>(encoding_version),
        static_cast<long>(encoding_version_));
  }
  int64_t lidar_model = lidar_model_;
  getParam<int64_t>(lidar_model_descriptor.name, lidar_model);
  if (!validLidarModel(lidar_model)) {
    RCLCPP_ERROR(
        getLogger(), "%s (got %ld), using %ld", kLidarModelError, static_cast<long>(lidar_model),
        static_cast<long>(lidar_model_));
  } else if (lidar_model > 0 && validVersion(encoding_version) && encoding_version < 6) {
    RCLCPP_WARN(getLogger(), "cloudini_lidar_model is ignored with cloudini_encoding_version below 6");
  }

  // The node calls this for the parameters of all its topics, so it only rejects invalid values: encodeTyped
  // reads the ones of this topic.
  auto param_change_callback = [](const std::vector<rclcpp::Parameter>& parameters) {
    auto result = rcl_interfaces::msg::SetParametersResult();
    result.successful = true;
    for (const auto& parameter : parameters) {
      if (parameter.get_name().find("cloudini_resolution") != std::string::npos) {
        if (!validResolution(parameter.as_double())) {
          result.successful = false;
          result.reason = kResolutionError;
          return result;
        }
      } else if (parameter.get_name().find("cloudini_encoding_version") != std::string::npos) {
        if (!validVersion(parameter.as_int())) {
          result.successful = false;
          result.reason = versionError();
          return result;
        }
      } else if (parameter.get_name().find("cloudini_lidar_model") != std::string::npos) {
        if (!validLidarModel(parameter.as_int())) {
          result.successful = false;
          result.reason = kLidarModelError;
          return result;
        }
      }
    }
    return result;
  };
  setParamCallback(param_change_callback);
}

// point_cloud_transport logs the error of the result; an exception would leave publish() and end the process
CloudiniPublisher::TypedEncodeResult CloudiniPublisher::encodeTyped(const sensor_msgs::msg::PointCloud2& raw) const
    try {
  // the current parameters of this topic; the defaults when it is not advertised or the value is not valid
  double resolution = resolution_;
  if (!getParam<double>("cloudini_resolution", resolution) || !validResolution(resolution)) {
    resolution = resolution_;
  }
  int64_t encoding_version = encoding_version_;
  if (!getParam<int64_t>("cloudini_encoding_version", encoding_version) || !validVersion(encoding_version)) {
    encoding_version = encoding_version_;
  }
  int64_t lidar_model = lidar_model_;
  if (!getParam<int64_t>("cloudini_lidar_model", lidar_model) || !validLidarModel(lidar_model)) {
    lidar_model = lidar_model_;
  }
  if (encoding_version < 6) {
    lidar_model = 0;  // older versions have no lidar model
  }
  auto info = Cloudini::ConvertToEncodingInfo(raw, resolution);
  info.version = static_cast<uint8_t>(encoding_version);
  // the encoder takes contiguous points: remove the padding of the rows, if any
  std::vector<uint8_t> contiguous_storage;
  const auto cloud_data = cloudini_ros::getContiguousPoints(Cloudini::ConvertToRosPointCloud2(raw), contiguous_storage);
  // The header repeats width and height: if they disagree with the data, the result cannot be decoded.
  if (cloud_data.size() != uint64_t{raw.width} * raw.height * raw.point_step) {
    return tl::make_unexpected(std::string("the size of data does not match width, height and point_step"));
  }
  Cloudini::RefineResolutionsToData(info, cloud_data);
  std::lock_guard<std::mutex> lock(encoder_mutex_);
  Cloudini::PointcloudEncoder& encoder = encoder_cache_.get(info, static_cast<int>(lidar_model));

  // copy all the fields from the raw point cloud to the compressed one
  point_cloud_interfaces::msg::CompressedPointCloud2 result;

  result.header = raw.header;
  result.width = raw.width;
  result.height = raw.height;
  // same fields as the Cloudini header: the subscriber compares them. The elements of an array are separate fields.
  for (const auto& field : info.fields) {
    sensor_msgs::msg::PointField msg_field;
    msg_field.name = field.name;
    msg_field.offset = field.offset;
    msg_field.datatype = static_cast<uint8_t>(field.type);
    msg_field.count = 1;
    result.fields.push_back(msg_field);
  }
  result.is_bigendian = false;
  result.point_step = raw.point_step;
  result.row_step = raw.width * raw.point_step;
  result.is_dense = raw.is_dense;
  result.format = "cloudini";

  // encode() sizes compressed_data to the bytes it writes
  encoder.encode(cloud_data, result.compressed_data);
  return result;
} catch (const std::exception& e) {
  return tl::make_unexpected(std::string(e.what()));
}

}  // namespace cloudini_point_cloud_transport
