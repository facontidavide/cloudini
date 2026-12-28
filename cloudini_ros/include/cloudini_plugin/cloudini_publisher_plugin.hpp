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

#ifndef CLOUDINI_PLUGIN__CLOUDINI_PUBLISHER_HPP_
#define CLOUDINI_PLUGIN__CLOUDINI_PUBLISHER_HPP_

#include <cloudini_lib/cloudini.hpp>
#include <memory>
#include <mutex>
#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>
#include <point_cloud_transport/point_cloud_transport.hpp>
#include <point_cloud_transport/simple_publisher_plugin.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>

namespace cloudini_point_cloud_transport {

// Plugin that uses Cloudini to compress point clouds
class CloudiniPublisher
    : public point_cloud_transport::SimplePublisherPlugin<point_cloud_interfaces::msg::CompressedPointCloud2> {
 public:
  CloudiniPublisher();

  std::string getTransportName() const override {
    return "cloudini";
  }

  void declareParameters(const std::string& base_topic) override;

  std::string getDataType() const override {
    return "point_cloud_interfaces/msg/CompressedPointCloud2";
  }

  TypedEncodeResult encodeTyped(const sensor_msgs::msg::PointCloud2& raw) const override;

 private:
  // Defaults of the parameters; encodeTyped reads the current values
  double resolution_ = 0.001;
  // 6 (default); 5 for decoders from 1.3.1 and earlier
  int64_t encoding_version_ = Cloudini::kEncodingVersion;
  // 0 (default): off; 1, 2: the lidar model for spinning lidars, wire version 7 (PointcloudEncoder::setLidarModel)
  int64_t lidar_model_ = 0;
  // one encoder for the topic (V6 reuses its per-chunk choices between clouds); encodeTyped is const
  mutable std::mutex encoder_mutex_;
  mutable Cloudini::PointcloudEncoderCache encoder_cache_;
};

}  // namespace cloudini_point_cloud_transport

#endif  // CLOUDINI_PLUGIN__CLOUDINI_PUBLISHER_HPP_
