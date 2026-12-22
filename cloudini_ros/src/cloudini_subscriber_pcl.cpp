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

#include "cloudini_ros/cloudini_subscriber_pcl.hpp"

#include <cloudini_lib/cloudini.hpp>
#include <cloudini_lib/pcl_conversion.hpp>
#include <cloudini_lib/ros_msg_utils.hpp>
#include <utility>

namespace cloudini_ros {

using namespace Cloudini;

CloudiniSubscriberPCL::CloudiniSubscriberPCL(
    rclcpp::Node::SharedPtr node, const std::string& topic_name, CallbackType callback, const rclcpp::QoS& qos_profile)
    : user_callback_(callback), node_(node.get()) {
  // Create generic subscription for efficient raw DDS message handling
  const std::string compressed_topic_type = "point_cloud_interfaces/msg/CompressedPointCloud2";

  std::function<void(std::shared_ptr<rclcpp::SerializedMessage>)> generic_callback =
      std::bind(&CloudiniSubscriberPCL::messageCallback, this, std::placeholders::_1);

  subscription_ = node->create_generic_subscription(topic_name, compressed_topic_type, qos_profile, generic_callback);

  RCLCPP_INFO(node_->get_logger(), "CloudiniSubscriberPCL created for topic: %s", topic_name.c_str());
}

CloudiniSubscriberPCL::CloudiniSubscriberPCL(
    rclcpp::Node* node, const std::string& topic_name, CallbackType callback, const rclcpp::QoS& qos_profile)
    : user_callback_(callback), node_(node) {
  // Create generic subscription for efficient raw DDS message handling
  const std::string compressed_topic_type = "point_cloud_interfaces/msg/CompressedPointCloud2";

  std::function<void(std::shared_ptr<rclcpp::SerializedMessage>)> generic_callback =
      std::bind(&CloudiniSubscriberPCL::messageCallback, this, std::placeholders::_1);

  subscription_ = node->create_generic_subscription(topic_name, compressed_topic_type, qos_profile, generic_callback);

  RCLCPP_INFO(node_->get_logger(), "CloudiniSubscriberPCL created for topic: %s", topic_name.c_str());
}

CloudiniSubscriberPCL::~CloudiniSubscriberPCL() = default;

std::string CloudiniSubscriberPCL::getTopicName() const {
  return subscription_->get_topic_name();
}

pcl::PCLPointCloud2::Ptr CloudiniSubscriberPCL::acquireCloudFromPool() {
  std::unique_ptr<pcl::PCLPointCloud2> cloud;

  // Try to get from pool
  {
    std::lock_guard<std::mutex> lock(cloud_pool_->mutex);
    if (!cloud_pool_->clouds.empty()) {
      cloud = std::move(cloud_pool_->clouds.back());
      cloud_pool_->clouds.pop_back();
    }
  }
  if (!cloud) {
    // Pool is empty, allocate new
    cloud = std::make_unique<pcl::PCLPointCloud2>();
  }

  // Create shared_ptr with custom deleter that returns to pool. The deleter shares the ownership of the pool:
  // the user can keep a cloud longer than this subscriber.
  return pcl::PCLPointCloud2::Ptr(cloud.release(), [pool = cloud_pool_](pcl::PCLPointCloud2* ptr) {
    std::unique_ptr<pcl::PCLPointCloud2> returned(ptr);
    std::lock_guard<std::mutex> lock(pool->mutex);
    // Return to pool if not full, otherwise delete
    if (pool->clouds.size() < MAX_POOL_SIZE) {
      // Clear the data but keep allocated memory for reuse
      returned->data.clear();
      returned->fields.clear();
      pool->clouds.push_back(std::move(returned));
    }
  });
}

void CloudiniSubscriberPCL::messageCallback(std::shared_ptr<rclcpp::SerializedMessage> msg) {
  try {
    // STEP 1: Convert the raw DDS message buffer to a ConstBufferView (zero-copy)
    const auto& input_msg = msg->get_rcl_serialized_message();
    const ConstBufferView raw_dds_msg(input_msg.buffer, input_msg.buffer_length);

    // STEP 2: Parse the raw DDS message to extract compressed data
    // This efficiently parses the CompressedPointCloud2 message without full deserialization
    const auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(raw_dds_msg);

    // STEP 3: Acquire a PCL cloud from the object pool (avoids allocation)
    auto pcl_cloud = acquireCloudFromPool();

    // STEP 4: Decode directly to PCL format
    // pc_info.data contains the compressed cloudini data
    if (pc_info.data.empty() && (pc_info.width == 0 || pc_info.height == 0)) {
      // An empty cloud has no payload, not even the Cloudini header (see convertPointCloud2ToCompressedCloud)
      pcl_cloud->width = pc_info.width;
      pcl_cloud->height = pc_info.height;
      pcl_cloud->point_step = pc_info.point_step;
      pcl_cloud->row_step = pc_info.width * pc_info.point_step;
      pcl_cloud->is_bigendian = false;
      pcl_cloud->data.clear();
      pcl_cloud->fields.clear();
      for (const auto& field : pc_info.fields) {
        pcl::PCLPointField pcl_field;
        pcl_field.name = field.name;
        pcl_field.offset = field.offset;
        pcl_field.datatype = static_cast<uint8_t>(field.type);
        pcl_field.count = 1;
        pcl_cloud->fields.push_back(pcl_field);
      }
    } else {
      PCLPointCloudDecode(pc_info.data, *pcl_cloud);
    }
    // The payload has neither the ROS header nor is_dense: take them from the message.
    // PCL stamps are in microseconds, as in pcl_conversions::toPCL.
    pcl_cloud->header.stamp = static_cast<uint64_t>(pc_info.ros_header.stamp_sec) * 1000000ULL +
                              static_cast<uint64_t>(pc_info.ros_header.stamp_nsec) / 1000ULL;
    pcl_cloud->header.frame_id = pc_info.ros_header.frame_id;
    pcl_cloud->is_dense = pc_info.is_dense;

    // STEP 5: Invoke user callback with the decoded PCL cloud
    user_callback_(pcl_cloud);

  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to decode Cloudini point cloud: %s", e.what());
  }
}

}  // namespace cloudini_ros
