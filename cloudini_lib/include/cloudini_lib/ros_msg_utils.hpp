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

#pragma once

#include <map>
#include <utility>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/contrib/nanocdr.hpp"
namespace cloudini_ros {

/**
 * @brief This structure mimics the sensor_msgs/msg/PointCloud2 message fields
 *
 * @details:
 * ---
 * sensor_msgs/msg/PointCloud2
 *     std_msgs/msg/Header header
 *     uint32 height
 *     uint32 width
 *     PointField[] fields
 *     bool    is_bigendian
 *     uint32  point_step
 *     uint32  row_step
 *     uint8[] data
 *     bool is_dense
 * ---
 * sensor_msgs/msg/PointField:
 *     string name
 *     uint32 offset
 *     uint8  datatype
 *     uint32 count
 *
 */
struct RosHeader {
  int32_t stamp_sec = 0;    // seconds
  uint32_t stamp_nsec = 0;  // nanoseconds
  std::string frame_id;     // frame ID
};

// This structure mimics the sensor_msgs/msg/PointCloud2 message fields
struct RosPointCloud2 {
  RosPointCloud2() = default;

  RosPointCloud2(const RosPointCloud2& other)
      : cdr_header(other.cdr_header),
        ros_header(other.ros_header),
        height(other.height),
        width(other.width),
        fields(other.fields),
        point_step(other.point_step),
        row_step(other.row_step),
        is_bigendian(other.is_bigendian),
        data(other.data),
        is_dense(other.is_dense),
        owned_data(other.owned_data) {
    rebindOwnedDataView(other);
  }

  RosPointCloud2(RosPointCloud2&& other) noexcept {
    const bool owned_data_view = other.dataViewsOwnedData();
    cdr_header = std::move(other.cdr_header);
    ros_header = std::move(other.ros_header);
    height = other.height;
    width = other.width;
    fields = std::move(other.fields);
    point_step = other.point_step;
    row_step = other.row_step;
    is_bigendian = other.is_bigendian;
    data = other.data;
    is_dense = other.is_dense;
    owned_data = std::move(other.owned_data);
    if (owned_data_view) {
      data = Cloudini::ConstBufferView(owned_data.data(), owned_data.size());
    }
  }

  RosPointCloud2& operator=(const RosPointCloud2& other) {
    if (this == &other) {
      return *this;
    }
    cdr_header = other.cdr_header;
    ros_header = other.ros_header;
    height = other.height;
    width = other.width;
    fields = other.fields;
    point_step = other.point_step;
    row_step = other.row_step;
    is_bigendian = other.is_bigendian;
    data = other.data;
    is_dense = other.is_dense;
    owned_data = other.owned_data;
    rebindOwnedDataView(other);
    return *this;
  }

  RosPointCloud2& operator=(RosPointCloud2&& other) noexcept {
    if (this == &other) {
      return *this;
    }
    const bool owned_data_view = other.dataViewsOwnedData();
    cdr_header = std::move(other.cdr_header);
    ros_header = std::move(other.ros_header);
    height = other.height;
    width = other.width;
    fields = std::move(other.fields);
    point_step = other.point_step;
    row_step = other.row_step;
    is_bigendian = other.is_bigendian;
    data = other.data;
    is_dense = other.is_dense;
    owned_data = std::move(other.owned_data);
    if (owned_data_view) {
      data = Cloudini::ConstBufferView(owned_data.data(), owned_data.size());
    }
    return *this;
  }

  nanocdr::CdrHeader cdr_header;
  RosHeader ros_header;                      // ROS header
  uint32_t height = 1;                       // default to unorganized point cloud
  uint32_t width = 0;                        // number of points when height == 1
  std::vector<Cloudini::PointField> fields;  // point fields
  uint32_t point_step = 0;                   // size of a single point in bytes
  uint32_t row_step = 0;                     // size of a single row in bytes, including any padding
  bool is_bigendian = false;                 // endianness (not used)
  Cloudini::ConstBufferView data;
  bool is_dense = true;  // whether all points are valid

  // Optional owned buffer used by lossy preprocessing helpers (e.g.
  // applyVizLossyPreprocessing) to hold a rewritten point payload. When
  // non-empty, `data` is expected to be a view over `owned_data`. Default
  // empty: `data` views the original DDS buffer.
  std::vector<uint8_t> owned_data;

 private:
  bool dataViewsOwnedData() const {
    return !owned_data.empty() && data.data() == owned_data.data() && data.size() == owned_data.size();
  }

  void rebindOwnedDataView(const RosPointCloud2& source) {
    if (source.dataViewsOwnedData()) {
      data = Cloudini::ConstBufferView(owned_data.data(), owned_data.size());
    }
  }
};

// Resolutions to be applied to the fields in RosPointCloud2 or EncodingInfo.
// Note that a resolution is 0, the entire field will be removed
using ResolutionProfile = std::map<std::string, float>;

/**
 * @brief Apply a resolution profile to the fields in the point cloud.
 * If a field has a resolution of 0, it will be removed.
 * The name of an array field (count > 1) applies to all its elements.
 *
 * @param profile The resolution profile to apply.
 * @param field The fields to apply the profile to.
 * @param default_resolution Optional default resolution to apply to FLOAT32 fields not in the profile.
 *        Packed color fields ("rgb", "rgba", ...; see Cloudini::isPackedColorField) are skipped
 *        and stay lossless, unless the profile names them explicitly.
 */
void applyResolutionProfile(
    const ResolutionProfile& profile, std::vector<Cloudini::PointField>& field,
    std::optional<float> default_resolution = std::nullopt);

Cloudini::EncodingInfo toEncodingInfo(const RosPointCloud2& pc_info);

//------------------------------------------------------------------------

void writePointCloudHeader(nanocdr::Encoder& encoder, const RosPointCloud2& pc_info);

// Extract information from a raw DDS message (sensor_msgs/msg/PointCloud2) or
// (point_cloud_interfaces/msg/CompressedPointCloud2) into a RosPointCloud2 structure.
// A field with count > 1 becomes one field per element, see Cloudini::ExpandArrayFields.
RosPointCloud2 getDeserializedPointCloudMessage(Cloudini::ConstBufferView pc2_dds_msg);

// The points of the cloud without the padding that PointCloud2 allows at the end of each row
// (row_step > width * point_step): the codec takes contiguous points. Returns pc_info.data when the rows have
// no padding; otherwise the points are copied into `storage`, which must outlive the returned view.
Cloudini::ConstBufferView getContiguousPoints(const RosPointCloud2& pc_info, std::vector<uint8_t>& storage);

// Given as input a raw DDS message, containing a sensor_msgs/msg/PointCloud2,
// apply compression and write the result into a point_cloud_interfaces/msg/CompressedPointCloud2.
// With `encoder_cache`, the encoder is reused across the messages of a stream (see PointcloudEncoderCache).
// The resolutions are first refined to the data (RefineResolutionsToData) unless `refine_resolutions` is false.
void convertPointCloud2ToCompressedCloud(
    const RosPointCloud2& pc_info, const Cloudini::EncodingInfo& encoding_info,
    std::vector<uint8_t>& compressed_dds_msg, Cloudini::PointcloudEncoderCache* encoder_cache = nullptr,
    bool refine_resolutions = true);

// The same with PointcloudEncoder::setLidarModel(lidar_model): 0 (off), 1 or 2.
void convertPointCloud2ToCompressedCloud(
    const RosPointCloud2& pc_info, const Cloudini::EncodingInfo& encoding_info,
    std::vector<uint8_t>& compressed_dds_msg, Cloudini::PointcloudEncoderCache* encoder_cache, bool refine_resolutions,
    int lidar_model);

// Assumining that pc_info contains compressed data, decompress it directly into raw_dds_msg
void convertCompressedCloudToPointCloud2(const RosPointCloud2& pc_info, std::vector<uint8_t>& pc2_dds_msg);

/**
 * @brief How applyVizLossyPreprocessing treats a stream of clouds (e.g. one topic).
 *
 * Set the first three members to what the encoder will use; the others belong to the preprocessing.
 */
struct VizPreprocessingState {
  uint8_t encoding_version = Cloudini::kEncodingVersion;
  bool refine_resolutions = true;  // as in convertPointCloud2ToCompressedCloud
  // PointcloudEncoder::setLidarModel. With the model the decision encodes each of the two candidates (all points, kept
  // points) twice, and the whole cloud, not samples: the model is fitted to the grid of the sensor, which a part of the
  // cloud does not have.
  int lidar_model = 0;

  bool drop_points = true;  // the last decision
  uint32_t clouds = 0;      // clouds that followed a decision; the next one is taken every 16 clouds
};

/**
 * @brief Visualization-oriented lossy preprocessing applied in place.
 *
 * Bundles three lossy operations that preserve every declared field:
 *   1. NaN drop. Points whose geometry triple (xyz) contains NaN/inf are
 *      removed.
 *   2. Voxel dedup (1mm resolution by default — uses xyz fields' resolution).
 *      Hash-based, order-preserving: first occurrence of each voxel wins.
 *   3. 1µs FLOAT64 quantization. Every FLOAT64 field whose `resolution` is
 *      unset gets `resolution = 1e-6` so the encoder routes it through
 *      FieldEncoderFloat_Lossy (quantize+varint) instead of Gorilla. Affects
 *      typically per-point `timestamp` / `time` fields stored as
 *      seconds-since-epoch FLOAT64.
 *
 * 1 and 2 are applied together, and only if they make the encoded cloud
 * smaller: removing points from a complete grid (an organized cloud, or one
 * stored firing by firing) breaks the regular spacing that the encoder uses
 * to predict a point from the row or firing before, which can cost more than
 * the points. The decision encodes small samples of the cloud with and
 * without them. If not applied, the cloud keeps all its points, its width and
 * its height.
 *
 * Modifies pc_info in place: sets resolution=1µs on FLOAT64 fields without
 * one and, if points are removed, rewrites pc_info.owned_data with the
 * remaining ones, points pc_info.data at it and sets width to the new point
 * count and height to 1.
 *
 * No-op if pc_info has no geometry triple. The triple is detected
 * structurally (first 3 FLOAT32 fields with shared resolution and consecutive
 * offsets {b, b+4, b+8}); the field names are never read.
 *
 * @param pc_info The cloud
 * @param state Optional: one per stream, to take the decision every 16 clouds instead of on every cloud
 */
void applyVizLossyPreprocessing(RosPointCloud2& pc_info, VizPreprocessingState* state = nullptr);

}  // namespace cloudini_ros
