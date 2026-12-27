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

#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "cloudini_lib/cloudini.hpp"

namespace mcap {
class McapReader;
class McapWriter;
class FileStreamReader;
}  // namespace mcap

// Parses a resolution profile (see McapConverter::addProfile), given as a string or as the path of a file
// that contains it. A resolution of 0 ("remove") removes the field.
std::map<std::string, float> ParseResolutionProfile(const std::string& profile_or_path);

class McapConverter {
 public:
  // key: topic name, value: topic type
  using TopicsMap = std::unordered_map<std::string, std::string>;

  // open a MCAP file and return the list of topics and types
  TopicsMap open(std::filesystem::path file_in);

  // Profiles are string that contain the resolution of each filed (xyz are aggregated). Example:
  //
  // "xyz:0.001; intensity:0.1; timestamp:0.000001; ring:remove"
  //
  // This means:
  //   - "x" / "y" / "z" fields with resolution of 0.001
  //   - "intensity" field with resolution of 0.1
  //   - "timestamp" field with resolution of 0.000001
  //   - "ring" field removed
  // `profile` can also be the path of a file that contains it.
  void addProfile(const std::string& profile);

  // Refine the resolutions to the data of each cloud (RefineResolutionsToData). On by default.
  void setRefineResolutions(bool refine) {
    refine_resolutions_ = refine;
  }

  // Code the clouds of spinning lidars with the lidar model (PointcloudEncoder::setLidarModel(2)). Off by default.
  void setLidarModel(bool lidar_model) {
    lidar_model_ = lidar_model;
  }

  // Wire version of the encoded clouds (default: Cloudini::kEncodingVersion, 6). Version 5 is read by
  // decoders from 1.3.1 and earlier, which cannot read version 6.
  void setEncodingVersion(int version);

  void encodePointClouds(
      std::filesystem::path file_out, std::optional<float> default_resolution,
      Cloudini::CompressionOption mcap_writer_compression, bool viz_lossy = false);

  // CompressedPointCloud2 is also the type of the other point_cloud_transport plugins (draco, zlib, zstd):
  // the topics that Cloudini did not compress are copied without changes, see otherFormatTopics()
  void decodePointClouds(std::filesystem::path file_out, Cloudini::CompressionOption mcap_writer_compression);

  // CompressedPointCloud2 topics that the last decodePointClouds() did not decode
  const std::set<std::string>& otherFormatTopics() const {
    return other_format_topics_;
  }

  // Topics with clouds that the last decodePointClouds() decoded
  const std::set<std::string>& decodedTopics() const {
    return decoded_topics_;
  }

  std::vector<std::pair<std::string, float>> getProfile() const;

  void printStatistics() const;

 private:
  std::ifstream input_stream_;
  std::shared_ptr<mcap::FileStreamReader> data_source_;
  std::shared_ptr<mcap::McapReader> reader_;
  TopicsMap topics_;

  // Fills other_format_channels_, other_format_topics_ and decoded_topics_, from the first cloud of each topic
  void findOtherFormats();

  void duplicateSchemasAndChannels(const mcap::McapReader& reader, mcap::McapWriter& writer, bool encoding);

  std::map<uint16_t, uint16_t> old_to_new_schema_id_;
  std::map<uint16_t, uint16_t> old_to_new_channel_id_;
  std::set<uint16_t> other_format_channels_;
  std::set<std::string> other_format_topics_;
  std::set<std::string> decoded_topics_;
  std::map<std::string, float> profile_resolutions_;
  uint8_t encoding_version_ = Cloudini::kEncodingVersion;
  bool refine_resolutions_ = true;
  bool lidar_model_ = false;

  size_t processed_messages_ = 0;
  size_t total_input_bytes_ = 0;
  size_t total_output_bytes_ = 0;
  std::chrono::microseconds total_processing_time_ = std::chrono::microseconds(0);
};
