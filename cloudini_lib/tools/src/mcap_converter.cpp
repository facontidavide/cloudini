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

#include "mcap_converter.hpp"

#include <cmath>
#include <iterator>
#include <set>
#include <stdexcept>

#include "cloudini_lib/ros_message_definitions.hpp"
#include "cloudini_lib/ros_msg_utils.hpp"

#define MCAP_IMPLEMENTATION
#include <mcap/reader.hpp>
#include <mcap/types.hpp>
#include <mcap/writer.hpp>

namespace {
// The reader skips what it cannot read, e.g. a corrupted chunk with all its messages
void reportReadProblem(const mcap::Status& status) {
  std::cerr << "Warning: part of the input file cannot be read, its messages are lost: " << status.message << std::endl;
}
}  // namespace

McapConverter::TopicsMap McapConverter::open(std::filesystem::path file_in) {
  input_stream_.open(file_in);
  data_source_ = std::make_shared<mcap::FileStreamReader>(input_stream_);
  reader_ = std::make_shared<mcap::McapReader>();
  auto res = reader_->open(*data_source_);
  if (!res.ok()) {
    reader_.reset();
    throw std::runtime_error("Error opening MCAP file: " + res.message);
  }

  TopicsMap topics;
  res = reader_->readSummary(mcap::ReadSummaryMethod::AllowFallbackScan);
  if (!res.ok()) {
    reader_.reset();
    throw std::runtime_error("Error reading MCAP sumamry: " + res.message);
  }

  for (const auto& [channel_id, channel_ptr] : reader_->channels()) {
    const auto& schema_ptr = reader_->schema(channel_ptr->schemaId);
    if (!schema_ptr) {
      continue;  // schema id 0: a channel without schema, e.g. JSON messages
    }
    if (schema_ptr->name == pointcloud_schema_name || schema_ptr->name == compressed_schema_name) {
      topics[channel_ptr->topic] = schema_ptr->name;
    }
  }
  topics_ = topics;
  return topics;
}

void McapConverter::duplicateSchemasAndChannels(
    const mcap::McapReader& reader, mcap::McapWriter& writer, bool encoding) {
  const auto old_schemas = reader.schemas();
  std::set<mcap::SchemaId> ordered_schema_id;
  for (const auto& [schema_id, _] : old_schemas) {
    ordered_schema_id.insert(schema_id);
  }

  const auto old_channels = reader.channels();
  std::set<mcap::ChannelId> ordered_channels_id;
  for (const auto& [channel_id, _] : old_channels) {
    ordered_channels_id.insert(channel_id);
  }

  auto copy_string_to_vector = [](const char* str, mcap::ByteArray& array) {
    size_t len = strlen(str);
    const auto* data_ptr = reinterpret_cast<const std::byte*>(str);
    array.resize(len);
    std::memcpy(array.data(), data_ptr, len);
  };

  old_to_new_schema_id_.clear();
  old_to_new_channel_id_.clear();

  for (const auto& schema_id : ordered_schema_id) {
    const auto& schema_ptr = old_schemas.at(schema_id);
    auto schema_name = schema_ptr->name;
    auto schema_data = schema_ptr->data;

    if (encoding && schema_name == pointcloud_schema_name) {
      schema_name = compressed_schema_name;
      copy_string_to_vector(compressed_schema_data, schema_data);
    }
    if (!encoding && schema_name == compressed_schema_name) {
      schema_name = pointcloud_schema_name;
      copy_string_to_vector(pointcloud_schema_data, schema_data);
    }

    mcap::Schema new_schema(schema_name, schema_ptr->encoding, schema_data);
    writer.addSchema(new_schema);
    old_to_new_schema_id_.insert({schema_id, new_schema.id});
  }

  // The channels that are copied without decoding keep the CompressedPointCloud2 schema
  std::map<mcap::SchemaId, mcap::SchemaId> unchanged_schema_id;
  for (const auto& channel_id : other_format_channels_) {
    const auto schema_id = old_channels.at(channel_id)->schemaId;
    if (!unchanged_schema_id.contains(schema_id)) {
      const auto& schema_ptr = old_schemas.at(schema_id);
      mcap::Schema schema(schema_ptr->name, schema_ptr->encoding, schema_ptr->data);
      writer.addSchema(schema);
      unchanged_schema_id.insert({schema_id, schema.id});
    }
  }

  for (const auto& channel_id : ordered_channels_id) {
    const auto channel_ptr = old_channels.at(channel_id);
    // schema id 0 means that the channel has no schema
    mcap::SchemaId new_schema_id = 0;
    if (other_format_channels_.contains(channel_id)) {
      new_schema_id = unchanged_schema_id.at(channel_ptr->schemaId);
    } else if (channel_ptr->schemaId != 0) {
      new_schema_id = old_to_new_schema_id_.at(channel_ptr->schemaId);
    }
    // Preserve the channel metadata (e.g. ROS2 offered_qos_profiles); the mcap::Channel
    // constructor defaults metadata to empty, which would silently drop the QoS profiles.
    mcap::Channel new_channel(channel_ptr->topic, channel_ptr->messageEncoding, new_schema_id, channel_ptr->metadata);
    writer.addChannel(new_channel);
    old_to_new_channel_id_.insert({channel_ptr->id, new_channel.id});
  }

  // copy the metadata from the reader to the writer
  for (const auto& [metadata_index_name, metadata_index] : reader_->metadataIndexes()) {
    mcap::Record mcap_record;
    auto status = mcap::McapReader::ReadRecord(*data_source_, metadata_index.offset, &mcap_record);
    if (!status.ok()) {
      throw std::runtime_error("Error reading MCAP metadata record: " + status.message);
    }
    mcap::Metadata mcap_metadata;
    status = mcap::McapReader::ParseMetadata(mcap_record, &mcap_metadata);
    if (!status.ok()) {
      throw std::runtime_error("Error parsing MCAP metadata record: " + status.message);
    }
    status = writer.write(mcap_metadata);
    if (!status.ok()) {
      throw std::runtime_error("Error copying MCAP metadata: " + status.message);
    }
  }

  // copy the attachments too
  for (const auto& [attachment_name, attachment_index] : reader_->attachmentIndexes()) {
    mcap::Record mcap_record;
    auto status = mcap::McapReader::ReadRecord(*data_source_, attachment_index.offset, &mcap_record);
    if (!status.ok()) {
      throw std::runtime_error("Error reading MCAP attachment record: " + status.message);
    }
    mcap::Attachment mcap_attachment;
    status = mcap::McapReader::ParseAttachment(mcap_record, &mcap_attachment);
    if (!status.ok()) {
      throw std::runtime_error("Error parsing MCAP attachment record: " + status.message);
    }
    status = writer.write(mcap_attachment);
    if (!status.ok()) {
      throw std::runtime_error("Error copying MCAP attachment: " + status.message);
    }
  }
}

void McapConverter::findOtherFormats() {
  other_format_channels_.clear();
  other_format_topics_.clear();
  decoded_topics_.clear();

  // The search below would read the whole file for a channel without messages. The counts are optional: an empty
  // map means that they are not available.
  const auto& statistics = reader_->statistics();
  const auto is_unused = [&statistics](mcap::ChannelId channel_id) {
    if (!statistics || statistics->channelMessageCounts.empty()) {
      return false;
    }
    const auto it = statistics->channelMessageCounts.find(channel_id);
    return it == statistics->channelMessageCounts.end() || it->second == 0;
  };

  std::set<mcap::ChannelId> pending;
  std::set<std::string, std::less<>> pending_topics;
  for (const auto& [channel_id, channel_ptr] : reader_->channels()) {
    const auto schema_ptr = reader_->schema(channel_ptr->schemaId);
    if (schema_ptr && schema_ptr->name == compressed_schema_name && !is_unused(channel_id)) {
      pending.insert(channel_id);
      pending_topics.insert(channel_ptr->topic);
    }
  }
  if (pending.empty()) {
    return;
  }

  mcap::ReadMessageOptions reader_options;
  reader_options.topicFilter = [&pending_topics](std::string_view topic) { return pending_topics.contains(topic); };
  mcap::ProblemCallback problem = [](const mcap::Status&) {};

  for (const auto& msg : reader_->readMessages(problem, reader_options)) {
    if (!pending.contains(msg.channel->id)) {
      continue;
    }
    const auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(
        Cloudini::ConstBufferView(msg.message.data, msg.message.dataSize));
    if (pc_info.data.empty()) {
      continue;  // an empty cloud: the next message tells the format
    }
    // The payload tells the format: publishers do not always fill the field "format" of the message
    constexpr size_t magic_size = Cloudini::kMagicHeaderLength;
    if (pc_info.data.size() < magic_size || memcmp(pc_info.data.data(), Cloudini::kMagicHeader, magic_size) != 0) {
      other_format_channels_.insert(msg.channel->id);
      other_format_topics_.insert(msg.channel->topic);
    } else {
      decoded_topics_.insert(msg.channel->topic);
    }
    pending.erase(msg.channel->id);
    if (pending.empty()) {
      break;
    }
  }
}

mcap::Compression toMcapCompression(Cloudini::CompressionOption compression) {
  switch (compression) {
    case Cloudini::CompressionOption::ZSTD:
      return mcap::Compression::Zstd;
    case Cloudini::CompressionOption::LZ4:
      return mcap::Compression::Lz4;
    case Cloudini::CompressionOption::NONE:
      return mcap::Compression::None;
    default:
      throw std::runtime_error("Unsupported compression option for MCAP writer");
  }
}
//------------------------------------------------------
void McapConverter::setEncodingVersion(int version) {
  if (version < Cloudini::kMinEncodingVersion || version > Cloudini::kEncodingVersion) {
    throw std::runtime_error(
        "Unsupported encoding version " + std::to_string(version) + " (" +
        std::to_string(Cloudini::kMinEncodingVersion) + " to " + std::to_string(Cloudini::kEncodingVersion) + ")");
  }
  encoding_version_ = static_cast<uint8_t>(version);
}

//------------------------------------------------------
void McapConverter::encodePointClouds(
    std::filesystem::path file_out, std::optional<float> default_resolution,
    Cloudini::CompressionOption mcap_writer_compression, bool viz_lossy) {
  if (!reader_) {
    throw std::runtime_error("McapReader is not initialized. Call open() first.");
  }
  processed_messages_ = 0;
  total_input_bytes_ = 0;
  total_output_bytes_ = 0;
  total_processing_time_ = std::chrono::microseconds(0);

  mcap::Status status{};

  mcap::McapWriter writer;
  mcap::McapWriterOptions writer_options(reader_->header()->profile);
  writer_options.compression = toMcapCompression(mcap_writer_compression);
  writer_options.chunkSize = 2 * 1024 * 1024;  // 2 MB chunk size

  status = writer.open(file_out.string(), writer_options);
  if (!status.ok()) {
    throw std::runtime_error("Error opening MCAP file for writing: " + status.message);
  }

  other_format_channels_.clear();  // every CompressedPointCloud2 is copied as it is
  other_format_topics_.clear();
  duplicateSchemasAndChannels(*reader_, writer, true);

  mcap::ReadMessageOptions reader_options;
  mcap::ProblemCallback problem = reportReadProblem;

  std::vector<uint8_t> compressed_dds_msg;
  // one encoder per channel, reused across its messages
  std::map<uint16_t, Cloudini::PointcloudEncoderCache> encoders;
  std::map<uint16_t, cloudini_ros::VizPreprocessingState> viz_states;

  for (const auto& msg : reader_->readMessages(problem, reader_options)) {
    mcap::Message new_msg = msg.message;
    new_msg.channelId = old_to_new_channel_id_.at(msg.channel->id);
    // default case (not a point cloud)
    if (!msg.schema || msg.schema->name != pointcloud_schema_name) {
      auto status = writer.write(new_msg);
      if (!status.ok()) {
        throw std::runtime_error("Error writing message to MCAP file: " + status.message);
      }
      continue;
    }
    processed_messages_++;
    const auto t1 = std::chrono::high_resolution_clock::now();

    Cloudini::ConstBufferView raw_dds_msg(msg.message.data, msg.message.dataSize);
    auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(raw_dds_msg);

    // Apply the profile to the encoding info. removing fields if resolution is 0
    // Remove first all fields that have resolution 0.0 in the profile
    cloudini_ros::applyResolutionProfile(profile_resolutions_, pc_info.fields, default_resolution);

    // Visualization-oriented lossy preprocessing: drop NaN and voxel-dedupe
    // (if the encoded cloud gets smaller), 1µs FLOAT64. Applied after applyResolutionProfile so xyz fields have
    // their resolutions set (used for the dedup voxel size). Modifies
    // pc_info in place.
    if (viz_lossy) {
      auto& viz_state = viz_states[msg.channel->id];
      viz_state.encoding_version = encoding_version_;
      viz_state.refine_resolutions = refine_resolutions_;
      viz_state.lidar_model = lidar_model_ ? 2 : 0;
      const bool dropped_before = viz_state.drop_points;
      cloudini_ros::applyVizLossyPreprocessing(pc_info, &viz_state);
      if (viz_state.drop_points != dropped_before) {
        // another kind of cloud from here on: the encoder would keep what it chose for the other kind until its
        // next probe
        encoders.erase(msg.channel->id);
      }
    }

    auto encoding_info = cloudini_ros::toEncodingInfo(pc_info);
    encoding_info.version = encoding_version_;
    // no need to do ZSTD compression twice
    if (mcap_writer_compression == Cloudini::CompressionOption::ZSTD) {
      encoding_info.compression_opt = Cloudini::CompressionOption::NONE;
      encoding_info.later_compression = Cloudini::CompressionOption::ZSTD;
    }

    cloudini_ros::convertPointCloud2ToCompressedCloud(
        pc_info, encoding_info, compressed_dds_msg, &encoders[msg.channel->id], refine_resolutions_,
        lidar_model_ ? 2 : 0);

    // copy pointers to compressed_dds_msg
    new_msg.data = reinterpret_cast<const std::byte*>(compressed_dds_msg.data());
    new_msg.dataSize = compressed_dds_msg.size();

    const auto t2 = std::chrono::high_resolution_clock::now();
    total_processing_time_ += std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1);
    total_input_bytes_ += msg.message.dataSize;
    total_output_bytes_ += new_msg.dataSize;

    auto status = writer.write(new_msg);

    if (!status.ok()) {
      throw std::runtime_error("Error writing message to MCAP file: " + status.message);
    }
  }
  writer.close();
}

//------------------------------------------------------
void McapConverter::printStatistics() const {
  if (processed_messages_ == 0) {
    return;
  }
  std::cout << "Processed " << processed_messages_ << " point cloud messages" << std::endl;
  double compression_ratio = static_cast<double>(total_output_bytes_) / static_cast<double>(total_input_bytes_);
  std::cout << "Avg Compression ratio: " << compression_ratio << std::endl;
  const double count = static_cast<double>(processed_messages_);
  const double avg_time_per_message = 0.001 * static_cast<double>(total_processing_time_.count()) / count;
  std::cout << "Average processing time per message: " << avg_time_per_message << " milliseconds" << std::endl;
}

//------------------------------------------------------
void McapConverter::decodePointClouds(
    std::filesystem::path file_out, Cloudini::CompressionOption mcap_writer_compression) {
  if (!reader_) {
    throw std::runtime_error("McapReader is not initialized. Call open() first.");
  }
  processed_messages_ = 0;
  total_input_bytes_ = 0;
  total_output_bytes_ = 0;
  total_processing_time_ = std::chrono::microseconds(0);

  mcap::McapWriter writer;
  mcap::McapWriterOptions writer_options(reader_->header()->profile);
  writer_options.compression = toMcapCompression(mcap_writer_compression);
  writer_options.chunkSize = 2 * 1024 * 1024;  // 10 MB chunk size

  auto status = writer.open(file_out.string(), writer_options);
  if (!status.ok()) {
    throw std::runtime_error("Error opening MCAP file for writing: " + status.message);
  }

  findOtherFormats();
  duplicateSchemasAndChannels(*reader_, writer, false);

  mcap::ReadMessageOptions reader_options;
  mcap::ProblemCallback problem = reportReadProblem;

  std::vector<uint8_t> decoded_cloud;
  std::vector<uint8_t> decoded_dds_msg;

  for (const auto& msg : reader_->readMessages(problem, reader_options)) {
    mcap::Message new_msg = msg.message;
    new_msg.channelId = old_to_new_channel_id_.at(msg.channel->id);
    // default case (not a point cloud, or not compressed with Cloudini)
    if (!msg.schema || msg.schema->name != compressed_schema_name || other_format_channels_.contains(msg.channel->id)) {
      auto status = writer.write(new_msg);
      if (!status.ok()) {
        throw std::runtime_error("Error writing message to MCAP file: " + status.message);
      }
      continue;
    }
    processed_messages_++;
    const auto t1 = std::chrono::high_resolution_clock::now();

    Cloudini::ConstBufferView raw_dds_msg(msg.message.data, msg.message.dataSize);
    const auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(raw_dds_msg);
    cloudini_ros::convertCompressedCloudToPointCloud2(pc_info, decoded_dds_msg);

    new_msg.data = reinterpret_cast<const std::byte*>(decoded_dds_msg.data());
    new_msg.dataSize = decoded_dds_msg.size();

    const auto t2 = std::chrono::high_resolution_clock::now();
    total_processing_time_ += std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1);
    total_input_bytes_ += msg.message.dataSize;
    total_output_bytes_ += new_msg.dataSize;

    auto status = writer.write(new_msg);
    if (!status.ok()) {
      throw std::runtime_error("Error writing message to MCAP file: " + status.message);
    }
  }
  writer.close();
}

//------------------------------------------------------
std::vector<std::string_view> split(std::string_view str, char delimiter) {
  std::vector<std::string_view> tokens;
  size_t start = 0, end = 0;
  while ((end = str.find(delimiter, start)) != std::string_view::npos) {
    tokens.push_back(str.substr(start, end - start));
    start = end + 1;
  }
  tokens.push_back(str.substr(start));
  return tokens;
}

// trim front and back spaces
std::string_view trimSpaces(std::string_view str) {
  size_t start = 0, end = str.size();
  while (start < end && std::isspace(str[start])) {
    start++;
  }
  while (end > start && std::isspace(str[end - 1])) {
    end--;
  }
  return str.substr(start, end - start);
}

std::map<std::string, float> ParseResolutionProfile(const std::string& profile_or_path) {
  std::string profile = profile_or_path;
  if (std::filesystem::is_regular_file(profile_or_path)) {
    std::ifstream file(profile_or_path);
    if (!file) {
      throw std::runtime_error("Cannot read the profile file: " + profile_or_path);
    }
    profile.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    if (file.bad()) {
      throw std::runtime_error("Cannot read the profile file: " + profile_or_path);
    }
  }
  std::map<std::string, float> resolutions;
  for (const auto& token : split(profile, ';')) {
    if (trimSpaces(token).empty()) {
      continue;  // a trailing ';' or a final newline
    }
    auto param_tokens = split(token, ':');
    if (param_tokens.size() != 2) {
      throw std::runtime_error("Invalid profile (wrong number of parameters): " + profile);
    }
    std::string field_str(trimSpaces(param_tokens[0]));
    std::string resolution_str(trimSpaces(param_tokens[1]));
    float resolution = 1.0f;
    if (resolution_str == "remove") {
      resolution = 0.0f;
    } else {
      try {
        resolution = std::stof(resolution_str);
      } catch (const std::invalid_argument&) {
        throw std::runtime_error("Invalid profile (failed conversion to float): " + profile);
      }
      if (!std::isfinite(resolution) || resolution < 0.0f) {
        throw std::runtime_error("Invalid profile (the resolution must be a positive number): " + profile);
      }
    }
    if (field_str == "xyz") {
      resolutions["x"] = resolution;
      resolutions["y"] = resolution;
      resolutions["z"] = resolution;
    } else {
      resolutions[field_str] = resolution;
    }
  }
  if (resolutions.empty()) {
    throw std::runtime_error("Invalid profile (no field:resolution entry): " + profile);
  }
  return resolutions;
}

void McapConverter::addProfile(const std::string& profile) {
  for (const auto& [field, resolution] : ParseResolutionProfile(profile)) {
    profile_resolutions_[field] = resolution;
  }
}

std::vector<std::pair<std::string, float>> McapConverter::getProfile() const {
  std::vector<std::pair<std::string, float>> profile;
  if (profile_resolutions_.empty()) {
    return {};
  }
  if (profile_resolutions_.count("x")) {
    profile.push_back({"x", profile_resolutions_.at("x")});
  }
  if (profile_resolutions_.count("y")) {
    profile.push_back({"y", profile_resolutions_.at("y")});
  }
  if (profile_resolutions_.count("z")) {
    profile.push_back({"z", profile_resolutions_.at("z")});
  }
  for (const auto& [field, resolution] : profile_resolutions_) {
    if (field != "x" && field != "y" && field != "z") {
      profile.push_back({field, resolution});
    }
  }
  return profile;
}
