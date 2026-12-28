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

#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "cloudini_lib/encoding_utils.hpp"
#include "cloudini_lib/field_decoder.hpp"
#include "cloudini_lib/field_encoder.hpp"

namespace Cloudini {

/// First stage of the encoding, using custom encoding
enum class EncodingOptions : uint8_t {
  // Do nothing. Compression is done in the second stage only.
  // We need this only for benchmarking purposes.
  NONE = 0,
  // Will apply lossy compression to FLOAT32 fields
  LOSSY = 1,
  // Lossless compression (e.g. XoR for FLOAT32).
  // Currently it has very poor performance, so it is not recommended.
  // Keeping it for future improvemnts
  LOSSLESS = 2,
};

/// Second stage of the encoding, using general purpose compression
enum class CompressionOption : uint8_t {
  // No compression
  NONE = 0,
  // LZ4 compression
  LZ4 = 1,
  // ZSTD compression
  ZSTD = 2
};

const char* ToString(const EncodingOptions& opt);
const char* ToString(const CompressionOption& opt);
const char* ToString(const FieldType& type);

EncodingOptions EncodingOptionsFromString(std::string_view str);
CompressionOption CompressionOptionFromString(std::string_view str);
FieldType FieldTypeFromString(std::string_view str);

namespace detail {
struct V6EncoderState;
struct V6DecoderState;
}  // namespace detail

// Version encoders write by default: 6. Decoders from 1.3.1 and earlier read up to version 5; set
// EncodingInfo::version = 5 to write for them.
constexpr const uint8_t kEncodingVersion = 6;
// Newest version the decoder reads. Version 7 is version 6 plus the lidar model: encoders write it only with
// PointcloudEncoder::setLidarModel, and 6 when they are asked for 7 without it.
constexpr const uint8_t kMaxEncodingVersion = 7;
// Oldest version the tools and the ROS nodes offer. PointcloudEncoder also writes versions 2 and 3, for old
// readers.
constexpr const uint8_t kMinEncodingVersion = 4;

struct EncodingInfo {
  // Fields in the point cloud
  std::vector<PointField> fields;

  // equal to number of points when (height == 1)
  uint32_t width = 0;

  // clouds that are not organized have height equal to 1
  uint32_t height = 1;

  // the size in bytes of a single point
  uint32_t point_step = 0;

  // the fist step of the encoding
  EncodingOptions encoding_opt = EncodingOptions::LOSSY;

  // future proof generic configuration string for the encoding stage
  std::string encoding_config;

  // the second step is a general purpose compression
  CompressionOption compression_opt = CompressionOption::ZSTD;

  // When false, compression runs in the calling thread instead of a worker thread.
  // Ignored when compression_opt == NONE. False by default in WebAssembly builds without pthreads, where
  // starting a thread throws.
#if defined(__EMSCRIPTEN__) && !defined(__EMSCRIPTEN_PTHREADS__)
  bool use_threads = false;
#else
  bool use_threads = true;
#endif

  uint8_t version = kEncodingVersion;

  // Encoder only, not in the header: with compression_opt == NONE, the compression that the caller applies to the
  // output afterwards (e.g. the chunks of an MCAP file). The lidar model then chooses what is smaller after it.
  CompressionOption later_compression = CompressionOption::NONE;

  bool operator==(const EncodingInfo& other) const {
    if (fields.size() != other.fields.size()) {
      return false;
    }
    for (size_t i = 0; i < fields.size(); ++i) {
      if (fields[i] != other.fields[i]) {
        return false;
      }
    }
    return width == other.width &&                //
           height == other.height &&              //
           point_step == other.point_step &&      //
           encoding_opt == other.encoding_opt &&  //
           compression_opt == other.compression_opt;
  }
  bool operator!=(const EncodingInfo& other) const {
    return !(*this == other);
  }
};

constexpr const char* kMagicHeader = "CLOUDINI_V";

constexpr int kMagicHeaderLength = 10;

enum class HeaderEncoding { BINARY, YAML };

/**
 * @brief Encode the header into the output buffer. Called by PointcloudEncode (exposed here for testing)
 *
 * @param header The header information to encode.
 * @param output The output buffer to write the encoded header data. Will be modified to point to the next data after
 * the header.
 * @return The size of the encoded header.
 */
void EncodeHeader(
    const EncodingInfo& header, std::vector<uint8_t>& output, HeaderEncoding encoding = HeaderEncoding::YAML);

/**
 * @brief Decode the header from the input buffer.
 *
 * @param info The encoding information.
 * @return HeaderInfo The decoded header information.
 */
EncodingInfo DecodeHeader(ConstBufferView& input);

/// Convert EncodingInfo to YAML. Used by EncodeHeader when HeaderEncoding::YAML is selected
std::string EncodingInfoToYAML(const EncodingInfo& info);

/// Read EncodingInfo from YAML. Naive implementation, it will work ONLY with YAML generated by EncodingInfoToYAML.
/// Manually edited YAML strings may not work
EncodingInfo EncodingInfoFromYAML(std::string_view yaml);

/// Upper bound for compressed payload size (header + chunk metadata + worst-case codec/compressor expansion).
size_t MaxCompressedSize(const EncodingInfo& info, size_t points_count, bool include_header = true);

/**
 * @brief Replaces the fields with more than one element (PointField::count > 1) with one field per element.
 *
 * The codec and its header have no array fields. The elements of "desc" are called "desc", "desc[1]", "desc[2]"...
 * Drivers do not always fill `count` correctly: elements outside the point, or that would overlap the
 * next field, are ignored.
 *
 * @param fields The fields; modified in place.
 * @param counts The number of elements of each field (0 is the same as 1).
 * @param point_step The size of a point in bytes.
 */
void ExpandArrayFields(std::vector<PointField>& fields, const std::vector<uint32_t>& counts, uint32_t point_step);

/// Opposite of ExpandArrayFields: joins the elements of each array in one field and returns the count of each field.
std::vector<uint32_t> JoinArrayFields(std::vector<PointField>& fields);

/**
 * @brief Coarsen the resolution of lossy floating point fields to the grid their values actually lie on.
 *
 * A field quantized with resolution `r` whose values are all integers (typical of `intensity` or `ring`
 * stored as FLOAT32) gets resolution 1, and is then stored exactly, with much smaller deltas. Otherwise,
 * if every value is a multiple of `k * r` for an integer k > 1 (e.g. a reflectance with 0.01 steps
 * quantized at 0.001), the resolution becomes `k * r`. Every value is checked: the new resolution is kept
 * only if every value still decodes within r / 2 (plus 0.1% of `r`) of the original. For large values
 * the float rounding of `k * r` usually rules it out.
 *
 * Only EncodingOptions::LOSSY is affected. The result depends on the data: call it on every cloud,
 * before creating the PointcloudEncoder. Readers need nothing new: the resolution is in the header.
 */
void RefineResolutionsToData(EncodingInfo& info, ConstBufferView cloud_data);

/**
 * @brief PointcloudEncoder is used to encode a point cloud into a compressed format.
 *
 * The encoder uses two stages of compression:
 * 1. First stage: applies lossy or lossless compression to the fields of the point cloud.
 * 2. Second stage: applies general-purpose compression (LZ4 or ZSTD) to the entire point cloud data.
 */
class PointcloudEncoder {
 public:
  PointcloudEncoder(const EncodingInfo& info);

  /**
   * @brief Encode the point cloud data into a compressed format.
   *
   * @param cloud_data The input point cloud data to be encoded.
   * @param output The output buffer to store the compressed data. It will be resized to fit the encoded data.
   * @return The size of the encoded data.
   */
  size_t encode(ConstBufferView cloud_data, std::vector<uint8_t>& output);

  // version that will not allocate any memory in output (must be pre-allocated). Use it at your own risk
  // Optionally, you can decide to write the header or not, in case you did that already before.
  size_t encode(ConstBufferView cloud_data, BufferView& output, bool write_header);

  const EncodingInfo& getEncodingInfo() const {
    return info_;
  }

  const std::vector<uint8_t>& getHeader() const {
    return header_;
  }

  // Changes the width and height written in the header of the next encoded clouds. Everything else in
  // the EncodingInfo stays; use it to encode clouds of varying size with the same encoder.
  void setCloudSize(uint32_t width, uint32_t height);

  // Opt-in, off (0) for a new encoder: codes the clouds of spinning lidars, organized or with a
  // field called "ring", with a model of the lidar, fitted to the clouds, when that is smaller. The decoded clouds are
  // the same. 1: the model gives x, y, z from one distance per point; 2: also takes those distances from an integer
  // field called "range", which then costs nothing. It needs version 6, and writes version 7, which decoders up
  // to 1.5.1 do not read. A change of level drops what the encoder learned from the previous clouds: with 0 it is as
  // new. Not during an encode().
  void setLidarModel(int level);

  ~PointcloudEncoder();

 private:
  void compressionWorker();
  void waitForCompressionComplete();

  EncodingInfo info_;
  std::vector<std::unique_ptr<FieldEncoder>> encoders_;
  std::unique_ptr<uint8_t[]> buffer_;
  size_t buffer_capacity_ = 0;
  std::vector<uint8_t> header_;

  // Worst-case sized output of encode(cloud, std::vector&), kept between calls (never zero-filled)
  std::unique_ptr<uint8_t[]> output_scratch_;
  size_t output_scratch_capacity_ = 0;

  // Double buffering and threading
  std::unique_ptr<uint8_t[]> buffer_compressing_;
  size_t buffer_compressing_capacity_ = 0;
  size_t buffer_compressing_size_ = 0;
  // offsets in buffer_compressing_ where stage 2 should start a new compressed block
  std::vector<size_t> block_starts_compressing_;

  // V6 encoder state kept between encode() calls (detected lag, predictor per chunk, buffers)
  std::unique_ptr<detail::V6EncoderState> v6_state_;

  // Thread synchronization
  std::mutex mutex_;
  std::thread compressing_thread_;
  std::condition_variable cv_ready_to_compress_;
  std::condition_variable cv_done_compressing_;

  // Thread state management
  bool has_data_to_compress_ = false;
  bool compression_done_ = false;
  bool should_exit_ = false;
  bool worker_failed_ = false;
  size_t compressed_size_ = 0;
  std::exception_ptr worker_exception_;

  BufferView output_view_;
};

/**
 * @brief Keeps one PointcloudEncoder for a stream of clouds (e.g. one topic).
 *
 * The encoder is reused while the fields, point step, options and version stay the same; a change of
 * width or height only updates its header. Reuse matters for V6: the encoder keeps the lag, the predictor
 * and mask kind it chose for each chunk and the coding modes of the integer fields, and codes the next
 * clouds in a single pass.
 */
class PointcloudEncoderCache {
 public:
  PointcloudEncoder& get(const EncodingInfo& info);
  // With PointcloudEncoder::setLidarModel(lidar_model). Ask for the same level at every cloud: a change of
  // level drops what the encoder learned.
  PointcloudEncoder& get(const EncodingInfo& info, int lidar_model);

 private:
  std::unique_ptr<PointcloudEncoder> encoder_;
};

/**
 * @brief PointcloudDecoder is used to decode a compressed point cloud into its original format.
 */
class PointcloudDecoder {
 public:
  PointcloudDecoder() {}

  /**
   * @brief Decode the compressed point cloud data into its original format.
   *
   * @param info The encoding information for the point cloud.
   * @param compressed_data The input compressed data to be decoded. It should NOT contain the header.
   * @param output The output buffer to store the decoded point cloud data. Memory should be already allocated
   */
  void decode(const EncodingInfo& info, ConstBufferView compressed_data, BufferView output);

  void decode(const EncodingInfo& info, ConstBufferView compressed_data, std::vector<uint8_t>& output) {
    output.resize(info.width * info.height * info.point_step);
    BufferView output_view(output.data(), output.size());
    decode(info, compressed_data, output_view);
  }

 private:
  void decodeImpl(const EncodingInfo& info, ConstBufferView compressed_data, BufferView output);

  void updateDecoders(const EncodingInfo& info);

  void decodeChunk(
      const EncodingInfo& info, detail::V6DecoderState& v6_state, ConstBufferView compressed_data, BufferView& output,
      size_t expected_points);

  std::vector<std::unique_ptr<FieldDecoder>> decoders_;
  std::vector<uint8_t> decompressed_buffer_;  // stage 2 output of very large chunks only
  size_t min_encoded_point_bytes_ = 0;
};
}  // namespace Cloudini
