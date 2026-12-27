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

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/field_decoder.hpp"
#include "codec_common.hpp"
#include "v6_spin_model.hpp"

namespace Cloudini::detail {

// The lag is detected on the first points of the first chunk.
constexpr size_t kV6LagDetectPoints = 8192;
// The lag, the predictors, the mask kind and the modes of the integer fields are probed again every this many
// clouds.
constexpr uint32_t kV6ReprobeInterval = 16;

// V6 (opt-in with EncodingInfo::version = 6): geometry predicted from the best neighbour, invalid-point
// mask, one stream per field. Requires LOSSY and x, y, z as the first three FLOAT32 fields with a
// resolution in (0, 1e18); other version-6 clouds use the V5 chunk layout (the decoder decides the same way).
bool UsesV6Codec(const EncodingInfo& info);

// State a PointcloudEncoder keeps between encode() calls with V6: the detected lag, the predictor and mask
// kind chosen for each chunk and the modes of the integer fields are reused for the next clouds, and probed
// again every few clouds.
struct V6EncoderScratch;  // buffers and the integer sections encoder, reused across calls (v6_codec.cpp)
struct V6EncoderState {
  struct ChunkChoice {
    static constexpr uint8_t kNotProbed = 0xFF;
    uint8_t predictor = kNotProbed;
    uint8_t mask = kNotProbed;
    // the streams stored as byte planes (version 7): of x, y, z, bits 0 to 2, and of the distances of the spin model
    uint8_t planes = kNotProbed;
    uint8_t spin_planes = kNotProbed;
  };
  // How a field is coded in a section of its own (version 7, see the kColumn* constants), when that is smaller.
  struct ColumnChoice {
    bool used = false;
    uint8_t coding = 0;
    double bytes_per_point = 0.0;  // where it was chosen
    bool as_distances = false;     // instead of `coding`, that of the distances of the chunk when they are not linked
  };
  int lidar_model = 0;        // see PointcloudEncoder::setLidarModel
  std::optional<size_t> lag;  // the row width for organized clouds, detected otherwise
  uint32_t encodes = 0;
  bool organized = false;  // the last cloud was
  std::vector<ChunkChoice> chunks;
  std::vector<ColumnChoice> columns;  // of every field of the cloud; empty: to be chosen
  bool columns_with_model = false;    // chosen for a cloud with the spin model
  std::shared_ptr<V6EncoderScratch> scratch;
  // The spin model is kept as long as it describes the clouds as well as the one it was fitted to; it is empty
  // when the standard predictors are better.
  V6SpinModel spin_model;
  std::vector<uint8_t> spin_parameters;  // the model as it is stored
  V6SpinStorage spin_storage;            // and how
  size_t spin_field = kNoField;          // the integer field that has its distances, if any
  int32_t spin_divisor = 1;              // of all its distances
  size_t spin_width = 0;                 // the cloud size it was fitted (or tried) for
  size_t spin_height = 0;
  bool spin_rings = false;  // rows and columns come from the ring field
  // The predictor of the distances of each chunk of that size, kNotProbed for the chunks that do not use the
  // model. Not in `chunks`, which follows the size of every cloud.
  std::vector<uint8_t> spin_predictors;
  size_t spin_points = 0;                // points of the last cloud coded with it
  size_t spin_misses = 0;                // and those that were not where it predicted
  std::optional<double> spin_fit_share;  // share of misses of the cloud it was fitted to
  bool refit_every_cloud =
      false;  // the azimuths of its columns differ from cloud to cloud: they are fitted to each one
  // Fitting the azimuths alone did not help: not again until there is another model, or this one lasts for some clouds.
  bool spin_refit_failed = false;
  // A model that is stale, or for another size, is fitted again after `spin_fit_wait` clouds that ask for it:
  // 0 at first, then 1, 2, 4... until a model lasts for some clouds. One that lasted and is stale: at once.
  bool spin_stale = false;
  uint32_t spin_fit_wait = 0;
  uint32_t spin_fit_interval = 1;
  // Clouds until the places of the rings are looked for again (see findRingPlaces), after a cloud without any.
  uint32_t spin_places_wait = 0;
  uint32_t spin_places_interval = 1;
  uint32_t spin_clouds = 0;  // in a row, that did not ask for a fit
  // Standard predictors or model: what was better before is likely to stay so. Compared again after 1, 2, 4...
  // probes of the choices of the chunks.
  bool spin_probe = true;  // such a probe was not used yet
  uint32_t spin_compare_in = 0;
  uint32_t spin_compare_interval = 1;
};

// What the decoder keeps from chunk to chunk of one cloud.
struct V6DecoderState {
  size_t first_point = 0;  // index of the first point of the next chunk
  V6SpinModel spin_model;  // from the first chunk that has one
};

size_t V6StageBufferSize(const EncodingInfo& info, size_t points_per_chunk);

void EncodeV6Stage1(
    const EncodingInfo& info, V6EncoderState& state, ConstBufferView cloud_data, size_t points_count,
    size_t points_per_chunk, const std::function<BufferView()>& get_stage_buffer,
    const std::function<void(size_t serialized_size, std::span<const size_t> section_starts)>& write_stage1_chunk);

void BuildV6Decoders(
    const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders, size_t& min_encoded_point_bytes);

void DecodeV6Stage1Chunk(
    const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders, V6DecoderState& state,
    ConstBufferView& encoded_view, BufferView& output_buffer, size_t expected_points);

}  // namespace Cloudini::detail
