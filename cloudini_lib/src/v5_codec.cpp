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

#include "v5_codec.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <type_traits>

#include "cloudini_lib/encoding_utils.hpp"
#include "cloudini_lib/field_encoder.hpp"
#include "codec_common.hpp"
#include "varint_block.hpp"

namespace Cloudini::detail {
namespace {

// V5 adaptive integer wire mode ids. These values are part of the V5 chunk
// format and must stay stable once V5 is released.
enum class AdaptiveIntMode : uint8_t {
  DeltaVarint = 0,
  Palette = 1,
  Rle = 2,
  DeltaRle = 3,
};

struct V5AdaptiveIntField {
  size_t field_index = 0;
  std::string name;
  FieldType type = FieldType::UNKNOWN;
  uint32_t offset = 0;
  size_t bytes_per_value = 0;
  std::vector<int64_t> values;
  std::vector<uint64_t> raw_values;
  std::vector<uint64_t> palette;
  std::vector<uint32_t> palette_indexes;
  std::vector<uint32_t> palette_slots;
  std::vector<uint32_t> palette_slot_generations;
  uint32_t palette_generation = 1;
  bool committed = false;
  AdaptiveIntMode committed_mode = AdaptiveIntMode::DeltaVarint;

  std::vector<uint8_t> section_bytes;
  bool streaming_section = false;
  size_t run_count_offset = 0;
  uint32_t stream_run_count = 0;
  int64_t stream_prev_value = 0;
  int64_t stream_run_diff = 0;
  uint64_t stream_run_raw = 0;
  uint64_t stream_run_len = 0;
  bool stream_has_run = false;
};

struct V5AdaptiveIntStats {
  size_t delta_bytes = 0;
  size_t palette_bytes = 0;
  size_t rle_bytes = 0;
  size_t delta_rle_bytes = 0;
  uint32_t rle_runs = 0;
  uint32_t delta_rle_runs = 0;
};

constexpr size_t kAdaptiveModeProbePoints = 4096;

struct V5EncoderPlan {
  std::vector<std::unique_ptr<FieldEncoder>> regular;
  std::vector<V5AdaptiveIntField> adaptive;
};

bool isV5AdaptiveIntType(FieldType type) {
  switch (type) {
    case FieldType::INT16:
    case FieldType::UINT16:
    case FieldType::INT32:
    case FieldType::UINT32:
    case FieldType::INT64:
    case FieldType::UINT64:
      return true;
    default:
      return false;
  }
}

int64_t readIntAsI64(const uint8_t* ptr, FieldType type) {
  switch (type) {
    case FieldType::INT16:
      return ToInt64<int16_t>(ptr);
    case FieldType::UINT16:
      return ToInt64<uint16_t>(ptr);
    case FieldType::INT32:
      return ToInt64<int32_t>(ptr);
    case FieldType::UINT32:
      return ToInt64<uint32_t>(ptr);
    case FieldType::INT64:
      return ToInt64<int64_t>(ptr);
    case FieldType::UINT64:
      return static_cast<int64_t>(ToInt64<uint64_t>(ptr));
    default:
      throw std::runtime_error("V5 adaptive int called on non-integer field");
  }
}

// Fixed-size loads: a memcpy of a run-time size becomes a library call, and the 8-byte reload of the
// narrower bytes it stored misses store-to-load forwarding.
inline uint64_t readRawBits(const uint8_t* ptr, size_t bytes) {
  switch (bytes) {
    case 1:
      return ptr[0];
    case 2: {
      uint16_t v;
      std::memcpy(&v, ptr, 2);
      return v;
    }
    case 4: {
      uint32_t v;
      std::memcpy(&v, ptr, 4);
      return v;
    }
    case 8: {
      uint64_t v;
      std::memcpy(&v, ptr, 8);
      return v;
    }
    default: {
      uint64_t out = 0;
      std::memcpy(&out, ptr, bytes);
      return out;
    }
  }
}

void appendRawBits(BufferView& out, uint64_t value, size_t bytes) {
  if (out.size() < bytes) {
    throw std::runtime_error("V5 adaptive int: output buffer full");
  }
  std::memcpy(out.data(), &value, bytes);
  out.trim_front(bytes);
}

void appendRawBits(std::vector<uint8_t>& out, uint64_t value, size_t bytes) {
  const size_t offset = out.size();
  out.resize(offset + bytes);
  std::memcpy(out.data() + offset, &value, bytes);
}

void appendU32(std::vector<uint8_t>& out, uint32_t value) {
  appendRawBits(out, value, sizeof(value));
}

void patchU32(std::vector<uint8_t>& out, size_t offset, uint32_t value) {
  std::memcpy(out.data() + offset, &value, sizeof(value));
}

uint8_t bitsForPaletteIndex(size_t unique_count) {
  if (unique_count <= 1) {
    return 0;
  }
  uint8_t bits = 0;
  size_t max_index = unique_count - 1;
  while (max_index > 0) {
    ++bits;
    max_index >>= 1u;
  }
  return bits;
}

void appendBitpackedIndexes(const std::vector<uint32_t>& indexes, uint8_t bits, BufferView& out) {
  if (bits == 0) {
    return;
  }
  if (out.size() < (indexes.size() * bits + 7u) / 8u) {
    throw std::runtime_error("V5 adaptive int: output buffer full");
  }
  uint64_t scratch = 0;
  unsigned held = 0;  // below 32 between indexes; an index has at most 32 bits
  uint8_t* ptr = out.data();
  for (uint32_t index : indexes) {
    scratch |= (static_cast<uint64_t>(index) << held);
    held += bits;
    if (held >= 32) {
      const auto word = static_cast<uint32_t>(scratch);
      std::memcpy(ptr, &word, sizeof(word));
      ptr += sizeof(word);
      scratch >>= 32u;
      held -= 32u;
    }
  }
  const size_t tail_bytes = (held + 7u) / 8u;
  std::memcpy(ptr, &scratch, tail_bytes);
  out.trim_front(static_cast<size_t>(ptr - out.data()) + tail_bytes);
}

size_t encodedUVarintSize(uint64_t value) {
  size_t bytes = 1;
  while (value > 0x7Fu) {
    value >>= 7u;
    ++bytes;
  }
  return bytes;
}

size_t encodedVarint64Size(int64_t value) {
  uint8_t tmp[10];
  return encodeVarint64(value, tmp);
}

size_t encodedDeltaVarintSectionSize(const std::vector<int64_t>& values) {
  size_t bytes = 1;  // mode byte
  int64_t prev = 0;
  for (int64_t value : values) {
    const int64_t diff = wrappingDiff(value, prev);
    prev = value;
    bytes += encodedVarint64Size(diff);
  }
  return bytes;
}

template <typename Callback>
void forEachDeltaRun(const std::vector<int64_t>& values, Callback callback) {
  int64_t prev = 0;
  size_t i = 0;
  while (i < values.size()) {
    const int64_t diff = wrappingDiff(values[i], prev);
    prev = values[i];
    size_t j = i + 1;
    while (j < values.size()) {
      const int64_t next_diff = wrappingDiff(values[j], prev);
      if (next_diff != diff) {
        break;
      }
      prev = values[j];
      ++j;
    }
    callback(diff, j - i);
    i = j;
  }
}

size_t encodedDeltaRleSectionSize(const std::vector<int64_t>& values, uint32_t& run_count) {
  size_t bytes = 1 + sizeof(uint32_t);  // mode byte + run count
  run_count = 0;
  forEachDeltaRun(values, [&](int64_t diff, size_t run_len) {
    bytes += encodedVarint64Size(diff) + encodedUVarintSize(run_len);
    ++run_count;
  });
  return bytes;
}

size_t encodedRleSectionSize(const std::vector<uint64_t>& raw_values, size_t bytes_per_value, uint32_t& run_count) {
  size_t bytes = 1 + sizeof(uint32_t);  // mode byte + run count
  run_count = 0;
  size_t i = 0;
  while (i < raw_values.size()) {
    const uint64_t value = raw_values[i];
    size_t j = i + 1;
    while (j < raw_values.size() && raw_values[j] == value) {
      ++j;
    }
    bytes += bytes_per_value + encodedUVarintSize(j - i);
    ++run_count;
    i = j;
  }
  return bytes;
}

size_t nextPowerOfTwo(size_t value) {
  size_t out = 1;
  while (out < value) {
    out <<= 1u;
  }
  return out;
}

size_t hashPaletteValue(uint64_t value) {
  value ^= value >> 30u;
  value *= 0xbf58476d1ce4e5b9ULL;
  value ^= value >> 27u;
  value *= 0x94d049bb133111ebULL;
  value ^= value >> 31u;
  return static_cast<size_t>(value);
}

void preparePaletteTable(V5AdaptiveIntField& field, size_t value_count) {
  const size_t slot_count = nextPowerOfTwo(std::max<size_t>(16, value_count * 2u));
  if (field.palette_slots.size() < slot_count) {
    field.palette_slots.assign(slot_count, 0);
    field.palette_slot_generations.assign(slot_count, 0);
  } else {
    ++field.palette_generation;
    if (field.palette_generation == 0) {
      std::fill(field.palette_slot_generations.begin(), field.palette_slot_generations.end(), 0);
      field.palette_generation = 1;
    }
  }
}

uint32_t addPaletteValue(V5AdaptiveIntField& field, uint64_t value) {
  const size_t mask = field.palette_slots.size() - 1u;
  size_t slot = hashPaletteValue(value) & mask;
  while (true) {
    if (field.palette_slot_generations[slot] != field.palette_generation) {
      const uint32_t index = static_cast<uint32_t>(field.palette.size());
      field.palette.push_back(value);
      field.palette_slots[slot] = index + 1u;
      field.palette_slot_generations[slot] = field.palette_generation;
      return index;
    }

    const uint32_t index = field.palette_slots[slot] - 1u;
    if (field.palette[index] == value) {
      return index;
    }
    slot = (slot + 1u) & mask;
  }
}

void buildPaletteIndexes(V5AdaptiveIntField& field) {
  const size_t count = field.raw_values.size();
  field.palette.clear();
  field.palette.reserve(count);
  field.palette_indexes.resize(count);
  preparePaletteTable(field, count);

  for (size_t i = 0; i < count; ++i) {
    field.palette_indexes[i] = addPaletteValue(field, field.raw_values[i]);
  }
}

size_t encodedPaletteSectionSize(const V5AdaptiveIntField& field) {
  const uint8_t bits = bitsForPaletteIndex(field.palette.size());
  return 1 + sizeof(uint16_t) + field.palette.size() * field.bytes_per_value +
         (static_cast<size_t>(bits) * field.raw_values.size() + 7u) / 8u;
}

AdaptiveIntMode selectBestAdaptiveIntMode(const V5AdaptiveIntStats& stats) {
  AdaptiveIntMode best_mode = AdaptiveIntMode::DeltaVarint;
  size_t best_size = stats.delta_bytes;
  if (stats.palette_bytes < best_size) {
    best_size = stats.palette_bytes;
    best_mode = AdaptiveIntMode::Palette;
  }
  if (stats.rle_bytes < best_size) {
    best_mode = AdaptiveIntMode::Rle;
    best_size = stats.rle_bytes;
  }
  if (stats.delta_rle_bytes < best_size) {
    best_mode = AdaptiveIntMode::DeltaRle;
  }
  return best_mode;
}

V5AdaptiveIntStats analyzeAdaptiveIntField(V5AdaptiveIntField& field) {
  V5AdaptiveIntStats stats;
  stats.delta_bytes = encodedDeltaVarintSectionSize(field.values);
  buildPaletteIndexes(field);
  stats.palette_bytes = encodedPaletteSectionSize(field);
  stats.rle_bytes = encodedRleSectionSize(field.raw_values, field.bytes_per_value, stats.rle_runs);
  stats.delta_rle_bytes = encodedDeltaRleSectionSize(field.values, stats.delta_rle_runs);
  return stats;
}

void appendDeltaVarintSection(const std::vector<int64_t>& values, BufferView& out) {
  appendByte(out, static_cast<uint8_t>(AdaptiveIntMode::DeltaVarint));
  int64_t prev = 0;
  for (int64_t value : values) {
    const int64_t diff = wrappingDiff(value, prev);
    prev = value;
    const size_t bytes = encodeVarint64(diff, out.data());
    out.trim_front(bytes);
  }
}

void appendVarint64(int64_t value, BufferView& out) {
  const size_t bytes = encodeVarint64(value, out.data());
  out.trim_front(bytes);
}

void appendVarint64(int64_t value, std::vector<uint8_t>& out) {
  uint8_t bytes[10];
  const size_t count = encodeVarint64(value, bytes);
  const size_t offset = out.size();
  out.resize(offset + count);
  std::memcpy(out.data() + offset, bytes, count);
}

void appendDeltaRleSection(const std::vector<int64_t>& values, BufferView& out) {
  appendByte(out, static_cast<uint8_t>(AdaptiveIntMode::DeltaRle));
  uint8_t* run_count_ptr = out.data();
  encode(uint32_t{0}, out);

  uint32_t run_count = 0;
  forEachDeltaRun(values, [&](int64_t diff, size_t run_len) {
    appendVarint64(diff, out);
    appendUVarint(run_len, out);
    ++run_count;
  });

  std::memcpy(run_count_ptr, &run_count, sizeof(run_count));
}

void appendPaletteSection(const V5AdaptiveIntField& field, BufferView& out) {
  appendByte(out, static_cast<uint8_t>(AdaptiveIntMode::Palette));
  encode(static_cast<uint16_t>(field.palette.size()), out);
  for (uint64_t value : field.palette) {
    appendRawBits(out, value, field.bytes_per_value);
  }
  appendBitpackedIndexes(field.palette_indexes, bitsForPaletteIndex(field.palette.size()), out);
}

void appendRleSection(const std::vector<uint64_t>& raw_values, size_t bytes_per_value, BufferView& out) {
  appendByte(out, static_cast<uint8_t>(AdaptiveIntMode::Rle));
  uint8_t* run_count_ptr = out.data();
  encode(uint32_t{0}, out);

  uint32_t run_count = 0;
  size_t i = 0;
  while (i < raw_values.size()) {
    const uint64_t value = raw_values[i];
    size_t j = i + 1;
    while (j < raw_values.size() && raw_values[j] == value) {
      ++j;
    }
    appendRawBits(out, value, bytes_per_value);
    appendUVarint(j - i, out);
    ++run_count;
    i = j;
  }

  std::memcpy(run_count_ptr, &run_count, sizeof(run_count));
}

// Palette mode needs the indexes from buildPaletteIndexes().
void appendAdaptiveIntSection(const V5AdaptiveIntField& field, AdaptiveIntMode mode, BufferView& out) {
  switch (mode) {
    case AdaptiveIntMode::DeltaVarint:
      appendDeltaVarintSection(field.values, out);
      break;
    case AdaptiveIntMode::Palette:
      appendPaletteSection(field, out);
      break;
    case AdaptiveIntMode::Rle:
      appendRleSection(field.raw_values, field.bytes_per_value, out);
      break;
    case AdaptiveIntMode::DeltaRle:
      appendDeltaRleSection(field.values, out);
      break;
  }
}

size_t serializeAdaptiveIntSection(
    const V5AdaptiveIntField& field, AdaptiveIntMode mode, size_t section_bytes, std::vector<uint8_t>& section) {
  section.resize(section_bytes);
  BufferView out(section.data(), section.size());
  appendAdaptiveIntSection(field, mode, out);
  return section.size() - out.size();
}

size_t sectionBytes(const V5AdaptiveIntStats& stats, AdaptiveIntMode mode) {
  switch (mode) {
    case AdaptiveIntMode::DeltaVarint:
      return stats.delta_bytes;
    case AdaptiveIntMode::Palette:
      return stats.palette_bytes;
    case AdaptiveIntMode::Rle:
      return stats.rle_bytes;
    case AdaptiveIntMode::DeltaRle:
      return stats.delta_rle_bytes;
  }
  return stats.delta_bytes;
}

// Below this stage-1 size the choice cannot matter much: skip the trial compression.
constexpr size_t kTrialCompressionMinBytes = 64;

// Adaptive sections are compressed by stage 2 together with the rest of the chunk, and the mode that is
// smallest before compression is not always the smallest after it. A palette stores every distinct value
// raw: for per-column timestamps (1024 distinct values per row) that table barely compresses, while
// delta-varint stores small deltas that repeat row after row. So, when stage 2 is enabled and the
// stage-1 winner is not DeltaVarint, both are serialized for the probe values and the one that
// compresses better is kept.
AdaptiveIntMode selectAdaptiveIntMode(
    V5AdaptiveIntField& field, const V5AdaptiveIntStats& stats, CompressionOption compression) {
  const AdaptiveIntMode stage1_best = selectBestAdaptiveIntMode(stats);
  if (compression == CompressionOption::NONE || stage1_best == AdaptiveIntMode::DeltaVarint ||
      sectionBytes(stats, stage1_best) <= kTrialCompressionMinBytes) {
    return stage1_best;
  }

  std::vector<uint8_t> section;
  std::vector<uint8_t> compressed;
  auto compressed_size = [&](AdaptiveIntMode mode) {
    const size_t section_bytes = serializeAdaptiveIntSection(field, mode, sectionBytes(stats, mode), section);
    compressed.resize(CompressBound(compression, section_bytes));
    BufferView compressed_view(compressed.data(), compressed.size());
    return static_cast<size_t>(
        CompressChunk(compression, ConstBufferView(section.data(), section_bytes), compressed_view));
  };
  return compressed_size(AdaptiveIntMode::DeltaVarint) < compressed_size(stage1_best) ? AdaptiveIntMode::DeltaVarint
                                                                                      : stage1_best;
}

void commitAdaptiveIntMode(V5AdaptiveIntField& field, CompressionOption compression) {
  if (field.committed) {
    return;
  }
  const V5AdaptiveIntStats stats = analyzeAdaptiveIntField(field);
  field.committed_mode = selectAdaptiveIntMode(field, stats, compression);
  field.committed = true;
}

void beginCommittedAdaptiveIntSection(V5AdaptiveIntField& field, size_t points_in_chunk) {
  field.section_bytes.clear();
  field.streaming_section = false;
  field.run_count_offset = 0;
  field.stream_run_count = 0;
  field.stream_prev_value = 0;
  field.stream_run_diff = 0;
  field.stream_run_raw = 0;
  field.stream_run_len = 0;
  field.stream_has_run = false;

  switch (field.committed_mode) {
    case AdaptiveIntMode::DeltaVarint:
      field.streaming_section = true;
      field.section_bytes.reserve(1u + points_in_chunk * 10u);
      appendByte(field.section_bytes, static_cast<uint8_t>(AdaptiveIntMode::DeltaVarint));
      break;
    case AdaptiveIntMode::DeltaRle:
      field.streaming_section = true;
      field.section_bytes.reserve(1u + sizeof(uint32_t) + points_in_chunk * 11u);
      appendByte(field.section_bytes, static_cast<uint8_t>(AdaptiveIntMode::DeltaRle));
      field.run_count_offset = field.section_bytes.size();
      appendU32(field.section_bytes, 0);
      break;
    case AdaptiveIntMode::Rle:
      field.streaming_section = true;
      field.section_bytes.reserve(1u + sizeof(uint32_t) + points_in_chunk * (field.bytes_per_value + 10u));
      appendByte(field.section_bytes, static_cast<uint8_t>(AdaptiveIntMode::Rle));
      field.run_count_offset = field.section_bytes.size();
      appendU32(field.section_bytes, 0);
      break;
    case AdaptiveIntMode::Palette:
      break;
  }
}

void flushDeltaRleRun(V5AdaptiveIntField& field) {
  if (!field.stream_has_run) {
    return;
  }
  appendVarint64(field.stream_run_diff, field.section_bytes);
  appendUVarint(field.stream_run_len, field.section_bytes);
  ++field.stream_run_count;
  field.stream_has_run = false;
}

void appendDeltaRleValue(V5AdaptiveIntField& field, int64_t value) {
  const int64_t diff = wrappingDiff(value, field.stream_prev_value);
  field.stream_prev_value = value;
  if (!field.stream_has_run) {
    field.stream_run_diff = diff;
    field.stream_run_len = 1;
    field.stream_has_run = true;
    return;
  }
  if (diff == field.stream_run_diff) {
    ++field.stream_run_len;
    return;
  }
  flushDeltaRleRun(field);
  field.stream_run_diff = diff;
  field.stream_run_len = 1;
  field.stream_has_run = true;
}

void flushRleRun(V5AdaptiveIntField& field) {
  if (!field.stream_has_run) {
    return;
  }
  appendRawBits(field.section_bytes, field.stream_run_raw, field.bytes_per_value);
  appendUVarint(field.stream_run_len, field.section_bytes);
  ++field.stream_run_count;
  field.stream_has_run = false;
}

void appendRleValue(V5AdaptiveIntField& field, uint64_t value) {
  if (!field.stream_has_run) {
    field.stream_run_raw = value;
    field.stream_run_len = 1;
    field.stream_has_run = true;
    return;
  }
  if (value == field.stream_run_raw) {
    ++field.stream_run_len;
    return;
  }
  flushRleRun(field);
  field.stream_run_raw = value;
  field.stream_run_len = 1;
  field.stream_has_run = true;
}

// Called once per point and field: flatten keeps GCC from moving the vector push out of line.
#if defined(__GNUC__)
__attribute__((flatten))
#endif
void appendCommittedValueToSection(V5AdaptiveIntField& field, const uint8_t* field_ptr) {
  switch (field.committed_mode) {
    case AdaptiveIntMode::DeltaVarint: {
      const int64_t value = readIntAsI64(field_ptr, field.type);
      const int64_t diff = wrappingDiff(value, field.stream_prev_value);
      field.stream_prev_value = value;
      appendVarint64(diff, field.section_bytes);
    } break;
    case AdaptiveIntMode::DeltaRle:
      appendDeltaRleValue(field, readIntAsI64(field_ptr, field.type));
      break;
    case AdaptiveIntMode::Rle:
      appendRleValue(field, readRawBits(field_ptr, field.bytes_per_value));
      break;
    case AdaptiveIntMode::Palette:
      field.raw_values.push_back(readRawBits(field_ptr, field.bytes_per_value));
      break;
  }
}

// Committed fields are coded field by field over blocks of this many points, which stay in L1.
constexpr size_t kCommittedBlockPoints = 512;

#if defined(CLOUDINI_SSE41)
// The delta-varints of `count` values of type T (at most 4 bytes), `step` bytes apart, 4 per step; `prev` is the
// value before the first one and is updated. Stops at the last values (fewer than 4) and at a group with a
// difference of 2^26 or more in magnitude: returns the number of values coded.
template <typename T>
size_t appendDeltaVarints4(const uint8_t* ptr, size_t step, size_t count, int64_t& prev, uint8_t*& out) {
  static_assert(sizeof(T) <= 4);
  auto read = [](const uint8_t* p) { return static_cast<int32_t>(ToInt64<T>(p)); };
  const __m128i none = _mm_setzero_si128();
  const __m128i order = _mm_set1_epi32(std::is_same_v<T, uint32_t> ? std::numeric_limits<int32_t>::min() : 0);
  __m128i last = _mm_set1_epi32(static_cast<int32_t>(prev));  // the value before each group, in lane 3
  size_t i = 0;
  for (; i + 4 <= count; i += 4, ptr += 4 * step) {
    const __m128i value = _mm_setr_epi32(read(ptr), read(ptr + step), read(ptr + 2 * step), read(ptr + 3 * step));
    const __m128i before = _mm_alignr_epi8(value, last, 12);
    const __m128i diff = _mm_sub_epi32(value, before);
    if constexpr (sizeof(T) == 4) {
      // the 32-bit difference is the 64-bit one when it has the sign that the order of the values gives
      const __m128i decreases = _mm_cmpgt_epi32(_mm_xor_si128(before, order), _mm_xor_si128(value, order));
      const __m128i wrapped = _mm_xor_si128(decreases, _mm_srai_epi32(diff, 31));
      const __m128i large = _mm_srli_epi32(_mm_abs_epi32(diff), 26);
      if (!_mm_testz_si128(_mm_or_si128(wrapped, large), _mm_set1_epi32(-1))) {
        break;
      }
    }
    out = writeVarints4(diff, none, none, out);
    last = value;
  }
  if (i > 0) {
    prev = ToInt64<T>(ptr - step);
  }
  return i;
}
#endif

// appendCommittedValueToSection over the points [first, last) of a chunk, at most kCommittedBlockPoints, for a
// field of type T: the same bytes, with the switches on the mode and on the type outside the loops.
template <typename T>
void appendCommittedRangeT(
    V5AdaptiveIntField& field, const uint8_t* points, size_t point_step, size_t first, size_t last) {
  const uint8_t* ptr = points + first * point_step + field.offset;
  switch (field.committed_mode) {
    case AdaptiveIntMode::DeltaVarint: {
      int64_t prev = field.stream_prev_value;
      const size_t count = last - first;
      assert(count <= kCommittedBlockPoints);
      uint8_t block[kCommittedBlockPoints * kMaxVarintBytes];  // not zero-filled, unlike a resized vector
      uint8_t* out = block;
      size_t i = 0;
      while (i < count) {
#if defined(CLOUDINI_SSE41)
        if constexpr (sizeof(T) <= 4) {
          i += appendDeltaVarints4<T>(ptr + i * point_step, point_step, count - i, prev, out);
        }
#endif
        // the values the block coder left: the last ones, or a group with a large difference
        for (const size_t end = std::min(count, i + 4); i < end; ++i) {
          const int64_t value = ToInt64<T>(ptr + i * point_step);
          out += encodeVarint64(wrappingDiff(value, prev), out);
          prev = value;
        }
      }
      field.section_bytes.insert(field.section_bytes.end(), block, out);
      field.stream_prev_value = prev;
    } break;
    case AdaptiveIntMode::DeltaRle:
      while (first < last) {
        appendDeltaRleValue(field, ToInt64<T>(ptr));
        ++first;
        ptr += point_step;
        // the rest of the run
        const auto diff = static_cast<uint64_t>(field.stream_run_diff);
        auto prev = static_cast<uint64_t>(field.stream_prev_value);
        const size_t start = first;
        for (; first < last && static_cast<uint64_t>(ToInt64<T>(ptr)) == prev + diff; ++first, ptr += point_step) {
          prev += diff;
        }
        field.stream_run_len += first - start;
        field.stream_prev_value = static_cast<int64_t>(prev);
      }
      break;
    case AdaptiveIntMode::Rle:
      while (first < last) {
        const uint64_t raw = readRawBits(ptr, sizeof(T));
        const size_t start = first;
        while (first < last && readRawBits(ptr, sizeof(T)) == raw) {
          ++first;
          ptr += point_step;
        }
        appendRleValue(field, raw);
        field.stream_run_len += first - start - 1;
      }
      break;
    case AdaptiveIntMode::Palette: {
      const size_t size = field.raw_values.size();
      field.raw_values.resize(size + (last - first));
      uint64_t* raw = field.raw_values.data() + size;
      for (; first < last; ++first, ptr += point_step) {
        *raw++ = readRawBits(ptr, sizeof(T));
      }
    } break;
  }
}

void appendCommittedRange(
    V5AdaptiveIntField& field, const uint8_t* points, size_t point_step, size_t first, size_t last) {
  switch (field.type) {
    case FieldType::INT16:
      return appendCommittedRangeT<int16_t>(field, points, point_step, first, last);
    case FieldType::UINT16:
      return appendCommittedRangeT<uint16_t>(field, points, point_step, first, last);
    case FieldType::INT32:
      return appendCommittedRangeT<int32_t>(field, points, point_step, first, last);
    case FieldType::UINT32:
      return appendCommittedRangeT<uint32_t>(field, points, point_step, first, last);
    case FieldType::INT64:
      return appendCommittedRangeT<int64_t>(field, points, point_step, first, last);
    case FieldType::UINT64:
      return appendCommittedRangeT<uint64_t>(field, points, point_step, first, last);
    default:
      throw std::runtime_error("V5 adaptive int called on non-integer field");
  }
}

void appendCommittedValueToSection(V5AdaptiveIntField& field, size_t index) {
  switch (field.committed_mode) {
    case AdaptiveIntMode::DeltaVarint: {
      const int64_t value = field.values[index];
      const int64_t diff = wrappingDiff(value, field.stream_prev_value);
      field.stream_prev_value = value;
      appendVarint64(diff, field.section_bytes);
    } break;
    case AdaptiveIntMode::DeltaRle:
      appendDeltaRleValue(field, field.values[index]);
      break;
    case AdaptiveIntMode::Rle:
      appendRleValue(field, field.raw_values[index]);
      break;
    case AdaptiveIntMode::Palette:
      break;
  }
}

void appendProbeValuesToCommittedSection(V5AdaptiveIntField& field) {
  if (!field.streaming_section) {
    return;
  }
  const size_t values_count =
      (field.committed_mode == AdaptiveIntMode::Rle) ? field.raw_values.size() : field.values.size();
  for (size_t i = 0; i < values_count; ++i) {
    appendCommittedValueToSection(field, i);
  }
}

void finishCommittedAdaptiveIntSection(V5AdaptiveIntField& field) {
  switch (field.committed_mode) {
    case AdaptiveIntMode::DeltaVarint:
      break;
    case AdaptiveIntMode::DeltaRle:
      flushDeltaRleRun(field);
      patchU32(field.section_bytes, field.run_count_offset, field.stream_run_count);
      break;
    case AdaptiveIntMode::Rle:
      flushRleRun(field);
      patchU32(field.section_bytes, field.run_count_offset, field.stream_run_count);
      break;
    case AdaptiveIntMode::Palette:
      break;
  }
}

void appendBufferedSection(const V5AdaptiveIntField& field, BufferView& out) {
  if (out.size() < field.section_bytes.size()) {
    throw std::runtime_error("V5 adaptive int: output buffer full");
  }
  std::memcpy(out.data(), field.section_bytes.data(), field.section_bytes.size());
  out.trim_front(field.section_bytes.size());
}

void prepareAdaptiveIntFieldForChunk(V5AdaptiveIntField& field, size_t points_in_chunk) {
  field.values.clear();
  field.raw_values.clear();
  field.section_bytes.clear();
  field.streaming_section = false;

  if (field.committed) {
    beginCommittedAdaptiveIntSection(field, points_in_chunk);
  }

  if (!field.committed) {
    field.values.reserve(points_in_chunk);
    field.raw_values.reserve(points_in_chunk);
  } else if (field.committed_mode == AdaptiveIntMode::Palette) {
    field.raw_values.reserve(points_in_chunk);
  }
}

void collectAdaptiveIntValue(V5AdaptiveIntField& field, const uint8_t* field_ptr) {
  if (!field.committed) {
    field.values.push_back(readIntAsI64(field_ptr, field.type));
    field.raw_values.push_back(readRawBits(field_ptr, field.bytes_per_value));
    return;
  }

  appendCommittedValueToSection(field, field_ptr);
}

void appendCommittedAdaptiveIntSection(V5AdaptiveIntField& field, CompressionOption compression, BufferView& out) {
  if (!field.committed) {
    commitAdaptiveIntMode(field, compression);
  } else if (field.streaming_section) {
    finishCommittedAdaptiveIntSection(field);
    appendBufferedSection(field, out);
    return;
  }

  if (field.committed_mode == AdaptiveIntMode::Palette) {
    buildPaletteIndexes(field);
  }

  appendAdaptiveIntSection(field, field.committed_mode, out);
}

V5EncoderPlan buildV5Plan(const EncodingInfo& info, size_t points_in_chunk) {
  V5EncoderPlan plan;

  const size_t start_index = AppendLeadingLossyFloatEncoder(info, plan.regular);
  for (size_t i = start_index; i < info.fields.size(); ++i) {
    const auto& field = info.fields[i];
    if (info.encoding_opt == EncodingOptions::LOSSY && isV5AdaptiveIntType(field.type)) {
      V5AdaptiveIntField adaptive;
      adaptive.field_index = i;
      adaptive.name = field.name;
      adaptive.type = field.type;
      adaptive.offset = field.offset;
      adaptive.bytes_per_value = static_cast<size_t>(SizeOf(field.type));
      adaptive.values.reserve(points_in_chunk);
      adaptive.raw_values.reserve(points_in_chunk);
      plan.adaptive.push_back(std::move(adaptive));
    } else {
      plan.regular.push_back(CreateCompatibleEncoder(info, field));
    }
  }
  return plan;
}

std::vector<V5AdaptiveIntField> getV5AdaptiveFields(const EncodingInfo& info) {
  std::vector<V5AdaptiveIntField> fields;
  if (info.encoding_opt != EncodingOptions::LOSSY) {
    return fields;
  }

  const size_t start_index = LeadingLossyFloatFieldCount(info);
  for (size_t i = start_index; i < info.fields.size(); ++i) {
    const auto& field = info.fields[i];
    if (isV5AdaptiveIntType(field.type)) {
      V5AdaptiveIntField adaptive;
      adaptive.field_index = i;
      adaptive.name = field.name;
      adaptive.type = field.type;
      adaptive.offset = field.offset;
      adaptive.bytes_per_value = static_cast<size_t>(SizeOf(field.type));
      fields.push_back(std::move(adaptive));
    }
  }
  return fields;
}

// Store = false: the section is decoded (to consume its bytes) but its values are not stored
// (a field at kDecodeButSkipStore).
template <size_t Bytes, bool Store>
void writeValueToPoint(uint64_t value, uint8_t* dst) {
  if constexpr (Store) {
    std::memcpy(dst, &value, Bytes);
  }
}

template <size_t Bytes, bool Store>
void decodeV5AdaptiveIntValues(
    const V5AdaptiveIntField& field, AdaptiveIntMode mode, ConstBufferView& input, uint8_t* output_base,
    size_t point_step, size_t expected_points) {
  switch (mode) {
    case AdaptiveIntMode::DeltaVarint: {
      uint64_t prev = 0;
      size_t i = 0;
      // While a longest-possible varint is readable, skip the per-byte bounds checks.
      const uint8_t* ptr = input.data();
      const uint8_t* const end = input.data() + input.size();
      for (; i < expected_points && static_cast<size_t>(end - ptr) >= kMaxVarintBytes; ++i) {
        int64_t diff = 0;
        ptr += decodeVarintUnchecked(ptr, diff);
        prev += static_cast<uint64_t>(diff);
        writeValueToPoint<Bytes, Store>(prev, output_base + i * point_step + field.offset);
      }
      input.trim_front(static_cast<size_t>(ptr - input.data()));
      for (; i < expected_points; ++i) {
        int64_t diff = 0;
        const auto consumed = decodeVarint(input.data(), input.size(), diff);
        input.trim_front(consumed);
        prev += static_cast<uint64_t>(diff);
        writeValueToPoint<Bytes, Store>(prev, output_base + i * point_step + field.offset);
      }
    } break;

    case AdaptiveIntMode::Palette: {
      uint16_t palette_count = 0;
      decode(input, palette_count);
      if (palette_count == 0) {
        throw std::runtime_error("V5 adaptive int: empty palette");
      }
      // the values stay where they are in the input: palette_count of Bytes each
      if (input.size() < palette_count * Bytes) {
        throw std::runtime_error("V5 adaptive int: truncated palette");
      }
      const uint8_t* const pal = input.data();
      input.trim_front(palette_count * Bytes);
      const uint8_t bits = bitsForPaletteIndex(palette_count);
      const size_t index_bytes = (static_cast<size_t>(bits) * expected_points + 7u) / 8u;
      if (input.size() < index_bytes) {
        throw std::runtime_error("V5 adaptive int: truncated palette indexes");
      }
      // Index i is at bit i * bits of the index bytes. bits <= 16, so it never crosses a 64-bit window
      // read at its byte: no loop-carried state. The last indexes, whose window would run past the
      // index bytes, are read the same way from a zero-padded copy (fewer than 8 bytes).
      const uint64_t mask = (uint64_t{1} << bits) - 1u;
      uint8_t* out = output_base + field.offset;
      auto decode_indexes = [&](const uint8_t* index_bits, size_t first_bit, size_t from, size_t to) {
        for (size_t i = from; i < to; ++i) {
          const size_t bitpos = i * bits - first_bit;
          uint64_t word;
          std::memcpy(&word, index_bits + (bitpos >> 3), sizeof(word));
          const uint32_t idx = static_cast<uint32_t>((word >> (bitpos & 7)) & mask);
          if (idx >= palette_count) {
            throw std::runtime_error("V5 adaptive int: palette index out of range");
          }
          if constexpr (Store) {
            std::memcpy(out + i * point_step, pal + size_t{idx} * Bytes, Bytes);
          }
        }
      };
      // first index whose window is not inside the index bytes (index_bytes == 0 when bits == 0)
      const size_t in_place = index_bytes < 8 ? 0 : std::min(expected_points, ((index_bytes - 8) * 8 + 7) / bits + 1);
      decode_indexes(input.data(), 0, 0, in_place);
      if (in_place < expected_points) {
        const size_t first_byte = in_place * bits / 8;
        uint8_t padded[16] = {};
        std::memcpy(padded, input.data() + first_byte, index_bytes - first_byte);
        decode_indexes(padded, first_byte * 8, in_place, expected_points);
      }
      input.trim_front(index_bytes);
    } break;

    case AdaptiveIntMode::Rle: {
      uint32_t run_count = 0;
      decode(input, run_count);
      size_t out_index = 0;
      for (uint32_t r = 0; r < run_count; ++r) {
        if (input.size() < field.bytes_per_value) {
          throw std::runtime_error("V5 adaptive int: truncated RLE value");
        }
        const uint64_t value = readRawBits(input.data(), field.bytes_per_value);
        input.trim_front(field.bytes_per_value);
        const uint64_t run_len = readUVarint(input);
        if (run_len > expected_points - out_index) {  // out_index <= expected_points: no wrap-around
          throw std::runtime_error("V5 adaptive int: RLE run exceeds point count");
        }
        for (uint64_t k = 0; k < run_len; ++k) {
          writeValueToPoint<Bytes, Store>(value, output_base + out_index * point_step + field.offset);
          ++out_index;
        }
      }
      if (out_index != expected_points) {
        throw std::runtime_error("V5 adaptive int: RLE run count does not fill chunk");
      }
    } break;

    case AdaptiveIntMode::DeltaRle: {
      uint32_t run_count = 0;
      decode(input, run_count);
      uint64_t prev = 0;
      size_t out_index = 0;
      auto apply_run = [&](int64_t diff, uint64_t run_len) {
        if (run_len > expected_points - out_index) {  // out_index <= expected_points: no wrap-around
          throw std::runtime_error("V5 adaptive int: Delta-RLE run exceeds point count");
        }
        for (uint64_t k = 0; k < run_len; ++k) {
          prev += static_cast<uint64_t>(diff);
          writeValueToPoint<Bytes, Store>(prev, output_base + out_index * point_step + field.offset);
          ++out_index;
        }
      };
      uint32_t r = 0;
      {  // While the longest difference and run length are readable, skip the per-byte bounds checks.
        const uint8_t* ptr = input.data();
        const uint8_t* const end = input.data() + input.size();
        for (; r < run_count && static_cast<size_t>(end - ptr) >= 2 * kMaxVarintBytes; ++r) {
          int64_t diff = 0;
          ptr += decodeVarintUnchecked(ptr, diff);
          uint64_t run_len = *ptr;
          if (run_len < 0x80u) {
            ++ptr;
          } else {
            ConstBufferView rest(ptr, static_cast<size_t>(end - ptr));
            run_len = readUVarint(rest);
            ptr = rest.data();
          }
          apply_run(diff, run_len);
        }
        input.trim_front(static_cast<size_t>(ptr - input.data()));
      }
      for (; r < run_count; ++r) {
        int64_t diff = 0;
        const auto consumed = decodeVarint(input.data(), input.size(), diff);
        input.trim_front(consumed);
        apply_run(diff, readUVarint(input));
      }
      if (out_index != expected_points) {
        throw std::runtime_error("V5 adaptive int: Delta-RLE run count does not fill chunk");
      }
    } break;

    default:
      throw std::runtime_error("V5 adaptive int: unknown mode");
  }
}

void decodeV5AdaptiveIntSection(
    const V5AdaptiveIntField& field, ConstBufferView& input, uint8_t* output_base, size_t point_step,
    size_t expected_points) {
  if (input.empty()) {
    throw std::runtime_error("V5 adaptive int: missing mode byte");
  }
  const uint8_t mode_byte = input.data()[0];
  input.trim_front(1);
  if (mode_byte > static_cast<uint8_t>(AdaptiveIntMode::DeltaRle)) {
    throw std::runtime_error("V5 adaptive int: unknown mode byte " + std::to_string(static_cast<int>(mode_byte)));
  }
  const auto mode = static_cast<AdaptiveIntMode>(mode_byte);
  if (field.offset == kDecodeButSkipStore) {
    // the offset is not used: decodeV5AdaptiveIntValues<*, false> only consumes the bytes
    switch (field.bytes_per_value) {
      case 2:
        return decodeV5AdaptiveIntValues<2, false>(field, mode, input, output_base, point_step, expected_points);
      case 4:
        return decodeV5AdaptiveIntValues<4, false>(field, mode, input, output_base, point_step, expected_points);
      case 8:
        return decodeV5AdaptiveIntValues<8, false>(field, mode, input, output_base, point_step, expected_points);
      default:
        throw std::runtime_error("V5 adaptive int: unsupported value size");
    }
  }

  switch (field.bytes_per_value) {
    case 2:
      decodeV5AdaptiveIntValues<2, true>(field, mode, input, output_base, point_step, expected_points);
      break;
    case 4:
      decodeV5AdaptiveIntValues<4, true>(field, mode, input, output_base, point_step, expected_points);
      break;
    case 8:
      decodeV5AdaptiveIntValues<8, true>(field, mode, input, output_base, point_step, expected_points);
      break;
    default:
      throw std::runtime_error("V5 adaptive int: unsupported value size");
  }
}

}  // namespace

bool UsesV5Codec(const EncodingInfo& info) {
  if (info.version < 5 || info.encoding_opt != EncodingOptions::LOSSY) {
    return false;
  }

  const size_t start_index = LeadingLossyFloatFieldCount(info);
  return std::any_of(info.fields.begin() + start_index, info.fields.end(), [](const auto& field) {
    return isV5AdaptiveIntType(field.type);
  });
}

size_t V5StageBufferSize(const EncodingInfo& info, size_t points_per_chunk) {
  const size_t max_per_point = MaxSerializedPointSize(info);
  return points_per_chunk * (std::max<size_t>(info.point_step, max_per_point) + 64u) + info.fields.size() * 64u + 1024u;
}

void EncodeV5Stage1(
    const EncodingInfo& info, ConstBufferView cloud_data, size_t points_count, size_t points_per_chunk,
    const std::function<BufferView()>& get_stage_buffer,
    const std::function<void(size_t serialized_size, std::span<const size_t> section_starts)>& write_stage1_chunk) {
  V5EncoderPlan plan = buildV5Plan(info, points_per_chunk);
  std::vector<size_t> section_starts;
  section_starts.reserve(plan.adaptive.size());

  size_t points_left = points_count;
  size_t point_offset = 0;
  while (points_left > 0) {
    const size_t chunk_points = std::min(points_left, points_per_chunk);
    for (auto& regular : plan.regular) {
      regular->reset();
    }
    for (auto& adaptive : plan.adaptive) {
      prepareAdaptiveIntFieldForChunk(adaptive, chunk_points);
    }

    BufferView stage_buffer = get_stage_buffer();
    BufferView stage_view(stage_buffer.data(), stage_buffer.size());

    auto encode_point_range = [&](size_t first, size_t last) {
      for (size_t i = first; i < last; ++i) {
        const uint8_t* point = cloud_data.data() + (point_offset + i) * info.point_step;
        ConstBufferView point_view(point, info.point_step);
        for (auto& regular : plan.regular) {
          regular->encode(point_view, stage_view);
        }
        for (auto& adaptive : plan.adaptive) {
          const uint8_t* field_ptr = point + adaptive.offset;
          collectAdaptiveIntValue(adaptive, field_ptr);
        }
      }
    };

    const bool has_uncommitted_adaptive =
        std::any_of(plan.adaptive.begin(), plan.adaptive.end(), [](const auto& field) { return !field.committed; });

    if (has_uncommitted_adaptive && chunk_points > kAdaptiveModeProbePoints) {
      encode_point_range(0, kAdaptiveModeProbePoints);
      for (auto& adaptive : plan.adaptive) {
        commitAdaptiveIntMode(adaptive, info.compression_opt);
        beginCommittedAdaptiveIntSection(adaptive, chunk_points);
        appendProbeValuesToCommittedSection(adaptive);
      }
      encode_point_range(kAdaptiveModeProbePoints, chunk_points);
    } else {
      encode_point_range(0, chunk_points);
    }

    for (auto& regular : plan.regular) {
      regular->flush(stage_view);
    }
    section_starts.clear();
    for (auto& adaptive : plan.adaptive) {
      section_starts.push_back(stage_buffer.size() - stage_view.size());
      appendCommittedAdaptiveIntSection(adaptive, info.compression_opt, stage_view);
    }

    write_stage1_chunk(stage_buffer.size() - stage_view.size(), section_starts);

    point_offset += chunk_points;
    points_left -= chunk_points;
  }
}

void BuildV5Decoders(
    const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders, size_t& min_encoded_point_bytes) {
  decoders.clear();
  min_encoded_point_bytes = 0;

  const size_t start_index = AppendLeadingLossyFloatDecoder(info, decoders);
  for (size_t index = start_index; index < info.fields.size(); ++index) {
    if (isV5AdaptiveIntType(info.fields[index].type)) {
      continue;
    }
    decoders.push_back(CreateCompatibleDecoder(info, info.fields[index]));
  }

  for (const auto& decoder : decoders) {
    min_encoded_point_bytes += decoder->minInputBytes();
  }
}

void DecodeV5Stage1Chunk(
    const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders, ConstBufferView& encoded_view,
    BufferView& output_buffer, size_t expected_points) {
  if (expected_points == 0) {
    throw std::runtime_error("V5 chunks require an expected point count");
  }
  const size_t output_bytes = expected_points * info.point_step;
  if (output_buffer.size() < output_bytes) {
    throw std::runtime_error("Output buffer is too small to hold the decoded V5 data");
  }

  ResetDecoders(decoders);
  uint8_t* chunk_output = output_buffer.data();
  // Typically only the xyz(i) vector is left here, when every other field is an adaptive section.
  DecodePoints(decoders, encoded_view, chunk_output, info.point_step, expected_points);

  DecodeAdaptiveIntSections(info, encoded_view, chunk_output, info.point_step, expected_points);
  if (!encoded_view.empty()) {
    throw std::runtime_error("V5 chunk has trailing bytes after decode");
  }
  output_buffer.trim_front(output_bytes);
}

//==========================================================================================
// Adaptive integer sections for V6 chunks

bool IsAdaptiveIntType(FieldType type) {
  return isV5AdaptiveIntType(type);
}

struct AdaptiveIntSectionsEncoder::Impl {
  std::vector<V5AdaptiveIntField> fields;
  // Size of the section of each field in the chunk its mode was chosen on, in bytes per point.
  std::vector<double> probed_bytes_per_point;
  bool stale = false;
};

namespace {
// A section coded with a kept mode that is more than twice as large as in the chunk the mode was chosen on
// (plus a quarter of a byte per point, and a few bytes for small chunks): the data has changed.
bool isStaleSection(size_t bytes, size_t count, double probed_bytes_per_point) {
  return static_cast<double>(bytes) > (2.0 * probed_bytes_per_point + 0.25) * static_cast<double>(count) + 64.0;
}
}  // namespace

AdaptiveIntSectionsEncoder::AdaptiveIntSectionsEncoder(
    const EncodingInfo& info, std::span<const size_t> field_indexes, size_t points_per_chunk)
    : impl_(std::make_unique<Impl>()) {
  for (const size_t index : field_indexes) {
    const auto& field = info.fields[index];
    V5AdaptiveIntField a;
    a.field_index = index;
    a.name = field.name;
    a.type = field.type;
    a.offset = field.offset;
    a.bytes_per_value = static_cast<size_t>(SizeOf(field.type));
    a.values.reserve(points_per_chunk);
    a.raw_values.reserve(points_per_chunk);
    impl_->fields.push_back(std::move(a));
  }
}

AdaptiveIntSectionsEncoder::~AdaptiveIntSectionsEncoder() = default;

void AdaptiveIntSectionsEncoder::resetModes() {
  for (auto& field : impl_->fields) {
    field.committed = false;
  }
  impl_->stale = false;
}

bool AdaptiveIntSectionsEncoder::modesAreStale() const {
  return impl_->stale;
}

void AdaptiveIntSectionsEncoder::encodeChunk(
    const uint8_t* points, size_t point_step, size_t count, CompressionOption compression, BufferView& out,
    const std::function<void()>& before_section, std::span<const uint8_t> skip_fields) {
  auto& adaptive = impl_->fields;
  const auto skipped = [skip_fields](const V5AdaptiveIntField& field) {
    return !skip_fields.empty() && skip_fields[field.field_index] != 0;
  };
  for (auto& field : adaptive) {
    prepareAdaptiveIntFieldForChunk(field, count);
  }
  // Field by field in blocks: each field writes a section of its own, so the order of the values within a
  // field, and the bytes, are those of the point-by-point loop.
  auto collect_range = [&](size_t first, size_t last) {
    for (size_t block = first; block < last; block += kCommittedBlockPoints) {
      const size_t block_end = std::min(last, block + kCommittedBlockPoints);
      for (auto& field : adaptive) {
        if (skipped(field)) {
          continue;
        }
        if (field.committed) {
          appendCommittedRange(field, points, point_step, block, block_end);
          continue;
        }
        for (size_t i = block; i < block_end; ++i) {
          collectAdaptiveIntValue(field, points + i * point_step + field.offset);
        }
      }
    }
  };
  // same mode selection as V5: probe the first kAdaptiveModeProbePoints of the first chunk
  // (a field skipped until now may choose its mode later than the others)
  std::vector<bool> uncommitted(adaptive.size());
  for (size_t index = 0; index < adaptive.size(); ++index) {
    uncommitted[index] = !adaptive[index].committed && !skipped(adaptive[index]);
  }
  const bool has_uncommitted = std::find(uncommitted.begin(), uncommitted.end(), true) != uncommitted.end();
  if (has_uncommitted && count > kAdaptiveModeProbePoints) {
    collect_range(0, kAdaptiveModeProbePoints);
    for (size_t index = 0; index < adaptive.size(); ++index) {
      if (!uncommitted[index]) {
        continue;
      }
      auto& field = adaptive[index];
      commitAdaptiveIntMode(field, compression);
      beginCommittedAdaptiveIntSection(field, count);
      appendProbeValuesToCommittedSection(field);
    }
    collect_range(kAdaptiveModeProbePoints, count);
  } else {
    collect_range(0, count);
  }
  impl_->probed_bytes_per_point.resize(adaptive.size());
  for (size_t index = 0; index < adaptive.size(); ++index) {
    if (skipped(adaptive[index])) {
      continue;
    }
    before_section();
    const size_t before = out.size();
    appendCommittedAdaptiveIntSection(adaptive[index], compression, out);
    const size_t bytes = before - out.size();
    if (uncommitted[index]) {  // the mode was chosen on this chunk
      impl_->probed_bytes_per_point[index] =
          static_cast<double>(bytes) / static_cast<double>(std::max<size_t>(count, 1));
    } else if (isStaleSection(bytes, count, impl_->probed_bytes_per_point[index])) {
      impl_->stale = true;
    }
  }
}

#if defined(CLOUDINI_SSE41)
namespace {

bool isStored(const V5AdaptiveIntField& field) {
  return field.offset != kDecodeButSkipStore;
}

// Delta-varint sections of values of at most 4 bytes, unpacked into columns and stored together, so that the
// points of a chunk (1.5 MB for an Ouster) are swept once and not once per field.
class DeferredDeltaVarints {
 public:
  DeferredDeltaVarints(uint8_t* points, size_t point_step, size_t count)
      : points_(points), point_step_(point_step), count_(count) {}

  // Unpacks the section at the start of `input`. False, with `input` untouched, when it must be decoded value by
  // value: another mode, 8-byte or skipped values, a varint longer than 4 bytes, or a malformed stream.
  bool add(const V5AdaptiveIntField& field, ConstBufferView& input) {
    if (field.bytes_per_value > 4 || !isStored(field) || input.empty() ||
        input.data()[0] != static_cast<uint8_t>(AdaptiveIntMode::DeltaVarint)) {
      return false;
    }
    if (used_ == columns_.size()) {
      store();
    }
    int32_t* const diffs = threadVarintColumn(columns_.size() * (count_ + 4)) + used_ * (count_ + 4);
    const uint8_t* stream_end = nullptr;
    if (!readVarintColumn(ConstBufferView(input.data() + 1, input.size() - 1), count_, diffs, stream_end)) {
      return false;
    }
    columns_[used_++] = {diffs, field.offset, field.bytes_per_value, _mm_setzero_si128()};
    input.trim_front(static_cast<size_t>(stream_end - input.data()));
    return true;
  }

  // Writes the values of the sections added so far.
  void store() {
    const size_t block = used_ == 1 ? count_ : 64;  // the points of a block fit the L1 cache with room to spare
    for (size_t first = 0; first < count_ && used_ > 0; first += block) {
      const size_t last = std::min(count_, first + block);
      for (size_t k = 0; k < used_; ++k) {
        columns_[k].bytes_per_value == 2 ? storeBlock<2>(columns_[k], first, last)
                                         : storeBlock<4>(columns_[k], first, last);
      }
    }
    used_ = 0;
  }

 private:
  struct Column {
    const int32_t* diffs = nullptr;
    size_t offset = 0;
    size_t bytes_per_value = 0;
    __m128i carry = _mm_setzero_si128();
  };

  // Running sums that wrap around like the 64-bit ones, whose low bytes they are.
  template <size_t Bytes>
  void storeBlock(Column& column, size_t first, size_t last) {
    // locals: the stores through uint8_t* could alias the members
    const size_t step = point_step_;
    const int32_t* const diffs = column.diffs;
    uint8_t* out = points_ + column.offset + first * step;
    __m128i carry = column.carry;
    size_t i = first;
    for (; i + 4 <= last; i += 4, out += 4 * step) {
      storeLanes<Bytes>(out, step, prefixSum4(_mm_loadu_si128(reinterpret_cast<const __m128i*>(diffs + i)), carry), 4);
    }
    if (i < last) {
      const __m128i sums = prefixSum4(_mm_loadu_si128(reinterpret_cast<const __m128i*>(diffs + i)), carry);
      storeLanes<Bytes>(out, step, sums, last - i);
    }
    column.carry = carry;
  }

  uint8_t* points_;
  size_t point_step_;
  size_t count_;
  std::array<Column, 8> columns_;
  size_t used_ = 0;
};

// The stored integer fields are inside the points and do not overlap: the order in which they are stored is free.
bool haveSeparateBytes(const std::vector<V5AdaptiveIntField>& fields, size_t point_step) {
  auto end = [](const V5AdaptiveIntField& f) { return uint64_t{f.offset} + f.bytes_per_value; };
  for (size_t a = 0; a < fields.size(); ++a) {
    if (!isStored(fields[a])) {
      continue;
    }
    if (end(fields[a]) > point_step) {
      return false;
    }
    for (size_t b = 0; b < a; ++b) {
      if (isStored(fields[b]) && fields[a].offset < end(fields[b]) && fields[b].offset < end(fields[a])) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace
#endif

void DecodeAdaptiveIntSections(
    const EncodingInfo& info, ConstBufferView& input, uint8_t* points, size_t point_step, size_t count,
    std::span<const uint8_t> skip_fields) {
  const std::vector<V5AdaptiveIntField> fields = getV5AdaptiveFields(info);
#if defined(CLOUDINI_SSE41)
  constexpr size_t kMaxFields = 64;  // the test for overlaps is quadratic
  // otherwise every section is stored before the next one is decoded: a later field overwrites an earlier one
  const bool separate = fields.size() <= kMaxFields && haveSeparateBytes(fields, point_step);
  DeferredDeltaVarints deferred(points, point_step, count);
#endif
  for (const auto& field : fields) {
    if (!skip_fields.empty() && skip_fields[field.field_index] != 0) {
      continue;
    }
#if defined(CLOUDINI_SSE41)
    if (g_block_decoders && deferred.add(field, input)) {
      if (!separate) {
        deferred.store();
      }
      continue;
    }
#endif
    decodeV5AdaptiveIntSection(field, input, points, point_step, count);
  }
#if defined(CLOUDINI_SSE41)
  deferred.store();
#endif
}

}  // namespace Cloudini::detail
