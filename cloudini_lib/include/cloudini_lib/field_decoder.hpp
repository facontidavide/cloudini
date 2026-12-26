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

#include <algorithm>
#include <array>
#include <stdexcept>

#include "cloudini_lib/encoding_utils.hpp"
#include "cloudini_lib/intrinsics.hpp"

namespace Cloudini {

class FieldDecoder {
 public:
  FieldDecoder() = default;

  virtual ~FieldDecoder() = default;

  /**
   * @brief Decode the field data from the input buffer to the output buffer.
   * The input buffer will be advanced, while the dest_point_view must be advanced by the user.BufferView
   *
   * @param input The input buffer containing the pointer to the current point. Advanced automatically.
   * @param dest_point_view The output buffer to write the decoded data. Must point at the point.
   */
  virtual void decode(ConstBufferView& input, BufferView dest_point_view) = 0;

  /**
   * @brief Decode `count` consecutive points, when this is the only per-point decoder of the chunk.
   * Same result as calling decode() once per point; derived classes may override it with a faster loop.
   *
   * @param input The encoded data. Advanced past the decoded points.
   * @param output The first point to write. Must have room for `count * point_step` bytes.
   */
  virtual void decodePoints(ConstBufferView& input, uint8_t* output, size_t point_step, size_t count) {
    for (size_t i = 0; i < count; ++i) {
      if (input.size() < min_input_bytes_) {
        throw std::runtime_error("Truncated encoded data: not enough bytes for a complete point");
      }
      decode(input, BufferView(output + i * point_step, point_step));
    }
  }

  virtual void reset() = 0;

  /// Largest number of input bytes one decode() can consume, or 0 when unbounded (no fast path).
  virtual size_t maxInputBytes() const {
    return 0;
  }

  /**
   * @brief Same result as decode(), for a caller that guarantees at least maxInputBytes() readable bytes
   * at `ptr` (so no per-byte bounds checks). Advances `ptr`. Only valid when maxInputBytes() != 0.
   */
  virtual void decodeUnchecked(const uint8_t*& /*ptr*/, uint8_t* /*point*/) {
    throw std::logic_error("FieldDecoder::decodeUnchecked: override it together with maxInputBytes()");
  }

  /// Minimum number of input bytes this decoder needs per call.
  /// Used by PointcloudDecoder for a single per-point bounds check.
  size_t minInputBytes() const {
    return min_input_bytes_;
  }

 protected:
  size_t min_input_bytes_ = 0;
};

//------------------------------------------------------------------------------------------
// Specialization for copying the field data
class FieldDecoderCopy : public FieldDecoder {
 public:
  FieldDecoderCopy(size_t field_offset, FieldType field_type) : offset_(field_offset), field_size_(SizeOf(field_type)) {
    min_input_bytes_ = field_size_;
  }

  void decode(ConstBufferView& input, BufferView dest_point_view) override {
    // The per-point check only guarantees the sum of the minimum sizes: the fields decoded before this
    // one may have used more, so check before reading.
    if (input.size() < field_size_) {
      throw std::runtime_error("FieldDecoderCopy::decode: truncated input");
    }
    const uint8_t* ptr = input.data();
    FieldDecoderCopy::decodeUnchecked(ptr, dest_point_view.data());
    input.trim_front(field_size_);
  }

  // Same result as decode() once per point, as one copy when the values are contiguous (a single-field
  // cloud), or a strided one with a compile-time size otherwise.
  void decodePoints(ConstBufferView& input, uint8_t* output, size_t point_step, size_t count) override {
    if (input.size() / field_size_ < count) {
      throw std::runtime_error("Truncated encoded data: not enough bytes for a complete point");
    }
    if (offset_ != kDecodeButSkipStore) {
      const uint8_t* src = input.data();
      uint8_t* dst = output + offset_;
      if (point_step == field_size_) {
        memcpy(dst, src, count * field_size_);
      } else {
        switch (field_size_) {
          case 1:
            copyStrided<1>(src, dst, point_step, count);
            break;
          case 2:
            copyStrided<2>(src, dst, point_step, count);
            break;
          case 4:
            copyStrided<4>(src, dst, point_step, count);
            break;
          case 8:
            copyStrided<8>(src, dst, point_step, count);
            break;
          default:
            for (size_t i = 0; i < count; ++i) {
              memcpy(dst + i * point_step, src + i * field_size_, field_size_);
            }
        }
      }
    }
    input.trim_front(count * field_size_);
  }

  void reset() override {}

  size_t maxInputBytes() const override {
    return field_size_;
  }

  void decodeUnchecked(const uint8_t*& ptr, uint8_t* point) override {
    if (offset_ != kDecodeButSkipStore) {
      memcpy(point + offset_, ptr, field_size_);
    }
    ptr += field_size_;
  }

 private:
  template <size_t N>
  static void copyStrided(const uint8_t* src, uint8_t* dst, size_t point_step, size_t count) {
    for (size_t i = 0; i < count; ++i) {
      memcpy(dst + i * point_step, src + i * N, N);
    }
  }

  size_t offset_ = 0;
  size_t field_size_ = 0;
};

//------------------------------------------------------------------------------------------
// Specialization for all the integer types
template <typename IntType>
class FieldDecoderInt : public FieldDecoder {
 public:
  FieldDecoderInt(size_t field_offset) : offset_(field_offset) {
    static_assert(std::is_integral<IntType>::value, "FieldDecoderInt requires an integral type");
    min_input_bytes_ = 1;  // smallest varint is 1 byte
  }

  void decode(ConstBufferView& input, BufferView dest_point_view) override {
    int64_t diff = 0;
    auto count = decodeVarint(input.data(), input.size(), diff);

    // wrap-around addition: a corrupted delta must not overflow a signed integer
    const int64_t value = static_cast<int64_t>(static_cast<uint64_t>(prev_value_) + static_cast<uint64_t>(diff));
    prev_value_ = value;
    if (offset_ != kDecodeButSkipStore) {
      memcpy(dest_point_view.data() + offset_, &value, sizeof(IntType));
    }
    input.trim_front(count);
  }

  void reset() override {
    prev_value_ = 0;
  }

  size_t maxInputBytes() const override {
    return kMaxVarintBytes;
  }

  void decodeUnchecked(const uint8_t*& ptr, uint8_t* point) override {
    int64_t diff = 0;
    ptr += decodeVarintUnchecked(ptr, diff);
    const int64_t value = static_cast<int64_t>(static_cast<uint64_t>(prev_value_) + static_cast<uint64_t>(diff));
    prev_value_ = value;
    if (offset_ != kDecodeButSkipStore) {
      memcpy(point + offset_, &value, sizeof(IntType));
    }
  }

 private:
  int64_t prev_value_ = 0;
  size_t offset_;
};

//------------------------------------------------------------------------------------------
// Specialization for floating point types and lossy compression
template <typename FloatType>
class FieldDecoderFloat_Lossy : public FieldDecoder {
 public:
  FieldDecoderFloat_Lossy(size_t field_offset, FloatType resolution) : offset_(field_offset), multiplier_(resolution) {
    if (resolution <= 0.0) {
      throw std::runtime_error("FieldDecoder(Float/Lossy) requires a resolution with value > 0.0");
    }
    min_input_bytes_ = 1;  // NaN marker or smallest varint
  }

  void decode(ConstBufferView& input, BufferView dest_point_view) override;

  // Same result as decode() once per point, without per-byte bounds checks while a longest varint fits.
  void decodePoints(ConstBufferView& input, uint8_t* output, size_t point_step, size_t count) override {
    const uint8_t* ptr = input.data();
    const uint8_t* const end = input.data() + input.size();
    size_t i = 0;
    for (; i < count && static_cast<size_t>(end - ptr) >= kMaxVarintBytes; ++i) {
      FieldDecoderFloat_Lossy::decodeUnchecked(ptr, output + i * point_step);
    }
    input.trim_front(static_cast<size_t>(ptr - input.data()));
    FieldDecoder::decodePoints(input, output + i * point_step, point_step, count - i);
  }

  void reset() override {
    prev_value_ = 0;
  }

  size_t maxInputBytes() const override {
    return kMaxVarintBytes;
  }

  void decodeUnchecked(const uint8_t*& ptr, uint8_t* point) override {
    FloatType value;
    if (*ptr == 0) {
      ++ptr;
      prev_value_ = 0;
      value = std::numeric_limits<FloatType>::quiet_NaN();
    } else {
      int64_t diff = 0;
      ptr += decodeVarintUnchecked(ptr, diff);
      prev_value_ = static_cast<int64_t>(static_cast<uint64_t>(prev_value_) + static_cast<uint64_t>(diff));
      value = static_cast<FloatType>(prev_value_) * multiplier_;
    }
    if (offset_ != kDecodeButSkipStore) {
      memcpy(point + offset_, &value, sizeof(FloatType));
    }
  }

 private:
  size_t offset_ = 0;
  FloatType multiplier_ = 0.0;
  int64_t prev_value_ = 0;
};

//------------------------------------------------------------------------------------------
// Specialization for floating point types and lossless compression
template <typename FloatType>
class FieldDecoderFloat_XOR : public FieldDecoder {
 public:
  FieldDecoderFloat_XOR(size_t field_offset) : offset_(field_offset) {
    static_assert(std::is_floating_point<FloatType>::value, "FieldDecoderFloat_XOR requires a floating point type");
    min_input_bytes_ = sizeof(IntType);
  }

  void decode(ConstBufferView& input, BufferView dest_point_view) override;

  void reset() override {
    prev_bits_ = 0;
  }

  size_t maxInputBytes() const override {
    return sizeof(IntType);
  }

  void decodeUnchecked(const uint8_t*& ptr, uint8_t* point) override {
    IntType residual = 0;
    memcpy(&residual, ptr, sizeof(IntType));
    ptr += sizeof(IntType);
    const IntType current_bits = residual ^ prev_bits_;
    prev_bits_ = current_bits;
    if (offset_ != kDecodeButSkipStore) {
      memcpy(point + offset_, &current_bits, sizeof(FloatType));
    }
  }

 private:
  using IntType = std::conditional_t<std::is_same<FloatType, float>::value, uint32_t, uint64_t>;
  size_t offset_;
  IntType prev_bits_ = 0;
};

//------------------------------------------------------------------------------------------
// Gorilla/Chimp-style bit-packed XOR decoder. Mirrors FieldEncoderFloat_Gorilla: the record of each value
// has its earliest bits lowest and is padded to whole bytes.
template <typename FloatType>
class FieldDecoderFloat_Gorilla : public FieldDecoder {
 public:
  FieldDecoderFloat_Gorilla(size_t field_offset) : offset_(field_offset) {
    static_assert(std::is_floating_point<FloatType>::value, "FieldDecoderFloat_Gorilla requires a floating point type");
    min_input_bytes_ = 0;  // decode() throws on truncation
  }

  void decode(ConstBufferView& input, BufferView dest_point_view) override {
    if (input.empty()) {
      throw std::runtime_error("FieldDecoderFloat_Gorilla: truncated input");
    }
    // from a zero-padded copy: a record that ends beyond the input is truncated
    uint8_t padded[kReadBytes] = {};
    memcpy(padded, input.data(), std::min(input.size(), kReadBytes));
    IntType value_bits;
    const size_t bytes = decodeRecord(padded, value_bits);
    if (bytes > input.size()) {
      throw std::runtime_error("FieldDecoderFloat_Gorilla: truncated input");
    }
    store(dest_point_view.data(), value_bits);
    input.trim_front(bytes);
  }

  void decodePoints(ConstBufferView& input, uint8_t* output, size_t point_step, size_t count) override {
    const uint8_t* ptr = input.data();
    const uint8_t* const end = input.data() + input.size();
    size_t i = 0;
    for (; i < count && static_cast<size_t>(end - ptr) >= kReadBytes; ++i) {
      FieldDecoderFloat_Gorilla::decodeUnchecked(ptr, output + i * point_step);
    }
    input.trim_front(static_cast<size_t>(ptr - input.data()));
    FieldDecoder::decodePoints(input, output + i * point_step, point_step, count - i);  // the last few points
  }

  // The bytes that decodeUnchecked() reads, more than the longest record (10).
  size_t maxInputBytes() const override {
    return kReadBytes;
  }

  void decodeUnchecked(const uint8_t*& ptr, uint8_t* point) override {
    IntType value_bits;
    ptr += decodeRecord(ptr, value_bits);
    store(point, value_bits);
  }

  void reset() override {
    prev_bits_ = 0;
    prev_leading_ = kLeadingSentinel;
    prev_trailing_ = 0;
    first_ = true;
  }

 private:
  using IntType = std::conditional_t<std::is_same<FloatType, float>::value, uint32_t, uint64_t>;
  static constexpr size_t kTypeBits = sizeof(IntType) * 8;
  static constexpr uint8_t kLeadingSentinel = 255;
  static constexpr size_t kReadBytes = 16;

  // Decodes the record at `ptr` (kReadBytes readable bytes) and returns its size in bytes.
  inline size_t decodeRecord(const uint8_t* ptr, IntType& value_bits);

  inline void store(uint8_t* point, IntType value_bits) const {
    if (offset_ != kDecodeButSkipStore) {
      memcpy(point + offset_, &value_bits, sizeof(FloatType));
    }
  }

  size_t offset_;
  IntType prev_bits_ = 0;
  uint8_t prev_leading_ = kLeadingSentinel;
  uint8_t prev_trailing_ = 0;
  // Unused. They keep the object layout of 1.5.1: programs instantiate this template too, and share its symbols
  // with the library.
  [[maybe_unused]] uint64_t reserved_bit_buf_ = 0;
  [[maybe_unused]] uint8_t reserved_bit_count_ = 0;
  bool first_ = true;
};

template <typename FloatType>
inline size_t FieldDecoderFloat_Gorilla<FloatType>::decodeRecord(const uint8_t* ptr, IntType& value_bits) {
  if (first_) {  // raw
    first_ = false;
    memcpy(&prev_bits_, ptr, sizeof(IntType));
    value_bits = prev_bits_;
    return sizeof(IntType);
  }
  uint64_t low;
  memcpy(&low, ptr, sizeof(low));
  if ((low & 1u) == 0) {  // same value as previous
    value_bits = prev_bits_;
    return 1;
  }
  unsigned header_bits = 2;
  if ((low & 2u) == 0) {
    // Reuse previous window. The encoder writes a new window first.
    if (prev_leading_ == kLeadingSentinel) {
      throw std::runtime_error("FieldDecoderFloat_Gorilla: window reused before it is set");
    }
  } else {
    // New window: leading(5), meaningful-1(6).
    header_bits = 13;
    const auto leading = static_cast<unsigned>((low >> 2) & 31u);
    const auto window = static_cast<unsigned>((low >> 7) & 63u) + 1;
    if (leading + window > kTypeBits) {
      throw std::runtime_error("FieldDecoderFloat_Gorilla: window larger than the value");
    }
    prev_leading_ = static_cast<uint8_t>(leading);
    prev_trailing_ = static_cast<uint8_t>(kTypeBits - leading - window);
  }
  const unsigned meaningful = static_cast<unsigned>(kTypeBits) - prev_leading_ - prev_trailing_;  // 1 to 64
  uint64_t high;
  memcpy(&high, ptr + sizeof(low), sizeof(high));
  const uint64_t bits = ((low >> header_bits) | (high << (64 - header_bits))) & (~uint64_t{0} >> (64 - meaningful));
  prev_bits_ ^= static_cast<IntType>(bits << prev_trailing_);
  value_bits = prev_bits_;
  return (header_bits + meaningful + 7) / 8;
}

//------------------------------------------------------------------------------------------
// Specialization for multiple consecutive floats
class FieldDecoderFloatN_Lossy : public FieldDecoder {
 public:
  struct FieldData {
    size_t offset = 0;
    float resolution = 0.001f;
    FieldData() = default;
    FieldData(size_t o, float r) : offset(o), resolution(r) {}
  };

  FieldDecoderFloatN_Lossy(const std::vector<FieldData>& field_data);

  void decode(ConstBufferView& input, BufferView dest_point_view) override;

  void decodePoints(ConstBufferView& input, uint8_t* output, size_t point_step, size_t count) override;

  void reset() override {
    prev_vect_ = Vector4i(0, 0, 0, 0);
  }

  size_t maxInputBytes() const override {
    return fields_count_ * kMaxVarintBytes;
  }

  void decodeUnchecked(const uint8_t*& ptr, uint8_t* point) override;

 private:
  template <size_t N>
  void decodePointsImpl(ConstBufferView& input, uint8_t* output, size_t point_step, size_t count);

  std::array<size_t, 4> offset_ = {0, 0, 0, 0};
  size_t fields_count_ = 0;

  Vector4i prev_vect_ = Vector4i(0, 0, 0, 0);
  Vector4f multiplier_ = Vector4f(0, 0, 0, 0);
};

//------------------------------------------------------------------------------------------
template <typename FloatType>
inline void FieldDecoderFloat_Lossy<FloatType>::decode(ConstBufferView& input, BufferView dest_point_view) {
  // checked here: the per-point check only guarantees the sum of the minimum sizes
  if (input.empty()) {
    throw std::runtime_error("FieldDecoderFloat_Lossy::decode: truncated input");
  }
  if (input.data()[0] == 0) {
    constexpr auto nan_value = std::numeric_limits<FloatType>::quiet_NaN();
    if (offset_ != kDecodeButSkipStore) {
      memcpy(dest_point_view.data() + offset_, &nan_value, sizeof(FloatType));
    }
    input.trim_front(1);
    reset();
    return;
  }

  int64_t diff = 0;
  const auto count = decodeVarint(input.data(), input.size(), diff);
  // wrap-around addition: a corrupted delta must not overflow a signed integer
  const int64_t value = static_cast<int64_t>(static_cast<uint64_t>(prev_value_) + static_cast<uint64_t>(diff));
  const FloatType value_real = static_cast<FloatType>(value) * multiplier_;
  prev_value_ = value;

  if (offset_ != kDecodeButSkipStore) {
    memcpy(dest_point_view.data() + offset_, &value_real, sizeof(value_real));
  }
  input.trim_front(count);
}

template <typename FloatType>
inline void FieldDecoderFloat_XOR<FloatType>::decode(ConstBufferView& input, BufferView dest_point_view) {
  // checked here: the per-point check only guarantees the sum of the minimum sizes
  if (input.size() < sizeof(IntType)) {
    throw std::runtime_error("FieldDecoderFloat_XOR::decode: truncated input");
  }
  const uint8_t* ptr = input.data();
  FieldDecoderFloat_XOR<FloatType>::decodeUnchecked(ptr, dest_point_view.data());
  input.trim_front(sizeof(IntType));
}
}  // namespace Cloudini
