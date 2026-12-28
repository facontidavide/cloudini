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

#include <array>
#include <cmath>
#include <stdexcept>

#include "cloudini_lib/encoding_utils.hpp"
#include "cloudini_lib/intrinsics.hpp"

namespace Cloudini {

class FieldEncoder {
 public:
  FieldEncoder() = default;

  virtual ~FieldEncoder() = default;

  /**
   * @brief Encode the field data from the input buffer to the output buffer.
   *
   * @param point_view The input buffer containing the pointer to the current point.
   * @param output The output buffer to write the encoded data. It will be advanced.
   * @return The number of bytes written to the output buffer.
   */
  virtual size_t encode(const ConstBufferView& point_view, BufferView& output) = 0;

  /**
   * @brief Same as calling encode() for `count` consecutive points, which encoders can do faster.
   *
   * @param points Pointer to the first point.
   * @param point_step Bytes from one point to the next.
   * @return The number of bytes written to the output buffer.
   */
  virtual size_t encodePoints(const uint8_t* points, size_t point_step, size_t count, BufferView& output) {
    size_t written = 0;
    for (size_t i = 0; i < count; ++i) {
      written += encode(ConstBufferView(points + i * point_step, point_step), output);
    }
    return written;
  }

  virtual void reset() = 0;

  // Flush any remaining buffered data. Default implementation does nothing.
  virtual size_t flush(BufferView& /*output*/) {
    return 0;
  }
};

//------------------------------------------------------------------------------------------
class FieldEncoderCopy : public FieldEncoder {
 public:
  FieldEncoderCopy(size_t field_offset, FieldType field_type)
      : offset_(field_offset), field_size_(SizeOf(field_type)) {}

  size_t encode(const ConstBufferView& point_view, BufferView& output) override {
    memcpy(output.data(), point_view.data() + offset_, field_size_);
    output.trim_front(field_size_);
    return field_size_;
  }

  // One copy when the values are contiguous (a single-field cloud), a strided one with a compile-time
  // size otherwise.
  size_t encodePoints(const uint8_t* points, size_t point_step, size_t count, BufferView& output) override {
    const uint8_t* src = points + offset_;
    uint8_t* dst = output.data();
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
            memcpy(dst + i * field_size_, src + i * point_step, field_size_);
          }
      }
    }
    output.trim_front(count * field_size_);
    return count * field_size_;
  }

  void reset() override {}

 private:
  template <size_t N>
  static void copyStrided(const uint8_t* src, uint8_t* dst, size_t point_step, size_t count) {
    for (size_t i = 0; i < count; ++i) {
      memcpy(dst + i * N, src + i * point_step, N);
    }
  }

  size_t offset_;
  size_t field_size_;
};

//------------------------------------------------------------------------------------------
// Specialization for all the integer types
template <typename IntType>
class FieldEncoderInt : public FieldEncoder {
 public:
  FieldEncoderInt(size_t field_offset) : offset_(field_offset) {
    static_assert(std::is_integral<IntType>::value, "FieldEncoderInt requires an integral type");
  }

  size_t encode(const ConstBufferView& point_view, BufferView& output) override {
    int64_t value = ToInt64<IntType>(point_view.data() + offset_);
    int64_t diff = wrappingDiff(value, prev_value_);
    prev_value_ = value;
    int64_t var_size = encodeVarint64(diff, output.data());
    output.trim_front(var_size);
    return var_size;
  }

  void reset() override {
    prev_value_ = 0;
  }

 private:
  int64_t prev_value_ = 0;
  size_t offset_ = 0;
};

//------------------------------------------------------------------------------------------
// Specialization for floating point types and lossy compression
template <typename FloatType>
class FieldEncoderFloat_Lossy : public FieldEncoder {
 public:
  FieldEncoderFloat_Lossy(size_t field_offset, FloatType resolution)
      : offset_(field_offset), multiplier_(1.0 / resolution) {
    if (!std::isfinite(resolution) || resolution <= 0.0) {
      throw std::runtime_error("FieldEncoder(Float/Lossy) requires a resolution with value > 0.0");
    }
  }

  size_t encode(const ConstBufferView& point_view, BufferView& output) override;

  // Same as encode() once per point, without a virtual call per point.
  size_t encodePoints(const uint8_t* points, size_t point_step, size_t count, BufferView& output) override {
    size_t written = 0;
    for (size_t i = 0; i < count; ++i) {
      written += FieldEncoderFloat_Lossy::encode(ConstBufferView(points + i * point_step, point_step), output);
    }
    return written;
  }

  void reset() override {
    prev_value_ = 0.0;
  }

 private:
  int64_t prev_value_ = 0.0;
  size_t offset_;
  FloatType multiplier_;
};

//------------------------------------------------------------------------------------------
// Specialization for floating point types and lossless compression
template <typename FloatType>
class FieldEncoderFloat_XOR : public FieldEncoder {
 public:
  FieldEncoderFloat_XOR(size_t field_offset) : offset_(field_offset) {
    static_assert(std::is_floating_point<FloatType>::value, "FieldEncoderFloat_XOR requires a floating point type");
  }

  size_t encode(const ConstBufferView& point_view, BufferView& output) override;

  void reset() override {
    prev_bits_ = 0;
  }

 private:
  using IntType = std::conditional_t<std::is_same<FloatType, float>::value, uint32_t, uint64_t>;
  size_t offset_;
  IntType prev_bits_ = 0;
};

//------------------------------------------------------------------------------------------
// Gorilla/Chimp-style bit-packed XOR for lossless float compression.
// Encoding (per value after the first):
//   - If XOR(curr, prev) == 0: emit 1 bit '0'.
//   - Else emit '1'; if the non-zero window (leading_zeros, trailing_zeros) fits
//     INSIDE the previously-emitted window (curr_leading >= prev_leading AND
//     curr_trailing >= prev_trailing), emit '0' + meaningful bits (prev window size).
//     Otherwise emit '1' + leading_zeros(5b) + meaningful_bit_count-1 (6b) + meaningful bits.
// The first value is emitted raw (32 or 64 bits).
//
// IMPORTANT: to make the encoder composable with other byte-oriented encoders in the same
// per-point loop (each field encoder writes to a shared output buffer), the bits of each value are
// padded to whole bytes. This costs up to 7 padding bits per call.
template <typename FloatType>
class FieldEncoderFloat_Gorilla : public FieldEncoder {
 public:
  FieldEncoderFloat_Gorilla(size_t field_offset) : offset_(field_offset) {
    static_assert(std::is_floating_point<FloatType>::value, "FieldEncoderFloat_Gorilla requires a floating point type");
  }

  size_t encode(const ConstBufferView& point_view, BufferView& output) override;

  size_t encodePoints(const uint8_t* points, size_t point_step, size_t count, BufferView& output) override;

  // Nothing to flush: encode() writes whole bytes.
  size_t flush(BufferView& /*output*/) override {
    return 0;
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
  static constexpr uint8_t kLeadingSentinel = 255;  // impossible-leading marker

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

// instantiated in field_encoder.cpp
extern template class FieldEncoderFloat_Gorilla<float>;
extern template class FieldEncoderFloat_Gorilla<double>;

//------------------------------------------------------------------------------------------
// Specialization for points XYZ and XYZI
class FieldEncoderFloatN_Lossy : public FieldEncoder {
 public:
  struct FieldData {
    size_t offset = 0;
    float resolution = 0.001f;
    FieldData() = default;
    FieldData(size_t o, float r) : offset(o), resolution(r) {}
  };

  FieldEncoderFloatN_Lossy(const std::vector<FieldData>& field_data);

  size_t encode(const ConstBufferView& point_view, BufferView& output) override;

  void reset() override {
    prev_vect_ = Vector4i(0, 0, 0, 0);
  }

 private:
  std::array<size_t, 4> offset_ = {0, 0, 0, 0};
  size_t fields_count_ = 0;

  Vector4i prev_vect_ = Vector4i(0, 0, 0, 0);
  Vector4f multiplier_ = Vector4f(0, 0, 0, 0);
};

//------------------------------------------------------------------------------------------
// The int64 of a rounded value; INT64_MIN when it is infinite or too large, so that every target writes the same
// bytes. The conversion instruction of x86-64 gives that by itself, others do not (ARM saturates).
template <typename FloatType>
inline int64_t stepsToInt64(FloatType steps) {
#if defined(__x86_64__) || defined(_M_X64)
  return static_cast<int64_t>(steps);
#else
  return std::fabs(steps) < FloatType(0x1p63) ? static_cast<int64_t>(steps) : INT64_MIN;
#endif
}

template <typename FloatType>
inline size_t FieldEncoderFloat_Lossy<FloatType>::encode(const ConstBufferView& point_view, BufferView& output) {
  FloatType value_real;
  memcpy(&value_real, point_view.data() + offset_, sizeof(FloatType));  // may not be aligned
  if (std::isnan(value_real)) {
    output.data()[0] = 0;  // value 0 is reserved for NaN
    prev_value_ = 0;
    output.trim_front(1);
    return 1;
  }
  const int64_t value = stepsToInt64(std::round(value_real * multiplier_));
  const int64_t delta = wrappingDiff(value, prev_value_);
  prev_value_ = value;
  auto count = encodeVarint64(delta, output.data());
  output.trim_front(count);
  return count;
}

template <typename IntType>
inline size_t FieldEncoderFloat_XOR<IntType>::encode(const ConstBufferView& point_view, BufferView& output) {
  IntType current_val_uint;
  memcpy(&current_val_uint, point_view.data() + offset_, sizeof(IntType));

  const IntType residual = current_val_uint ^ prev_bits_;
  prev_bits_ = current_val_uint;

  memcpy(output.data(), &residual, sizeof(IntType));
  output.trim_front(sizeof(IntType));
  return sizeof(IntType);
}

//------------------------------------------------------------------------------------------

}  // namespace Cloudini
