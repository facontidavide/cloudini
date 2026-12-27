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

#include "cloudini_lib/field_encoder.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace Cloudini {

FieldEncoderFloatN_Lossy::FieldEncoderFloatN_Lossy(const std::vector<FieldData>& field_data)
    : fields_count_(field_data.size()) {
  if (fields_count_ < 2) {
    throw std::runtime_error("FieldEncoderFloatN_Lossy requires at least one field");
  }
  if (fields_count_ > 4) {
    throw std::runtime_error("FieldEncoderFloatN_Lossy can have at most 4 fields");
  }

  for (size_t i = 0; i < fields_count_; ++i) {
    if (!std::isfinite(field_data[i].resolution) || field_data[i].resolution <= 0.0F) {
      throw std::runtime_error("FieldEncoderFloatN_Lossy requires a resolution with value > 0.0");
    }
    multiplier_[i] = 1.0F / (field_data[i].resolution);
    offset_[i] = field_data[i].offset;
  }
}

size_t FieldEncoderFloatN_Lossy::encode(const ConstBufferView& point_view, BufferView& output) {
  // memcpy: fields of packed point layouts (e.g. point_step 22 or 26) are not 4-byte aligned
  float values[4];
  for (size_t i = 0; i < 4; ++i) {
    memcpy(&values[i], point_view.data() + offset_[i], sizeof(float));
  }
  const Vector4f vect_real(values[0], values[1], values[2], values[3]);

  const Vector4f normalized_vect = vect_real * multiplier_;
  const Vector4i vect_int = cast_vector4f_to_vector4i(normalized_vect);
  const Vector4i delta = vect_int - prev_vect_;
  prev_vect_ = vect_int;

  auto* ptr_out = output.data();

#if defined(ARCH_X86_SSE)
  // SIMD NaN detection: compare vector with itself, NaN != NaN
  const __m128 nan_mask = _mm_cmpneq_ps(vect_real.data.m, vect_real.data.m);
  const int nan_bits = _mm_movemask_ps(nan_mask);

  // Early path for no NaNs (most common case)
  if (nan_bits == 0) [[likely]] {
    ptr_out += encodeVarint64(delta[0], ptr_out);
    ptr_out += encodeVarint64(delta[1], ptr_out);
    if (fields_count_ > 2) {
      ptr_out += encodeVarint64(delta[2], ptr_out);
    }
    if (fields_count_ > 3) {
      ptr_out += encodeVarint64(delta[3], ptr_out);
    }
    const auto count = static_cast<size_t>(ptr_out - output.data());
    output.trim_front(count);
    return count;
  }
#endif

  // Fallback path (with NaNs or no SIMD)
  for (size_t i = 0; i < fields_count_; ++i) {
    if (std::isnan(vect_real[i])) [[unlikely]] {
      *ptr_out = 0;
      prev_vect_[i] = 0;
      ptr_out++;
    } else {
      ptr_out += encodeVarint64(delta[i], ptr_out);
    }
  }

  const auto count = static_cast<size_t>(ptr_out - output.data());
  output.trim_front(count);
  return count;
}

//------------------------------------------------------------------------------------------
template <typename FloatType>
size_t FieldEncoderFloat_Gorilla<FloatType>::encode(const ConstBufferView& point_view, BufferView& output) {
  IntType current_val_uint;
  memcpy(&current_val_uint, point_view.data() + offset_, sizeof(IntType));

  // The record of this value, earliest bits lowest: `header_bits` bits of `header`, then `meaningful` bits.
  uint64_t header = 0;
  unsigned header_bits = 0;
  uint64_t bits = 0;
  unsigned meaningful = 0;
  const IntType xor_val = current_val_uint ^ prev_bits_;
  prev_bits_ = current_val_uint;
  if (first_) {
    // The first value raw, 32 or 64 bits.
    first_ = false;
    bits = current_val_uint;
    meaningful = kTypeBits;
  } else if (xor_val == 0) {
    header_bits = 1;  // Same value: single '0' bit.
  } else {
    const auto leading = static_cast<uint8_t>(std::countl_zero(xor_val));
    const auto trailing = static_cast<uint8_t>(std::countr_zero(xor_val));
    if (leading >= prev_leading_ && trailing >= prev_trailing_) {
      // Fits inside previous window: '1', '0'.
      header = 1;
      header_bits = 2;
      meaningful = static_cast<unsigned>(kTypeBits) - prev_leading_ - prev_trailing_;
    } else {
      // New window: '1', '1', leading zeros (5 bits), meaningful - 1 (6 bits).
      prev_leading_ = std::min<uint8_t>(leading, 31);
      prev_trailing_ = trailing;
      meaningful = static_cast<unsigned>(kTypeBits) - prev_leading_ - prev_trailing_;
      header = 3u | (static_cast<uint64_t>(prev_leading_) << 2) | (static_cast<uint64_t>(meaningful - 1) << 7);
      header_bits = 13;
    }
    bits = static_cast<uint64_t>(xor_val >> prev_trailing_);
  }

  // At most 13 + 64 bits: 8 bytes, then the 2 with the bits shifted out of them.
  const uint64_t low = header | (bits << header_bits);
  const auto high = static_cast<uint16_t>(header_bits == 0 ? 0 : bits >> (64 - header_bits));
  const size_t bytes = (header_bits + meaningful + 7) / 8;
  if (output.size() >= sizeof(low) + sizeof(high)) {
    memcpy(output.data(), &low, sizeof(low));
    memcpy(output.data() + sizeof(low), &high, sizeof(high));
  } else {  // the end of the buffer: only the bytes of the record
    if (output.size() < bytes) {
      throw std::runtime_error("FieldEncoderFloat_Gorilla: output buffer too small");
    }
    memcpy(output.data(), &low, std::min(bytes, sizeof(low)));
    if (bytes > sizeof(low)) {
      memcpy(output.data() + sizeof(low), &high, bytes - sizeof(low));
    }
  }
  output.trim_front(bytes);
  return bytes;
}

template <typename FloatType>
size_t FieldEncoderFloat_Gorilla<FloatType>::encodePoints(
    const uint8_t* points, size_t point_step, size_t count, BufferView& output) {
  size_t written = 0;
  for (size_t i = 0; i < count; ++i) {
    written += FieldEncoderFloat_Gorilla::encode(ConstBufferView(points + i * point_step, point_step), output);
  }
  return written;
}

template class FieldEncoderFloat_Gorilla<float>;
template class FieldEncoderFloat_Gorilla<double>;

}  // namespace Cloudini
