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
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "varint_block.hpp"

namespace Cloudini::detail {

//------------------------------------------------------------------------------------------
// Byte planes (version 7): the varints of a stream with their first bytes together, then the second bytes of the
// varints that have one, the third and the fourth ones. As many bytes as the stream, and no sizes to store: the
// continuation bits of a plane count the bytes of the next one. Stage 2 codes each plane with its own statistics,
// and the decoder does not have to find where a varint starts. Only for varints of at most 4 bytes.

constexpr size_t kVarintPlanes = 4;

// For each mask of 8 bits: the number of its bits, the shuffle that gathers the bytes of its bits at the front, and
// the one that brings them back (0 elsewhere).
struct BytePlaneTables {
  std::array<uint8_t, 256> count{};
  alignas(8) std::array<std::array<uint8_t, 8>, 256> gather{};
  alignas(8) std::array<std::array<uint8_t, 8>, 256> spread{};
};
inline constexpr BytePlaneTables kBytePlanes = [] {
  BytePlaneTables tables;
  for (unsigned mask = 0; mask < 256; ++mask) {
    uint8_t rank = 0;
    tables.gather[mask].fill(0x80);
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const bool set = (mask >> bit) & 1u;
      tables.spread[mask][bit] = set ? rank : 0x80;
      if (set) {
        tables.gather[mask][rank++] = bit;
      }
    }
    tables.count[mask] = rank;
  }
  return tables;
}();

// The planes of the `size` bytes of whole varints at `stream`, written at `out` (room for size + 8 bytes); `spare` is
// a buffer. Returns the size of the first plane, or 0 when there is a varint of more than 4 bytes.
inline size_t splitVarintPlanes(const uint8_t* stream, size_t size, uint8_t* out, ScratchArray<uint8_t>& spare) {
  uint8_t* const second = spare.ensure(size / 2 + size / 3 + size / 4 + 3 * 8);
  std::array<uint8_t*, kVarintPlanes> begin = {out, second, second + size / 2 + 8, second + size / 2 + size / 3 + 16};
  std::array<uint8_t*, kVarintPlanes> cursor = begin;
  size_t i = 0;
  size_t plane = 0;  // of the next byte
#if defined(CLOUDINI_SSE41)
  if (g_block_encoders) {
    // bit 8: the byte before these 8
    unsigned before[kVarintPlanes] = {0, 0, 0, 0};  // is of plane k and has a continuation bit
    for (; i + 8 <= size; i += 8) {
      const __m128i bytes = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(stream + i));
      const unsigned more = static_cast<unsigned>(_mm_movemask_epi8(bytes)) & 0xFFu;
      const auto put = [&](size_t k, unsigned mask) {
        const __m128i shuffle = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(kBytePlanes.gather[mask].data()));
        _mm_storel_epi64(reinterpret_cast<__m128i*>(cursor[k]), _mm_shuffle_epi8(bytes, shuffle));
        cursor[k] += kBytePlanes.count[mask];
      };
      const unsigned any_before = before[0] | before[1] | before[2];  // at most one of them is set
      unsigned rest = ((more << 1) | any_before) & 0xFFu;             // the bytes that continue a varint
      unsigned at = ~rest & 0xFFu;
      put(0, at);
      for (size_t k = 1; k < kVarintPlanes; ++k) {
        const unsigned next = ((at & more) << 1) | before[k - 1];
        before[k - 1] = (at & more) >> 7;
        at = next & 0xFFu;
        if (at != 0) {
          put(k, at);
        }
        rest &= ~at;
      }
      if (rest != 0 || (at & more) != 0) {
        return 0;
      }
    }
    plane = before[0] ? 1 : before[1] ? 2 : before[2] ? 3 : 0;
  }
#endif
  for (; i < size; ++i) {
    if (plane == kVarintPlanes) {
      return 0;
    }
    *cursor[plane]++ = stream[i];
    plane = stream[i] >= 0x80u ? plane + 1 : 0;
  }
  if (plane != 0) {
    return 0;
  }
  const auto first_plane = static_cast<size_t>(cursor[0] - begin[0]);
  uint8_t* end = cursor[0];
  for (size_t k = 1; k < kVarintPlanes; ++k) {
    end = std::copy(begin[k], cursor[k], end);
  }
  return first_plane;
}

// Where the planes of `count` varints at the start of `input` begin, and their end.
inline std::array<const uint8_t*, kVarintPlanes + 1> findVarintPlanes(ConstBufferView input, size_t count) {
  std::array<const uint8_t*, kVarintPlanes + 1> begin{};
  const uint8_t* const input_end = input.data() + input.size();
  begin[0] = input.data();
  for (size_t k = 0; k < kVarintPlanes; ++k) {
    if (count > static_cast<size_t>(input_end - begin[k])) {
      throw std::runtime_error("byte planes: truncated stream");
    }
    begin[k + 1] = begin[k] + count;
    size_t continued = 0, i = 0;
#if defined(CLOUDINI_SSE41)
    __m128i sums = _mm_setzero_si128();
    for (; i + 16 <= count; i += 16) {
      const __m128i bytes = _mm_loadu_si128(reinterpret_cast<const __m128i*>(begin[k] + i));
      const __m128i high = _mm_and_si128(_mm_srli_epi16(bytes, 7), _mm_set1_epi8(1));
      sums = _mm_add_epi64(sums, _mm_sad_epu8(high, _mm_setzero_si128()));
    }
    continued = static_cast<size_t>(_mm_cvtsi128_si32(sums)) + static_cast<size_t>(_mm_extract_epi32(sums, 2));
#endif
    for (; i < count; ++i) {
      continued += begin[k][i] >> 7;
    }
    count = continued;
  }
  if (count != 0) {
    throw std::runtime_error("byte planes: a varint of more than 4 bytes");
  }
  return begin;
}

// The varints of the planes at the start of `input`, one after the other, for the decoders that read value by value.
// Moves `input` to the end of the planes.
inline void joinVarintPlanes(ConstBufferView& input, size_t count, std::vector<uint8_t>& out) {
  const auto begin = findVarintPlanes(input, count);
  std::array<const uint8_t*, kVarintPlanes + 1> ptr = begin;
  out.resize(static_cast<size_t>(begin[kVarintPlanes] - begin[0]));
  uint8_t* cursor = out.data();
  for (size_t i = 0; i < count; ++i) {
    size_t k = 0;
    while (((*cursor++ = *ptr[k]++) & 0x80u) != 0) {
      ++k;  // no further than the last plane, which has no continuation bit
    }
  }
  input.trim_front(out.size());
}

#if defined(CLOUDINI_SSE41)
// Reads the values of a stream stored as byte planes, 8 per step, in as many calls as wanted.
class VarintPlaneReader {
 public:
  // The planes of `count` varints at the start of `input`; it must outlive the reader.
  VarintPlaneReader(ConstBufferView input, size_t count) {
    const auto begin = findVarintPlanes(input, count);
    std::copy_n(begin.begin(), kVarintPlanes, ptr_.begin());
    end_ = begin[kVarintPlanes];
    two_planes_ = begin[2] == end_;
    // A step reads 8 bytes of each plane, while they are inside the input. A short plane at the end of the input has
    // only a few bytes for many values: it is read from a copy.
    const uint8_t* const input_end = input.data() + input.size();
    for (size_t k = 1; k < kVarintPlanes; ++k) {
      const auto size = static_cast<size_t>(begin[k + 1] - begin[k]);
      last_read_[k] = begin[k + 1];
      if (input_end - begin[k + 1] < 8) {
        if (size <= kShortPlane) {
          std::memcpy(copies_[k], begin[k], size);
          std::memset(copies_[k] + size, 0, 8);
          ptr_[k] = copies_[k];
          last_read_[k] = ptr_[k] + size;
        } else {
          last_read_[k] = input_end - 8;
        }
      }
    }
  }
  VarintPlaneReader(const VarintPlaneReader&) = delete;
  VarintPlaneReader& operator=(const VarintPlaneReader&) = delete;

  // Where the stream ends.
  const uint8_t* end() const {
    return end_;
  }

  // The next `count` values, no more than are left. False for a zero code. Every call but the last one with a multiple
  // of 8.
  bool read(size_t count, int32_t* out) {
    return two_planes_ ? readBlocks<true>(count, out) : readBlocks<false>(count, out);
  }

 private:
  static constexpr size_t kShortPlane = 256;

  template <bool TwoPlanes>
  bool readBlocks(size_t count, int32_t* out) {
    const uint8_t *p0 = ptr_[0], *p1 = ptr_[1], *p2 = ptr_[2], *p3 = ptr_[3];  // in registers
    const uint8_t *const last1 = last_read_[1], *const last2 = last_read_[2], *const last3 = last_read_[3];
    const __m128i low7 = _mm_set1_epi8(0x7F);
    const __m128i groups = _mm_set1_epi16(static_cast<short>(0x8001));  // b0 + (b1 << 7)
    const __m128i halves = _mm_set1_epi32(0x40000001);                  // low + (high << 14)
    const __m128i one16 = _mm_set1_epi16(1), one32 = _mm_set1_epi32(1), zero = _mm_setzero_si128();
    const auto load = [](const uint8_t* p) { return _mm_loadl_epi64(reinterpret_cast<const __m128i*>(p)); };
    const auto store = [](int32_t* p, __m128i v) { _mm_storeu_si128(reinterpret_cast<__m128i*>(p), v); };
    // the next bytes of a plane, for the values that continue after `bytes`
    const auto take = [&load](const uint8_t*& p, __m128i bytes) {
      const size_t mask = static_cast<size_t>(_mm_movemask_epi8(bytes)) & 0xFFu;
      const __m128i next = _mm_shuffle_epi8(load(p), load(kBytePlanes.spread[mask].data()));
      p += kBytePlanes.count[mask];
      return next;
    };
    const auto value32 = [&](__m128i code) {  // encodeVarint64 in reverse: minus 1, then zig-zag
      const __m128i u = _mm_sub_epi32(code, one32);
      return _mm_xor_si128(_mm_srli_epi32(u, 1), _mm_sub_epi32(zero, _mm_and_si128(u, one32)));
    };
    __m128i zeros = zero;  // a lane with a zero code
    size_t i = 0;
    for (; i + 8 <= count && p1 <= last1 && (TwoPlanes || (p2 <= last2 && p3 <= last3)); i += 8, p0 += 8) {
      const __m128i b0 = load(p0);
      const __m128i b1 = take(p1, b0);
      const __m128i low = _mm_maddubs_epi16(groups, _mm_and_si128(_mm_unpacklo_epi8(b0, b1), low7));
      if constexpr (TwoPlanes) {
        zeros = _mm_or_si128(zeros, _mm_cmpeq_epi16(low, zero));
        const __m128i u = _mm_sub_epi16(low, one16);
        const __m128i value = _mm_xor_si128(_mm_srli_epi16(u, 1), _mm_sub_epi16(zero, _mm_and_si128(u, one16)));
        store(out + i, _mm_cvtepi16_epi32(value));
        store(out + i + 4, _mm_cvtepi16_epi32(_mm_srli_si128(value, 8)));
      } else {
        const __m128i b2 = take(p2, b1);
        const __m128i b3 = take(p3, b2);
        const __m128i high = _mm_maddubs_epi16(groups, _mm_and_si128(_mm_unpacklo_epi8(b2, b3), low7));
        const __m128i code0 = _mm_madd_epi16(_mm_unpacklo_epi16(low, high), halves);
        const __m128i code1 = _mm_madd_epi16(_mm_unpackhi_epi16(low, high), halves);
        zeros = _mm_or_si128(zeros, _mm_or_si128(_mm_cmpeq_epi32(code0, zero), _mm_cmpeq_epi32(code1, zero)));
        store(out + i, value32(code0));
        store(out + i + 4, value32(code1));
      }
    }
    ptr_ = {p0, p1, p2, p3};
    if (_mm_movemask_epi8(zeros) != 0) {
      return false;
    }
    for (; i < count; ++i) {
      uint32_t code = 0;
      uint8_t byte = 0x80;
      for (size_t k = 0; byte >= 0x80u; ++k) {  // the last plane has no continuation bit
        byte = *ptr_[k]++;
        code |= static_cast<uint32_t>(byte & 0x7Fu) << (7 * k);
      }
      if (code == 0) {
        return false;
      }
      out[i] = static_cast<int32_t>(((code - 1) >> 1) ^ (uint32_t{0} - ((code - 1) & 1u)));
    }
    return true;
  }

  std::array<const uint8_t*, kVarintPlanes> ptr_;
  std::array<const uint8_t*, kVarintPlanes> last_read_{};  // 8 bytes can be read up to here
  const uint8_t* end_ = nullptr;
  bool two_planes_ = false;
  uint8_t copies_[kVarintPlanes][kShortPlane + 8];
};

// The whole stream into a column of int32. False for a zero code.
inline bool readVarintPlanes(ConstBufferView input, size_t count, int32_t* out, const uint8_t*& stream_end) {
  VarintPlaneReader reader(input, count);
  stream_end = reader.end();
  return reader.read(count, out);
}
#endif

}  // namespace Cloudini::detail
