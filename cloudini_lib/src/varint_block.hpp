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
#include <limits>
#include <utility>

#include "codec_common.hpp"
#include "simd.hpp"

namespace Cloudini::detail {

#if defined(CLOUDINI_SSE41)
//------------------------------------------------------------------------------------------
// Block encoding: 4 varints with one byte shuffle.

// Byte shuffle that packs 4 varints of 0 to 4 bytes (lane k at bytes 4k to 4k + 3) to the front, by
// l0 + 5 l1 + 25 l2 + 125 l3, and the packed length.
struct VarintPack {
  alignas(16) uint8_t shuffle[16];
  uint8_t total;
};
inline constexpr std::array<VarintPack, 625> kVarintPacks = [] {
  std::array<VarintPack, 625> table{};
  for (int index = 0; index < 625; ++index) {
    for (uint8_t& byte : table[index].shuffle) {
      byte = 0x80;  // a zero byte in the output
    }
    int rest = index, pos = 0;
    for (int lane = 0; lane < 4; ++lane) {
      const int len = rest % 5;
      rest /= 5;
      for (int b = 0; b < len; ++b) {
        table[index].shuffle[pos++] = static_cast<uint8_t>(lane * 4 + b);
      }
    }
    table[index].total = static_cast<uint8_t>(pos);
  }
  return table;
}();

// The entries of kVarintPacks for 4 varints of 1 to 3 bytes, by the lanes longer than 1 byte (bits 0 to 3) and
// than 2 bytes (bits 4 to 7).
inline constexpr std::array<VarintPack, 256> kShortVarintPacks = [] {
  std::array<VarintPack, 256> table{};
  for (unsigned mask = 0; mask < 256; ++mask) {
    unsigned index = 0;
    for (unsigned lane = 0, weight = 1; lane < 4; ++lane, weight *= 5) {
      index += weight * (1 + ((mask >> lane) & 1u) + ((mask >> (lane + 4)) & 1u));
    }
    table[mask] = kVarintPacks[index];
  }
  return table;
}();

// Writes the varints of 4 residuals (encodeVarint64 of r: zigzag + 1), or a NaN marker byte 0 where `marker`
// is set, or nothing where `skip` is set. Needs 16 writable bytes at `out`.
CLOUDINI_FORCE_INLINE uint8_t* writeVarints4(__m128i residual, __m128i marker, __m128i skip, uint8_t* out) {
  const __m128i zigzag = _mm_xor_si128(_mm_slli_epi32(residual, 1), _mm_srai_epi32(residual, 31));
  const __m128i code = _mm_andnot_si128(marker, _mm_add_epi32(zigzag, _mm_set1_epi32(1)));
  const __m128i ge2 = _mm_cmpgt_epi32(code, _mm_set1_epi32(0x7F));
  const __m128i ge3 = _mm_cmpgt_epi32(code, _mm_set1_epi32(0x3FFF));
  const __m128i ge4 = _mm_cmpgt_epi32(code, _mm_set1_epi32(0x1FFFFF));
  if (_mm_movemask_epi8(_mm_or_si128(ge4, skip)) == 0) {  // the common case: 1 to 3 bytes each
    const __m128i groups = _mm_or_si128(
        _mm_and_si128(code, _mm_set1_epi32(0x7F)),
        _mm_or_si128(
            _mm_and_si128(_mm_slli_epi32(code, 1), _mm_set1_epi32(0x7F00)),
            _mm_and_si128(_mm_slli_epi32(code, 2), _mm_set1_epi32(0x7F0000))));
    const __m128i more =
        _mm_or_si128(_mm_and_si128(ge2, _mm_set1_epi32(0x80)), _mm_and_si128(ge3, _mm_set1_epi32(0x8000)));
    const int longer = _mm_movemask_ps(_mm_castsi128_ps(ge2)) | (_mm_movemask_ps(_mm_castsi128_ps(ge3)) << 4);
    const VarintPack& pack = kShortVarintPacks[static_cast<size_t>(longer)];
    _mm_storeu_si128(
        reinterpret_cast<__m128i*>(out),
        _mm_shuffle_epi8(
            _mm_or_si128(groups, more), _mm_load_si128(reinterpret_cast<const __m128i*>(pack.shuffle))));
    return out + pack.total;
  }
  // 7-bit groups into bytes
  const __m128i bytes = _mm_or_si128(
      _mm_or_si128(
          _mm_and_si128(code, _mm_set1_epi32(0x7F)), _mm_and_si128(_mm_slli_epi32(code, 1), _mm_set1_epi32(0x7F00))),
      _mm_or_si128(
          _mm_and_si128(_mm_slli_epi32(code, 2), _mm_set1_epi32(0x7F0000)),
          _mm_and_si128(_mm_slli_epi32(code, 3), _mm_set1_epi32(0x7F000000))));
  const __m128i continuation = _mm_or_si128(
      _mm_and_si128(ge2, _mm_set1_epi32(0x80)),
      _mm_or_si128(_mm_and_si128(ge3, _mm_set1_epi32(0x8000)), _mm_and_si128(ge4, _mm_set1_epi32(0x800000))));
  // length 1 to 4 (compare masks are -1), 0 where skipped
  __m128i len = _mm_sub_epi32(_mm_sub_epi32(_mm_sub_epi32(_mm_set1_epi32(1), ge2), ge3), ge4);
  len = _mm_andnot_si128(skip, len);
  const __m128i weighted = _mm_mullo_epi32(len, _mm_setr_epi32(1, 5, 25, 125));
  const __m128i sum2 = _mm_add_epi32(weighted, _mm_shuffle_epi32(weighted, _MM_SHUFFLE(1, 0, 3, 2)));
  const int index = _mm_cvtsi128_si32(_mm_add_epi32(sum2, _mm_shuffle_epi32(sum2, _MM_SHUFFLE(2, 3, 0, 1))));
  const VarintPack& pack = kVarintPacks[static_cast<size_t>(index)];
  const __m128i packed = _mm_shuffle_epi8(
      _mm_or_si128(bytes, continuation), _mm_load_si128(reinterpret_cast<const __m128i*>(pack.shuffle)));
  _mm_storeu_si128(reinterpret_cast<__m128i*>(out), packed);
  return out + pack.total;
}

//------------------------------------------------------------------------------------------
// Block decoding of a stream of varints (encodeVarint64: zig-zag + 1, 7 bits per byte): up to 4 values per
// byte shuffle, into a column of int32. It handles the streams whose varints have at most 4 bytes (values
// below 2^27 in magnitude) and no zero code (the NaN marker of the float streams, invalid elsewhere), and
// reports the others, which the callers decode value by value.
//
// The serial part of decoding is the position of the next varint, known only once the previous ones are
// parsed. Several streams decoded in the same loop overlap those chains, so a single stream is first cut
// into kVarintChains parts at varint boundaries (a varint starts after any byte below 0x80), found with a
// scan of the continuation bits.

// Byte shuffle that spreads the first varints among 8 stream bytes into 32-bit lanes, by the continuation
// bits of those bytes: as many as end within the 8 bytes, at most 4, of at most 4 bytes each.
struct VarintUnpack {
  alignas(16) uint8_t shuffle[16];
  uint8_t count;        // varints unpacked; 0 when the first one is longer than 4 bytes
  uint8_t bytes;        // their total size
  uint8_t empty_lanes;  // the lanes without a varint, as a movemask
};
inline constexpr std::array<VarintUnpack, 256> kVarintUnpacks = [] {
  std::array<VarintUnpack, 256> table{};
  for (unsigned mask = 0; mask < 256; ++mask) {
    VarintUnpack& unpack = table[mask];
    for (uint8_t& byte : unpack.shuffle) {
      byte = 0x80;  // a zero byte in the lane
    }
    unsigned pos = 0, lane = 0;
    while (lane < 4) {
      unsigned len = 1;
      while (pos + len <= 8 && ((mask >> (pos + len - 1)) & 1u)) {
        ++len;
      }
      if (pos + len > 8 || len > 4) {
        break;  // ends beyond the 8 bytes, or too long
      }
      for (unsigned b = 0; b < len; ++b) {
        unpack.shuffle[lane * 4 + b] = static_cast<uint8_t>(pos + b);
      }
      pos += len;
      ++lane;
    }
    unpack.count = static_cast<uint8_t>(lane);
    unpack.bytes = static_cast<uint8_t>(pos);
    // with no varint at all the lanes never match: the caller gives up
    unpack.empty_lanes = lane == 0 ? 0xFF : static_cast<uint8_t>((0xFu << lane) & 0xFu);
  }
  return table;
}();

// Unpacks the next varints of a stream (1 to 4) into values at `out`, which needs room for 4. Reads 16
// bytes at `ptr`. False for a zero code and for a varint longer than 4 bytes.
CLOUDINI_FORCE_INLINE bool unpackVarints(const uint8_t*& ptr, int32_t*& out) {
  const __m128i bytes = _mm_loadu_si128(reinterpret_cast<const __m128i*>(ptr));
  const VarintUnpack& unpack = kVarintUnpacks[static_cast<size_t>(_mm_movemask_epi8(bytes) & 0xFF)];
  const __m128i lanes = _mm_and_si128(
      _mm_shuffle_epi8(bytes, _mm_load_si128(reinterpret_cast<const __m128i*>(unpack.shuffle))), _mm_set1_epi8(0x7F));
  // 7-bit groups: b0 + (b1 << 7) in each 16-bit half, then lo + (hi << 14)
  const __m128i halves = _mm_maddubs_epi16(_mm_set1_epi16(static_cast<short>(0x8001)), lanes);
  const __m128i code = _mm_madd_epi16(halves, _mm_set1_epi32(0x40000001));
  const int zero_lanes = _mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(code, _mm_setzero_si128())));
  if (zero_lanes != unpack.empty_lanes) {
    return false;
  }
  // encodeVarint64 in reverse: minus 1, then zig-zag
  const __m128i u = _mm_sub_epi32(code, _mm_set1_epi32(1));
  const __m128i value =
      _mm_xor_si128(_mm_srli_epi32(u, 1), _mm_sub_epi32(_mm_setzero_si128(), _mm_and_si128(u, _mm_set1_epi32(1))));
  _mm_storeu_si128(reinterpret_cast<__m128i*>(out), value);
  out += unpack.count;
  ptr += unpack.bytes;
  return true;
}

// One varint, for the end of a stream. False when unpackVarints would be, or at `end`.
inline bool readVarintChecked(const uint8_t*& ptr, const uint8_t* end, int32_t& value) {
  uint32_t code = 0;
  for (unsigned shift = 0; shift < 28; shift += 7) {
    if (ptr == end) {
      return false;
    }
    const uint8_t byte = *ptr++;
    code |= static_cast<uint32_t>(byte & 0x7Fu) << shift;
    if (byte < 0x80u) {
      if (code == 0) {
        return false;
      }
      const uint32_t u = code - 1;
      value = static_cast<int32_t>((u >> 1) ^ (uint32_t{0} - (u & 1u)));
      return true;
    }
  }
  return false;
}

// count[k] varints of each of N streams into the columns `out` (room for count[k] + 3 values each), in one
// loop. Stream k starts at ptr[k] and may not go beyond end[k]; 16 bytes can be read anywhere before
// `readable_end`. On success ptr[k] is the end of the varints of stream k.
template <size_t N>
bool readVarintStreams(
    std::array<const uint8_t*, N>& ptr, const std::array<const uint8_t*, N>& end, const uint8_t* readable_end,
    const std::array<size_t, N>& count, const std::array<int32_t*, N>& out) {
  std::array<int32_t*, N> cursor = out;
  // Steps that stream k can take without a test: each one unpacks at most 4 values and 8 bytes.
  auto safe_steps = [&](size_t k) {
    const size_t values_left = count[k] - static_cast<size_t>(cursor[k] - out[k]);
    const size_t bytes_left = static_cast<size_t>(readable_end - ptr[k]);
    return std::min(values_left / 4, bytes_left >= 16 ? (bytes_left - 16) / 8 + 1 : 0);
  };
  for (;;) {
    std::array<size_t, N> active{};
    size_t active_count = 0;
    size_t steps = std::numeric_limits<size_t>::max();
    for (size_t k = 0; k < N; ++k) {
      if (const size_t s = safe_steps(k); s > 0) {
        active[active_count++] = k;
        steps = std::min(steps, s);
      }
    }
    if (active_count == 0) {
      break;
    }
    // the active streams in one loop: their pointer chains overlap
    auto run = [&]<size_t... I>(std::index_sequence<I...>) {
      std::array<const uint8_t*, sizeof...(I)> p = {ptr[active[I]]...};
      std::array<int32_t*, sizeof...(I)> c = {cursor[active[I]]...};
      bool ok = true;
      for (size_t s = 0; s < steps && ok; ++s) {
        ok = (unpackVarints(p[I], c[I]) && ...);
      }
      ((ptr[active[I]] = p[I], cursor[active[I]] = c[I]), ...);
      return ok;
    };
    bool ok = true;
    if (N >= 4 && active_count == 4) {
      ok = run(std::make_index_sequence<(N >= 4 ? 4 : 1)>{});
    } else if (N >= 3 && active_count == 3) {
      ok = run(std::make_index_sequence<(N >= 3 ? 3 : 1)>{});
    } else if (N >= 2 && active_count == 2) {
      ok = run(std::make_index_sequence<(N >= 2 ? 2 : 1)>{});
    } else {
      ok = run(std::make_index_sequence<1>{});
    }
    if (!ok) {
      return false;
    }
  }
  for (size_t k = 0; k < N; ++k) {  // the last values of each stream
    if (ptr[k] > end[k]) {
      return false;
    }
    for (int32_t* const column_end = out[k] + count[k]; cursor[k] < column_end; ++cursor[k]) {
      if (!readVarintChecked(ptr[k], end[k], *cursor[k])) {
        return false;
      }
    }
  }
  return true;
}

// Decodes the start of a stream while most of its varints have one byte, as in the slowly changing fields: 16 of
// them per step, without a chain. Groups of 16 bytes with a longer varint go through unpackVarints(); it stops
// when more than a quarter of the groups do, and near the end. Advances `ptr`, `out` and `count` (the values
// left). False for a malformed stream or a varint longer than 4 bytes.
bool readSingleByteVarints(const uint8_t*& ptr, const uint8_t* readable_end, size_t& count, int32_t*& out);

// The `count` varints of the stream at `begin`, which ends somewhere before `readable_end`, into `out` (room
// for count + 3 values). On success `stream_end` is the end of the stream.
bool readVarintStream(
    const uint8_t* begin, const uint8_t* readable_end, size_t count, int32_t* out, const uint8_t*& stream_end);

// The int32 column of this thread that the block decoders unpack a section into, one for all of them (a
// section is decoded before the next one is read).
inline int32_t* threadVarintColumn(size_t count) {
  thread_local ScratchArray<int32_t> column;
  return column.ensure(count);
}

// The `count` varints of the stream at the start of `input`, which may go on after the stream, into the column
// of this thread, followed by 4 zeros (the last group of 4 values may be partial). Null when the stream must be
// decoded value by value; otherwise `stream_end` is its end.
inline int32_t* readVarintColumn(ConstBufferView input, size_t count, const uint8_t*& stream_end) {
  int32_t* const column = threadVarintColumn(count + 4);
  if (!readVarintStream(input.data(), input.data() + input.size(), count, column, stream_end)) {
    return nullptr;
  }
  std::memset(column + count, 0, 4 * sizeof(int32_t));
  return column;
}

// Running sums of the 4 values of `x`, added to lane 3 of `carry`, which then holds the last sum in every
// lane. The arithmetic wraps around.
CLOUDINI_FORCE_INLINE __m128i prefixSum4(__m128i x, __m128i& carry) {
  x = _mm_add_epi32(x, _mm_slli_si128(x, 4));
  x = _mm_add_epi32(_mm_add_epi32(x, _mm_slli_si128(x, 8)), carry);
  carry = _mm_shuffle_epi32(x, _MM_SHUFFLE(3, 3, 3, 3));
  return x;
}

// The largest of the 4 lanes of `x`, unsigned.
CLOUDINI_FORCE_INLINE uint32_t maxLaneU32(__m128i x) {
  const __m128i m2 = _mm_max_epu32(x, _mm_shuffle_epi32(x, _MM_SHUFFLE(1, 0, 3, 2)));
  return static_cast<uint32_t>(_mm_cvtsi128_si32(_mm_max_epu32(m2, _mm_shuffle_epi32(m2, _MM_SHUFFLE(2, 3, 0, 1)))));
}

// The low `Bytes` bytes of the first `lanes` lanes of `v` (1 to 4), at `point` and every `step` bytes after.
template <size_t Bytes>
CLOUDINI_FORCE_INLINE void storeLanes(uint8_t* point, size_t step, __m128i v, size_t lanes) {
  static_assert(Bytes <= 4);
  if (lanes == 4) {
    const auto v0 = static_cast<uint32_t>(_mm_cvtsi128_si32(v)), v1 = static_cast<uint32_t>(_mm_extract_epi32(v, 1));
    const auto v2 = static_cast<uint32_t>(_mm_extract_epi32(v, 2)), v3 = static_cast<uint32_t>(_mm_extract_epi32(v, 3));
    std::memcpy(point, &v0, Bytes);
    std::memcpy(point + step, &v1, Bytes);
    std::memcpy(point + 2 * step, &v2, Bytes);
    std::memcpy(point + 3 * step, &v3, Bytes);
    return;
  }
  alignas(16) uint32_t lane[4];
  _mm_store_si128(reinterpret_cast<__m128i*>(lane), v);
  for (size_t k = 0; k < lanes; ++k) {
    std::memcpy(point + k * step, &lane[k], Bytes);
  }
}

#endif  // CLOUDINI_SSE41

}  // namespace Cloudini::detail
