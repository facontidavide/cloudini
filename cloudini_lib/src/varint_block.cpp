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

#include "varint_block.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

namespace Cloudini::detail {

#if defined(CLOUDINI_SSE41)
namespace {

constexpr size_t kVarintChains = 4;

// Where the varints number index[0] <= index[1] <= ... of a stream start: after as many bytes below 0x80.
// False when the stream has fewer varints before `end`.
template <size_t N>
bool findVarintStarts(
    const uint8_t* begin, const uint8_t* end, const std::array<size_t, N>& index,
    std::array<const uint8_t*, N>& start) {
  static constexpr std::array<uint8_t, 256> kBits = [] {
    std::array<uint8_t, 256> table{};
    for (unsigned value = 0; value < 256; ++value) {
      for (unsigned bit = 0; bit < 8; ++bit) {
        table[value] = static_cast<uint8_t>(table[value] + ((value >> bit) & 1u));
      }
    }
    return table;
  }();
  size_t found = 0;
  while (found < N && index[found] == 0) {
    start[found++] = begin;
  }
  size_t varints = 0;  // that end before ptr
  const uint8_t* ptr = begin;
  for (; found < N && end - ptr >= 16; ptr += 16) {
    const __m128i bytes = _mm_loadu_si128(reinterpret_cast<const __m128i*>(ptr));
    unsigned ends = ~static_cast<unsigned>(_mm_movemask_epi8(bytes)) & 0xFFFFu;  // the bytes below 0x80
    const size_t block = size_t{kBits[ends & 0xFFu]} + kBits[ends >> 8];
    while (found < N && index[found] <= varints + block) {  // starts within these 16 bytes, or right after
      unsigned rest = ends;
      for (size_t skip = index[found] - varints; skip > 1; --skip) {
        rest &= rest - 1;
      }
      start[found++] = ptr + std::countr_zero(rest) + 1;
    }
    varints += block;
  }
  for (; found < N && ptr < end; ++ptr) {
    varints += *ptr < 0x80u;
    while (found < N && index[found] == varints) {
      start[found++] = ptr + 1;
    }
  }
  return found == N;
}

}  // namespace

bool readSingleByteVarints(const uint8_t*& ptr, const uint8_t* readable_end, size_t& count, int32_t*& out) {
  const __m128i one = _mm_set1_epi8(1);
  const __m128i zero = _mm_setzero_si128();
  int budget = 16;  // groups with longer varints that may still come
  while (count >= 16 && readable_end - ptr >= 32 && budget > 0) {
    const __m128i codes = _mm_loadu_si128(reinterpret_cast<const __m128i*>(ptr));
    if (_mm_movemask_epi8(codes) != 0) {
      budget -= 3;
      for (const uint8_t* const group_end = ptr + 16; ptr < group_end && count >= 4;) {
        const int32_t* const before = out;
        if (!unpackVarints(ptr, out)) {
          return false;
        }
        count -= static_cast<size_t>(out - before);
      }
      continue;
    }
    if (_mm_movemask_epi8(_mm_cmpeq_epi8(codes, zero)) != 0) {
      return false;
    }
    budget = std::min(budget + 1, 64);
    // encodeVarint64 in reverse, in bytes: minus 1, then zig-zag
    const __m128i u = _mm_sub_epi8(codes, one);
    const __m128i value = _mm_xor_si128(
        _mm_and_si128(_mm_srli_epi16(u, 1), _mm_set1_epi8(0x7F)), _mm_sub_epi8(zero, _mm_and_si128(u, one)));
    auto* const lanes = reinterpret_cast<__m128i*>(out);
    _mm_storeu_si128(lanes, _mm_cvtepi8_epi32(value));
    _mm_storeu_si128(lanes + 1, _mm_cvtepi8_epi32(_mm_srli_si128(value, 4)));
    _mm_storeu_si128(lanes + 2, _mm_cvtepi8_epi32(_mm_srli_si128(value, 8)));
    _mm_storeu_si128(lanes + 3, _mm_cvtepi8_epi32(_mm_srli_si128(value, 12)));
    ptr += 16;
    out += 16;
    count -= 16;
  }
  return true;
}

bool readVarintStream(
    const uint8_t* begin, const uint8_t* readable_end, size_t count, int32_t* out, const uint8_t*& stream_end) {
  constexpr size_t N = kVarintChains;
  if (!readSingleByteVarints(begin, readable_end, count, out)) {
    return false;
  }
  if (count < 16 * N) {  // not worth the scan
    std::array<const uint8_t*, 1> one = {begin};
    if (!readVarintStreams<1>(one, {readable_end}, readable_end, {count}, {out})) {
      return false;
    }
    stream_end = one[0];
    return true;
  }
  // N parts of count / N varints, the last one with the rest. Its end is where its varints end: only the
  // N - 1 boundaries between the parts are searched.
  const size_t part = count / N;
  std::array<size_t, N - 1> index;
  std::array<const uint8_t*, N - 1> boundary;
  for (size_t k = 0; k + 1 < N; ++k) {
    index[k] = (k + 1) * part;
  }
  if (!findVarintStarts<N - 1>(begin, readable_end, index, boundary)) {
    return false;
  }
  std::array<const uint8_t*, N> ptr;
  std::array<const uint8_t*, N> end;
  std::array<size_t, N> counts;
  std::array<int32_t*, N> columns;
  for (size_t k = 0; k < N; ++k) {
    ptr[k] = k == 0 ? begin : boundary[k - 1];
    end[k] = k + 1 < N ? boundary[k] : readable_end;
    counts[k] = k + 1 < N ? part : count - (N - 1) * part;
    columns[k] = out + k * part;
  }
  // A part only writes the 4 lanes of a step inside its own values, so the parts do not overwrite each other.
  if (!readVarintStreams<N>(ptr, end, readable_end, counts, columns)) {
    return false;
  }
  for (size_t k = 0; k + 1 < N; ++k) {
    if (ptr[k] != end[k]) {
      return false;
    }
  }
  stream_end = ptr[N - 1];
  return true;
}

#endif  // CLOUDINI_SSE41

}  // namespace Cloudini::detail
