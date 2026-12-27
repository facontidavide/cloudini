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
#include <cstddef>
#include <cstdint>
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
size_t splitVarintPlanes(const uint8_t* stream, size_t size, uint8_t* out, ScratchArray<uint8_t>& spare);

// The varints of the planes at the start of `input`, one after the other, for the decoders that read value by value.
// Moves `input` to the end of the planes.
void joinVarintPlanes(ConstBufferView& input, size_t count, std::vector<uint8_t>& out);

#if defined(CLOUDINI_SSE41)
// The values of `count` varints stored as byte planes at the start of `input`, 8 per step, and where the planes end.
// False for a zero code.
bool readVarintPlanes(ConstBufferView input, size_t count, int32_t* out, const uint8_t*& stream_end);
#endif

}  // namespace Cloudini::detail
