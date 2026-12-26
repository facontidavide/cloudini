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

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <random>
#include <vector>

#include "cloudini_lib/encoding_utils.hpp"
#include "varint_block.hpp"

using namespace Cloudini;

#if defined(CLOUDINI_HAS_VARINT_BLOCKS)
// The packing of 4 varints against encodeVarint64, for every combination of codes around each change of length.
TEST(VarintBlock, FourVarintsPackedAsOneByOne) {
  const uint32_t codes[] = {1,      2,        0x7F,     0x80,     0x81,     0x3FFF,
                            0x4000, 0x4001,   0x1FFFFF, 0x200000, 0x200001, 0xFFFFFFF};
  constexpr size_t kCodes = std::size(codes);
  auto residual = [](uint32_t code) { return int32_t((code - 1) >> 1) ^ -int32_t((code - 1) & 1); };
  std::mt19937 rng(32);
  for (size_t combination = 0; combination < kCodes * kCodes * kCodes * kCodes; ++combination) {
    int32_t values[4];
    for (size_t lane = 0, rest = combination; lane < 4; ++lane, rest /= kCodes) {
      values[lane] = residual(codes[rest % kCodes]);
    }
    for (const bool plain : {true, false}) {  // or with random NaN markers and skipped lanes
      int32_t marker[4] = {}, skip[4] = {};
      uint8_t expected[16 + 10] = {};
      size_t size = 0;
      for (int lane = 0; lane < 4; ++lane) {
        const uint32_t kind = plain ? 0 : rng() % 4;
        if (kind == 1) {
          marker[lane] = -1;
          expected[size++] = 0;
        } else if (kind == 2) {
          skip[lane] = -1;
        } else {
          size += encodeVarint64(values[lane], expected + size);
        }
      }
      uint8_t bytes[16];
      const uint8_t* end = detail::writeVarints4(
          _mm_loadu_si128(reinterpret_cast<const __m128i*>(values)),
          _mm_loadu_si128(reinterpret_cast<const __m128i*>(marker)),
          _mm_loadu_si128(reinterpret_cast<const __m128i*>(skip)), bytes);
      ASSERT_EQ(size_t(end - bytes), size) << combination;
      ASSERT_EQ(std::memcmp(bytes, expected, size), 0) << combination;
    }
  }
}

// Runs of one-byte varints, with longer ones at every position of a group of 16 bytes, or so many that the bulk
// reader gives up: the values that were encoded, and the position after the last one read.
TEST(VarintBlock, OneByteVarintRunsWithLongerOnes) {
  std::mt19937 rng(33);
  const int32_t longer[] = {64, -64, 8191, 8192, -8193, 1048575, 1048576, -100000000};
  bool gave_up = false, crossed_a_group = false;
  auto check = [&](const std::vector<int32_t>& values) {
    std::vector<uint8_t> stream;
    std::vector<size_t> starts;
    for (const int32_t value : values) {
      uint8_t bytes[10];
      starts.push_back(stream.size());
      stream.insert(stream.end(), bytes, bytes + encodeVarint64(value, bytes));
    }
    starts.push_back(stream.size());

    std::vector<int32_t> column(values.size() + 4);
    const uint8_t* ptr = stream.data();
    int32_t* out = column.data();
    size_t left = values.size();
    ASSERT_TRUE(detail::readSingleByteVarints(ptr, stream.data() + stream.size(), left, out));
    const size_t read = size_t(out - column.data());
    ASSERT_EQ(read + left, values.size());
    ASSERT_EQ(size_t(ptr - stream.data()), starts[read]);
    ASSERT_TRUE(std::equal(values.begin(), values.begin() + read, column.begin()));
    gave_up |= left > 100;

    std::fill(column.begin(), column.end(), 0);
    const uint8_t* stream_end = nullptr;
    ASSERT_TRUE(detail::readVarintStream(
        stream.data(), stream.data() + stream.size(), values.size(), column.data(), stream_end));
    ASSERT_EQ(stream_end, stream.data() + stream.size());
    ASSERT_TRUE(std::equal(values.begin(), values.end(), column.begin()));
  };
  auto one_byte = [&] { return int32_t(rng() % 127) - 63; };  // codes 1 to 127
  for (const int32_t value : longer) {
    for (size_t position = 0; position < 48; ++position) {
      for (size_t n : {size_t(49), size_t(64), size_t(150)}) {
        std::vector<int32_t> values(n);
        std::generate(values.begin(), values.end(), one_byte);
        values[position] = value;
        check(values);
        crossed_a_group |= position == 15;
      }
    }
  }
  for (uint32_t one_in : {2u, 5u, 16u, 40u, 100u}) {
    for (size_t n : {size_t(63), size_t(500), size_t(5003)}) {
      std::vector<int32_t> values(n);
      for (auto& value : values) {
        value = rng() % one_in == 0 ? longer[rng() % std::size(longer)] : one_byte();
      }
      check(values);
    }
  }
  EXPECT_TRUE(gave_up);
  EXPECT_TRUE(crossed_a_group);
}
#else
TEST(VarintBlock, NotAvailable) {
  GTEST_SKIP() << "built without SSE4.1";
}
#endif
