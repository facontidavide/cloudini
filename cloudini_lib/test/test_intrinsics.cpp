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

#include <cloudini_lib/intrinsics.hpp>
#include <limits>

TEST(Intrinsics, Vectors) {
  Vector4f a(1.1f, 2.2f, 3.3f, -4.4f);

  ASSERT_FLOAT_EQ(a[0], 1.1f);
  ASSERT_FLOAT_EQ(a[1], 2.2f);
  ASSERT_FLOAT_EQ(a[2], 3.3f);
  ASSERT_FLOAT_EQ(a[3], -4.4f);

  Vector4f b(-0.1f, -0.2f, -0.3f, 0.4f);

  Vector4f c = a + b;
  ASSERT_FLOAT_EQ(c[0], 1.0f);
  ASSERT_FLOAT_EQ(c[1], 2.0f);
  ASSERT_FLOAT_EQ(c[2], 3.0f);
  ASSERT_FLOAT_EQ(c[3], -4.0f);

  auto ai = cast_vector4f_to_vector4i(a);
  ASSERT_EQ(ai[0], 1);
  ASSERT_EQ(ai[1], 2);
  ASSERT_EQ(ai[2], 3);
  ASSERT_EQ(ai[3], -4);

  Vector4i di(1, 2, 3, -4);
  ASSERT_EQ(di[0], 1);
  ASSERT_EQ(di[1], 2);
  ASSERT_EQ(di[2], 3);
  ASSERT_EQ(di[3], -4);
}

// The scalar code gives the values of the SSE4.1 code: V4 and V5 write the same bytes on every platform.
TEST(Intrinsics, CastRoundsLikeSSE) {
  constexpr float kInf = std::numeric_limits<float>::infinity();
  const auto ties = cast_vector4f_to_vector4i(Vector4f(0.5f, 1.5f, -2.5f, -3.5f));
  EXPECT_EQ(ties[0], 0);
  EXPECT_EQ(ties[1], 2);
  EXPECT_EQ(ties[2], -2);
  EXPECT_EQ(ties[3], -4);
  const auto out_of_range =
      cast_vector4f_to_vector4i(Vector4f(0x1p31f, -kInf, std::numeric_limits<float>::quiet_NaN(), -0x1p31f));
  const auto wrapped = out_of_range - Vector4i(1, 0, 0, 0);
  EXPECT_EQ(out_of_range[0], INT32_MIN);
  EXPECT_EQ(out_of_range[1], INT32_MIN);
  EXPECT_EQ(out_of_range[2], INT32_MIN);
  EXPECT_EQ(out_of_range[3], INT32_MIN);
  EXPECT_EQ(wrapped[0], INT32_MAX);
}
