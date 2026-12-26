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

// The SIMD code of the library is written with SSE4.1 intrinsics, under CLOUDINI_SSE41. On 64-bit ARM they
// are translated to NEON by sse2neon (CLOUDINI_USE_SSE2NEON, see CMakeLists.txt). Internal: the public headers
// must not include it, or every user on ARM would need sse2neon and get its macros.
#if defined(__SSE4_1__)
#define CLOUDINI_SSE41 1
#include <immintrin.h>
#elif defined(__aarch64__) && defined(CLOUDINI_USE_SSE2NEON)
#define CLOUDINI_SSE41 1
#include <sse2neon.h>
#endif

#if defined(CLOUDINI_SSE41)
#include "codec_common.hpp"

namespace Cloudini::detail {

// The int32 of 4 values that are already integers, below 2^31 in magnitude.
CLOUDINI_FORCE_INLINE __m128i roundedToInt32x4(__m128 v) {
#if defined(__aarch64__)
  // sse2neon's _mm_cvtps_epi32 calls fegetround() and patches out-of-range lanes: neither is needed here
  return vreinterpretq_s64_s32(vcvtnq_s32_f32(v));
#else
  return _mm_cvtps_epi32(v);
#endif
}

}  // namespace Cloudini::detail
#endif
