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
