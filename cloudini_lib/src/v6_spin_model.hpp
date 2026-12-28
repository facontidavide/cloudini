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
#include <initializer_list>
#include <span>
#include <utility>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/intrinsics.hpp"
#include "codec_common.hpp"
#include "simd.hpp"

namespace Cloudini::detail {

// The spin model is the "lidar model" of the public API (PointcloudEncoder::setLidarModel), wire version 7.
//
// The model of a spinning lidar behind an organized cloud, or a cloud with a field that tells the ring of each point
// (see V6RingGrid). Point (row r, column c) lies near
//
//     p(r, c) = Rz(A_c) * (O_r + d * D_r)
//
// with an azimuth A_c per column and a line (origin O_r, direction D_r) per row, so a point has one free
// number, d. D need not have unit length: d can also be a range field that the cloud already has, in units of
// its own, and D is then what makes p follow it. In units of the quantization step, and in fixed point.

// The point before the rotation, M = O + d * D, is held with F fractional bits, which the model chooses: the
// farther the cloud reaches, the fewer. D is held as D = D' * 2^S, with one scale S for the model: S > 0 when the
// unit of d is coarser than 1.25 quantization steps. The limits below keep every factor of v6SpinPredict inside
// int32 and every sum inside int64, so that SSE4.1 can compute the same (_mm_mul_epi32). In units of 2^-F steps:
//
//     |d * D| <  2^(30 - F - S) * 1.25 * 2^S * 2^F = 1.25 * 2^30        (F and S cancel)
//     |O|     <= 2^(41 - F) / 2^12 * 2^F           = 2^29
//     |M|     <= 2^29 + 1.25 * 2^30 + 1            < 2^31
//
// so the rotated coordinates stay below 1.75 * 2^23 steps. M is (d * D' + O * 2^(18 - S)) / 2^(30 - F - S), rounded:
// the terms of the numerator stay below 1.25 * 2^(60 - F - S) and 2^(59 - F - S), the shift is from 10 to 22, and
// 18 - S >= 10 keeps O exact. The encoder keeps to the limits, the decoder checks them.
constexpr int kSpinMinFraction = 8;
constexpr int kSpinMaxFraction = 12;
constexpr int kSpinMaxScale = 8;                                // D up to 320 steps
constexpr int64_t v6SpinMaxDistance(int fraction, int scale) {  // |d| below
  return int64_t{1} << (30 - fraction - scale);
}
constexpr int64_t v6SpinMaxOrigin(int fraction) {  // |O| up to, scaled by 2^12
  return int64_t{1} << (41 - fraction);
}
constexpr int64_t kSpinMaxDirection = int64_t{5} << 28;         // |D'| up to 1.25
constexpr int64_t kSpinMaxCosSin = int64_t{1} << 24;            // |cos|, |sin| up to 1
constexpr double kSpinMaxQuantized = double(int64_t{1} << 22);  // the encoder's |q| below
constexpr size_t kSpinMinColumns = 16;

// The frame of the cloud need not be that of the sensor. The model turns about the axis `axis` of the cloud: 0 for z, 1
// for x, 2 for y, and its own x, y, z are the coordinates v6SpinCoordinate of the cloud. A turn the other way round, or
// about the axis upside down, is in the azimuths and the lines. The sensor is at the centre T, which is added to p.
//
// A sensor that moves during its turn, or whose points were moved to where they are from its position at one time, sees
// each column from another place. The model of such a cloud has a motion, linear in the time t of the column, which
// goes from -1 to 1 over the columns:
//
//     p(r, c) = m + (a, b, 0) x m + T + t * V        with m = Rz(A_c) * (O_r + d * D_r), (a, b) = w0 + t * w1
//
// a shift, and a small rotation about a horizontal axis (that about z is part of A_c). It takes
// integers too: T and V scaled by 2^12, w0 and w1 by 2^30, t by 2^20. The rotation changes x and y by M.z times at most
// 2^-4, the shift by at most 2^19 steps, and M.z by M.x and M.y times at most 2^-3 each: with the limits below the
// coordinates stay below 1.87 * 2^23 steps, and the sums of the products, with 24 + F fractional bits, below 2^57.
constexpr int64_t v6SpinMaxShift(int fraction) {  // |T|, |V| up to
  return int64_t{1} << (38 - fraction);
}
constexpr int64_t kSpinMaxTilt = int64_t{1} << 25;  // |w0|, |w1| up to 1/32
constexpr size_t v6SpinCoordinate(int axis, size_t k) {
  return (k + static_cast<size_t>(axis)) % 3;
}
struct V6SpinMotion {
  std::array<int64_t, 3> speed{};  // V
  std::array<int64_t, 4> tilt{};   // w0, w1

  bool empty() const {
    return *this == V6SpinMotion{};
  }
  bool operator==(const V6SpinMotion&) const = default;
};
// What the motion does to the points of a column, see v6SpinPredict.
struct V6SpinMotionColumn {
  int32_t x_of_z, y_of_z, z_of_x, z_of_y;  // of M, scaled by 2^24
  std::array<int64_t, 3> shift;            // T + t * V with 24 + F fractional bits, plus a half to round
};
// The same for the encoder, which takes points, as floats, back to the sensor: T + t * V, a and b.
struct V6SpinMotionBack {
  std::array<float, 3> shift;
  float a, b;

  // The point m that the motion takes to p. Without the square of the rotation it would be off by a fraction of a step.
  std::array<float, 3> back(std::array<float, 3> p) const {
    const float x = p[0] - shift[0], y = p[1] - shift[1], z = p[2] - shift[2];
    const float z1 = z + (b * x - a * y);
    const float x1 = x - b * z1, y1 = y + a * z1;
    return {x1, y1, z + (b * x1 - a * y1)};
  }
};
// The time of a column, scaled by 2^20.
constexpr int64_t v6SpinTime(size_t column, size_t width) {
  return ((2 * static_cast<int64_t>(column) + 1 - static_cast<int64_t>(width)) * (int64_t{1} << 20)) /
         static_cast<int64_t>(width);
}

struct V6CosSin {  // scaled by 2^24
  int32_t cos, sin;
};

struct V6SpinRow {
  std::array<int64_t, 3> origin{};     // scaled by 2^12
  std::array<int64_t, 3> direction{};  // D', scaled by 2^30
  bool fitted = true;                  // encoder only: false for the default line of a row with too few points
};
struct V6SpinModel {
  std::vector<int32_t> cos;  // of the azimuth of each column, scaled by 2^24
  std::vector<int32_t> sin;
  std::vector<V6CosSin> cos_sin;  // both, for V6SpinRings4, see setV6SpinCosSin
  std::vector<V6SpinRow> rows;
  int axis = 0;
  std::array<int64_t, 3> centre{};  // T, scaled by 2^12
  bool has_motion = false;          // `motion` is stored, also when all its values are 0
  V6SpinMotion motion;
  std::vector<V6SpinMotionColumn> motion_columns;  // empty without a motion, see setV6SpinMotion
  std::vector<V6SpinMotionBack> motion_back;       // likewise, encoder only, see setV6SpinMotionBack
  std::vector<int32_t> places;                     // of the rings, see V6RingGrid
  int32_t back_step = 0;                           // likewise
  int fraction = kSpinMaxFraction;                 // F
  int scale = 0;                                   // S
  // Encoder only: the distances count the steps in which the sensor measures ranges (or units of its range field).
  // A step can be as short as a quantization step: the coordinates before quantization tell which one it was.
  bool in_steps = false;

  int64_t maxDistance() const {  // |d| below
    return v6SpinMaxDistance(fraction, scale);
  }
  bool empty() const {
    return rows.empty();
  }
  bool hasFrame() const {  // other than that of the sensor
    return axis != 0 || centre != std::array<int64_t, 3>{} || has_motion;
  }
  // The centre in quantization steps, for points as floats.
  std::array<float, 3> centreSteps() const {
    return {
        static_cast<float>(centre[0]) * 0x1p-12f, static_cast<float>(centre[1]) * 0x1p-12f,
        static_cast<float>(centre[2]) * 0x1p-12f};
  }
};

// Fills the cos_sin of a model from its cos and sin: after each change of them.
void setV6SpinCosSin(V6SpinModel& model);
// Fills the motion_columns of a model from its motion and its azimuths: after each change of them.
void setV6SpinMotion(V6SpinModel& model);
// Fills its motion_back, for the encoder: after each change of the motion.
void setV6SpinMotionBack(V6SpinModel& model);

// The origin with the 30 - S fractional bits of d * D', plus the half that makes the shift to M round.
CLOUDINI_FORCE_INLINE int64_t v6SpinRoundedOrigin(int64_t origin, int fraction, int scale) {
  return origin * (int64_t{1} << (18 - scale)) + (int64_t{1} << (29 - fraction - scale));
}

// What is added to the rotated x or y with 24 + F fractional bits, and to z with F, before the shift: the centre and
// a half. The centre adds less than 2^27 to M.z, which stays in int32.
CLOUDINI_FORCE_INLINE int64_t v6SpinShiftXY(int64_t centre, int fraction) {
  return centre * (int64_t{1} << (12 + fraction)) + (int64_t{1} << (23 + fraction));
}
CLOUDINI_FORCE_INLINE int64_t v6SpinShiftZ(int64_t centre, int fraction) {
  return (centre >> (12 - fraction)) + (int64_t{1} << (fraction - 1));
}

// The quantized x, y, z (of the model) predicted for distance d: the one definition the encoder and the decoder share,
// in integers so that every platform computes the same.
CLOUDINI_FORCE_INLINE std::array<int64_t, 3> v6SpinPredict(
    const V6SpinModel& model, size_t row_index, size_t column, int64_t d) {
  const V6SpinRow& row = model.rows[row_index];
  const int f = model.fraction, scale = model.scale;
  const int64_t c = model.cos[column], s = model.sin[column];
  const int64_t mx = (d * row.direction[0] + v6SpinRoundedOrigin(row.origin[0], f, scale)) >> (30 - f - scale);
  const int64_t my = (d * row.direction[1] + v6SpinRoundedOrigin(row.origin[1], f, scale)) >> (30 - f - scale);
  const int64_t mz = (d * row.direction[2] + v6SpinRoundedOrigin(row.origin[2], f, scale)) >> (30 - f - scale);
  if (model.has_motion) {
    const V6SpinMotionColumn& m = model.motion_columns[column];
    return {
        (mx * c - my * s + mz * m.x_of_z + m.shift[0]) >> (24 + f),
        (mx * s + my * c + mz * m.y_of_z + m.shift[1]) >> (24 + f),
        (mz * (int64_t{1} << 24) + mx * m.z_of_x + my * m.z_of_y + m.shift[2]) >> (24 + f)};
  }
  return {
      (mx * c - my * s + v6SpinShiftXY(model.centre[0], f)) >> (24 + f),
      (mx * s + my * c + v6SpinShiftXY(model.centre[1], f)) >> (24 + f), (mz + v6SpinShiftZ(model.centre[2], f)) >> f};
}

// Where the points of a cloud, or of a chunk, are in the grid of the model when a field with the ring tells it. The row
// is the ring. The points of a column, a firing of the sensor, are stored one after the other, in the order of the
// places of their rings: 0 to rows - 1, the rings themselves when these rise. From a point to the next one, with s the
// step from the place of the first to that of the second,
//
//     s <= -back_step          is the next column,
//     s >= rows - back_step    is the column before,
//     any other                is the same column.
//
// So a new column starts where the place does not go up, when back_step is 0. Sensors whose points are stored in the
// order of their times, for example two sensors in one cloud, may swap points of a firing, and of neighbouring firings:
// then back_step is how far the place may go back within a column.
struct V6RingGrid {
  static constexpr int32_t kMaxRings = 1024;

  std::vector<int32_t> row;     // of every point, in [0, kMaxRings), and room for 4 more
  std::vector<int32_t> column;  // likewise
  size_t width = 0;
  size_t height = 0;
  std::vector<int32_t> places;  // of the rings; empty when they are the rings
  int32_t back_step = 0;

  // For V6SpinRings4: the place of every point, and the ring at each place. By their places the points of a firing are
  // neighbours in the tables of the rows, whatever the order of the rings.
  std::vector<int32_t> slot;
  std::vector<int32_t> ring_of_slot;
  const int32_t* slots() const {
    return places.empty() ? row.data() : slot.data();
  }

  // Makes `values`, one of the vectors here, fit for n points, with 0 in the 4 values after them.
  static void resize(std::vector<int32_t>& values, size_t n);

  void setPlaces(const std::vector<int32_t>& places_of_rings, int32_t step);

  // Fills `column` (and `slot`) from `row` for the first n > 0 points, the first of them in column `first`; the columns
  // stay within int32. All the rings must have a place. Returns the first and the last column.
  std::pair<int32_t, int32_t> findColumns(size_t n, int32_t first);
};

// The places of the rings 0 to height - 1 in a firing, found from the points of a cloud, at least one: rings that
// follow each other within a part of a firing are neighbours on a circle.
std::vector<int32_t> findRingPlaces(std::span<const int32_t> rings, size_t height);

#if defined(CLOUDINI_SSE41)
CLOUDINI_FORCE_INLINE __m128i load128(const void* p) {
  return _mm_loadu_si128(static_cast<const __m128i*>(p));
}

// Four vectors of 4 lanes, as the 4 vectors of their lanes 0, 1, 2 and 3.
CLOUDINI_FORCE_INLINE void transpose4(__m128i a, __m128i b, __m128i c, __m128i d, __m128i (&out)[4]) {
  const __m128i ab = _mm_unpacklo_epi32(a, b), ab_high = _mm_unpackhi_epi32(a, b);
  const __m128i cd = _mm_unpacklo_epi32(c, d), cd_high = _mm_unpackhi_epi32(c, d);
  out[0] = _mm_unpacklo_epi64(ab, cd), out[1] = _mm_unpackhi_epi64(ab, cd);
  out[2] = _mm_unpacklo_epi64(ab_high, cd_high), out[3] = _mm_unpackhi_epi64(ab_high, cd_high);
}

// The V6SpinMotionColumns of 4 points.
struct V6SpinMotion4 {
  __m128i x_of_z, y_of_z, z_of_x, z_of_y;
  __m128i shift_even[3], shift_odd[3];  // of the lanes 0 and 2, 1 and 3
  __m128 back_shift[3], a, b;

  void set(const V6SpinMotionColumn* columns, const V6SpinMotionBack* backs, const int32_t* column) {
    const V6SpinMotionColumn* const m[4] = {
        columns + column[0], columns + column[1], columns + column[2], columns + column[3]};
    static_assert(offsetof(V6SpinMotionColumn, z_of_y) == 3 * sizeof(int32_t));
    __m128i factors[4];
    transpose4(load128(m[0]), load128(m[1]), load128(m[2]), load128(m[3]), factors);
    x_of_z = factors[0], y_of_z = factors[1], z_of_x = factors[2], z_of_y = factors[3];
    __m128i xy[4], z[4];
    for (size_t k = 0; k < 4; ++k) {
      xy[k] = load128(m[k]->shift.data());
      z[k] = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(&m[k]->shift[2]));
    }
    shift_even[0] = _mm_unpacklo_epi64(xy[0], xy[2]), shift_odd[0] = _mm_unpacklo_epi64(xy[1], xy[3]);
    shift_even[1] = _mm_unpackhi_epi64(xy[0], xy[2]), shift_odd[1] = _mm_unpackhi_epi64(xy[1], xy[3]);
    shift_even[2] = _mm_unpacklo_epi64(z[0], z[2]), shift_odd[2] = _mm_unpacklo_epi64(z[1], z[3]);
    if (backs) {
      static_assert(offsetof(V6SpinMotionBack, a) == 3 * sizeof(float));
      const V6SpinMotionBack &p = backs[column[0]], &q = backs[column[1]], &r = backs[column[2]], &s = backs[column[3]];
      back_shift[0] = _mm_loadu_ps(p.shift.data()), back_shift[1] = _mm_loadu_ps(q.shift.data());
      back_shift[2] = _mm_loadu_ps(r.shift.data()), a = _mm_loadu_ps(s.shift.data());
      _MM_TRANSPOSE4_PS(back_shift[0], back_shift[1], back_shift[2], a);
      b = _mm_setr_ps(p.b, q.b, r.b, s.b);
    }
  }

  // V6SpinMotionBack::back, with the same operations in the same order.
  CLOUDINI_FORCE_INLINE void back(__m128 (&p)[3]) const {
    const __m128 x = _mm_sub_ps(p[0], back_shift[0]), y = _mm_sub_ps(p[1], back_shift[1]);
    const __m128 z = _mm_sub_ps(p[2], back_shift[2]);
    const __m128 z1 = _mm_add_ps(z, _mm_sub_ps(_mm_mul_ps(b, x), _mm_mul_ps(a, y)));
    p[0] = _mm_sub_ps(x, _mm_mul_ps(b, z1));
    p[1] = _mm_add_ps(y, _mm_mul_ps(a, z1));
    p[2] = _mm_add_ps(z, _mm_sub_ps(_mm_mul_ps(b, p[0]), _mm_mul_ps(a, p[1])));
  }
};

// Finds them for points in given columns: usually all four are in one, and in that of the points before.
class V6SpinMotionLookup {
 public:
  explicit V6SpinMotionLookup(const V6SpinModel& model)
      : columns_(model.motion_columns.data()), backs_(model.motion_back.empty() ? nullptr : model.motion_back.data()) {}

  CLOUDINI_FORCE_INLINE const V6SpinMotion4& at(const int32_t* column) {
    const __m128i four = _mm_loadu_si128(reinterpret_cast<const __m128i*>(column));
    const __m128i differ = _mm_xor_si128(four, last_);
    if (!_mm_testz_si128(differ, differ)) {
      last_ = four;
      found_.set(columns_, backs_, column);
    }
    return found_;
  }
  // `count` columns from `column` on, the last of them again for the rest of the four.
  CLOUDINI_FORCE_INLINE const V6SpinMotion4& from(size_t column, size_t count) {
    const auto first = static_cast<int32_t>(column), last = static_cast<int32_t>(column + count - 1);
    const int32_t four[4] = {first, std::min(first + 1, last), std::min(first + 2, last), std::min(first + 3, last)};
    return at(four);
  }

 private:
  const V6SpinMotionColumn* columns_;
  const V6SpinMotionBack* backs_;  // null in the decoder
  __m128i last_ = _mm_set1_epi32(-1);
  V6SpinMotion4 found_{};
};

// v6SpinPredict of 4 consecutive columns of a row. The even and the odd lanes are computed apart, as 64-bit
// values. SSE4.1 has no arithmetic shift of those. The shift to M needs none: M fits int32, and a logical shift by
// 22 or less gives the same low 32 bits. The shift by 24 + F >= 32 is one of the high halves, as int32.
struct V6SpinPredict4 {
  __m128i shift_m, shift_xy, shift_z_odd, shift_z;
  __m128i add_x, add_y, add_z;

  explicit V6SpinPredict4(const V6SpinModel& model) {
    const int f = model.fraction;
    const int m = 30 - f - model.scale;
    shift_m = _mm_cvtsi32_si128(m);
    shift_xy = _mm_cvtsi32_si128(24 + f - 32);  // of the high halves
    shift_z_odd = _mm_cvtsi32_si128(32 - m);
    shift_z = _mm_cvtsi32_si128(f);
    add_x = _mm_set1_epi64x(v6SpinShiftXY(model.centre[0], f));
    add_y = _mm_set1_epi64x(v6SpinShiftXY(model.centre[1], f));
    add_z = _mm_set1_epi32(static_cast<int32_t>(v6SpinShiftZ(model.centre[2], f)));
  }

  // x, y, z for the distances d and the cos and sin of 4 columns. even(axis) and odd(axis) are the d * D' + O of the
  // lanes 0 and 2, 1 and 3. `motion` is for a model that moves.
  template <bool Moves, typename Even, typename Odd>
  CLOUDINI_FORCE_INLINE void predict(
      __m128i c0, __m128i s0, Even&& even, Odd&& odd, const V6SpinMotion4* motion, __m128i (&out)[3]) const {
    const __m128i c1 = _mm_srli_epi64(c0, 32), s1 = _mm_srli_epi64(s0, 32);
    const __m128i mx0 = _mm_srl_epi64(even(0), shift_m), mx1 = _mm_srl_epi64(odd(0), shift_m);
    const __m128i my0 = _mm_srl_epi64(even(1), shift_m), my1 = _mm_srl_epi64(odd(1), shift_m);
    if constexpr (Moves) {
      const __m128i mz0 = _mm_srl_epi64(even(2), shift_m), mz1 = _mm_srl_epi64(odd(2), shift_m);
      const __m128i one = _mm_set1_epi32(1 << 24);
      const __m128i zx = motion->z_of_x, zy = motion->z_of_y;
      const auto add = [&](size_t k, __m128i xy0, __m128i xy1, __m128i of_z) {  // the products of x and y, and of z
        const __m128i sum0 = _mm_add_epi64(_mm_add_epi64(xy0, _mm_mul_epi32(mz0, of_z)), motion->shift_even[k]);
        const __m128i sum1 =
            _mm_add_epi64(_mm_add_epi64(xy1, _mm_mul_epi32(mz1, _mm_srli_epi64(of_z, 32))), motion->shift_odd[k]);
        out[k] = _mm_sra_epi32(_mm_blend_epi16(_mm_srli_epi64(sum0, 32), sum1, 0xCC), shift_xy);
      };
      add(0, _mm_sub_epi64(_mm_mul_epi32(mx0, c0), _mm_mul_epi32(my0, s0)),
          _mm_sub_epi64(_mm_mul_epi32(mx1, c1), _mm_mul_epi32(my1, s1)), motion->x_of_z);
      add(1, _mm_add_epi64(_mm_mul_epi32(mx0, s0), _mm_mul_epi32(my0, c0)),
          _mm_add_epi64(_mm_mul_epi32(mx1, s1), _mm_mul_epi32(my1, c1)), motion->y_of_z);
      add(2, _mm_add_epi64(_mm_mul_epi32(mx0, zx), _mm_mul_epi32(my0, zy)),
          _mm_add_epi64(_mm_mul_epi32(mx1, _mm_srli_epi64(zx, 32)), _mm_mul_epi32(my1, _mm_srli_epi64(zy, 32))), one);
      return;
    }
    const __m128i mz = _mm_blend_epi16(_mm_srl_epi64(even(2), shift_m), _mm_sll_epi64(odd(2), shift_z_odd), 0xCC);
    auto join = [this](__m128i even, __m128i odd, __m128i add) {
      const __m128i high = _mm_blend_epi16(_mm_srli_epi64(_mm_add_epi64(even, add), 32), _mm_add_epi64(odd, add), 0xCC);
      return _mm_sra_epi32(high, shift_xy);
    };
    out[0] = join(
        _mm_sub_epi64(_mm_mul_epi32(mx0, c0), _mm_mul_epi32(my0, s0)),
        _mm_sub_epi64(_mm_mul_epi32(mx1, c1), _mm_mul_epi32(my1, s1)), add_x);
    out[1] = join(
        _mm_add_epi64(_mm_mul_epi32(mx0, s0), _mm_mul_epi32(my0, c0)),
        _mm_add_epi64(_mm_mul_epi32(mx1, s1), _mm_mul_epi32(my1, c1)), add_y);
    out[2] = _mm_sra_epi32(_mm_add_epi32(mz, add_z), shift_z);
  }
};

struct V6SpinRow4 : V6SpinPredict4 {
  __m128i direction[3];
  __m128i origin[3];

  V6SpinRow4(const V6SpinModel& model, size_t row) : V6SpinPredict4(model) {
    for (size_t axis = 0; axis < 3; ++axis) {
      direction[axis] = _mm_set1_epi32(static_cast<int32_t>(model.rows[row].direction[axis]));
      origin[axis] = _mm_set1_epi64x(v6SpinRoundedOrigin(model.rows[row].origin[axis], model.fraction, model.scale));
    }
  }

  // x, y, z for the distances d of the columns whose cos and sin start at `cos` and `sin`.
  template <bool Moves = false>
  CLOUDINI_FORCE_INLINE void predict(
      const int32_t* cos, const int32_t* sin, __m128i d, __m128i (&out)[3],
      const V6SpinMotion4* motion = nullptr) const {
    const __m128i d1 = _mm_srli_epi64(d, 32);
    V6SpinPredict4::predict<Moves>(
        _mm_loadu_si128(reinterpret_cast<const __m128i*>(cos)), _mm_loadu_si128(reinterpret_cast<const __m128i*>(sin)),
        [&](size_t axis) { return _mm_add_epi64(_mm_mul_epi32(d, direction[axis]), origin[axis]); },
        [&](size_t axis) { return _mm_add_epi64(_mm_mul_epi32(d1, direction[axis]), origin[axis]); }, motion, out);
  }
};

// The same for 4 points of a ring grid. Usually these are neighbours in a column.
class V6SpinRings4 : V6SpinPredict4 {
 public:
  struct Rows {  // the parameters of 4 rows; `odd` lanes are 1 and 3, in the places of 0 and 2
    __m128i direction[3], direction_odd[3];
    __m128i origin_even[3], origin_odd[3];
  };
  struct Points {  // where 4 points are
    __m128i cos, sin;
    const Rows* rows;
  };

  // Made for every chunk: its cost depends on the rows only, as a few bytes can describe millions of columns.
  V6SpinRings4(const V6SpinModel& model, const V6RingGrid& grid)
      : V6SpinPredict4(model), cos_sin_(model.cos_sin.data()) {
    const size_t height = model.rows.size();
    for (size_t r = 0; r < height; ++r) {
      const V6SpinRow& row = model.rows[grid.places.empty() ? r : static_cast<size_t>(grid.ring_of_slot[r])];
      Slot& slot = slots_.emplace_back();
      for (size_t axis = 0; axis < 3; ++axis) {
        slot.direction[axis] = static_cast<int32_t>(row.direction[axis]);
        slot.origin[axis] = v6SpinRoundedOrigin(row.origin[axis], model.fraction, model.scale);
      }
    }
    for (int32_t r = 0; r + 4 <= static_cast<int32_t>(height); ++r) {
      const int32_t slots[4] = {r, r + 1, r + 2, r + 3};
      neighbours_.push_back(rowsOf(slots));
    }
  }

  // Points with these V6RingGrid::slots() and columns, all of them in the grid. `other` is for rows that are no
  // neighbours.
  CLOUDINI_FORCE_INLINE Points locate(const int32_t* slot, const int32_t* column, Rows& other) const {
    Points at;
    const __m128i slots = _mm_loadu_si128(reinterpret_cast<const __m128i*>(slot));
    const __m128i columns = _mm_loadu_si128(reinterpret_cast<const __m128i*>(column));
    const __m128i steps = _mm_sub_epi32(slots, _mm_setr_epi32(0, 1, 2, 3));
    // slots less 0, 1, 2, 3 and columns: the same in all lanes
    const __m128i differ = _mm_or_si128(
        _mm_xor_si128(steps, _mm_shuffle_epi32(steps, 0)), _mm_xor_si128(columns, _mm_shuffle_epi32(columns, 0)));
    if (_mm_testz_si128(differ, differ)) {  // neighbours in a column
      at.rows = &neighbours_[static_cast<size_t>(slot[0])];
      at.cos = _mm_set1_epi32(cos_sin_[static_cast<size_t>(column[0])].cos);
      at.sin = _mm_set1_epi32(cos_sin_[static_cast<size_t>(column[0])].sin);
    } else {
      other = rowsOf(slot);
      at.rows = &other;
      const auto pair = [&](size_t k) {
        return _mm_loadl_epi64(reinterpret_cast<const __m128i*>(&cos_sin_[static_cast<size_t>(column[k])]));
      };
      const __m128 low = _mm_castsi128_ps(_mm_unpacklo_epi64(pair(0), pair(1)));
      const __m128 high = _mm_castsi128_ps(_mm_unpacklo_epi64(pair(2), pair(3)));
      at.cos = _mm_castps_si128(_mm_shuffle_ps(low, high, _MM_SHUFFLE(2, 0, 2, 0)));
      at.sin = _mm_castps_si128(_mm_shuffle_ps(low, high, _MM_SHUFFLE(3, 1, 3, 1)));
    }
    return at;
  }

  template <bool Moves = false>
  CLOUDINI_FORCE_INLINE void predict(
      const Points& at, __m128i d, __m128i (&out)[3], const V6SpinMotion4* motion = nullptr) const {
    const Rows& rows = *at.rows;
    const __m128i d1 = _mm_srli_epi64(d, 32);
    V6SpinPredict4::predict<Moves>(
        at.cos, at.sin,
        [&](size_t axis) { return _mm_add_epi64(_mm_mul_epi32(d, rows.direction[axis]), rows.origin_even[axis]); },
        [&](size_t axis) { return _mm_add_epi64(_mm_mul_epi32(d1, rows.direction_odd[axis]), rows.origin_odd[axis]); },
        motion, out);
  }

 private:
  struct Slot {  // the parameters of a row, as Rows has them
    std::array<int32_t, 4> direction{};
    std::array<int64_t, 4> origin{};
  };

  Rows rowsOf(const int32_t* slot) const {
    const Slot* const all = slots_.data();
    const Slot &a = all[slot[0]], &b = all[slot[1]], &c = all[slot[2]], &d = all[slot[3]];
    Rows rows;
    __m128i direction[4];
    transpose4(load128(&a.direction), load128(&b.direction), load128(&c.direction), load128(&d.direction), direction);
    for (size_t axis = 0; axis < 3; ++axis) {
      rows.direction[axis] = direction[axis];
      rows.direction_odd[axis] = _mm_srli_epi64(direction[axis], 32);
    }
    const auto origins = [](const Slot& first, const Slot& second, __m128i(&out)[3]) {
      const __m128i first_xy = load128(&first.origin[0]), second_xy = load128(&second.origin[0]);
      out[0] = _mm_unpacklo_epi64(first_xy, second_xy);
      out[1] = _mm_unpackhi_epi64(first_xy, second_xy);
      out[2] = _mm_unpacklo_epi64(load128(&first.origin[2]), load128(&second.origin[2]));
    };
    origins(a, c, rows.origin_even);
    origins(b, d, rows.origin_odd);
    return rows;
  }

  const V6CosSin* cos_sin_;  // of the columns, in the model
  std::vector<Slot> slots_;
  std::vector<Rows> neighbours_;  // by the first slot
};
#endif

// How the azimuths of the columns are stored.
enum class V6SpinColumns : uint8_t {
  CosSin = 0,         // cos and sin of each one
  Step = 1,           // a constant step from column to column
  StepResiduals = 2,  // and the difference of each column from it
};
struct V6SpinColumnTable {
  V6SpinColumns kind = V6SpinColumns::CosSin;
  int64_t start = 0;               // the azimuth of column 0, in 2^-32 turns
  int64_t step = 0;                // in 2^-40 turns
  int shift = 0;                   // StepResiduals: the residuals are in units of 2^shift * 2^-32 turns
  std::vector<int64_t> residuals;  // empty without them
};
constexpr int kSpinMaxResidualShift = 24;
constexpr int kSpinMaxOriginShift = 12;  // of the zero bits that are not stored of the parameters of the rows
constexpr int kSpinMaxDirectionShift = 20;

// How the parameters of a model are stored.
struct V6SpinStorage {
  V6SpinColumnTable columns;
  int origin_shift = 0;  // zero bits of every origin and direction
  int direction_shift = 0;
};

// Those of an angle in 2^-32 turns, by linear interpolation in a table (off by up to 3e-7):
// integers, the same on every platform.
V6CosSin v6CosSin(uint32_t angle);

// The columns of `model` (its width is the size of `cos`) from a table that is not CosSin, with its cos_sin and
// motion_columns.
void setV6SpinColumns(const V6SpinColumnTable& table, V6SpinModel& model);

// The tables with a constant step nearest to the columns of a model, one for each of `shifts`: with the residuals in
// units of 2^shift when that is >= 0.
std::vector<V6SpinColumnTable> stepV6SpinColumns(const V6SpinModel& model, std::initializer_list<int> shifts);

// The parameters of the rows rounded to multiples of 2^shift: they stay within the limits.
void roundV6SpinRows(V6SpinModel& model, int origin_shift, int direction_shift);

// Where the fit reads x, y, z of the points of a cloud, and their inverse resolutions.
struct V6SpinInput {
  const uint8_t* points = nullptr;
  size_t point_step = 0;
  std::array<uint32_t, 3> offset{};
  std::array<double, 3> inv_resolution{};
  size_t width = 0;
  size_t height = 0;
  // The distance of every point when a field of the cloud gives it (0 without a return), else empty: then d is
  // the distance along the line, in quantization steps.
  std::span<const int64_t> distance;
};

// Fits the model to an organized cloud. False (and no model) when the cloud has no usable points. Without a field
// for the distances, `in_steps` is another model of the cloud, whose distances count the range steps of the sensor;
// empty when it finds no such steps. When more than half of the points are off the first model by more than a
// quantization step, `other_frame` is one with another axis or centre, or with a motion, and `other_in_steps` the same
// with range steps; else both are empty. When the points are much nearer to that one, `model` and `in_steps` are empty.
bool FitV6SpinModel(
    const V6SpinInput& input, V6SpinModel& model, V6SpinModel* in_steps = nullptr, V6SpinModel* other_frame = nullptr,
    V6SpinModel* other_in_steps = nullptr);

// The azimuths of the columns, and the motion if it has one, of another cloud of the same sensor, of any width, for the
// rows of `model`: a sensor that does not lock its rotation, or that moves, has others in every cloud. Much faster than
// a fit. False when the cloud has no usable points; the model is then not usable either. `grid` tells where the points
// are when they are not stored row by row. The x, y, z of `input` are those of the model, see v6SpinCoordinate. The
// cos_sin and motion_columns are left to setV6SpinColumns, which the caller needs for the azimuths as they are stored.
bool RefitV6SpinColumns(const V6SpinInput& input, V6SpinModel& model, const V6RingGrid* grid = nullptr);

}  // namespace Cloudini::detail
