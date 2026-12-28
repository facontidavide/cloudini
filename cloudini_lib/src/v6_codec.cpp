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

#include "v6_codec.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numeric>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>

#include "byte_planes.hpp"
#include "cloudini_lib/encoding_utils.hpp"
#include "cloudini_lib/field_encoder.hpp"
#include "codec_common.hpp"
#include "simd.hpp"
#include "v5_codec.hpp"
#include "v6_spin_model.hpp"
#include "varint_block.hpp"

namespace Cloudini::detail {

//==========================================================================================
// V6: geometry predicted from the best neighbour, invalid-point mask, one stream per field.
//
// Stage 1 of a chunk of n points:
//   geometry section   u8 mode (V6GeometryMode):
//                        Raw: the x, y and z FLOAT32 columns, n values each.
//                        Predicted: u8 predictor (V6Predictor), uvarint lag K, u8 mask kind (V6MaskKind),
//                          [ceil(n / 8) validity bytes, LSB first, when there is a mask; version 7: the bits after
//                          the last point are 0],
//                          [version 7: u8 planes, bit k set when stream k is stored as byte planes, see
//                          byte_planes.hpp; bits 3 to 7 are reserved, 0],
//                          uvarint size of the x stream, uvarint size of the y stream,
//                          then the x, y and z streams: one varint per valid point (encodeVarint64,
//                          0 = NaN), the residual of the quantized value against the prediction. For the
//                          predictions a NaN has the value predicted for it, and an invalid point that of the point
//                          before it, 0 at the start.
//                        Spin (version 7 or newer): predictor, lag and mask as above, for the distances;
//                          u8 1 + the index of the integer field whose values are the distances, 0 for none:
//                          the field has no integer section in this chunk, and is 0 at every invalid point;
//                          [uvarint g when there is a field: d is g times the value v that its stream codes];
//                          u8 flags: bit 0, the parameters of the model follow (the first chunk with this mode, and
//                          no other: a message has at most one model);
//                          bit 1, the d stream is stored as byte planes; bit 2, the row of every point is its ring, not
//                          given by the size of the cloud: in all the chunks with this mode, or in none; bits 3 to 7
//                          are reserved, 0;
//                          [with bit 2: u8 1 + the index of the field with the ring, which has no other section in this
//                          chunk: an integer of up to 32 bits, or a FLOAT32 with a resolution, whose quantized values
//                          are the rings; u8 predictor (V6Predictor); uvarint column of the
//                          first point of the chunk; and the rings of all the points as in a column section. They give
//                          the columns of the others, see "Columns from rings"];
//                          [uvarint width, uvarint height, u8 fraction, u8 scale (V6SpinModel), u8 origin shift,
//                          u8 direction shift, u8 kind of the azimuths (bits 0 and 1: V6SpinColumns, 3 is reserved;
//                          bit 2: a frame other than that of the sensor; bit 3, only with bit 2: a motion; bit 4, only
//                          with rings: places of the rings; bits 5 to 7 are reserved, 0), then encodeVarint64 of the
//                          azimuths (CosSin: cos of the columns, as second differences, sin likewise; Step: the first
//                          azimuth in 2^-32 turns, the step in 2^-40 turns; StepResiduals: the same, a u8 shift, and a
//                          residual per column), the origins (3 per row) and the directions (3 per row), without
//                          their shift; with bit 2: u8 axis (V6SpinModel; 0, 1 or 2), and the centre T, 3 values; with
//                          bit 3: the V6SpinMotion, V (3 values) and then w0 and w1 (2 each); with bit 4: uvarint
//                          back_step, and a uvarint place per row (V6RingGrid), each number from 0 to height - 1 once],
//                          uvarint size of the d stream, then three streams: d (or v), one varint per valid point (the
//                          residual against the predictor as in a column section that codes only the valid points,
//                          see "Predictors of the columns"); the corrections
//                          e = q - v6SpinPredict, in the x, y, z of the model (see v6SpinCoordinate), one byte per
//                          valid point, (ex + 1) + 3 (ey + 1) + 9 (ez + 1) when all three are in [-1, 1], else
//                          kV6SpinEscape; and ex, ey, ez of each escaped point as varints.
//   listed fields      (version 7) uvarint, bit k set when field 3 + k is in a section of its own at the end of the
//                        chunk, and in none of the next two. The bits are for the fields 3 to 66; the encoder lists
//                        only fields with an index below kMaxListedFields.
//   regular columns    every other field that is not an integer of 16 to 64 bits, in field order. A FLOAT32 field with
//                        a resolution: u8 mode, then the raw values (0), or one residual stream with the Previous
//                        predictor (1). Any other field: its V4 field encoder run over the points.
//   integer sections   the V5 adaptive sections of the other integer fields, in field order.
//   column sections    (version 7) one per listed field, in any order: u8 index of the field, u8 coding
//                        (the kColumn* constants), then a varint per coded point, the residual of the value (an integer
//                        of 16 or 32 bits, or the quantized float) against the predictor, modulo 2^32. The coded points
//                        are all, or with kColumnValidOnly those that the mask of the chunk has as valid: the field is 0
//                        at the others.
//
// Predictors of the columns: as for x, y, z, with the lag K of the geometry header (0 with raw geometry, which leaves
// Previous and SecondOrder), but Median works in rows of K values, see v7MedianRows. A point that is not coded has, for
// the predictions of the next ones, the value predicted for it; but with SecondOrder the value before it, 0 at the
// start. So SecondOrder predicts no change after such a point: of 10, 12, not coded, 14 the last residual is 2.
//
// The spin section has the fields of the distances and of the rings as 1 + index in a u8: only the fields 3 to 254 can
// be these.
//
// The decoder rejects a message with a reserved bit or value, or with a number beyond the limits in v6_spin_model.hpp.
// In version 7 also: a second model, chunks with rows from the rings and from the size of the cloud, validity bits after
// the last point of a chunk, and kColumnValidOnly in a chunk without a mask.
//
// The prediction of the spin model, in integers: >> rounds down, / towards 0, and every product and sum is exact (the
// limits keep them in 64 bits) but where "modulo" is said. F is the fraction, S the scale; O, D, T, V, w0, w1 are the
// stored numbers, O and D times 2^ their shift. For a point in row r and column c of W, with distance d:
//
//   azimuth   Step: A = start + ((step * c modulo 2^64) >> 8) modulo 2^32, in 2^-32 turns; the product is unsigned, and
//             so is its shift. StepResiduals: plus residual[c] * 2^shift, modulo 2^32.
//             sine(A) = (s[i] + (((s[i + 1] - s[i]) * f) >> 20) + 32) >> 6, scaled by 2^24, with i = A >> 20, f = A
//             modulo 2^20, and s[k] = sin(2 pi k / 4096) * 2^30 rounded to the nearest. cosine(A) = sine(A + 2^30).
//             CosSin: the cosines and the sines are stored, scaled by 2^24.
//   line      M[k] = (d * D[r][k] + O[r][k] * 2^(18 - S) + 2^(29 - F - S)) >> (30 - F - S), k = 0, 1, 2
//   turn      with C, s the cosine and the sine of the column, and R = 2^(23 + F):
//             x = (M[0] * C - M[1] * s + T[0] * 2^(12 + F) + R) >> (24 + F)
//             y = (M[0] * s + M[1] * C + T[1] * 2^(12 + F) + R) >> (24 + F)
//             z = (M[2] * 2^24 + T[2] * 2^(12 + F) + R) >> (24 + F)
//   motion    with the flag, t = ((2 c + 1 - W) * 2^20) / W, and
//             a = w0[0] + ((t * w1[0]) >> 20), b = w0[1] + ((t * w1[1]) >> 20), T'[k] = T[k] + ((t * V[k]) >> 20):
//             x = (M[0] * C - M[1] * s + M[2] * (b >> 6) + T'[0] * 2^(12 + F) + R) >> (24 + F)
//             y = (M[0] * s + M[1] * C - M[2] * (a >> 6) + T'[1] * 2^(12 + F) + R) >> (24 + F)
//             z = (M[2] * 2^24 + M[0] * ((a * s - b * C) >> 30) + M[1] * ((a * C + b * s) >> 30)
//                  + T'[2] * 2^(12 + F) + R) >> (24 + F)
//             The motion of zeros gives what no motion gives.
//   axis      x, y, z are the coordinates axis, (axis + 1) % 3 and (axis + 2) % 3 of the cloud.
//
// Without rings the point i of the cloud is in row i / W and column i % W.
// Columns from rings: the row of a point is its ring, and its place is that of the ring, or the ring itself when the
// model stores no places. The first point of a chunk is in the column that the chunk gives, whatever the chunk before.
// For each next one, with s its place less that of the point before it in the chunk: s <= -back_step is one column
// more, else s >= height - back_step one column less, else it is the same column. Without places back_step is 0, and
// no column is one less. Points without a valid position count as the others. Every ring must be below the height of
// the model, and every column in [0, W).
//
// Memory of the decoder: a few bytes can describe all the columns of a spin model (Step), so a model is accepted only
// when the caller has room for every point of the cloud that is left, and has at most as many columns as the cloud has
// points (half of that without rings: at least 2 rows). A column takes 16 bytes, and 40 more with a motion: at most 56
// bytes per point of the cloud. What is made again for every chunk depends on the rows, not on the columns. Every other
// value of the model takes a byte of the message at least.
//
// Quantized value q = round(v / resolution): in float precision (as V4) while |q| < 2^22, in double
// precision beyond. The decoder reconstructs float(double(q) * resolution).
namespace {

//------------------------------------------------------------------------------------------
// Format

enum class V6GeometryMode : uint8_t { Raw = 0, Predicted = 1, Spin = 2 };
enum class V6Predictor : uint8_t { Previous = 0, LagK = 1, Median = 2, SecondOrder = 3 };
enum class V6MaskKind : uint8_t { None = 0, NaN = 1, Zero = 2 };

constexpr bool v6UsesLag(V6Predictor p) {
  return p == V6Predictor::LagK || p == V6Predictor::Median;
}

// The predictors in the order in which they are tried: a later one must be better.
constexpr V6Predictor kV6Predictors[] = {
    V6Predictor::Previous, V6Predictor::SecondOrder, V6Predictor::LagK, V6Predictor::Median};

// The predictor, or Previous when the lag does not fit n points.
constexpr V6Predictor usableV6Predictor(V6Predictor predictor, size_t lag, size_t n) {
  return v6UsesLag(predictor) && (lag < 2 || lag + 1 >= n) ? V6Predictor::Previous : predictor;
}

constexpr auto kNoPrediction = static_cast<V6Predictor>(0xFF);  // not stored: for columns of residuals

constexpr size_t kV6GeometryFields = 3;
constexpr size_t kV6MaxLag = 2100;
// The predictor of a chunk is chosen on its first kV6ProbePoints points, but in version 7 on all of them: the rows of
// a lidar differ.
constexpr size_t kV6ProbePoints = 4096;
// The correction byte of a point whose corrections have varints of their own.
constexpr uint8_t kV6SpinEscape = 27;
// Residuals of the azimuths that are fitted to every cloud: in units of 2^12 * 2^-32 turns, 6 microradians.
constexpr int kRefitColumnsShift = 12;
// Flags of a spin section.
constexpr uint8_t kSpinHasParameters = 1;
constexpr uint8_t kSpinPlanes = 2;
constexpr uint8_t kSpinRings = 4;
// Of the parameters of a spin model, with the kind of its azimuths: an axis and a centre, a V6SpinMotion, and the
// places of the rings.
constexpr uint8_t kSpinHasFrame = 4;
constexpr uint8_t kSpinHasMotion = 8;
constexpr uint8_t kSpinHasPlaces = 16;
// Coding of a column section (version 7): the predictor, and these flags; the others are reserved, 0.
constexpr uint8_t kColumnPredictor = 3;
constexpr uint8_t kColumnValidOnly = 4;  // the points without a valid position are 0 and not coded
constexpr uint8_t kColumnPlanes = 8;     // stored as byte planes
constexpr uint8_t kColumnCodings = 15;
// Quantized values beyond this magnitude make the chunk store its geometry raw.
constexpr double kV6MaxQuantized = 1125899906842624.0;  // 2^50
// Values that quantize within this magnitude are quantized in float precision, as the V4 FloatN
// encoder does (error below one resolution step); larger ones in double precision.
constexpr float kV6FloatQuantized = 4194304.0f;  // 2^22
// Fields with a larger resolution (or a NaN one) are not V6-coded, so that no decoded value, even from a
// corrupted stream, leaves the float range.
constexpr float kV6MaxResolution = 1e18f;

bool isV6Resolution(const std::optional<float>& resolution) {
  return resolution && *resolution > 0.0f && *resolution < kV6MaxResolution;
}

// FLOAT32 fields with a resolution after x, y, z (e.g. intensity): coded like one geometry axis, with the
// Previous predictor, in a column of their own.
bool isV6FloatColumn(const EncodingInfo& info, size_t index) {
  const auto& field = info.fields[index];
  return index >= kV6GeometryFields && field.type == FieldType::FLOAT32 && isV6Resolution(field.resolution);
}

// The largest of the rings, a huge number when one is negative.
uint32_t highestRing(const std::vector<int32_t>& rings) {
  uint32_t highest = 0;
  for (const int32_t ring : rings) {
    highest = std::max(highest, static_cast<uint32_t>(ring));
  }
  return highest;
}

// The fields that can have a column section (version 7).
bool isV7Column(const EncodingInfo& info, size_t index) {
  const auto& field = info.fields[index];
  return isV6FloatColumn(info, index) ||
         (index >= kV6GeometryFields && IsAdaptiveIntType(field.type) && SizeOf(field.type) <= 4);
}

// The fields that can have the rings of a spin section: any integer of up to 32 bits, or a float with a resolution,
// whose quantized values are the rings.
bool isV7RingField(const EncodingInfo& info, size_t index) {
  const FieldType type = info.fields[index].type;
  return index >= kV6GeometryFields &&
         ((type >= FieldType::INT8 && type <= FieldType::UINT32) || isV6FloatColumn(info, index));
}

// The fields that can have the distances of a spin section.
bool isV7RangeField(const EncodingInfo& info, size_t index) {
  return IsAdaptiveIntType(info.fields[index].type);
}

// The fields after x, y, z that are not V5 adaptive integer sections: float columns and V4-coded fields.
bool isV6RegularField(const EncodingInfo& info, size_t index) {
  return index >= kV6GeometryFields && !IsAdaptiveIntType(info.fields[index].type);
}

// Offsets and resolutions of x, y, z.
struct V6Geometry {
  std::array<uint32_t, 3> offset{};
  std::array<float, 3> resolution{};
  std::array<double, 3> inv_resolution{};
  std::array<float, 3> inv_resolution_f{};
  bool contiguous = false;  // x, y, z at consecutive offsets, 16 bytes readable from x within the point
};

V6Geometry makeV6Geometry(const EncodingInfo& info) {
  V6Geometry geometry;
  geometry.contiguous = info.fields[1].offset == info.fields[0].offset + 4 &&
                        info.fields[2].offset == info.fields[0].offset + 8 &&
                        info.fields[0].offset + 16 <= info.point_step;
  for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
    geometry.offset[axis] = info.fields[axis].offset;
    geometry.resolution[axis] = *info.fields[axis].resolution;
    geometry.inv_resolution[axis] = 1.0 / static_cast<double>(geometry.resolution[axis]);
    geometry.inv_resolution_f[axis] = 1.0f / geometry.resolution[axis];
  }
  return geometry;
}

float readF32(const uint8_t* ptr) {
  float value;
  std::memcpy(&value, ptr, sizeof(value));
  return value;
}

// Header of the geometry section (see the layout above). For a predicted chunk, `valid_bits` holds the
// validity bits when there is a mask, and `stream_bytes` the sizes of the x and y streams.
struct V6GeometryHeader {
  V6GeometryMode mode = V6GeometryMode::Raw;
  V6Predictor predictor = V6Predictor::Previous;
  size_t lag = 0;
  V6MaskKind mask = V6MaskKind::None;
  std::span<const uint8_t> valid_bits;
  std::array<size_t, 2> stream_bytes{};
  uint8_t planes = 0;  // the streams stored as byte planes, bits 0 to 2
};

void appendBytes(BufferView& out, const uint8_t* data, size_t size) {
  if (out.size() < size) {
    throw std::runtime_error("V6: output buffer full");
  }
  std::memcpy(out.data(), data, size);
  out.trim_front(size);
}

void appendV6GeometryHeader(const V6GeometryHeader& header, uint8_t version, BufferView& out) {
  appendByte(out, static_cast<uint8_t>(header.mode));
  if (header.mode == V6GeometryMode::Raw) {
    return;
  }
  appendByte(out, static_cast<uint8_t>(header.predictor));
  appendUVarint(header.lag, out);
  appendByte(out, static_cast<uint8_t>(header.mask));
  if (header.mask != V6MaskKind::None) {
    appendBytes(out, header.valid_bits.data(), header.valid_bits.size());
  }
  if (header.mode == V6GeometryMode::Spin) {
    return;  // the caller writes the rest
  }
  if (version >= 7) {
    appendByte(out, header.planes);
  }
  appendUVarint(header.stream_bytes[0], out);
  appendUVarint(header.stream_bytes[1], out);
}

// Reads the header of the geometry section of a chunk of n points, and checks it.
V6GeometryHeader readV6GeometryHeader(ConstBufferView& input, size_t n, uint8_t version) {
  V6GeometryHeader header;
  uint8_t byte = 0;
  decode(input, byte);
  if (byte > static_cast<uint8_t>(version >= 7 ? V6GeometryMode::Spin : V6GeometryMode::Predicted)) {
    throw std::runtime_error("V6: unknown geometry mode");
  }
  header.mode = static_cast<V6GeometryMode>(byte);
  if (header.mode == V6GeometryMode::Raw) {
    return header;
  }
  decode(input, byte);
  if (byte > static_cast<uint8_t>(V6Predictor::SecondOrder)) {
    throw std::runtime_error("V6: unknown predictor");
  }
  header.predictor = static_cast<V6Predictor>(byte);
  // a lag beyond the chunk is the same as n + 1: no point has a neighbour that far back
  header.lag = static_cast<size_t>(std::min<uint64_t>(readUVarint(input), n + 1));
  if (v6UsesLag(header.predictor) && header.lag == 0) {  // a point would be predicted from itself
    throw std::runtime_error("V6: predictor with a lag of 0");
  }
  decode(input, byte);
  if (byte > static_cast<uint8_t>(V6MaskKind::Zero)) {
    throw std::runtime_error("V6: unknown mask kind");
  }
  header.mask = static_cast<V6MaskKind>(byte);
  if (header.mask != V6MaskKind::None) {
    const size_t mask_bytes = (n + 7) / 8;
    if (input.size() < mask_bytes) {
      throw std::runtime_error("V6: truncated validity mask");
    }
    header.valid_bits = {input.data(), mask_bytes};
    if (version >= 7 && n % 8 != 0 && (header.valid_bits.back() >> (n % 8)) != 0) {
      throw std::runtime_error("V7: validity bits beyond the points of the chunk");
    }
    input.trim_front(mask_bytes);
  }
  if (header.mode == V6GeometryMode::Spin) {
    return header;  // the rest is read by decodeV6SpinSection
  }
  if (version >= 7) {
    decode(input, header.planes);
    if (header.planes > 7) {
      throw std::runtime_error("V7: unknown stream layout");
    }
  }
  const uint64_t x_bytes = readUVarint(input);
  const uint64_t y_bytes = readUVarint(input);
  if (x_bytes > input.size() || y_bytes > input.size() - x_bytes) {
    throw std::runtime_error("V6: geometry stream sizes exceed the chunk");
  }
  header.stream_bytes = {static_cast<size_t>(x_bytes), static_cast<size_t>(y_bytes)};
  return header;
}

// n FLOAT32 values of a field, copied bit-exact.
void appendRawFloatColumn(BufferView& out, const uint8_t* points, size_t point_step, size_t offset, size_t n) {
  if (out.size() < n * sizeof(float)) {
    throw std::runtime_error("V6: output buffer full");
  }
  for (size_t i = 0; i < n; ++i) {
    std::memcpy(out.data() + i * sizeof(float), points + i * point_step + offset, sizeof(float));
  }
  out.trim_front(n * sizeof(float));
}

void readRawFloatColumn(ConstBufferView& input, uint8_t* points, size_t point_step, uint32_t offset, size_t n) {
  if (input.size() < n * sizeof(float)) {
    throw std::runtime_error("V6: truncated raw column");
  }
  if (offset != kDecodeButSkipStore) {
    for (size_t i = 0; i < n; ++i) {
      std::memcpy(points + i * point_step + offset, input.data() + i * sizeof(float), sizeof(float));
    }
  }
  input.trim_front(n * sizeof(float));
}

//------------------------------------------------------------------------------------------
// Prediction, shared by the encoder and the decoder

inline int64_t wrapV6(uint64_t value) {
  return static_cast<int64_t>(value);
}

// Prediction of value i of one axis from the values already reconstructed (`history`, same axis only). The
// arithmetic wraps around: values decoded from a corrupted stream can be anywhere in the int64 range (the
// encoder's values stay below 2^50, where wrapping never happens). Interior: i >= lag + 2 is guaranteed,
// so the boundary tests fold away. T: int64_t, or int32_t for the encoder's block coder.
template <V6Predictor P, bool Interior = false, typename T = int64_t>
CLOUDINI_FORCE_INLINE int64_t v6Predict(const T* history, size_t i, size_t lag) {
  if constexpr (P == kNoPrediction) {
    return 0;
  }
  const int64_t previous = (Interior || i >= 1) ? history[i - 1] : 0;
  if constexpr (P == V6Predictor::Previous) {
    return previous;
  } else if constexpr (P == V6Predictor::LagK) {
    return (Interior || i >= lag) ? history[i - lag] : previous;
  } else if constexpr (P == V6Predictor::Median) {
    if (!Interior && i <= lag) {
      return previous;
    }
    // LOCO-I median edge detector
    const int64_t left = previous, up = history[i - lag], up_left = history[i - lag - 1];
    const int64_t high = std::max(left, up), low = std::min(left, up);
    if constexpr (sizeof(T) == 4) {  // no overflow: the same value without branches, which are hard to predict
      return std::max(low, std::min(high, left + up - up_left));
    }
    return up_left >= high ? low : (up_left <= low ? high : wrapV6(uint64_t(left) + uint64_t(up) - uint64_t(up_left)));
  } else {
    return (Interior || i >= 2) ? wrapV6(2 * uint64_t(previous) - uint64_t(history[i - 2])) : previous;
  }
}

// Calls f(std::integral_constant<V6Predictor, P>{}) with the predictor known at run time.
template <typename F>
decltype(auto) withV6Predictor(V6Predictor predictor, F&& f) {
  switch (predictor) {
    case V6Predictor::Previous:
      return f(std::integral_constant<V6Predictor, V6Predictor::Previous>{});
    case V6Predictor::LagK:
      return f(std::integral_constant<V6Predictor, V6Predictor::LagK>{});
    case V6Predictor::Median:
      return f(std::integral_constant<V6Predictor, V6Predictor::Median>{});
    default:
      return f(std::integral_constant<V6Predictor, V6Predictor::SecondOrder>{});
  }
}

// The same for the mask kind.
template <typename F>
decltype(auto) withV6Mask(V6MaskKind mask, F&& f) {
  switch (mask) {
    case V6MaskKind::None:
      return f(std::integral_constant<V6MaskKind, V6MaskKind::None>{});
    case V6MaskKind::NaN:
      return f(std::integral_constant<V6MaskKind, V6MaskKind::NaN>{});
    default:
      return f(std::integral_constant<V6MaskKind, V6MaskKind::Zero>{});
  }
}

// Prediction in the column sections (version 7): values of 32 bits, all arithmetic modulo 2^32, in rows of `lag` values
// from the start of the chunk, so that several rows can be decoded in the same loop. As v6Predict, except that Median
// predicts the first value of a row from the one above it.
inline int32_t v7Add(int32_t a, int32_t b) {
  return static_cast<int32_t>(static_cast<uint32_t>(a) + static_cast<uint32_t>(b));
}

inline int32_t v7Residual(int32_t value, int64_t prediction) {
  return static_cast<int32_t>(static_cast<uint32_t>(value) - static_cast<uint32_t>(static_cast<uint64_t>(prediction)));
}

inline int32_t v7Median(int32_t left, int32_t up, int32_t up_left) {
  const int32_t clamped = std::max(std::min(left, up), std::min(std::max(left, up), up_left));
  return static_cast<int32_t>(static_cast<uint32_t>(left) + static_cast<uint32_t>(up) - static_cast<uint32_t>(clamped));
}

// Shorter rows are decoded one value at a time, which is slow: the encoder does not use Median for them.
constexpr size_t kV7MinMedianRow = 16;

// Runs over the values of a column with the Median predictor. Decoding (Fill = false), h = prediction + in. In the
// encoder (Fill = true), h = in for the valid points and the prediction for the others; h may be `in`. An invalid
// point has the residual 0 when it is decoded, so it gets the same value.
template <bool Fill>
void v7MedianRows(const int32_t* in, const uint8_t* valid, size_t n, size_t lag, int32_t* h) {
  const auto value = [&](size_t i, int32_t prediction) {
    if constexpr (Fill) {
      return valid[i] ? in[i] : prediction;
    }
    return v7Add(prediction, in[i]);
  };
  const auto row_part = [&](size_t row, size_t column, size_t end) {  // of a row after the first one
    for (; column < end; ++column) {
      const size_t i = row + column;
      h[i] = value(i, column == 0 ? h[i - lag] : v7Median(h[i - 1], h[i - lag], h[i - lag - 1]));
    }
  };
  int32_t previous = 0;
  for (size_t i = 0; i < std::min(n, lag); ++i) {
    h[i] = previous = value(i, previous);
  }
  size_t row = lag;
#if defined(CLOUDINI_SSE41)
  // 4 rows at a time, each one column behind the row above it: the lane of a row then has all its neighbours in the
  // two steps before.
  const auto load = [](const int32_t* p) { return _mm_loadu_si128(reinterpret_cast<const __m128i*>(p)); };
  const auto store = [](int32_t* p, __m128 v) { _mm_storeu_si128(reinterpret_cast<__m128i*>(p), _mm_castps_si128(v)); };
  for (; lag >= kV7MinMedianRow && row + 4 * lag <= n && g_block_decoders; row += 4 * lag) {
    for (size_t k = 0; k < 4; ++k) {
      row_part(row + k * lag, 0, 4 - k);
    }
    const auto lanes = [&](size_t column) {  // of the 4 rows, the first one at `column`
      return _mm_setr_epi32(
          h[row + column], h[row + lag + column - 1], h[row + 2 * lag + column - 2], h[row + 3 * lag + column - 3]);
    };
    // the first step is for the columns 4, 3, 2, 1: `left` is one column before, `up_left` one before that
    __m128i left = lanes(3);
    __m128i up_left = _mm_setr_epi32(h[row - lag + 3], h[row + 2], h[row + lag + 1], h[row + 2 * lag]);
    size_t column = 4;
    for (; column + 4 <= lag; column += 4) {
      const __m128i above = load(h + row - lag + column);
      __m128 x[4], v[4];
      for (size_t k = 0; k < 4; ++k) {
        const size_t i = row + k * lag + column - k;
        x[k] = _mm_castsi128_ps(load(in + i));
        if constexpr (Fill) {
          int32_t four;
          std::memcpy(&four, valid + i, sizeof(four));
          v[k] = _mm_castsi128_ps(_mm_cmpgt_epi32(_mm_cvtepu8_epi32(_mm_cvtsi32_si128(four)), _mm_setzero_si128()));
        }
      }
      _MM_TRANSPOSE4_PS(x[0], x[1], x[2], x[3]);
      if constexpr (Fill) {
        _MM_TRANSPOSE4_PS(v[0], v[1], v[2], v[3]);
      }
      const auto step = [&](size_t k, __m128i above_lane3) {
        const __m128i up = _mm_alignr_epi8(left, above_lane3, 12);
        const __m128i low = _mm_min_epi32(left, up), high = _mm_max_epi32(left, up);
        const __m128i clamped = _mm_max_epi32(low, _mm_min_epi32(high, up_left));
        const __m128i prediction = _mm_sub_epi32(_mm_add_epi32(left, up), clamped);
        if constexpr (Fill) {
          left = _mm_castps_si128(_mm_blendv_ps(_mm_castsi128_ps(prediction), x[k], v[k]));
        } else {
          left = _mm_add_epi32(prediction, _mm_castps_si128(x[k]));
        }
        up_left = up;
        x[k] = _mm_castsi128_ps(left);
      };
      step(0, _mm_slli_si128(above, 12));
      step(1, _mm_slli_si128(above, 8));
      step(2, _mm_slli_si128(above, 4));
      step(3, above);
      _MM_TRANSPOSE4_PS(x[0], x[1], x[2], x[3]);
      for (size_t k = 0; k < 4; ++k) {
        store(h + row + k * lag + column - k, x[k]);
      }
    }
    for (size_t k = 0; k < 4; ++k) {
      row_part(row + k * lag, column - k, lag);
    }
  }
#endif
  for (; row < n; row += lag) {
    row_part(row, 0, std::min(lag, n - row));
  }
}

// Value of a quantized step. While q is exact in a float, float(q) * resolution gives the same bits (the
// double product of two floats is exact, and both round it once), so the double product costs nothing more.
// Defined for every q: V6 resolutions are below kV6MaxResolution, so |q * res| < 2^63 * 1e18 < FLT_MAX.
inline float v6Reconstruct(int64_t q, double resolution) {
  return static_cast<float>(static_cast<double>(q) * resolution);
}

//------------------------------------------------------------------------------------------
// Encoder: quantization

// x, y, z of one point quantized in float precision (the same values as quantizeV6Chunk). Bits 0-2 of
// `nan` / `zero` flag the NaN / 0.0f axes.
struct V6PointQuantized {
  alignas(16) int32_t q[4];
  int nan;
  int zero;
};

#if defined(CLOUDINI_SSE41)
// The int32 of 4 values that are already integers, below 2^31 in magnitude.
CLOUDINI_FORCE_INLINE __m128i roundedToInt32x4(__m128 v) {
#if defined(__aarch64__)
  // sse2neon's _mm_cvtps_epi32 calls fegetround() and patches out-of-range lanes: neither is needed here
  return vreinterpretq_s64_s32(vcvtnq_s32_f32(v));
#else
  return _mm_cvtps_epi32(v);
#endif
}

// x, y, z of a point in lanes 0-2, 0 in lane 3.
CLOUDINI_FORCE_INLINE __m128 loadV6Xyz(const V6Geometry& geometry, const uint8_t* point) {
  if (geometry.contiguous) {
    const __m128 xyzw = _mm_loadu_ps(reinterpret_cast<const float*>(point + geometry.offset[0]));
    return _mm_blend_ps(xyzw, _mm_setzero_ps(), 0x8);
  }
  return _mm_setr_ps(
      readF32(point + geometry.offset[0]), readF32(point + geometry.offset[1]), readF32(point + geometry.offset[2]),
      0.0f);
}
#endif

// false when a value is infinite or quantizes beyond kV6FloatQuantized.
CLOUDINI_FORCE_INLINE bool quantizeV6Point(const V6Geometry& geometry, const uint8_t* point, V6PointQuantized& out) {
#if defined(CLOUDINI_SSE41)
  const __m128 v = loadV6Xyz(geometry, point);
  const __m128 inv =
      _mm_setr_ps(geometry.inv_resolution_f[0], geometry.inv_resolution_f[1], geometry.inv_resolution_f[2], 0.0f);
  const __m128 scaled = _mm_round_ps(_mm_mul_ps(v, inv), _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
  const __m128 magnitude = _mm_andnot_ps(_mm_set1_ps(-0.0f), scaled);
  const __m128 is_nan = _mm_cmpunord_ps(v, v);
  // Not below the limit. That includes a NaN product of a value that is not NaN: 0 times the infinite
  // inverse of a resolution below 1 / FLT_MAX, which the double-precision path quantizes to 0.
  if (_mm_movemask_ps(_mm_andnot_ps(is_nan, _mm_cmpnlt_ps(magnitude, _mm_set1_ps(kV6FloatQuantized)))) != 0) {
    return false;
  }
  out.nan = _mm_movemask_ps(is_nan) & 7;
  out.zero = _mm_movemask_ps(_mm_cmpeq_ps(v, _mm_setzero_ps())) & 7;
  _mm_store_si128(reinterpret_cast<__m128i*>(out.q), roundedToInt32x4(_mm_andnot_ps(is_nan, scaled)));
  return true;
#else
  out.nan = 0;
  out.zero = 0;
  for (size_t axis = 0; axis < 3; ++axis) {
    const float v = readF32(point + geometry.offset[axis]);
    const float scaled = std::nearbyint(v * geometry.inv_resolution_f[axis]);
    if (std::isnan(v)) {
      out.nan |= 1 << axis;
      out.q[axis] = 0;
      continue;
    }
    if (!(std::fabs(scaled) < kV6FloatQuantized)) {
      return false;
    }
    out.zero |= (v == 0.0f) << axis;
    out.q[axis] = static_cast<int32_t>(scaled);
  }
  return true;
#endif
}

// Mask kind of a chunk: the more frequent of all-NaN and all-zero points, None when there are neither.
V6MaskKind scanV6MaskKind(const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t n) {
  size_t nan_points = 0, zero_points = 0;
  for (size_t i = 0; i < n; ++i) {
    const uint8_t* point = points + i * point_step;
#if defined(CLOUDINI_SSE41)
    const __m128 v = loadV6Xyz(geometry, point);
    nan_points += (_mm_movemask_ps(_mm_cmpunord_ps(v, v)) & 7) == 7;
    zero_points += (_mm_movemask_ps(_mm_cmpeq_ps(v, _mm_setzero_ps())) & 7) == 7;
#else
    int nan_axes = 0, zero_axes = 0;
    for (size_t axis = 0; axis < 3; ++axis) {
      const float v = readF32(point + geometry.offset[axis]);
      nan_axes += std::isnan(v);
      zero_axes += (v == 0.0f);
    }
    nan_points += (nan_axes == 3);
    zero_points += (zero_axes == 3);
#endif
  }
  if (nan_points == 0 && zero_points == 0) {
    return V6MaskKind::None;
  }
  return nan_points >= zero_points ? V6MaskKind::NaN : V6MaskKind::Zero;
}

// Quantized value of v, 0 for NaN: in float precision while it stays below kV6FloatQuantized, in double
// precision beyond.
inline double quantizeV6Value(float v, float inv_resolution_f, double inv_resolution) {
  if (std::isnan(v)) {
    return 0.0;
  }
  const float scaled_f = std::nearbyint(v * inv_resolution_f);
  return std::fabs(scaled_f) < kV6FloatQuantized ? static_cast<double>(scaled_f)
                                                 : std::nearbyint(static_cast<double>(v) * inv_resolution);
}

// Quantized geometry of the first points of a chunk, axis-major (value i of axis a at a * points + i).
struct V6ChunkGeometry {
  size_t points = 0;
  std::vector<int64_t> quantized;  // NaN axes as 0
  std::vector<uint8_t> nan;
  std::vector<uint8_t> valid;  // 1 per point: coded in the streams
  V6MaskKind mask = V6MaskKind::None;
  bool raw = false;  // a value the integer streams cannot hold: the chunk stores its geometry raw
};

// Quantizes the first n points of a chunk. The mask kind is the one of these n points, unless `mask` gives
// the kind of the whole chunk (scanV6MaskKind), when only a prefix of the chunk is quantized for probing.
// Stops at the first value the integer streams cannot hold (infinite or too large): the chunk is raw.
void quantizeV6Chunk(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t n, V6ChunkGeometry& out,
    std::optional<V6MaskKind> mask = std::nullopt) {
  out.points = n;
  out.quantized.resize(n * 3);
  out.nan.resize(n * 3);
  out.valid.assign(n, 1);
  out.raw = false;
  out.mask = V6MaskKind::None;
  size_t nan_points = 0, zero_points = 0;
  for (size_t i = 0; i < n; ++i) {
    const uint8_t* point = points + i * point_step;
    V6PointQuantized quantized;
    if (quantizeV6Point(geometry, point, quantized)) {  // the same values as the per-axis code below
      for (size_t axis = 0; axis < 3; ++axis) {
        out.nan[axis * n + i] = (quantized.nan >> axis) & 1;
        out.quantized[axis * n + i] = quantized.q[axis];
      }
      nan_points += (quantized.nan == 7);
      zero_points += (quantized.zero == 7);
      continue;
    }
    int nan_axes = 0, zero_axes = 0;
    for (size_t axis = 0; axis < 3; ++axis) {
      const float v = readF32(point + geometry.offset[axis]);
      const bool is_nan = std::isnan(v);
      out.nan[axis * n + i] = is_nan;
      nan_axes += is_nan;
      zero_axes += (v == 0.0f);
      const double scaled = quantizeV6Value(v, geometry.inv_resolution_f[axis], geometry.inv_resolution[axis]);
      if (!(std::fabs(scaled) < kV6MaxQuantized)) {
        out.raw = true;
        return;
      }
      out.quantized[axis * n + i] = static_cast<int64_t>(scaled);
    }
    nan_points += (nan_axes == 3);
    zero_points += (zero_axes == 3);
  }
  if (mask) {
    out.mask = *mask;
  } else if (nan_points > 0 || zero_points > 0) {
    out.mask = nan_points >= zero_points ? V6MaskKind::NaN : V6MaskKind::Zero;
  }
  if (out.mask == V6MaskKind::None) {
    return;
  }
  for (size_t i = 0; i < n; ++i) {
    bool invalid = true;
    for (size_t axis = 0; axis < 3; ++axis) {
      const bool is_nan = out.nan[axis * n + i];
      invalid &= out.mask == V6MaskKind::NaN ? is_nan
                                             : (!is_nan && out.quantized[axis * n + i] == 0 &&
                                                readF32(points + i * point_step + geometry.offset[axis]) == 0.0f);
    }
    out.valid[i] = !invalid;
  }
}

//------------------------------------------------------------------------------------------
// Encoder: residual streams

// The three residual streams of a chunk, and the values the decoder will reconstruct (`history`, what the
// predictors read), axis-major.
struct V6Streams {
  std::array<ScratchArray<uint8_t>, 3> data;
  std::array<size_t, 3> size{0, 0, 0};
  uint8_t planes = 0;                   // the streams to store as byte planes, bits 0 to 2,
  std::array<size_t, 3> first_plane{};  // and the size of the first plane of those that are
  ScratchArray<uint8_t> spare;
  ScratchArray<int64_t> history;
  // block coder (encodeV6GeometryBlocks): quantized values, axis-major, and the validity of each point
  ScratchArray<int32_t> q32;
  ScratchArray<uint8_t> valid8;
};

// Buffers for `count` points (grow only).
void reserveV6Streams(V6Streams& streams, size_t count) {
  streams.first_plane = {};
  streams.history.ensure(3 * count);
  for (size_t axis = 0; axis < 3; ++axis) {
    streams.data[axis].ensure(count * kMaxVarintBytes + 16);
  }
}

// Residual stream of one axis for predictor P, written at `out`; returns its size. `history` receives the
// values the decoder reconstructs: an invalid point repeats the previous value, a NaN the prediction.
template <V6Predictor P>
size_t encodeV6Axis(
    const int64_t* quantized, const uint8_t* nan, const uint8_t* valid, size_t n, size_t lag, int64_t* history,
    uint8_t* out) {
  uint8_t* cursor = out;
  for (size_t i = 0; i < n; ++i) {
    if (valid && !valid[i]) {
      history[i] = i >= 1 ? history[i - 1] : 0;
      continue;
    }
    const int64_t prediction = v6Predict<P>(history, i, lag);
    if (nan[i]) {
      history[i] = prediction;
      *cursor++ = 0;  // NaN marker
      continue;
    }
    history[i] = quantized[i];
    cursor += encodeVarint64(quantized[i] - prediction, cursor);
  }
  return static_cast<size_t>(cursor - out);
}

#if defined(CLOUDINI_SSE41)
//------------------------------------------------------------------------------------------
// Block coder: the streams of encodeV6GeometryFused in phases over the whole chunk, with 4 values per step.
//
//   1. quantize 4 points at a time into int32 columns (float path only: |q| < 2^22),
//   2. fill invalid points with the previous value (the history the decoder keeps),
//   3. predict 4 values at a time from the filled columns,
//   4. write 4 varints at a time with one byte shuffle.
//
// The residuals stay below 2^25 (predictions are combinations of at most three values below 2^22), so every
// varint has at most 4 bytes. Points with some but not all axes NaN make the history depend on the
// prediction: such chunks use the per-point coder.

// Prediction of 4 values from the filled column `h` at i to i + 3 (interior points only).
template <V6Predictor P>
CLOUDINI_FORCE_INLINE __m128i predictV6x4(const int32_t* h, size_t i, size_t lag) {
  if constexpr (P == kNoPrediction) {
    return _mm_setzero_si128();
  }
  const __m128i left = _mm_loadu_si128(reinterpret_cast<const __m128i*>(h + i - 1));
  if constexpr (P == V6Predictor::Previous) {
    return left;
  } else if constexpr (P == V6Predictor::LagK) {
    return _mm_loadu_si128(reinterpret_cast<const __m128i*>(h + i - lag));
  } else if constexpr (P == V6Predictor::Median) {
    const __m128i up = _mm_loadu_si128(reinterpret_cast<const __m128i*>(h + i - lag));
    const __m128i up_left = _mm_loadu_si128(reinterpret_cast<const __m128i*>(h + i - lag - 1));
    const __m128i high = _mm_max_epi32(left, up), low = _mm_min_epi32(left, up);
    const __m128i gradient = _mm_sub_epi32(_mm_add_epi32(left, up), up_left);
    const __m128i ul_ge_high = _mm_xor_si128(_mm_cmpgt_epi32(high, up_left), _mm_set1_epi32(-1));
    const __m128i ul_le_low = _mm_xor_si128(_mm_cmpgt_epi32(up_left, low), _mm_set1_epi32(-1));
    const __m128i t = _mm_blendv_epi8(gradient, high, ul_le_low);
    return _mm_blendv_epi8(t, low, ul_ge_high);
  } else {
    const __m128i left2 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(h + i - 2));
    return _mm_sub_epi32(_mm_slli_epi32(left, 1), left2);
  }
}

// Where encodeV6ColumnBlocks writes the varints of the residuals: one after the other,
struct V6VarintWriter {
  uint8_t* out;

  void one(int64_t residual) {
    out += encodeVarint64(residual, out);
  }
  CLOUDINI_FORCE_INLINE void eight(__m128i residual0, __m128i residual1, __m128i skip0, __m128i skip1) {
    out = writeVarints4(residual0, _mm_setzero_si128(), skip0, out);
    out = writeVarints4(residual1, _mm_setzero_si128(), skip1, out);
  }
};

// or as byte planes (byte_planes.hpp). Every plane needs room for 8 bytes more. The varints have at most 4 bytes.
struct V6PlaneWriter {
  std::array<uint8_t*, kVarintPlanes> out;

  void one(int64_t residual) {
    uint8_t bytes[kMaxVarintBytes];
    const size_t size = encodeVarint64(residual, bytes);
    for (size_t k = 0; k < std::min(size, kVarintPlanes); ++k) {
      *out[k]++ = bytes[k];
    }
  }
  CLOUDINI_FORCE_INLINE void eight(__m128i residual0, __m128i residual1, __m128i skip0, __m128i skip1) {
    const auto code_of = [](__m128i residual, __m128i skip) {  // 0 where skipped
      const __m128i zigzag = _mm_xor_si128(_mm_slli_epi32(residual, 1), _mm_srai_epi32(residual, 31));
      return _mm_andnot_si128(skip, _mm_add_epi32(zigzag, _mm_set1_epi32(1)));
    };
    const __m128i code0 = code_of(residual0, skip0), code1 = code_of(residual1, skip1);
    const __m128i zero = _mm_setzero_si128();
    // the low 14 bits of each code, for the first two planes, and the 14 above
    const __m128i low14 = _mm_set1_epi32(0x3FFF);
    const __m128i low = _mm_packs_epi32(_mm_and_si128(code0, low14), _mm_and_si128(code1, low14));
    const __m128i high0 = _mm_srli_epi32(code0, 14), high1 = _mm_srli_epi32(code1, 14);
    const __m128i first = _mm_and_si128(low, _mm_set1_epi16(0x7F));
    const __m128i second = _mm_srli_epi16(low, 7);
    if (_mm_testz_si128(_mm_or_si128(high0, high1), _mm_or_si128(high0, high1))) {
      const __m128i ge2 = _mm_cmpgt_epi16(second, zero);
      if (_mm_testz_si128(_mm_or_si128(skip0, skip1), _mm_or_si128(skip0, skip1))) {
        const __m128i bytes = _mm_or_si128(first, _mm_and_si128(ge2, _mm_set1_epi16(0x80)));
        _mm_storel_epi64(reinterpret_cast<__m128i*>(out[0]), _mm_packus_epi16(bytes, bytes));
        out[0] += 8;
      } else {
        put(0, first, _mm_xor_si128(_mm_packs_epi32(skip0, skip1), _mm_set1_epi16(-1)), ge2);
      }
      put(1, second, ge2, zero);
      return;
    }
    const __m128i high = _mm_packs_epi32(high0, high1);
    const __m128i ge3 = _mm_cmpgt_epi16(high, zero);
    const __m128i ge2 = _mm_or_si128(ge3, _mm_cmpgt_epi16(second, zero));
    const __m128i fourth = _mm_srli_epi16(high, 7);
    const __m128i ge4 = _mm_cmpgt_epi16(fourth, zero);
    put(0, first, _mm_xor_si128(_mm_packs_epi32(skip0, skip1), _mm_set1_epi16(-1)), ge2);
    put(1, second, ge2, ge3);
    put(2, _mm_and_si128(high, _mm_set1_epi16(0x7F)), ge3, ge4);
    put(3, fourth, ge4, zero);
  }

 private:
  // Appends to plane k the bytes (7 bits in lanes of 16) of the values in `lanes`; those in `more` continue.
  CLOUDINI_FORCE_INLINE void put(size_t k, __m128i bytes, __m128i lanes, __m128i more) {
    const auto mask = static_cast<size_t>(_mm_movemask_epi8(_mm_packs_epi16(lanes, lanes))) & 0xFFu;
    const __m128i with_bit = _mm_or_si128(bytes, _mm_and_si128(more, _mm_set1_epi16(0x80)));
    const __m128i shuffle = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(kBytePlanes.gather[mask].data()));
    _mm_storel_epi64(
        reinterpret_cast<__m128i*>(out[k]), _mm_shuffle_epi8(_mm_packus_epi16(with_bit, with_bit), shuffle));
    out[k] += kBytePlanes.count[mask];
  }
};

// The residual stream of one filled column; points with valid[i] == 0 are skipped (valid may be null). Checked: false
// when there is a residual of more than 4 bytes; otherwise there must be none.
template <V6Predictor P, bool Checked, typename Writer>
bool encodeV6ColumnBlocks(const int32_t* h, const uint8_t* valid, size_t n, size_t lag, Writer& output) {
  Writer writer = output;  // a local: its pointers stay in registers
  size_t first_interior = 1;
  if constexpr (P == V6Predictor::LagK) {
    first_interior = std::max<size_t>(lag, 1);
  } else if constexpr (P == V6Predictor::Median) {
    first_interior = lag + 1;
  } else if constexpr (P == V6Predictor::SecondOrder) {
    first_interior = 2;
  }
  first_interior = std::min(first_interior, n);
  // the first values (not every neighbour exists yet) and the last ones (fewer than 8), one at a time
  uint64_t largest_one = 0;
  auto code_one = [&](size_t i) {
    if (!valid || valid[i]) {
      const int64_t residual = v7Residual(h[i], v6Predict<P>(h, i, lag));
      largest_one = std::max(largest_one, static_cast<uint64_t>(std::abs(residual)));
      writer.one(residual);
    }
  };
  size_t i = 0;
  for (; i < first_interior; ++i) {
    code_one(i);
  }
  const __m128i none = _mm_setzero_si128();
  __m128i largest = none;
  const auto residual4 = [&](size_t k) {
    const __m128i value = _mm_loadu_si128(reinterpret_cast<const __m128i*>(h + k));
    const __m128i residual = _mm_sub_epi32(value, predictV6x4<P>(h, k, lag));
    if constexpr (Checked) {
      largest = _mm_max_epu32(largest, _mm_abs_epi32(residual));
    }
    return residual;
  };
  for (; i + 8 <= n; i += 8) {
    const __m128i residual0 = residual4(i), residual1 = residual4(i + 4);
    __m128i skip0 = none, skip1 = none;
    if (valid) {
      const __m128i valid8 = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(valid + i));
      if (_mm_testz_si128(valid8, valid8)) {
        continue;  // 8 invalid points: nothing to write
      }
      skip0 = _mm_cmpeq_epi32(_mm_cvtepu8_epi32(valid8), none);
      skip1 = _mm_cmpeq_epi32(_mm_cvtepu8_epi32(_mm_srli_si128(valid8, 4)), none);
    }
    writer.eight(residual0, residual1, skip0, skip1);
  }
  for (; i < n; ++i) {
    code_one(i);
  }
  output = writer;
  return !Checked || std::max<uint64_t>(maxLaneU32(largest), largest_one) < (1u << 27) - 1;
}

// encodeV6ColumnBlocks into `stream`, as byte planes when `planes`. Returns the size of the stream, 0 when it is not
// coded (Checked), and in `first_plane` that of the first plane, 0 without planes.
template <V6Predictor P, bool Checked>
size_t encodeV6ColumnBlocks(
    const int32_t* h, const uint8_t* valid, size_t n, size_t lag, bool planes, ScratchArray<uint8_t>& stream,
    ScratchArray<uint8_t>& spare, size_t& first_plane) {
  uint8_t* const begin = stream.ensure(n * kMaxVarintBytes + 16);
  first_plane = 0;
  if (!planes) {
    V6VarintWriter writer{begin};
    return encodeV6ColumnBlocks<P, Checked>(h, valid, n, lag, writer) ? static_cast<size_t>(writer.out - begin) : 0;
  }
  const size_t room = n + 8;
  uint8_t* const others = spare.ensure(3 * room);
  V6PlaneWriter writer{{begin, others, others + room, others + 2 * room}};
  if (!encodeV6ColumnBlocks<P, Checked>(h, valid, n, lag, writer)) {
    return 0;
  }
  first_plane = static_cast<size_t>(writer.out[0] - begin);
  uint8_t* end = writer.out[0];
  for (size_t k = 1; k < kVarintPlanes; ++k) {
    end = std::copy(others + (k - 1) * room, writer.out[k], end);
  }
  return static_cast<size_t>(end - begin);
}

// 4 values quantized in float precision: `q` (0 for NaN) and the NaN lanes. False when a value quantizes to
// kV6FloatQuantized steps or more: the caller takes the double-precision path.
CLOUDINI_FORCE_INLINE bool quantizeV6x4(__m128 v, __m128 inv_resolution, __m128i& q, __m128& is_nan) {
  const __m128 scaled = _mm_round_ps(_mm_mul_ps(v, inv_resolution), _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
  const __m128 magnitude = _mm_andnot_ps(_mm_set1_ps(-0.0f), scaled);
  is_nan = _mm_cmpunord_ps(v, v);
  // Not below the limit. That includes a NaN product of a value that is not NaN: 0 times the infinite
  // inverse of a resolution below 1 / FLT_MAX, which the double-precision path quantizes to 0.
  if (_mm_movemask_ps(_mm_andnot_ps(is_nan, _mm_cmpnlt_ps(magnitude, _mm_set1_ps(kV6FloatQuantized)))) != 0) {
    return false;
  }
  q = roundedToInt32x4(_mm_andnot_ps(is_nan, scaled));
  return true;
}

// x, y, z of points i to i + 3 as three vectors.
CLOUDINI_FORCE_INLINE void loadV6Xyz4(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t i, __m128& x, __m128& y, __m128& z) {
  const uint8_t* p = points + i * point_step;
  if (geometry.contiguous) {
    __m128 r0 = _mm_loadu_ps(reinterpret_cast<const float*>(p + geometry.offset[0]));
    __m128 r1 = _mm_loadu_ps(reinterpret_cast<const float*>(p + point_step + geometry.offset[0]));
    __m128 r2 = _mm_loadu_ps(reinterpret_cast<const float*>(p + 2 * point_step + geometry.offset[0]));
    __m128 r3 = _mm_loadu_ps(reinterpret_cast<const float*>(p + 3 * point_step + geometry.offset[0]));
    _MM_TRANSPOSE4_PS(r0, r1, r2, r3);
    x = r0;
    y = r1;
    z = r2;
    return;
  }
  auto column = [&](size_t axis) {
    const size_t o = geometry.offset[axis];
    return _mm_setr_ps(
        readF32(p + o), readF32(p + point_step + o), readF32(p + 2 * point_step + o), readF32(p + 3 * point_step + o));
  };
  x = column(0);
  y = column(1);
  z = column(2);
}

enum class V6BlockResult { Coded, NeedsDouble, PartialNaN };

// The streams of encodeV6GeometryFused<P, M>, or NeedsDouble / PartialNaN when the caller must use another
// coder. Sets the validity bits like encodeV6GeometryFused.
template <V6Predictor P, V6MaskKind M>
V6BlockResult encodeV6GeometryBlocks(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t n, size_t lag, V6Streams& streams,
    uint8_t* valid_bits) {
  streams.q32.ensure(3 * n + 4);
  streams.valid8.ensure(n + 4);
  int32_t* q[3] = {streams.q32.data(), streams.q32.data() + n, streams.q32.data() + 2 * n};
  uint8_t* valid = streams.valid8.data();
  const __m128 inv[3] = {
      _mm_set1_ps(geometry.inv_resolution_f[0]), _mm_set1_ps(geometry.inv_resolution_f[1]),
      _mm_set1_ps(geometry.inv_resolution_f[2])};
  // 4 validity bits to 4 bytes of 0 / 1
  static constexpr std::array<uint32_t, 16> kNibbleBytes = [] {
    std::array<uint32_t, 16> t{};
    for (uint32_t bits = 0; bits < 16; ++bits) {
      for (uint32_t k = 0; k < 4; ++k) {
        t[bits] |= ((bits >> k) & 1u) << (8 * k);
      }
    }
    return t;
  }();
  bool any_invalid = false;
  int32_t previous[3] = {0, 0, 0};  // last valid value of each axis (the history of invalid points)

  // 1. quantize 4 points; 2. invalid points repeat the previous value. `count` < 4 only for the last group.
  auto quantize4 = [&](size_t i, const __m128(&v)[3], int count) -> V6BlockResult {
    __m128i qv[3];
    int nan_bits[3], zero_bits[3];
    for (int axis = 0; axis < 3; ++axis) {
      __m128 is_nan;
      if (!quantizeV6x4(v[axis], inv[axis], qv[axis], is_nan)) {
        return V6BlockResult::NeedsDouble;
      }
      nan_bits[axis] = _mm_movemask_ps(is_nan);
      if constexpr (M == V6MaskKind::Zero) {
        zero_bits[axis] = _mm_movemask_ps(_mm_cmpeq_ps(v[axis], _mm_setzero_ps()));
      }
    }
    const int lanes = (1 << count) - 1;
    const int all_nan = nan_bits[0] & nan_bits[1] & nan_bits[2];
    const int any_nan = nan_bits[0] | nan_bits[1] | nan_bits[2];
    int invalid = 0, partial = 0;
    if constexpr (M == V6MaskKind::None) {
      partial = any_nan;
    } else if constexpr (M == V6MaskKind::NaN) {
      invalid = all_nan;
      partial = any_nan & ~all_nan;
    } else {
      invalid = zero_bits[0] & zero_bits[1] & zero_bits[2];
      partial = any_nan;
    }
    invalid &= lanes;
    if ((partial & lanes) != 0) {
      return V6BlockResult::PartialNaN;
    }
    if constexpr (M != V6MaskKind::None) {
      const int valid_nibble = ~invalid & lanes;
      valid_bits[i / 8] |= static_cast<uint8_t>(valid_nibble << (i % 8));  // i is a multiple of 4
      const uint32_t bytes = kNibbleBytes[static_cast<size_t>(valid_nibble)];
      std::memcpy(valid + i, &bytes, 4);
    }
    for (int axis = 0; axis < 3; ++axis) {
      int32_t lane[4];
      _mm_storeu_si128(reinterpret_cast<__m128i*>(lane), qv[axis]);
      if (invalid == lanes) {  // all invalid: repeat the previous value
        any_invalid = true;
        for (int k = 0; k < 4; ++k) {
          lane[k] = previous[axis];
        }
      } else if (invalid != 0) {
        any_invalid = true;
        for (int k = 0; k < count; ++k) {
          lane[k] = ((invalid >> k) & 1) ? previous[axis] : lane[k];
          previous[axis] = lane[k];
        }
      } else {
        previous[axis] = lane[count - 1];
      }
      if (count == 4) {
        std::memcpy(q[axis] + i, lane, 4 * sizeof(int32_t));
      } else {
        for (int k = 0; k < count; ++k) {
          q[axis][i + static_cast<size_t>(k)] = lane[k];
        }
      }
    }
    return V6BlockResult::Coded;
  };
  size_t i = 0;
  for (; i + 4 <= n; i += 4) {
    __m128 v[3];
    loadV6Xyz4(geometry, points, point_step, i, v[0], v[1], v[2]);
    const V6BlockResult result = quantize4(i, v, 4);
    if (result != V6BlockResult::Coded) {
      return result;
    }
  }
  if (i < n) {
    float lane[3][4] = {};
    for (size_t k = 0; i + k < n; ++k) {
      for (size_t axis = 0; axis < 3; ++axis) {
        lane[axis][k] = readF32(points + (i + k) * point_step + geometry.offset[axis]);
      }
    }
    const __m128 v[3] = {_mm_loadu_ps(lane[0]), _mm_loadu_ps(lane[1]), _mm_loadu_ps(lane[2])};
    const V6BlockResult result = quantize4(i, v, static_cast<int>(n - i));
    if (result != V6BlockResult::Coded) {
      return result;
    }
  }

  // 3. and 4. predict and write
  for (size_t axis = 0; axis < 3; ++axis) {
    streams.size[axis] = encodeV6ColumnBlocks<P, false>(
        q[axis], any_invalid ? valid : nullptr, n, lag, (streams.planes >> axis) & 1, streams.data[axis], streams.spare,
        streams.first_plane[axis]);
  }
  return V6BlockResult::Coded;
}
#endif

// Quantizes and codes the chunk in one pass, for a predictor and a mask kind already known. With a mask,
// sets the validity bit of each valid point in `valid_bits` (zeroed by the caller). Returns false when a
// value needs the double-precision path (quantizeV6Chunk). Same streams as encodeV6Axis on each axis.
// With SSE4.1 the block coder does it, 4 values per step; point by point otherwise, and for chunks that
// have points with some but not all axes NaN.
template <V6Predictor P, V6MaskKind M>
bool encodeV6GeometryFused(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t n, size_t lag, V6Streams& streams,
    uint8_t* valid_bits) {
#if defined(CLOUDINI_SSE41)
  switch (encodeV6GeometryBlocks<P, M>(geometry, points, point_step, n, lag, streams, valid_bits)) {
    case V6BlockResult::Coded:
      return true;
    case V6BlockResult::NeedsDouble:
      return false;
    case V6BlockResult::PartialNaN:
      if constexpr (M != V6MaskKind::None) {
        std::memset(valid_bits, 0, (n + 7) / 8);  // set again below
      }
      break;
  }
#endif
  int64_t* history[3] = {streams.history.data(), streams.history.data() + n, streams.history.data() + 2 * n};
  uint8_t* cursor[3] = {streams.data[0].data(), streams.data[1].data(), streams.data[2].data()};
  V6PointQuantized point;
  for (size_t i = 0; i < n; ++i) {
    if (!quantizeV6Point(geometry, points + i * point_step, point)) {
      return false;
    }
    if constexpr (M != V6MaskKind::None) {
      if ((M == V6MaskKind::NaN ? point.nan : point.zero) == 7) {  // invalid point: repeats the previous value
        for (size_t axis = 0; axis < 3; ++axis) {
          history[axis][i] = i >= 1 ? history[axis][i - 1] : 0;
        }
        continue;
      }
      valid_bits[i / 8] |= static_cast<uint8_t>(1u << (i % 8));
    }
    for (size_t axis = 0; axis < 3; ++axis) {
      const int64_t prediction = v6Predict<P>(history[axis], i, lag);
      if (point.nan & (1 << axis)) {
        history[axis][i] = prediction;
        *cursor[axis]++ = 0;  // NaN marker
      } else {
        history[axis][i] = point.q[axis];
        cursor[axis] += encodeVarint64(point.q[axis] - prediction, cursor[axis]);
      }
    }
  }
  for (size_t axis = 0; axis < 3; ++axis) {
    streams.size[axis] = static_cast<size_t>(cursor[axis] - streams.data[axis].data());
  }
  return true;
}

// One-pass coding of a chunk (see encodeV6GeometryFused).
bool buildV6StreamsFused(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t n, V6Predictor predictor, size_t lag,
    V6MaskKind mask, V6Streams& streams, uint8_t* valid_bits) {
  reserveV6Streams(streams, n);
  return withV6Predictor(predictor, [&](auto predictor_tag) {
    return withV6Mask(mask, [&](auto mask_tag) {
      return encodeV6GeometryFused<decltype(predictor_tag)::value, decltype(mask_tag)::value>(
          geometry, points, point_step, n, lag, streams, valid_bits);
    });
  });
}

// Two-pass coding: the residual streams of a quantized chunk, one axis at a time.
void buildV6Streams(const V6ChunkGeometry& chunk, V6Predictor predictor, size_t lag, V6Streams& streams) {
  const size_t count = chunk.points;
  reserveV6Streams(streams, count);
  const uint8_t* valid = chunk.mask == V6MaskKind::None ? nullptr : chunk.valid.data();
  withV6Predictor(predictor, [&](auto predictor_tag) {
    for (size_t axis = 0; axis < 3; ++axis) {
      streams.size[axis] = encodeV6Axis<decltype(predictor_tag)::value>(
          chunk.quantized.data() + axis * count, chunk.nan.data() + axis * count, valid, count, lag,
          streams.history.data() + axis * count, streams.data[axis].data());
    }
  });
}

//------------------------------------------------------------------------------------------
// Encoder: choosing the lag and the predictor

// Lag between a point and "the same laser one firing earlier": the lag with the smallest mean distance
// between points i and i - lag, on a sample of the first points of the chunk.
// The sample of --viz (dropPaysOnSample in ros_msg_utils.cpp) relies on the lag being detected on these points.
size_t detectV6Lag(const V6ChunkGeometry& chunk) {
  const size_t n = std::min<size_t>(chunk.points, kV6LagDetectPoints);
  if (n < 64) {
    return 0;
  }
  // forward-filled copy of the first n points, point-major for the lag scan
  std::vector<int64_t> filled(n * 3, 0);
  for (size_t i = 0; i < n; ++i) {
    for (size_t axis = 0; axis < 3; ++axis) {
      const bool keep = chunk.valid[i] && !chunk.nan[axis * chunk.points + i];
      filled[i * 3 + axis] =
          keep ? chunk.quantized[axis * chunk.points + i] : (i >= 1 ? filled[(i - 1) * 3 + axis] : 0);
    }
  }
  const size_t max_lag = std::min(kV6MaxLag, n / 2);
  constexpr size_t kSamples = 64;
  const size_t span = n - max_lag;
  size_t best_lag = 0;
  int64_t best_cost = 0;
  for (size_t lag = 2; lag <= max_lag; ++lag) {
    int64_t cost = 0;
    for (size_t sample = 0; sample < kSamples; ++sample) {
      const size_t i = max_lag + (sample * span) / kSamples;
      for (size_t axis = 0; axis < 3; ++axis) {
        cost += std::llabs(filled[i * 3 + axis] - filled[(i - lag) * 3 + axis]);
      }
      if (best_lag != 0 && cost >= best_cost) {
        break;  // a lag wins only with a smaller cost
      }
    }
    if (best_lag == 0 || cost < best_cost) {
      best_lag = lag;
      best_cost = cost;
    }
  }
  return best_lag;
}

// Varint length of a value by its count of leading zero bits: ceil((64 - clz) / 7).
constexpr std::array<uint8_t, 64> kV6VarintBytes = [] {
  std::array<uint8_t, 64> table{};
  for (int clz = 0; clz < 64; ++clz) {
    table[clz] = static_cast<uint8_t>((64 - clz + 6) / 7);
  }
  return table;
}();

#if defined(CLOUDINI_SSE41)
// Counts the bytes that V6VarintWriter would write.
struct V6VarintCounter {
  __m128i total = _mm_setzero_si128();  // of each lane
  size_t others = 0;

  void one(int64_t residual) {
    uint8_t varint[kMaxVarintBytes];
    others += encodeVarint64(residual, varint);
  }
  CLOUDINI_FORCE_INLINE void eight(__m128i residual0, __m128i residual1, __m128i skip0, __m128i skip1) {
    four(residual0, skip0);
    four(residual1, skip1);
  }
  size_t bytes() const {
    alignas(16) uint32_t lane[4];
    _mm_store_si128(reinterpret_cast<__m128i*>(lane), total);
    return others + lane[0] + lane[1] + lane[2] + lane[3];
  }

 private:
  CLOUDINI_FORCE_INLINE void four(__m128i residual, __m128i skip) {
    const __m128i zigzag = _mm_xor_si128(_mm_slli_epi32(residual, 1), _mm_srai_epi32(residual, 31));
    const __m128i code = _mm_andnot_si128(skip, _mm_add_epi32(zigzag, _mm_set1_epi32(1)));
    for (const int limit : {0, 0x7F, 0x3FFF, 0x1FFFFF}) {
      total = _mm_sub_epi32(total, _mm_cmpgt_epi32(code, _mm_set1_epi32(limit)));
    }
  }
};

// The columns that the predictors read for the first `count` points of a chunk, axis-major in streams.q32. False when
// the block coder cannot code them.
bool fillV6Columns(const V6ChunkGeometry& chunk, size_t count, V6Streams& streams) {
  int32_t* out = streams.q32.ensure(3 * count + 4);
  bool ok = true;
  for (size_t axis = 0; axis < 3; ++axis) {
    const int64_t* quantized = chunk.quantized.data() + axis * chunk.points;
    const uint8_t* nan = chunk.nan.data() + axis * chunk.points;
    int32_t previous = 0;
    for (size_t i = 0; i < count; ++i) {
      if (chunk.valid[i]) {
        ok &= !nan[i] && std::llabs(quantized[i]) < static_cast<int64_t>(kV6FloatQuantized);
        previous = static_cast<int32_t>(quantized[i]);
      }
      *out++ = previous;
    }
  }
  return ok;
}
#endif

// Size of the residual stream of one axis for predictor P (as encodeV6Axis), without writing it. Stops
// early, returning at least `budget`, once the size reaches `budget`.
template <V6Predictor P>
size_t estimateV6Axis(
    const int64_t* quantized, const uint8_t* nan, const uint8_t* valid, size_t n, size_t lag, int64_t* history,
    size_t budget) {
  size_t bytes = 0;
  for (size_t i = 0; i < n; ++i) {
    if ((i & 511) == 0 && bytes >= budget) {
      return bytes;
    }
    if (valid && !valid[i]) {
      history[i] = i >= 1 ? history[i - 1] : 0;
      continue;
    }
    const int64_t prediction = v6Predict<P>(history, i, lag);
    if (nan[i]) {
      history[i] = prediction;
      ++bytes;
      continue;
    }
    history[i] = quantized[i];
    const int64_t residual = quantized[i] - prediction;
    const uint64_t zigzag = (static_cast<uint64_t>(residual) << 1) ^ static_cast<uint64_t>(residual >> 63);
    bytes += kV6VarintBytes[std::countl_zero(zigzag + 1)];  // encodeVarint64 codes zigzag + 1
  }
  return bytes;
}

// Stage-1 size of the first `count` points for a predictor; stops early once it reaches `budget` (the
// result is then at least `budget`).
size_t estimateV6Streams(
    const V6ChunkGeometry& chunk, size_t count, V6Predictor predictor, size_t lag, V6Streams& streams, size_t budget) {
  streams.history.ensure(count);
  const uint8_t* valid = chunk.mask == V6MaskKind::None ? nullptr : chunk.valid.data();
  size_t bytes = 0;
  for (size_t axis = 0; axis < 3 && bytes < budget; ++axis) {
    const int64_t* quantized = chunk.quantized.data() + axis * chunk.points;
    const uint8_t* nan = chunk.nan.data() + axis * chunk.points;
    bytes += withV6Predictor(predictor, [&](auto predictor_tag) {
      return estimateV6Axis<decltype(predictor_tag)::value>(
          quantized, nan, valid, count, lag, streams.history.data(), budget - bytes);
    });
  }
  return bytes;
}

// The predictor with the smallest stage-1 size on the first points of the chunk.
V6Predictor chooseV6Predictor(const V6ChunkGeometry& chunk, size_t probe, size_t lag, V6Streams& streams) {
  V6Predictor best = V6Predictor::Previous;
  size_t best_bytes = std::numeric_limits<size_t>::max();
#if defined(CLOUDINI_SSE41)
  const bool in_blocks = g_block_encoders && fillV6Columns(chunk, probe, streams);
#endif
  const auto size_of = [&](V6Predictor candidate) {
#if defined(CLOUDINI_SSE41)
    if (in_blocks) {
      V6VarintCounter counter;
      withV6Predictor(candidate, [&](auto predictor_tag) {
        for (size_t axis = 0; axis < 3; ++axis) {
          encodeV6ColumnBlocks<decltype(predictor_tag)::value, false>(
              streams.q32.data() + axis * probe, chunk.mask == V6MaskKind::None ? nullptr : chunk.valid.data(), probe,
              lag, counter);
        }
      });
      return counter.bytes();
    }
#endif
    // a candidate wins only with a smaller size, so its estimate can stop at the best size so far
    return estimateV6Streams(chunk, probe, candidate, lag, streams, best_bytes);
  };
  for (const V6Predictor candidate : kV6Predictors) {
    if (usableV6Predictor(candidate, lag, probe) != candidate) {
      continue;
    }
    const size_t bytes = size_of(candidate);
    if (bytes < best_bytes) {
      best_bytes = bytes;
      best = candidate;
    }
  }
  return best;
}

//------------------------------------------------------------------------------------------
// Encoder: float columns

// One float column: u8 mode (V6GeometryMode), then the raw FLOAT32 values or the residual stream with the
// Previous predictor. One pass in float precision; when a value needs double precision, the two-pass path.
void encodeV6FloatColumn(
    const uint8_t* points, size_t point_step, uint32_t offset, float resolution, size_t n, V6Streams& streams,
    std::vector<int64_t>& quantized, std::vector<uint8_t>& nan, BufferView& out) {
  streams.history.ensure(n);
  streams.data[0].ensure(n * kMaxVarintBytes);
  const float inv_resolution_f = 1.0f / resolution;
  uint8_t* cursor = streams.data[0].data();
  int64_t previous = 0;
  size_t i = 0;
#if defined(CLOUDINI_SSE41)
  {  // 4 values per step while they stay in float precision; the loop below codes the rest
    const __m128 inv = _mm_set1_ps(inv_resolution_f);
    const __m128i none = _mm_setzero_si128();
    int32_t previous4 = 0;
    for (; i + 4 <= n; i += 4) {
      const uint8_t* p = points + i * point_step + offset;
      const __m128 v =
          _mm_setr_ps(readF32(p), readF32(p + point_step), readF32(p + 2 * point_step), readF32(p + 3 * point_step));
      __m128i q;
      __m128 is_nan;
      if (!quantizeV6x4(v, inv, q, is_nan)) {
        break;
      }
      const int nan_bits = _mm_movemask_ps(is_nan);
      __m128i predicted;
      if (nan_bits == 0) {  // previous value of each lane: the lane before, the last value for lane 0
        predicted = _mm_alignr_epi8(q, _mm_set1_epi32(previous4), 12);  // previous4 in lane 3
        previous4 = _mm_extract_epi32(q, 3);
      } else {  // a NaN keeps the prediction
        int32_t lane[4], pred[4];
        _mm_storeu_si128(reinterpret_cast<__m128i*>(lane), q);
        for (int k = 0; k < 4; ++k) {
          pred[k] = previous4;
          previous4 = ((nan_bits >> k) & 1) ? previous4 : lane[k];
        }
        predicted = _mm_loadu_si128(reinterpret_cast<const __m128i*>(pred));
      }
      cursor = writeVarints4(_mm_sub_epi32(q, predicted), _mm_castps_si128(is_nan), none, cursor);
    }
    previous = previous4;
  }
#endif
  for (; i < n; ++i) {
    const float v = readF32(points + i * point_step + offset);
    if (std::isnan(v)) {
      *cursor++ = 0;  // NaN marker; the prediction stays
      continue;
    }
    const float scaled = std::nearbyint(v * inv_resolution_f);
    if (!(std::fabs(scaled) < kV6FloatQuantized)) {
      break;
    }
    const auto q = static_cast<int64_t>(scaled);
    cursor += encodeVarint64(q - previous, cursor);
    previous = q;
  }
  if (i == n) {
    appendByte(out, static_cast<uint8_t>(V6GeometryMode::Predicted));
    appendBytes(out, streams.data[0].data(), static_cast<size_t>(cursor - streams.data[0].data()));
    return;
  }
  quantized.resize(n);
  nan.resize(n);
  const double inv_resolution = 1.0 / static_cast<double>(resolution);
  for (size_t i = 0; i < n; ++i) {
    const float v = readF32(points + i * point_step + offset);
    nan[i] = std::isnan(v);
    const double scaled = quantizeV6Value(v, inv_resolution_f, inv_resolution);
    if (!(std::fabs(scaled) < kV6MaxQuantized)) {  // infinite or too large: the column is stored raw
      appendByte(out, static_cast<uint8_t>(V6GeometryMode::Raw));
      appendRawFloatColumn(out, points, point_step, offset, n);
      return;
    }
    quantized[i] = static_cast<int64_t>(scaled);
  }
  appendByte(out, static_cast<uint8_t>(V6GeometryMode::Predicted));
  const size_t bytes = encodeV6Axis<V6Predictor::Previous>(
      quantized.data(), nan.data(), nullptr, n, 0, streams.history.data(), streams.data[0].data());
  appendBytes(out, streams.data[0].data(), bytes);
}

//------------------------------------------------------------------------------------------
// Encoder: column sections (version 7)

// The values of a field at n points, as they are coded: the 32 bits of an integer, or a float in steps of its
// resolution. False when a float is NaN, or too large: the field then has a float column.
template <typename T>
void readV7Ints(const uint8_t* ptr, size_t point_step, size_t n, int32_t* out) {
  for (size_t i = 0; i < n; ++i, ptr += point_step) {
    T value;
    std::memcpy(&value, ptr, sizeof(T));
    out[i] = static_cast<int32_t>(value);
  }
}

bool readV7Column(const PointField& field, const uint8_t* points, size_t point_step, size_t n, int32_t* out) {
  const uint8_t* ptr = points + field.offset;
  switch (field.type) {
    case FieldType::INT8:
      readV7Ints<int8_t>(ptr, point_step, n, out);
      return true;
    case FieldType::UINT8:
      readV7Ints<uint8_t>(ptr, point_step, n, out);
      return true;
    case FieldType::INT16:
      readV7Ints<int16_t>(ptr, point_step, n, out);
      return true;
    case FieldType::UINT16:
      readV7Ints<uint16_t>(ptr, point_step, n, out);
      return true;
    case FieldType::INT32:
    case FieldType::UINT32:
      readV7Ints<int32_t>(ptr, point_step, n, out);
      return true;
    default:
      break;
  }
  const float inv_resolution = 1.0f / *field.resolution;
  size_t i = 0;
#if defined(CLOUDINI_SSE41)
  const __m128 inv = _mm_set1_ps(inv_resolution);
  for (; i + 4 <= n; i += 4, ptr += 4 * point_step) {
    const __m128 v = _mm_setr_ps(
        readF32(ptr), readF32(ptr + point_step), readF32(ptr + 2 * point_step), readF32(ptr + 3 * point_step));
    __m128i q;
    __m128 is_nan;
    if (!quantizeV6x4(v, inv, q, is_nan) || _mm_movemask_ps(is_nan) != 0) {
      return false;
    }
    _mm_storeu_si128(reinterpret_cast<__m128i*>(out + i), q);
  }
#endif
  for (; i < n; ++i, ptr += point_step) {
    const float scaled = std::nearbyint(readF32(ptr) * inv_resolution);
    if (!(std::fabs(scaled) < kV6FloatQuantized)) {
      return false;
    }
    out[i] = static_cast<int32_t>(scaled);
  }
  return true;
}

// Whether the values of the invalid points are all 0.
bool isZeroWhereInvalid(const int32_t* values, const uint8_t* valid, size_t n) {
  int32_t any = 0;
  for (size_t i = 0; i < n; ++i) {
    any |= values[i] & (int32_t{valid[i]} - 1);
  }
  return any == 0;
}

// Gives the invalid points the values that the decoder has there: see decodeV7Predictor.
void fillV7Column(int32_t* values, const uint8_t* valid, size_t n, V6Predictor predictor, size_t lag) {
  if (predictor == V6Predictor::Median) {
    v7MedianRows<true>(values, valid, n, lag, values);
    return;
  }
  const size_t from_above = predictor == V6Predictor::LagK ? std::min(n, lag) : n;
  int32_t previous = 0;
  for (size_t i = 0; i < from_above; ++i) {
    previous = values[i] = valid[i] ? values[i] : previous;
  }
  for (size_t i = from_above; i < n; ++i) {
    values[i] = valid[i] ? values[i] : values[i - lag];
  }
}

// The residuals of a filled column with the Median predictor.
void v7MedianResiduals(const int32_t* h, size_t n, size_t lag, int32_t* out) {
  for (size_t i = 0; i < std::min(n, lag); ++i) {
    out[i] = static_cast<int32_t>(static_cast<uint32_t>(h[i]) - (i > 0 ? static_cast<uint32_t>(h[i - 1]) : 0u));
  }
  for (size_t row = lag; row < n; row += lag) {
    const size_t end = std::min(n, row + lag);
    out[row] = static_cast<int32_t>(static_cast<uint32_t>(h[row]) - static_cast<uint32_t>(h[row - lag]));
    size_t i = row + 1;
#if defined(CLOUDINI_SSE41)
    for (; i + 4 <= end; i += 4) {
      const __m128i value = _mm_loadu_si128(reinterpret_cast<const __m128i*>(h + i));
      _mm_storeu_si128(
          reinterpret_cast<__m128i*>(out + i), _mm_sub_epi32(value, predictV6x4<V6Predictor::Median>(h, i, lag)));
    }
#endif
    for (; i < end; ++i) {
      const int32_t prediction = v7Median(h[i - 1], h[i - lag], h[i - lag - 1]);
      out[i] = static_cast<int32_t>(static_cast<uint32_t>(h[i]) - static_cast<uint32_t>(prediction));
    }
  }
}

// The residual stream of a column, for the points with valid[i] != 0 (all of them when `valid` is null), as byte
// planes when `planes` and possible. Fills the values of the other points first. Returns its size, and in `first_plane`
// that of the first plane, 0 without planes.
size_t encodeV7Column(
    int32_t* values, const uint8_t* valid, size_t n, V6Predictor predictor, size_t lag, bool planes,
    ScratchArray<uint8_t>& stream, ScratchArray<uint8_t>& spare, size_t& first_plane) {
  if (valid) {
    fillV7Column(values, valid, n, predictor, lag);
  }
  if (predictor == V6Predictor::Median) {
    thread_local ScratchArray<int32_t> residuals;
    v7MedianResiduals(values, n, lag, residuals.ensure(n));
    values = residuals.data();
  }
  return withV6Predictor(predictor, [&](auto predictor_tag) {
    constexpr V6Predictor P =
        decltype(predictor_tag)::value == V6Predictor::Median ? kNoPrediction : decltype(predictor_tag)::value;
#if defined(CLOUDINI_SSE41)
    if (g_block_encoders) {
      if (const size_t size =
              encodeV6ColumnBlocks<P, true>(values, valid, n, lag, planes, stream, spare, first_plane)) {
        return size;
      }
    }
#endif
    uint8_t* const out = stream.ensure(n * kMaxVarintBytes + 16);
    uint8_t* cursor = out;
    for (size_t i = 0; i < n; ++i) {
      if (!valid || valid[i]) {
        cursor += encodeVarint64(v7Residual(values[i], v6Predict<P>(values, i, lag)), cursor);
      }
    }
    const auto size = static_cast<size_t>(cursor - out);
    first_plane = 0;
    if (planes) {
      ScratchArray<uint8_t> split;
      first_plane = splitVarintPlanes(out, size, split.ensure(size + 8), spare);
      if (first_plane != 0) {
        std::copy_n(split.data(), size, out);
      }
    }
    return size;
  });
}

//------------------------------------------------------------------------------------------
// Encoder: the spin model (geometry mode Spin, see v6_spin_model.hpp)

// The streams of a chunk: the distances d, the correction bytes and the escaped corrections.
struct V6SpinStreams {
  std::array<ScratchArray<uint8_t>, 3> data;
  std::array<size_t, 3> size{};
  bool planes = false;     // d is to be stored as byte planes,
  size_t first_plane = 0;  // and the size of the first one, 0 when it is not
  ScratchArray<uint8_t> spare;
  size_t misses = 0;               // points whose corrections are not all zero
  std::vector<int64_t> field;      // the distances that a field of the cloud gives
  ScratchArray<int32_t> distance;  // of every point, below 2^22; any value where it is invalid
  // block coder: the validity of each point
  ScratchArray<uint8_t> valid8;
  ScratchArray<int32_t> field32;  // `field` for the block coder, -1 for what is not a distance

  std::span<const uint8_t> stream(size_t k) {
    return {data[k].data(), size[k]};
  }
};

// Values of an integer field of n points.
template <typename T>
void readV6IntColumn(const uint8_t* points, size_t point_step, size_t offset, size_t n, std::vector<int64_t>& out) {
  out.resize(n);
  for (size_t i = 0; i < n; ++i) {
    out[i] = ToInt64<T>(points + i * point_step + offset);
  }
}

void readV6IntColumn(
    const uint8_t* points, size_t point_step, const PointField& field, size_t n, std::vector<int64_t>& out) {
  switch (field.type) {
    case FieldType::INT16:
      return readV6IntColumn<int16_t>(points, point_step, field.offset, n, out);
    case FieldType::UINT16:
      return readV6IntColumn<uint16_t>(points, point_step, field.offset, n, out);
    case FieldType::INT32:
      return readV6IntColumn<int32_t>(points, point_step, field.offset, n, out);
    case FieldType::UINT32:
      return readV6IntColumn<uint32_t>(points, point_step, field.offset, n, out);
    case FieldType::INT64:
      return readV6IntColumn<int64_t>(points, point_step, field.offset, n, out);
    case FieldType::UINT64:  // values beyond int64 become negative, which no distance is
      return readV6IntColumn<uint64_t>(points, point_step, field.offset, n, out);
    default:
      throw std::runtime_error("V6: not an integer field");
  }
}

// Two fields share bytes of a point.
bool overlap(const PointField& a, const PointField& b) {
  return uint64_t{a.offset} < uint64_t{b.offset} + SizeOf(b.type) &&
         uint64_t{b.offset} < uint64_t{a.offset} + SizeOf(a.type);
}

// Field `index` shares bytes with another one.
bool sharesBytes(const EncodingInfo& info, size_t index) {
  const PointField& field = info.fields[index];
  return std::any_of(info.fields.begin(), info.fields.end(), [&field](const PointField& other) {
    return &other != &field && overlap(field, other);
  });
}

// The decoder can restore the values of a field at the points of a chunk from the distances: they are distances at the
// valid points and 0 at the others.
bool areV6Distances(const V6ChunkGeometry& chunk, const std::vector<int64_t>& values, const V6SpinModel& model) {
  const int64_t limit = model.maxDistance();
  bool ok = true;
  for (size_t i = 0; i < chunk.points; ++i) {
    ok &= chunk.valid[i] ? (values[i] >= 0 && values[i] < limit) : values[i] == 0;
  }
  return ok;
}

// The distance of a point along the line of its row, d = ((Rz(-A) q) - O) . D / (D . D), in float precision: the
// block coder does the same operations in the same order, to choose the same d.
struct V6SpinProjection {
  float x, y, z, offset;

  V6SpinProjection(const V6SpinModel& model, size_t row_index) {
    const V6SpinRow& row = model.rows[row_index];
    const double direction_unit = std::ldexp(0x1p-30, model.scale);
    std::array<double, 3> origin, direction;
    double norm2 = 0.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      origin[axis] = static_cast<double>(row.origin[axis]) * 0x1p-12;
      direction[axis] = static_cast<double>(row.direction[axis]) * direction_unit;
      norm2 += direction[axis] * direction[axis];
    }
    for (double& value : direction) {
      value = norm2 > 0.0 ? value / norm2 : 0.0;
    }
    x = static_cast<float>(direction[0] * 0x1p-24);  // for the scale of cos and sin
    y = static_cast<float>(direction[1] * 0x1p-24);
    z = static_cast<float>(direction[2]);
    offset = static_cast<float>(origin[0] * direction[0] + origin[1] * direction[1] + origin[2] * direction[2]);
  }

  float along(float qx, float qy, float qz, float cos, float sin) const {
    return qx * (cos * x - sin * y) + qy * (sin * x + cos * y) + qz * z - offset;
  }

#if defined(CLOUDINI_SSE41)
  // For 4 points, with the members of their rows.
  CLOUDINI_FORCE_INLINE static __m128 along(
      __m128 qx, __m128 qy, __m128 qz, __m128 cos, __m128 sin, __m128 x4, __m128 y4, __m128 z4, __m128 offset4) {
    const __m128 kx = _mm_sub_ps(_mm_mul_ps(cos, x4), _mm_mul_ps(sin, y4));
    const __m128 ky = _mm_add_ps(_mm_mul_ps(sin, x4), _mm_mul_ps(cos, y4));
    const __m128 xy = _mm_add_ps(_mm_mul_ps(qx, kx), _mm_mul_ps(qy, ky));
    return _mm_sub_ps(_mm_add_ps(xy, _mm_mul_ps(qz, z4)), offset4);
  }
#endif
};

// Codes the corrections of the points of a quantized chunk, whose first point is point `first` of
// the cloud, at `points`. Their distances are streams.field when `linked`, else it computes them. False when the model
// cannot code them: a value too large, or a point with some but not all axes NaN.
bool codeV6SpinCorrections(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, const V6ChunkGeometry& chunk, size_t first,
    const V6SpinModel& model, const V6RingGrid* grid, bool linked, V6SpinStreams& streams) {
  const size_t count = chunk.points;
  int32_t* const distance = streams.distance.ensure(count + 4);
  std::fill_n(distance, count, 0);
  uint8_t* code = streams.data[1].ensure(count);
  uint8_t* escape = streams.data[2].ensure(3 * count * kMaxVarintBytes);
  constexpr uint8_t kNoCorrection = 13;
  streams.misses = 0;
  const size_t width = model.cos.size();
  const auto limit = static_cast<float>(model.maxDistance() - 1);
  const std::array<float, 3> centre = model.centreSteps();
  std::vector<V6SpinProjection> projections;
  for (size_t r = 0; r < model.rows.size(); ++r) {
    projections.emplace_back(model, r);
  }
  size_t i = 0;
  while (i < count) {
    const size_t r = grid ? static_cast<size_t>(grid->row[first + i]) : (first + i) / width;
    size_t column = grid ? static_cast<size_t>(grid->column[first + i]) : (first + i) % width;
    const size_t row_end = grid ? i + 1 : std::min(count, i + width - column);
    const V6SpinProjection& projection = projections[r];
    for (; i < row_end; ++i, ++column) {
      if (!chunk.valid[i]) {
        continue;
      }
      std::array<int64_t, 3> q;
      for (size_t axis = 0; axis < 3; ++axis) {
        const size_t from = v6SpinCoordinate(model.axis, axis) * chunk.points + i;
        q[axis] = chunk.quantized[from];
        if (chunk.nan[from] || std::llabs(q[axis]) >= static_cast<int64_t>(kSpinMaxQuantized)) {
          return false;
        }
      }
      int64_t d;
      if (linked) {
        d = streams.field[i];
      } else {
        // any d in the limits is right, a better one only makes the corrections smaller
        std::array<float, 3> v;
        for (size_t axis = 0; axis < 3; ++axis) {
          const size_t from = v6SpinCoordinate(model.axis, axis);
          v[axis] = model.in_steps
                        ? readF32(points + i * point_step + geometry.offset[from]) * geometry.inv_resolution_f[from]
                        : static_cast<float>(q[axis]);
        }
        if (model.has_motion) {
          v = model.motion_back[column].back(v);
        } else {
          v = {v[0] - centre[0], v[1] - centre[1], v[2] - centre[2]};
        }
        const float along = projection.along(
            v[0], v[1], v[2], static_cast<float>(model.cos[column]), static_cast<float>(model.sin[column]));
        d = static_cast<int64_t>(std::nearbyint(std::min(std::max(along, -limit), limit)));
      }
      distance[i] = static_cast<int32_t>(d);
      const std::array<int64_t, 3> predicted = v6SpinPredict(model, r, column, d);
      const std::array<int64_t, 3> e = {q[0] - predicted[0], q[1] - predicted[1], q[2] - predicted[2]};
      if (std::max({std::llabs(e[0]), std::llabs(e[1]), std::llabs(e[2])}) <= 1) {
        *code = static_cast<uint8_t>(e[0] + 3 * e[1] + 9 * e[2] + kNoCorrection);
      } else {
        *code = kV6SpinEscape;
        for (const int64_t value : e) {
          escape += encodeVarint64(value, escape);
        }
      }
      streams.misses += *code++ != kNoCorrection;
    }
  }
  streams.size[1] = static_cast<size_t>(code - streams.data[1].data());
  streams.size[2] = static_cast<size_t>(escape - streams.data[2].data());
  return true;
}

// After codeV6SpinCorrections, with the distances of a field: divides them by the largest divisor of `divisor` that
// all have, and returns it. A sensor may report its ranges in steps of several units.
int64_t divideV6SpinDistances(const V6ChunkGeometry& chunk, int64_t divisor, V6SpinStreams& streams) {
  int32_t* const distance = streams.distance.data();
  for (size_t i = 0; i < chunk.points && divisor != 1; ++i) {
    divisor = chunk.valid[i] ? std::gcd(divisor, int64_t{distance[i]}) : divisor;
  }
  if (divisor > 1) {
    for (size_t i = 0; i < chunk.points; ++i) {
      distance[i] /= static_cast<int32_t>(divisor);  // 0 at the invalid points
    }
  }
  return std::max<int64_t>(divisor, 1);  // 0 when all are 0
}

// The stream of the distances of n points, as a column section codes them. `valid` is null when all are valid; the
// others get the values that the decoder has there.
void codeV6SpinDistances(const uint8_t* valid, size_t n, V6Predictor predictor, size_t lag, V6SpinStreams& streams) {
  streams.size[0] = encodeV7Column(
      streams.distance.data(), valid, n, predictor, lag, streams.planes, streams.data[0], streams.spare,
      streams.first_plane);
}
void codeV6SpinDistances(const V6ChunkGeometry& chunk, V6Predictor predictor, size_t lag, V6SpinStreams& streams) {
  codeV6SpinDistances(
      chunk.mask == V6MaskKind::None ? nullptr : chunk.valid.data(), chunk.points, predictor, lag, streams);
}

#if defined(CLOUDINI_SSE41)
// Byte shuffle that packs the first bytes of the lanes set in the index, and their number.
struct V6LanePack {
  alignas(16) uint8_t shuffle[16];
  uint8_t count;
};
constexpr std::array<V6LanePack, 16> kV6LanePacks = [] {
  std::array<V6LanePack, 16> table{};
  for (unsigned lanes = 0; lanes < 16; ++lanes) {
    for (uint8_t& byte : table[lanes].shuffle) {
      byte = 0x80;
    }
    for (unsigned lane = 0; lane < 4; ++lane) {
      if ((lanes >> lane) & 1u) {
        table[lanes].shuffle[table[lanes].count++] = static_cast<uint8_t>(4 * lane);
      }
    }
  }
  return table;
}();

// Stands for the type of the integer field when its values are in V6SpinStreams::field32.
struct V6SpinField32 {};

// Block coder of a chunk with the spin model, 4 points per step: quantizes, takes the distances from the integer
// field `field` of type T (or from the points when T is void), predicts and writes the correction streams in one
// pass. The same as quantizeV6Chunk and codeV6SpinCorrections, but for the distances of the invalid points, and with
// their validity in streams.valid8 when there are any. `mask` is the mask kind that the chunk had before; it becomes
// the one of this cloud, whose bits are set in `valid_bits` (zeroed by the caller). False when those functions must
// code the chunk, or reject it: a value that needs double precision, a point with some but not all axes NaN, another
// mask kind, a field that is not the distance, or not a multiple of `divisor`.
template <V6MaskKind M, typename T, bool Rings, bool Moves>
bool encodeV6SpinBlocks(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t n, size_t first,
    const V6SpinModel& model, const V6RingGrid* grid, size_t field, int32_t divisor, V6SpinStreams& streams,
    uint8_t* valid_bits, V6MaskKind& mask) {
  constexpr bool kLinked = !std::is_void_v<T>;
  int32_t* const distance = streams.distance.ensure(n + 4);
  uint8_t* const valid8 = streams.valid8.ensure(n + 4);
  [[maybe_unused]] const int32_t* const field32 = streams.field32.data();
  uint8_t* code = streams.data[1].ensure(n + 4);
  uint8_t* escape = streams.data[2].ensure(3 * n * kMaxVarintBytes);
  const size_t width = model.cos.size();
  __m128 inv[3], centre[3];
  for (size_t axis = 0; axis < 3; ++axis) {
    inv[axis] = _mm_set1_ps(geometry.inv_resolution_f[v6SpinCoordinate(model.axis, axis)]);
    centre[axis] = _mm_set1_ps(model.centreSteps()[axis]);
  }
  const auto limit = static_cast<int32_t>(model.maxDistance() - 1);
  const __m128i limit4 = _mm_set1_epi32(limit);
  const __m128 limit_ps = _mm_set1_ps(static_cast<float>(limit));
  const __m128 minus_limit_ps = _mm_set1_ps(-static_cast<float>(limit));
  const __m128i lane_bits = _mm_setr_epi32(1, 2, 4, 8);
  const __m128i no_correction = _mm_set1_epi32(13), two = _mm_set1_epi32(2);
  const __m128i divisor4 = _mm_set1_epi32(divisor);
  const __m128 inv_divisor = _mm_set1_ps(1.0f / static_cast<float>(divisor));
  size_t invalid_points = 0, zero_points = 0, misses = 0;

  // Points i to i + count - 1 at `p`, where 4 can be read. along(x, y, z) gives their distances, predict(d, out) the
  // points at them.
  auto encode4 = [&](
      const uint8_t* p, size_t i, size_t count, [[maybe_unused]] const V6SpinMotion4* motion, auto&& along_line,
      auto&& predict) __attribute__((always_inline)) {
    const int lanes = (1 << count) - 1;
    __m128 v[3];
    loadV6Xyz4(geometry, p, point_step, 0, v[0], v[1], v[2]);
    if (model.axis != 0) {  // the coordinates of the model: see v6SpinCoordinate
      const __m128 x = v[0], y = v[1], z = v[2];
      v[0] = model.axis == 1 ? y : z, v[1] = model.axis == 1 ? z : x, v[2] = model.axis == 1 ? x : y;
    }
    __m128i q[3];
    __m128 nan[3];
    if (!quantizeV6x4(v[0], inv[0], q[0], nan[0]) || !quantizeV6x4(v[1], inv[1], q[1], nan[1]) ||
        !quantizeV6x4(v[2], inv[2], q[2], nan[2])) {
      return false;
    }
    const int any_nan = _mm_movemask_ps(_mm_or_ps(_mm_or_ps(nan[0], nan[1]), nan[2])) & lanes;
    // all three are 0.0f or -0.0f: the bits without the sign are 0
    const __m128i bits = _mm_castps_si128(_mm_or_ps(_mm_or_ps(v[0], v[1]), v[2]));
    const int zero =
        _mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(_mm_slli_epi32(bits, 1), _mm_setzero_si128()))) & lanes;
    int invalid = 0;
    if constexpr (M == V6MaskKind::NaN) {
      invalid = any_nan;
      if (any_nan != 0 && any_nan != (_mm_movemask_ps(_mm_and_ps(_mm_and_ps(nan[0], nan[1]), nan[2])) & lanes)) {
        return false;
      }
      zero_points += kV6LanePacks[static_cast<size_t>(zero)].count;
    } else {
      invalid = zero;
      if (any_nan != 0 || (M == V6MaskKind::None && zero != 0)) {
        return false;
      }
    }
    const int valid = lanes & ~invalid;
    const V6LanePack& pack = kV6LanePacks[static_cast<size_t>(valid)];
    if constexpr (M != V6MaskKind::None) {
      invalid_points += count - pack.count;
      const unsigned shifted = static_cast<unsigned>(valid) << (i % 8);
      valid_bits[i / 8] |= static_cast<uint8_t>(shifted);
      if (shifted > 0xFF) {
        valid_bits[i / 8 + 1] |= static_cast<uint8_t>(shifted >> 8);
      }
      const __m128i set = _mm_cmpeq_epi32(_mm_and_si128(_mm_set1_epi32(valid), lane_bits), lane_bits);
      const __m128i bytes = _mm_shuffle_epi8(_mm_srli_epi32(set, 31), _mm_set1_epi32(0x0C080400));
      const int bytes4 = _mm_cvtsi128_si32(bytes);
      std::memcpy(valid8 + i, &bytes4, sizeof(bytes4));
    }

    __m128i d;
    if constexpr (kLinked) {
      int32_t value[4];
      for (size_t k = 0; k < 4; ++k) {
        if constexpr (std::is_same_v<T, V6SpinField32>) {
          value[k] = k < count ? field32[i + k] : 0;
        } else {
          value[k] = k < count ? static_cast<int32_t>(ToInt64<T>(p + field + k * point_step)) : 0;
        }
      }
      d = _mm_loadu_si128(reinterpret_cast<const __m128i*>(value));
      // a distance at the valid points, 0 at the others
      const int in_range = _mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(_mm_max_epu32(d, limit4), limit4)));
      const int is_zero = _mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(d, _mm_setzero_si128())));
      if (in_range != 0xF || (invalid & ~is_zero) != 0) {
        return false;
      }
    } else {
      const auto coordinate = [&](size_t axis) {
        return model.in_steps ? _mm_mul_ps(v[axis], inv[axis]) : _mm_cvtepi32_ps(q[axis]);
      };
      __m128 still[3] = {coordinate(0), coordinate(1), coordinate(2)};
      if constexpr (Moves) {
        motion->back(still);
      } else {
        for (size_t axis = 0; axis < 3; ++axis) {
          still[axis] = _mm_sub_ps(still[axis], centre[axis]);
        }
      }
      const __m128 along = along_line(still[0], still[1], still[2]);
      d = _mm_cvtps_epi32(_mm_min_ps(_mm_max_ps(along, minus_limit_ps), limit_ps));
    }
    __m128i divided = d;
    if (kLinked && divisor != 1) {
      // the quotient of a multiple is exact after rounding: |d| < 2^22
      divided = _mm_cvtps_epi32(_mm_mul_ps(_mm_cvtepi32_ps(d), inv_divisor));
      if (_mm_movemask_epi8(_mm_cmpeq_epi32(_mm_mullo_epi32(divided, divisor4), d)) != 0xFFFF) {
        return false;
      }
    }
    _mm_storeu_si128(reinterpret_cast<__m128i*>(distance + i), divided);
    if (valid == 0) {
      return true;
    }

    __m128i predicted[3];
    predict(d, predicted);
    const __m128i one = _mm_set1_epi32(1);
    const __m128i ex = _mm_add_epi32(_mm_sub_epi32(q[0], predicted[0]), one);  // plus 1
    const __m128i ey = _mm_add_epi32(_mm_sub_epi32(q[1], predicted[1]), one);
    const __m128i ez = _mm_add_epi32(_mm_sub_epi32(q[2], predicted[2]), one);
    const __m128i largest = _mm_max_epu32(_mm_max_epu32(ex, ey), ez);
    const __m128i small = _mm_cmpeq_epi32(_mm_max_epu32(largest, two), two);  // all three in [0, 2]
    const __m128i sum = _mm_add_epi32(
        _mm_add_epi32(ex, _mm_add_epi32(ey, _mm_slli_epi32(ey, 1))), _mm_add_epi32(ez, _mm_slli_epi32(ez, 3)));
    const __m128i codes = _mm_blendv_epi8(_mm_set1_epi32(kV6SpinEscape), sum, small);
    const int packed =
        _mm_cvtsi128_si32(_mm_shuffle_epi8(codes, _mm_load_si128(reinterpret_cast<const __m128i*>(pack.shuffle))));
    std::memcpy(code, &packed, sizeof(packed));
    code += pack.count;
    const int hits = _mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(codes, no_correction)));
    misses += kV6LanePacks[static_cast<size_t>(valid & ~hits)].count;
    const int escapes = valid & ~_mm_movemask_ps(_mm_castsi128_ps(small));
    if (escapes != 0) {
      int32_t e[3][4];
      _mm_storeu_si128(reinterpret_cast<__m128i*>(e[0]), _mm_sub_epi32(ex, one));
      _mm_storeu_si128(reinterpret_cast<__m128i*>(e[1]), _mm_sub_epi32(ey, one));
      _mm_storeu_si128(reinterpret_cast<__m128i*>(e[2]), _mm_sub_epi32(ez, one));
      for (int k = 0; k < 4; ++k) {
        for (int axis = 0; axis < 3 && ((escapes >> k) & 1); ++axis) {
          escape += encodeVarint64(e[axis][k], escape);
        }
      }
    }
    return true;
  };

  std::vector<uint8_t> tail(4 * point_step);
  V6SpinMotionLookup motions(model);
  if constexpr (Rings) {
    const V6SpinRings4 rings(model, *grid);
    std::vector<V6SpinProjection> projections;  // by slot
    for (size_t r = 0; r < grid->height; ++r) {
      projections.emplace_back(model, grid->places.empty() ? r : static_cast<size_t>(grid->ring_of_slot[r]));
    }
    for (size_t i = 0; i < n; i += 4) {
      const size_t count = std::min<size_t>(4, n - i);
      const uint8_t* p = points + i * point_step;
      int32_t row[4] = {}, column[4] = {};
      const int32_t *rows = grid->slots() + first + i, *columns = grid->column.data() + first + i;
      if (count < 4) {
        std::memcpy(tail.data(), p, count * point_step);
        std::copy_n(rows, count, row), std::copy_n(columns, count, column);
        p = tail.data(), rows = row, columns = column;
      }
      V6SpinRings4::Rows other;
      const V6SpinRings4::Points at = rings.locate(rows, columns, other);
      const auto along = [&](__m128 x, __m128 y, __m128 z) {
        static_assert(sizeof(V6SpinProjection) == 4 * sizeof(float));
        const V6SpinProjection* const table = projections.data();
        __m128 of_rows[4];  // x, y, z and offset
        for (size_t k = 0; k < 4; ++k) {
          of_rows[k] = _mm_loadu_ps(reinterpret_cast<const float*>(table + rows[k]));
        }
        _MM_TRANSPOSE4_PS(of_rows[0], of_rows[1], of_rows[2], of_rows[3]);
        return V6SpinProjection::along(
            x, y, z, _mm_cvtepi32_ps(at.cos), _mm_cvtepi32_ps(at.sin), of_rows[0], of_rows[1], of_rows[2], of_rows[3]);
      };
      const V6SpinMotion4* const motion = Moves ? &motions.at(columns) : nullptr;
      const auto predict = [&](__m128i d, __m128i(&out)[3]) { rings.predict<Moves>(at, d, out, motion); };
      if (!encode4(p, i, count, motion, along, predict)) {
        return false;
      }
    }
  }
  for (size_t i = Rings ? n : 0; i < n;) {
    const size_t r = (first + i) / width;
    size_t column = (first + i) % width;
    const size_t row_end = std::min(n, i + width - column);
    const V6SpinRow4 row(model, r);
    const V6SpinProjection projection(model, r);
    const __m128 px = _mm_set1_ps(projection.x), py = _mm_set1_ps(projection.y);
    const __m128 pz = _mm_set1_ps(projection.z), offset = _mm_set1_ps(projection.offset);
    const auto encode_row4 = [&](const uint8_t* p, size_t count, const int32_t* cos, const int32_t* sin)
        __attribute__((always_inline)) {
      const V6SpinMotion4* motion = nullptr;
      if constexpr (Moves) {
        motion = &motions.from(column, count);
      }
      const auto along = [&](__m128 x, __m128 y, __m128 z) {
        return V6SpinProjection::along(
            x, y, z, _mm_cvtepi32_ps(_mm_loadu_si128(reinterpret_cast<const __m128i*>(cos))),
            _mm_cvtepi32_ps(_mm_loadu_si128(reinterpret_cast<const __m128i*>(sin))), px, py, pz, offset);
      };
      const auto predict = [&](__m128i d, __m128i(&out)[3]) { row.predict<Moves>(cos, sin, d, out, motion); };
      return encode4(p, i, count, motion, along, predict);
    };
    for (; i + 4 <= row_end; i += 4, column += 4) {
      if (!encode_row4(points + i * point_step, 4, model.cos.data() + column, model.sin.data() + column)) {
        return false;
      }
    }
    if (i < row_end) {
      const size_t count = row_end - i;
      std::memcpy(tail.data(), points + i * point_step, count * point_step);
      int32_t cos[4] = {}, sin[4] = {};
      std::copy_n(model.cos.data() + column, count, cos);
      std::copy_n(model.sin.data() + column, count, sin);
      if (!encode_row4(tail.data(), count, cos, sin)) {
        return false;
      }
      i = row_end;
    }
  }
  if (zero_points > invalid_points) {  // M is NaN, but Zero is the mask kind of this cloud
    return false;
  }
  mask = invalid_points > 0 ? M : V6MaskKind::None;
  streams.misses = misses;
  streams.size[1] = static_cast<size_t>(code - streams.data[1].data());
  streams.size[2] = static_cast<size_t>(escape - streams.data[2].data());
  return true;
}

// encodeV6SpinBlocks for the types known at run time; `field` is null for distances from the points.
bool encodeV6SpinBlocks(
    const V6Geometry& geometry, const uint8_t* points, size_t point_step, size_t n, size_t first,
    const V6SpinModel& model, const V6RingGrid* grid, const PointField* field, int32_t divisor, V6SpinStreams& streams,
    uint8_t* valid_bits, V6MaskKind& mask) {
  auto with_grid = [&]<typename T, bool Rings, bool Moves>(
                       std::type_identity<T>, std::bool_constant<Rings>, std::bool_constant<Moves>) {
    const size_t offset = field ? field->offset : 0;
    return withV6Mask(mask, [&](auto mask_tag) {
      return encodeV6SpinBlocks<decltype(mask_tag)::value, T, Rings, Moves>(
          geometry, points, point_step, n, first, model, grid, offset, divisor, streams, valid_bits, mask);
    });
  };
  auto with_type = [&]<typename T>(std::type_identity<T> type) {
    return grid ? with_grid(type, std::true_type{}, std::false_type{})
                : with_grid(type, std::false_type{}, std::false_type{});
  };
  if (!field) {
    const std::type_identity<void> type;
    if (model.has_motion) {
      return grid ? with_grid(type, std::true_type{}, std::true_type{})
                  : with_grid(type, std::false_type{}, std::true_type{});
    }
    return with_type(type);
  }
  if (model.has_motion) {
    return false;  // the encoder fits a motion only to distances from the points
  }
  switch (field->type) {
    case FieldType::UINT16:
      return with_type(std::type_identity<uint16_t>{});
    case FieldType::UINT32:
      return with_type(std::type_identity<uint32_t>{});
    default: {  // unusual types of a range
      readV6IntColumn(points, point_step, *field, n, streams.field);
      int32_t* const field32 = streams.field32.ensure(n);
      for (size_t i = 0; i < n; ++i) {
        const int64_t value = streams.field[i];
        field32[i] = value == static_cast<int32_t>(value) ? static_cast<int32_t>(value) : -1;
      }
      return with_type(std::type_identity<V6SpinField32>{});
    }
  }
}
#endif

// The predictor of the distances of a chunk with the smallest stream.
V6Predictor chooseV6SpinPredictor(const V6ChunkGeometry& chunk, size_t lag, V6SpinStreams& streams) {
  V6Predictor best = V6Predictor::Previous;
  size_t best_bytes = std::numeric_limits<size_t>::max();
  for (const V6Predictor candidate : kV6Predictors) {
    if (usableV6Predictor(candidate, lag, chunk.points) != candidate) {
      continue;
    }
    codeV6SpinDistances(chunk, candidate, lag, streams);
    if (streams.size[0] < best_bytes) {
      best_bytes = streams.size[0];
      best = candidate;
    }
  }
  return best;
}

// The parameters of the model as they are stored (see decodeV6SpinModel).
std::vector<uint8_t> serializeV6SpinModel(const V6SpinModel& model, const V6SpinStorage& storage) {
  std::vector<uint8_t> out;
  appendUVarint(model.cos.size(), out);
  appendUVarint(model.rows.size(), out);
  for (const int value : {model.fraction, model.scale, storage.origin_shift, storage.direction_shift}) {
    out.push_back(static_cast<uint8_t>(value));
  }
  const auto kind = static_cast<uint8_t>(storage.columns.kind);
  out.push_back(static_cast<uint8_t>(
      kind | (model.hasFrame() ? kSpinHasFrame : 0) | (model.has_motion ? kSpinHasMotion : 0) |
      (model.places.empty() ? 0 : kSpinHasPlaces)));
  auto append = [&out](int64_t value) {
    uint8_t bytes[kMaxVarintBytes];
    out.insert(out.end(), bytes, bytes + encodeVarint64(value, bytes));
  };
  if (storage.columns.kind == V6SpinColumns::CosSin) {
    for (const auto* values : {&model.cos, &model.sin}) {
      int64_t previous = 0, step = 0;  // nearly the same step from every column to the next
      for (const int32_t value : *values) {
        append(value - previous - step);
        step = value - previous;
        previous = value;
      }
    }
  } else {
    append(storage.columns.start);
    append(storage.columns.step);
    if (storage.columns.kind == V6SpinColumns::StepResiduals) {
      out.push_back(static_cast<uint8_t>(storage.columns.shift));
      for (const int64_t residual : storage.columns.residuals) {
        append(residual);
      }
    }
  }
  for (const V6SpinRow& row : model.rows) {
    for (const int64_t value : row.origin) {
      append(value >> storage.origin_shift);
    }
  }
  for (const V6SpinRow& row : model.rows) {
    for (const int64_t value : row.direction) {
      append(value >> storage.direction_shift);
    }
  }
  if (model.hasFrame()) {
    out.push_back(static_cast<uint8_t>(model.axis));
    std::for_each(model.centre.begin(), model.centre.end(), append);
  }
  if (model.has_motion) {
    std::for_each(model.motion.speed.begin(), model.motion.speed.end(), append);
    std::for_each(model.motion.tilt.begin(), model.motion.tilt.end(), append);
  }
  if (!model.places.empty()) {
    appendUVarint(static_cast<uint64_t>(model.back_step), out);
    for (const int32_t place : model.places) {
      appendUVarint(static_cast<uint64_t>(place), out);
    }
  }
  return out;
}

}  // namespace

//==========================================================================================
// Encoder

bool UsesV6Codec(const EncodingInfo& info) {
  if (info.version < 6 || info.encoding_opt != EncodingOptions::LOSSY || info.fields.size() < kV6GeometryFields) {
    return false;
  }
  for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
    const auto& field = info.fields[axis];
    if (field.type != FieldType::FLOAT32 || !isV6Resolution(field.resolution)) {
      return false;
    }
  }
  return true;
}

size_t V6StageBufferSize(const EncodingInfo& info, size_t points_per_chunk) {
  return V5StageBufferSize(info, points_per_chunk) + points_per_chunk / 8 + 1024;
}

// What an encoder reuses from cloud to cloud: buffers, and the encoder of the integer fields with the modes
// it chose (the fields of a PointcloudEncoder never change).
struct V6EncoderScratch {
  std::unique_ptr<AdaptiveIntSectionsEncoder> adaptive;
  V6ChunkGeometry chunk;
  V6Streams streams;
  V6SpinStreams spin;
  V6RingGrid grid;
  std::vector<uint8_t> mask_bits;
  std::vector<size_t> section_starts;
  std::vector<uint8_t> trial;  // output of trial compressions
  std::vector<int64_t> column_quantized;
  std::vector<uint8_t> column_nan;
  // column sections: the values of each field, its stream, and the validity of the points
  std::vector<ScratchArray<int32_t>> columns;
  ScratchArray<uint8_t> column_stream;
  std::vector<uint8_t> column_valid;
  std::vector<uint8_t> probe_points;
  std::vector<uint8_t> skip_fields;  // by the integer sections: coded elsewhere
  ScratchArray<uint8_t> planes, spare;
};

namespace {

// The coding of the column sections is chosen on twice this many points.
constexpr size_t kColumnProbePoints = 8192;
constexpr size_t kColumnMinGain = 256;  // the least gain of a column section, in points per byte
constexpr size_t kMedianMinGain = 50;   // and of the Median predictor there, as a part of the size
constexpr size_t kMaxListedFields = kV6GeometryFields + 32;

// A spin model that lasts for this many clouds is of a sensor that does not change all the time.
constexpr uint32_t kSpinSettledClouds = 8;

// Encodes the chunks of one cloud. The lag, the predictor and mask kind of each chunk, and the modes of the
// integer fields come from the previous clouds of the stream (V6EncoderState), which may have another size:
// unorganized scans vary from cloud to cloud. They are probed again every kV6ReprobeInterval clouds, and
// the chunk choices also for a chunk the previous clouds did not have.
class V6CloudEncoder {
 public:
  using ChunkChoice = V6EncoderState::ChunkChoice;

  V6CloudEncoder(const EncodingInfo& info, V6EncoderState& state, size_t points_count, size_t points_per_chunk)
      : info_(info),
        state_(state),
        geometry_(makeV6Geometry(info)),
        points_count_(points_count),
        points_per_chunk_(points_per_chunk),
        ring_field_(findField(info, "ring", isV7RingField)),
        range_field_(findField(info, "range", isV7RangeField)) {
    std::vector<size_t> adaptive_indexes;
    for (size_t index = kV6GeometryFields; index < info.fields.size(); ++index) {
      const auto& field = info.fields[index];
      if (isV6FloatColumn(info, index)) {
        regular_.emplace_back(index, nullptr);
      } else if (IsAdaptiveIntType(field.type)) {
        adaptive_indexes.push_back(index);
      } else {
        regular_.emplace_back(index, CreateCompatibleEncoder(info, field));
      }
    }
    if (!state_.scratch) {
      state_.scratch = std::make_shared<V6EncoderScratch>();
    }
    if (!state_.scratch->adaptive) {
      state_.scratch->adaptive = std::make_unique<AdaptiveIntSectionsEncoder>(info, adaptive_indexes, points_per_chunk);
    }

    const size_t chunks_count = (points_count + points_per_chunk - 1) / points_per_chunk;
    // The row width of an organized cloud is no lag for a cloud in firing order, nor are the choices made with it. Not
    // without the lidar model: the bytes of version 6 stay as they are.
    const bool other_order = state_.lidar_model != 0 && state_.organized != (info.height > 1);
    state_.organized = info.height > 1;
    if (state_.encodes++ % kV6ReprobeInterval == 0 || other_order) {
      state_.lag.reset();
      state_.chunks.resize(chunks_count);
      for (ChunkChoice& choice : state_.chunks) {
        choice.predictor = choice.planes = choice.spin_planes = ChunkChoice::kNotProbed;
      }
      state_.columns.clear();
      state_.spin.probe = true;
      state_.scratch->adaptive->resetModes();
    } else {
      state_.chunks.resize(chunks_count);
      if (state_.scratch->adaptive->modesAreStale()) {  // the integer fields changed: choose their modes again
        state_.scratch->adaptive->resetModes();
      }
    }
    if (info.height > 1) {  // organized clouds: the point one row up
      state_.lag = info.width;
    }
  }

  // Before the chunks: fits the spin model when it is time to, and chooses the chunks that use it.
  void beginCloud(const uint8_t* cloud) {
    cloud_ = cloud;
    if (state_.lidar_model == 0) {
      return;
    }
    state_.spin.stale |= spinModelIsStale();
    state_.spin.points = state_.spin.misses = 0;
    if (geometry_.resolution[0] != geometry_.resolution[1] || !findSpinGrid(cloud)) {  // the model rotates x into y
      return;
    }
    refitSpinColumns(cloud);
    startSpinCloud(cloud);
    if (state_.spin.predictors.size() < state_.chunks.size()) {
      // A ring grid of the same size can have more points, and so more chunks: compared at the next probe.
      state_.spin.predictors.resize(state_.chunks.size(), ChunkChoice::kNotProbed);
      compareSpinSoon();
    }
    // The lag of a cloud that is not organized is found again from time to time, also when the model stays and no chunk
    // was probed.
    for (size_t first = 0; !state_.lag && first < points_count_; first += points_per_chunk_) {
      V6ChunkGeometry& chunk = state_.scratch->chunk;
      const size_t n = std::min(points_per_chunk_, points_count_ - first);
      quantizeV6Chunk(geometry_, cloud + first * info_.point_step, info_.point_step, n, chunk);
      if (!chunk.raw) {
        state_.lag = detectV6Lag(chunk);
      }
    }
    state_.spin.points = state_.spin.misses = 0;  // of this cloud, from here on
  }

  // The rows of the cloud, and how its columns follow from them, are those that the state is for. The highest rings may
  // have no return in this cloud.
  bool hasRowsOfState() const {
    const V6SpinModel& model = state_.spin.chosen.model;
    return state_.spin.rings == (grid_ != nullptr) &&
           (!grid_ || model.empty() || (grid_->places == model.places && grid_->back_step == model.back_step)) &&
           (grid_ ? spin_height_ <= state_.spin.height : spin_height_ == state_.spin.height);
  }

  // Fits the model, or tries it against the standard predictors, when it is time to.
  void startSpinCloud(const uint8_t* cloud) {
    const bool same_size = state_.spin.width == spin_width_ && hasRowsOfState();
    if (same_size && !state_.spin.stale) {
      if (++state_.spin.clouds >= kSpinSettledClouds) {
        state_.spin.fit.wait = state_.spin.fit.interval = 1;
        state_.spin.refit_failed = false;
      }
    } else {
      if (same_size && state_.spin.clouds >= kSpinSettledClouds) {
        state_.spin.fit.wait = 0;  // the sensor changed, after a while
      }
      state_.spin.clouds = 0;
      if (state_.spin.fit.wait == 0) {
        state_.spin.width = spin_width_;
        state_.spin.height = spin_height_;
        state_.spin.rings = grid_ != nullptr;
        state_.spin.stale = false;
        state_.spin.fit.startWait();
        probeSpin(cloud, /*refit=*/true);
        compareSpinSoon();
        state_.spin.probe = false;
        use_spin_ = !state_.spin.chosen.model.empty();
        return;
      }
      --state_.spin.fit.wait;
      if (!same_size) {
        return;  // with the standard predictors; the next cloud may be of the size of the model again
      }
    }
    if (state_.spin.probe && --state_.spin.compare_in == 0) {
      const bool had_model = !state_.spin.chosen.model.empty();
      probeSpin(cloud, /*refit=*/!had_model);
      if (had_model && state_.spin.chosen.model.empty()) {  // it was good until now: it may be this cloud only
        compareSpinSoon();
      } else {
        state_.spin.compare_in = state_.spin.compare_interval;
        state_.spin.compare_interval = std::min<uint32_t>(2 * state_.spin.compare_interval, 64);
      }
    }
    state_.spin.probe = false;
    use_spin_ = !state_.spin.chosen.model.empty();
  }

  // The rows and columns of the model: those of an organized cloud, or, when the cloud is not stored row by row, those
  // that the ring field gives (see V6RingGrid). False when there are none.
  bool findSpinGrid(const uint8_t* cloud) {
    grid_ = nullptr;
    spin_width_ = info_.width;
    spin_height_ = info_.height;
    if (uint64_t{info_.width} * info_.height != points_count_) {  // the decoder checks the model against the size
      return false;
    }
    const bool organized = info_.height > 1 && info_.width >= kSpinMinColumns;
    if (ring_field_ == kNoField) {
      return organized;
    }
    V6RingGrid& grid = state_.scratch->grid;
    const auto read_rings = [&](size_t n, int32_t* out) {
      return readV7Column(info_.fields[ring_field_], cloud, info_.point_step, n, out);
    };
    std::array<int32_t, 1024> start{};
    const size_t prefix = std::min(points_count_, start.size());  // tells the clouds that are stored row by row
    if (!read_rings(prefix, start.data())) {
      return organized;
    }
    size_t repeated = 0;
    for (size_t i = 1; i < prefix; ++i) {
      repeated += start[i] == start[i - 1];
    }
    if (2 * repeated > prefix) {
      return organized;
    }
    // When the last fit gave no model, the columns are only for the clouds with another fit: they all may have another
    // width, so only `spin.fit` tells which.
    if (state_.spin.rings && state_.spin.chosen.model.empty()) {
      if (state_.spin.fit.wait > 0) {
        --state_.spin.fit.wait;
        return false;
      }
      state_.spin.stale = true;
    }
    V6RingGrid::resize(grid.row, points_count_);
    if (!read_rings(points_count_, grid.row.data())) {
      return organized;
    }
    const uint32_t highest = highestRing(grid.row);
    if (highest == 0 || highest >= V6RingGrid::kMaxRings) {
      return organized;
    }
    grid.height = highest + 1;
    if (!findGridColumns(grid) || grid.width < kSpinMinColumns) {
      return organized;
    }
    grid_ = &grid;
    spin_width_ = grid.width;
    spin_height_ = grid.height;
    return true;
  }

  // Finds the columns of the points of a ring grid: with the places of the rings of the model, with rings that rise, or
  // with places found from this cloud. On average at least half of the rings must have a point in every column.
  bool findGridColumns(V6RingGrid& grid) {
    const size_t rings = grid.height;
    const auto has_columns = [&](const std::vector<int32_t>& places, int32_t back_step) {
      grid.setPlaces(places, back_step);
      const auto [low, high] = grid.findColumns(points_count_, 0);
      grid.width = static_cast<size_t>(high - low) + 1;
      grid.height = places.empty() ? rings : places.size();
      if (2 * uint64_t{points_count_} < uint64_t{grid.width} * rings) {
        return false;
      }
      for (size_t i = 0; low < 0 && i < points_count_; ++i) {
        grid.column[i] -= low;
      }
      return true;
    };
    const V6SpinModel& model = state_.spin.chosen.model;
    if ((model.places.size() >= rings && has_columns(model.places, model.back_step)) || has_columns({}, 0)) {
      return true;
    }
    if (state_.spin.places.wait > 0) {
      --state_.spin.places.wait;
      return false;
    }
    const std::vector<int32_t> places = findRingPlaces({grid.row.data(), points_count_}, rings);
    // The second one for points in the order of their times, see V6RingGrid.
    if (has_columns(places, 0) || has_columns(places, static_cast<int32_t>(rings / 4))) {
      state_.spin.places.interval = 1;
      return true;
    }
    state_.spin.places.startWait();
    return false;
  }

  // When the model does not describe the clouds any more, or they have another width, the azimuths of the columns may
  // be all that changed: then they are fitted to this cloud and, if that was right, to every next one. A model with a
  // motion is still better than none while it waits for the next whole fit.
  void refitSpinColumns(const uint8_t* cloud) {
    const bool same_width = state_.spin.width == spin_width_;
    if (state_.spin.chosen.model.empty() || !hasRowsOfState() ||
        (state_.spin.refit_every_cloud && state_.spin.stale &&
         !(state_.spin.chosen.model.has_motion && state_.spin.fit.wait > 0)) ||
        (!state_.spin.refit_every_cloud && ((same_width && !state_.spin.stale) || state_.spin.refit_failed))) {
      return;
    }
    V6SpinModel model = state_.spin.chosen.model;
    V6SpinInput input{cloud, info_.point_step, {}, {}, spin_width_, model.rows.size(), {}};
    for (size_t axis = 0; axis < 3; ++axis) {
      input.offset[axis] = geometry_.offset[v6SpinCoordinate(model.axis, axis)];
      input.inv_resolution[axis] = geometry_.inv_resolution[v6SpinCoordinate(model.axis, axis)];
    }
    if (!RefitV6SpinColumns(input, model, grid_)) {
      return;
    }
    std::optional<V6SpinState> before;
    if (!state_.spin.refit_every_cloud && !same_width) {
      before = state_.spin;
    }
    V6SpinStorage& storage = state_.spin.chosen.storage;
    storage.columns = std::move(stepV6SpinColumns(model, {kRefitColumnsShift}).front());
    setV6SpinColumns(storage.columns, model);
    state_.spin.chosen.parameters = serializeV6SpinModel(model, storage);
    state_.spin.chosen.model = std::move(model);
    state_.spin.width = spin_width_;
    state_.spin.predictors.resize(
        state_.chunks.size(), state_.spin.predictors.empty() ? ChunkChoice::kNotProbed : state_.spin.predictors.back());
    if (!state_.spin.refit_every_cloud) {
      state_.spin.refit_every_cloud = true;
      state_.spin.points = state_.spin.misses = 0;
      probeSpin(cloud, /*refit=*/false);
      // A few more points are off than after a whole fit. With many more it is another sensor; but not for a model with
      // a motion, which moves the points off the rows of the first cloud: there only the measured size counts.
      const double share = static_cast<double>(state_.spin.misses) / std::max<double>(1.0, state_.spin.points);
      const double fit_share = state_.spin.fit_share.value_or(share);
      state_.spin.refit_every_cloud =
          !state_.spin.chosen.model.empty() &&
          (state_.spin.chosen.model.has_motion || share <= std::max(1.5 * fit_share, fit_share + 0.1));
      state_.spin.stale = !state_.spin.refit_every_cloud;
      state_.spin.points = state_.spin.misses = 0;
      if (state_.spin.refit_every_cloud) {
        state_.spin.fit_share = share;  // what to expect of the next clouds
      }
      if (state_.spin.stale && before) {  // the next cloud may be of the size of the model again
        state_.spin = std::move(*before);
        spin_planes_.clear();
      }
      state_.spin.refit_failed = !state_.spin.refit_every_cloud;
    }
  }

  // After the chunks.
  void endCloud() {
    if (columns_are_stale_) {
      state_.columns.clear();  // the next cloud chooses again
    }
  }

  std::vector<size_t>& sectionStarts() {
    return state_.scratch->section_starts;
  }

  // Appends the stage-1 sections of chunk `chunk_index` (n points) to `out`, calling mark_section() before
  // each one.
  void encodeChunk(
      const uint8_t* points, size_t n, size_t chunk_index, BufferView& out, const std::function<void()>& mark_section) {
    ChunkChoice& choice = state_.chunks[chunk_index];
    if (state_.columns_with_model != use_spin_) {  // coded as the distances of the model, or not
      state_.columns_with_model = use_spin_;
      state_.columns.clear();
    }
    if (use_spin_ && state_.spin.predictors[chunk_index] != ChunkChoice::kNotProbed) {
      if (const std::optional<SpinSection> spin = encodeSpin(points, n, chunk_index, out, mark_section)) {
        appendOtherFields(points, n, out, mark_section, spin->valid_bits, state_.lag.value_or(0), *spin);
        return;
      }
    }
    if (choice.predictor == ChunkChoice::kNotProbed) {
      probeChunk(points, n, choice);
    }
    V6Streams& streams = state_.scratch->streams;
    const bool probe_planes = info_.version >= 7 && choice.planes == ChunkChoice::kNotProbed;
    streams.planes = info_.version >= 7 && !probe_planes ? choice.planes : 0;
    V6GeometryHeader header = codeGeometry(points, n, choice);
    std::array<size_t, 3>& first_plane = streams.first_plane;
    if (info_.version >= 7 && header.mode == V6GeometryMode::Predicted) {
      for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
        if (first_plane[axis] == 0 && (probe_planes || ((choice.planes >> axis) & 1))) {
          first_plane[axis] = splitStream(streams.data[axis], streams.size[axis], probe_planes);
        }
        header.planes |= static_cast<uint8_t>((first_plane[axis] != 0) << axis);
      }
      choice.planes = probe_planes ? header.planes : choice.planes;
    }
    appendV6GeometryHeader(header, info_.version, out);
    for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
      mark_section();
      if (header.mode == V6GeometryMode::Raw) {
        appendRawFloatColumn(out, points, info_.point_step, geometry_.offset[axis], n);
      } else {
        appendStream(streams.data[axis], streams.size[axis], first_plane[axis], out, mark_section);
      }
    }
    appendOtherFields(points, n, out, mark_section, header.valid_bits, header.lag, {});
  }

 private:
  // The first field after x, y, z with this name that has accept(info, index), if it shares no bytes with another one:
  // the decoder writes it together with x, y, z, not in the order of the fields. Else kNoField.
  static size_t findField(
      const EncodingInfo& info, std::string_view name, bool (*accept)(const EncodingInfo&, size_t)) {
    for (size_t index = kV6GeometryFields; index < info.fields.size() && index < 255; ++index) {
      if (info.fields[index].name == name && accept(info, index)) {
        return sharesBytes(info, index) ? kNoField : index;
      }
    }
    return kNoField;
  }

  // The next probe compares the model with the standard predictors.
  void compareSpinSoon() {
    state_.spin.compare_in = 1;
    state_.spin.compare_interval = 2;
  }

  // The previous cloud had many more points off the model than the cloud it was fitted to: the sensor changed.
  bool spinModelIsStale() {
    if (state_.spin.points == 0) {
      return false;
    }
    const double share = static_cast<double>(state_.spin.misses) / static_cast<double>(state_.spin.points);
    if (!state_.spin.fit_share) {
      state_.spin.fit_share = share;  // that was the cloud it was fitted to
    }
    return share > std::max(1.5 * *state_.spin.fit_share, *state_.spin.fit_share + 0.02);
  }

  // Chooses the lag (once per probe) and the predictor of the chunk on its first points, and counts its
  // mask kind over all of them, so that every choice is the one the two-pass path would make. A chunk
  // whose first points are raw stays unprobed: it is raw.
  void probeChunk(const uint8_t* points, size_t n, ChunkChoice& choice) {
    V6ChunkGeometry& chunk = state_.scratch->chunk;
    const size_t probe = info_.version >= 7 ? n : std::min(n, kV6ProbePoints);
    const size_t prefix = state_.lag ? probe : std::max(probe, std::min(n, kV6LagDetectPoints));
    quantizeV6Chunk(
        geometry_, points, info_.point_step, prefix, chunk,
        prefix < n ? std::optional(scanV6MaskKind(geometry_, points, info_.point_step, n)) : std::nullopt);
    if (chunk.raw) {
      return;
    }
    if (!state_.lag) {
      state_.lag = detectV6Lag(chunk);
    }
    choice.predictor = static_cast<uint8_t>(chooseV6Predictor(chunk, probe, *state_.lag, state_.scratch->streams));
    choice.mask = static_cast<uint8_t>(chunk.mask);
  }

  // The compression that the sizes are compared after: the one of the encoder, else the one the caller applies later.
  CompressionOption stage2Compression() const {
    return info_.compression_opt != CompressionOption::NONE ? info_.compression_opt : info_.later_compression;
  }

  // Size of a stream after stage 2.
  size_t compressedSize(std::span<const uint8_t> stream) {
    const CompressionOption stage2 = stage2Compression();
    if (stage2 == CompressionOption::NONE) {
      return stream.size();
    }
    std::vector<uint8_t>& buffer = state_.scratch->trial;
    buffer.resize(CompressBound(stage2, stream.size()));
    BufferView out(buffer.data(), buffer.size());
    return CompressChunk(stage2, ConstBufferView(stream.data(), stream.size()), out);
  }

  // A stream of varints after stage 2, as it is and as byte planes; first_plane is 0 when the planes are not better.
  struct StoredSizes {
    size_t plain = 0;
    size_t planes = 0;
    size_t first_plane = 0;

    size_t best() const {
      return first_plane != 0 ? planes : plain;
    }
  };

  // Compares them. The planes are left in the scratch buffer.
  StoredSizes compareStorage(const uint8_t* stream, size_t size) {
    StoredSizes sizes;
    sizes.plain = compressedSize({stream, size});
    if (stage2Compression() == CompressionOption::NONE) {
      return sizes;
    }
    V6EncoderScratch& scratch = *state_.scratch;
    uint8_t* const planes = scratch.planes.ensure(size + 8);
    const size_t first_plane = splitVarintPlanes(stream, size, planes, scratch.spare);
    if (first_plane == 0) {
      return sizes;
    }
    sizes.planes = compressedSize({planes, first_plane}) + compressedSize({planes + first_plane, size - first_plane});
    if (sizes.planes + sizes.plain / 256 + 16 < sizes.plain) {  // one more block for stage 2: not for a few bytes
      sizes.first_plane = first_plane;
    }
    return sizes;
  }

  // Stores a stream of varints as byte planes: in any case, or when `compare`, if they are smaller after stage 2.
  // Returns the size of the first plane, 0 when the stream is as it was.
  size_t splitStream(ScratchArray<uint8_t>& stream, size_t size, bool compare) {
    V6EncoderScratch& scratch = *state_.scratch;
    const size_t first_plane =
        compare ? compareStorage(stream.data(), size).first_plane
                : splitVarintPlanes(stream.data(), size, scratch.planes.ensure(size + 8), scratch.spare);
    if (first_plane != 0) {
      std::swap(stream, scratch.planes);
    }
    return first_plane;
  }

  // A stream as it is when first_plane is 0, else as byte planes: two blocks for stage 2.
  static void appendStream(
      ScratchArray<uint8_t>& stream, size_t size, size_t first_plane, BufferView& out,
      const std::function<void()>& mark_section) {
    const size_t first = first_plane != 0 ? first_plane : size;
    appendBytes(out, stream.data(), first);
    if (first < size) {
      mark_section();
      appendBytes(out, stream.data() + first, size - first);
    }
  }

  // codeV6SpinCorrections for a trial of `model`, by the block coder when it can.
  bool trySpinCorrections(
      const uint8_t* points, const V6ChunkGeometry& chunk, size_t first, const V6SpinModel& model, size_t field) {
    V6EncoderScratch& scratch = *state_.scratch;
    const bool linked = field != kNoField;
#if defined(CLOUDINI_SSE41)
    if (g_block_encoders) {
      V6MaskKind mask = chunk.mask;
      scratch.mask_bits.assign((chunk.points + 7) / 8, 0);
      if (encodeV6SpinBlocks(
              geometry_, points, info_.point_step, chunk.points, first, model, grid_,
              linked ? &info_.fields[field] : nullptr, /*divisor=*/1, scratch.spin, scratch.mask_bits.data(), mask)) {
        return true;
      }
    }
#endif
    return codeV6SpinCorrections(geometry_, points, info_.point_step, chunk, first, model, grid_, linked, scratch.spin);
  }

  // A model fitted to the cloud: with the distances of the integer field `field`, or from the points when it is
  // kNoField.
  // Then there may be others: with the distances as numbers of range steps of the sensor, and both in another frame.
  std::vector<V6SpinCandidate> fitSpin(const uint8_t* cloud, size_t field) {
    V6SpinInput input{cloud, info_.point_step, geometry_.offset, geometry_.inv_resolution, spin_width_, spin_height_,
                      {}};
    std::vector<int64_t> range;
    if (field != kNoField) {
      readV6IntColumn(cloud, info_.point_step, info_.fields[field], points_count_, range);
    }
    std::vector<std::array<float, 3>> rows;  // the points of a ring grid row by row, 0 where there is none
    if (grid_) {
      rows.assign(spin_width_ * spin_height_, {});
      std::vector<int64_t> row_range(field != kNoField ? rows.size() : 0);
      for (size_t i = 0; i < points_count_; ++i) {
        const size_t to = static_cast<size_t>(grid_->row[i]) * spin_width_ + static_cast<size_t>(grid_->column[i]);
        for (size_t axis = 0; axis < 3; ++axis) {
          rows[to][axis] = readF32(cloud + i * info_.point_step + geometry_.offset[axis]);
        }
        if (field != kNoField) {
          row_range[to] = range[i];
        }
      }
      input.points = reinterpret_cast<const uint8_t*>(rows.data());
      input.point_step = sizeof(rows[0]);
      input.offset = {0, sizeof(float), 2 * sizeof(float)};
      range = std::move(row_range);
    }
    input.distance = range;
    std::vector<V6SpinCandidate> candidates(4);
    for (V6SpinCandidate& candidate : candidates) {
      candidate.field = field;
    }
    FitV6SpinModel(input, candidates[0].model, &candidates[1].model, &candidates[2].model, &candidates[3].model);
    std::erase_if(candidates, [](const V6SpinCandidate& candidate) { return candidate.model.empty(); });
    for (V6SpinCandidate& candidate : candidates) {
      if (grid_) {
        candidate.model.places = grid_->places;
        candidate.model.back_step = grid_->back_step;
      }
      chooseSpinStorage(cloud, candidate);
    }
    return candidates;
  }

  // Stores a fitted model with the parameters that make its table and the corrections smallest, after stage 2 and
  // measured on the first points of each chunk. They become the parameters of the model: the encoder predicts as the
  // decoder will.
  void chooseSpinStorage(const uint8_t* cloud, V6SpinCandidate& candidate) {
    const bool linked = candidate.field != kNoField;
    struct Probe {
      V6ChunkGeometry chunk;
      std::vector<int64_t> field;
      const uint8_t* points = nullptr;
      size_t first = 0;
      double scale = 1.0;  // points of the chunk per point of the probe
    };
    std::vector<Probe> probes;
    for (size_t first = 0; first < points_count_; first += points_per_chunk_) {
      const size_t n = std::min(points_per_chunk_, points_count_ - first);
      const size_t count = std::min(n, kV6ProbePoints);
      const uint8_t* points = cloud + first * info_.point_step;
      Probe probe;
      quantizeV6Chunk(
          geometry_, points, info_.point_step, count, probe.chunk,
          scanV6MaskKind(geometry_, points, info_.point_step, n));
      if (probe.chunk.raw) {
        continue;
      }
      if (linked) {
        readV6IntColumn(points, info_.point_step, info_.fields[candidate.field], count, probe.field);
        if (!areV6Distances(probe.chunk, probe.field, candidate.model)) {
          continue;
        }
      }
      probe.points = points;
      probe.first = first;
      probe.scale = static_cast<double>(n) / static_cast<double>(count);
      probes.push_back(std::move(probe));
    }
    V6SpinStreams& spin = state_.scratch->spin;
    double best_cost = std::numeric_limits<double>::infinity();
    V6SpinModel best_model;
    V6SpinStorage best_storage;
    constexpr double kNotCoded = 0x1p40;  // more than any size: the variant that codes the most probes wins
    const auto consider = [&](V6SpinModel model, V6SpinStorage storage) {
      if (storage.columns.kind != V6SpinColumns::CosSin) {
        setV6SpinColumns(storage.columns, model);
      }
      roundV6SpinRows(model, storage.origin_shift, storage.direction_shift);
      std::vector<uint8_t> parameters = serializeV6SpinModel(model, storage);
      double cost = static_cast<double>(compressedSize(parameters));
      for (Probe& probe : probes) {
        if (cost >= best_cost) {
          return;  // it only grows
        }
        spin.field.swap(probe.field);
        if (trySpinCorrections(probe.points, probe.chunk, probe.first, model, candidate.field)) {
          cost += probe.scale * static_cast<double>(compressedSize(spin.stream(1)) + compressedSize(spin.stream(2)));
        } else {
          cost += kNotCoded;
        }
        spin.field.swap(probe.field);
      }
      if (cost < best_cost) {
        best_cost = cost;
        best_model = std::move(model);
        best_storage = std::move(storage);
        candidate.parameters = std::move(parameters);
      }
    };
    consider(candidate.model, {});
    for (V6SpinColumnTable& table : stepV6SpinColumns(candidate.model, {-1, 14, 12})) {  // of 24 and 6 microradians
      consider(candidate.model, {std::move(table), 0, 0});
    }
    // From a distance of 100 m a direction off by 2^-20 is off by 0.1 mm, and by 2^-24 by 6 um.
    const V6SpinColumnTable columns = best_storage.columns;
    for (const auto& [origin_shift, direction_shift] : {std::pair{4, 6}, {7, 10}}) {
      consider(candidate.model, {columns, origin_shift, direction_shift});
    }
    candidate.model = std::move(best_model);
    candidate.storage = std::move(best_storage);
  }

  // Compares the model it has with the standard predictors; or when `refit` one fitted to this cloud: with the
  // distances of the range field, and also with distances from the points if that saves nothing or most points are off.
  void probeSpin(const uint8_t* cloud, bool refit) {
    V6SpinCandidate kept = std::exchange(state_.spin.chosen, {});
    state_.spin.predictors.assign(state_.chunks.size(), ChunkChoice::kNotProbed);
    state_.scratch->spin.planes = false;  // the last chunk may have left it on: the trials compare the plain streams
    standard_sizes_.assign(state_.chunks.size(), 0);
    range_sizes_.assign(state_.chunks.size(), {});
    spin_planes_.clear();
    double saved = 0.0;
    if (!refit) {
      compareSpin(cloud, kept, saved, /*only_candidate=*/true);
      return;
    }
    state_.spin.fit_share.reset();
    state_.spin.refit_every_cloud = state_.spin.refit_failed = false;  // of the model before
    const size_t range_field = state_.lidar_model >= 2 ? range_field_ : kNoField;
    for (const size_t field : {range_field, kNoField}) {
      for (V6SpinCandidate& candidate : fitSpin(cloud, field)) {
        compareSpin(cloud, candidate, saved, /*only_candidate=*/false);
      }
      // A model of a moving sensor, or away from the origin, may do better without the field.
      const bool most_are_off = 2 * state_.spin.misses > state_.spin.points;
      if ((saved > 0.0 && !most_are_off) || range_field == kNoField) {
        return;
      }
    }
  }

  // Size after stage 2 of the distances of the chunk in the scratch buffers followed by the stream of a field.
  size_t sizeAfterDistances(std::span<const uint8_t> stream) {
    const std::span<const uint8_t> distances = state_.scratch->spin.stream(0);
    std::vector<uint8_t> both(distances.begin(), distances.end());
    both.insert(both.end(), stream.begin(), stream.end());
    return compressedSize(both);
  }

  // The stream of the "range" field at the points of the quantized chunk in the scratch buffers.
  std::span<const uint8_t> codeRangeField(const uint8_t* points, V6Predictor predictor) {
    V6EncoderScratch& scratch = *state_.scratch;
    const size_t n = scratch.chunk.points;
    thread_local ScratchArray<int32_t> values;
    readV7Column(info_.fields[range_field_], points, info_.point_step, n, values.ensure(n + 4));
    size_t first_plane = 0;
    const size_t size = encodeV7Column(
        values.data(), scratch.chunk.valid.data(), n, predictor, *state_.lag, /*planes=*/false, scratch.column_stream,
        scratch.spare, first_plane);
    return {scratch.column_stream.data(), size};
  }

  // Its size after stage 2, the same for every model.
  size_t rangeFieldSize(size_t chunk_index, const uint8_t* points, V6Predictor predictor) {
    size_t& size = range_sizes_[chunk_index][static_cast<size_t>(predictor)];
    if (size == 0) {
      size = compressedSize(codeRangeField(points, predictor));
    }
    return size;
  }

  // The size after stage 2 of the distances of that chunk followed by the "range" field, both with `predictor`.
  // The field repeats most residuals of the distances, and a point where the two differ breaks fewer of these matches
  // with the previous point than with a predictor that looks at several points.
  size_t sizeWithRangeField(const uint8_t* points, V6Predictor predictor) {
    codeV6SpinDistances(state_.scratch->chunk, predictor, *state_.lag, state_.scratch->spin);
    return sizeAfterDistances(codeRangeField(points, predictor));
  }

  // Compares a model with the standard predictors on each chunk, by the size after stage 2:
  // the corrections are nearly all the same byte, a whole byte each before it. A chunk uses the model when it
  // saves at least 10%, the cloud when that also pays for the parameters and saves more than `best_saved` bytes: the
  // model is then the one of the state, and `best_saved` what it saves: at least that when it is the only candidate.
  void compareSpin(const uint8_t* cloud, V6SpinCandidate& candidate, double& best_saved, bool only_candidate) {
    V6EncoderScratch& scratch = *state_.scratch;
    V6ChunkGeometry& chunk = scratch.chunk;
    double saved = -static_cast<double>(compressedSize(candidate.parameters));
    std::vector<uint8_t> predictors(state_.chunks.size(), ChunkChoice::kNotProbed);
    const bool linked = candidate.field != kNoField;
    int64_t divisor = 0;  // of the distances of all the chunks
    std::vector<int64_t> divisors(state_.chunks.size(), 0);
    std::vector<uint8_t> planes(state_.chunks.size(), ChunkChoice::kNotProbed);
    for (size_t index = 0; index < state_.chunks.size(); ++index) {
      const size_t first = index * points_per_chunk_;
      const size_t n = std::min(points_per_chunk_, points_count_ - first);
      const uint8_t* points = cloud + first * info_.point_step;
      ChunkChoice& choice = state_.chunks[index];
      if (choice.predictor == ChunkChoice::kNotProbed) {
        probeChunk(points, n, choice);  // quantizes all of it: the version is 7
        if (choice.predictor == ChunkChoice::kNotProbed) {
          continue;  // raw
        }
      } else {
        quantizeV6Chunk(geometry_, points, info_.point_step, n, chunk);
      }
      if (chunk.raw) {
        continue;
      }
      if (linked) {
        readV6IntColumn(points, info_.point_step, info_.fields[candidate.field], n, scratch.spin.field);
        if (!areV6Distances(chunk, scratch.spin.field, candidate.model)) {
          continue;
        }
      }
      if (!trySpinCorrections(points, chunk, first, candidate.model, candidate.field)) {
        continue;
      }
      if (linked) {
        divisors[index] = divideV6SpinDistances(chunk, 0, scratch.spin);
        divisor = std::gcd(divisor, divisors[index]);
      }
      state_.spin.points += scratch.spin.size[1];
      state_.spin.misses += scratch.spin.misses;
      V6Predictor predictor = chooseV6SpinPredictor(chunk, *state_.lag, scratch.spin);
      size_t added = std::numeric_limits<size_t>::max();  // by the distances to the "range" field that is coded anyway
      size_t field_section = linked ? deltaSectionSize(scratch.spin.field) : 0;  // what linking the field saves
      if (linked && SizeOf(info_.fields[candidate.field].type) <= 4) {           // or a column section
        for (const V6Predictor p : {V6Predictor::Previous, predictor}) {
          field_section = std::min(field_section, rangeFieldSize(index, points, p));
        }
      }
      if (!linked && range_field_ != kNoField && SizeOf(info_.fields[range_field_].type) == 4) {
        const size_t previous = sizeWithRangeField(points, V6Predictor::Previous);
        const size_t both = predictor == V6Predictor::Previous ? previous : sizeWithRangeField(points, predictor);
        const size_t field =
            std::min(rangeFieldSize(index, points, V6Predictor::Previous), rangeFieldSize(index, points, predictor));
        predictor = previous <= both ? V6Predictor::Previous : predictor;
        added = std::min(previous, both) - std::min({previous, both, field});
      }
      codeV6SpinDistances(chunk, predictor, *state_.lag, scratch.spin);
      const StoredSizes distances = compareStorage(scratch.spin.data[0].data(), scratch.spin.size[0]);
      planes[index] = distances.first_plane != 0;
      size_t spin = std::min(added, distances.best());
      for (size_t k = 1; k < 3; ++k) {
        spin += compressedSize(scratch.spin.stream(k));
      }
      size_t standard = standard_sizes_[index] + field_section;
      if (standard_sizes_[index] == 0) {
        const auto usable = usableV6Predictor(static_cast<V6Predictor>(choice.predictor), *state_.lag, n);
        scratch.streams.planes = 0;
        scratch.mask_bits.assign((n + 7) / 8, 0);
        if (!buildV6StreamsFused(
                geometry_, points, info_.point_step, n, usable, *state_.lag, chunk.mask, scratch.streams,
                scratch.mask_bits.data())) {
          buildV6Streams(chunk, usable, *state_.lag, scratch.streams);
        }
        const auto model_is_better = [&] {  // whatever the next axes add
          return 10 * spin < 9 * standard && saved + static_cast<double>(standard) > static_cast<double>(spin);
        };
        for (size_t axis = 0; axis < 3 && !(only_candidate && model_is_better()); ++axis) {
          const size_t size = compareStorage(scratch.streams.data[axis].data(), scratch.streams.size[axis]).best();
          standard += size;
          standard_sizes_[index] += size;
        }
      }
      if (10 * spin < 9 * standard) {
        predictors[index] = static_cast<uint8_t>(predictor);
        saved += static_cast<double>(standard - spin);
      }
    }
    if (saved <= best_saved) {
      return;
    }
    best_saved = saved;
    state_.spin.chosen = std::move(candidate);
    state_.spin.divisor = static_cast<int32_t>(std::max<int64_t>(divisor, 1));
    state_.spin.predictors = std::move(predictors);
    for (size_t index = 0; index < planes.size(); ++index) {
      if (divisors[index] != divisor) {  // the stream will be another one
        planes[index] = ChunkChoice::kNotProbed;
      }
    }
    spin_planes_ = std::move(planes);
  }

  // Size after stage 2 of the delta-varint section of an integer field: what linking it saves.
  size_t deltaSectionSize(const std::vector<int64_t>& values) {
    std::vector<uint8_t> section(values.size() * kMaxVarintBytes);
    size_t size = 0;
    int64_t previous = 0;
    for (const int64_t value : values) {
      size += encodeVarint64(value - previous, section.data() + size);
      previous = value;
    }
    return compressedSize({section.data(), size});
  }

  // What the other sections of a chunk depend on of its spin section.
  struct SpinSection {
    size_t linked_field = kNoField;  // the integer field that it also codes, if any
    size_t ring_field = kNoField;    // likewise, with the rings
    std::span<const uint8_t> valid_bits;
    std::optional<uint8_t> coding;  // of its distances, as that of a column section, when they are no field
  };

  // Appends the geometry section of a chunk coded with the spin model. Empty, with nothing appended, when the model
  // cannot code the chunk, or no longer describes it: the chunk then keeps the standard predictors until the model
  // is compared or fitted again.
  std::optional<SpinSection> encodeSpin(
      const uint8_t* points, size_t n, size_t chunk_index, BufferView& out, const std::function<void()>& mark_section) {
    const size_t first = chunk_index * points_per_chunk_;
    ChunkChoice& choice = state_.chunks[chunk_index];
    uint8_t& predictor = state_.spin.predictors[chunk_index];
    const auto leave_model = [&] {
      predictor = ChunkChoice::kNotProbed;
      compareSpinSoon();
      return std::nullopt;
    };
    V6EncoderScratch& scratch = *state_.scratch;
    const std::vector<uint8_t>& parameters = state_.spin.chosen.parameters;
    // The streams take at most 5 bytes per value and the correction byte, 21 per point, out of the 30 that
    // MaxCompressedSize counts for x, y, z: the parameters must fit in the rest.
    if (!spin_model_written_ && parameters.size() > 8 * n) {
      return std::nullopt;
    }
    V6GeometryHeader header;
    header.mode = V6GeometryMode::Spin;
    header.lag = state_.lag.value_or(0);
    header.predictor = usableV6Predictor(static_cast<V6Predictor>(predictor), header.lag, n);
    bool linked = state_.spin.chosen.field != kNoField;
    bool coded = false;
    uint8_t spin_planes = choice.spin_planes;
    if (spin_planes == ChunkChoice::kNotProbed && !spin_planes_.empty()) {
      spin_planes = spin_planes_[chunk_index];
    }
    const bool probe_planes = spin_planes == ChunkChoice::kNotProbed;
    scratch.spin.planes = !probe_planes && spin_planes != 0;
    scratch.spin.first_plane = 0;
#if defined(CLOUDINI_SSE41)
    if (g_block_encoders) {
      header.mask = static_cast<V6MaskKind>(choice.mask);
      scratch.mask_bits.assign((n + 7) / 8, 0);
      coded = encodeV6SpinBlocks(
          geometry_, points, info_.point_step, n, first, state_.spin.chosen.model, grid_,
          linked ? &info_.fields[state_.spin.chosen.field] : nullptr, state_.spin.divisor, scratch.spin,
          scratch.mask_bits.data(), header.mask);
      if (coded) {
        codeV6SpinDistances(
            header.mask != V6MaskKind::None ? scratch.spin.valid8.data() : nullptr, n, header.predictor, header.lag,
            scratch.spin);
      }
    }
#endif
    if (!coded) {
      scratch.spin.first_plane = 0;
      quantizeV6Chunk(geometry_, points, info_.point_step, n, scratch.chunk);
      if (scratch.chunk.raw) {
        return leave_model();
      }
      if (linked) {
        readV6IntColumn(points, info_.point_step, info_.fields[state_.spin.chosen.field], n, scratch.spin.field);
        linked = areV6Distances(scratch.chunk, scratch.spin.field, state_.spin.chosen.model);
      }
      if (!codeV6SpinCorrections(
              geometry_, points, info_.point_step, scratch.chunk, first, state_.spin.chosen.model, grid_, linked,
              scratch.spin)) {
        return leave_model();
      }
      if (linked) {
        const int64_t divisor = divideV6SpinDistances(scratch.chunk, state_.spin.divisor, scratch.spin);
        if (divisor != state_.spin.divisor) {
          state_.spin.divisor = static_cast<int32_t>(divisor);
          compareSpinSoon();  // which finds it again: these may be a few odd values
        }
      }
      codeV6SpinDistances(scratch.chunk, header.predictor, header.lag, scratch.spin);
      header.mask = scratch.chunk.mask;
      packMask(scratch.chunk, n);
    }
    if (header.mask != V6MaskKind::None) {
      choice.mask = static_cast<uint8_t>(header.mask);  // for the block coder of the next cloud
    }
    header.valid_bits = scratch.mask_bits;
    state_.spin.points += scratch.spin.size[1];
    state_.spin.misses += scratch.spin.misses;
    // More than half of the points that the model was fitted to predict are now off, and by more than a step (more
    // than a byte per point of escaped corrections): not the sensor position it was fitted to.
    const auto valid = static_cast<double>(scratch.spin.size[1]);
    if (state_.spin.fit_share &&
        static_cast<double>(scratch.spin.misses) > 0.5 * (1.0 + *state_.spin.fit_share) * valid &&
        scratch.spin.size[2] > scratch.spin.size[1]) {
      return leave_model();
    }
    if (scratch.spin.size[1] == 0) {  // no points: the model, which stays, would be stored for nothing
      return std::nullopt;
    }
    SpinSection section;
    section.linked_field = linked ? state_.spin.chosen.field : kNoField;
    section.ring_field = grid_ ? ring_field_ : kNoField;
    if (header.mask != V6MaskKind::None) {
      section.valid_bits = header.valid_bits;
    }
    size_t first_plane = scratch.spin.first_plane;
    if (first_plane == 0 && (probe_planes || spin_planes != 0)) {
      first_plane = splitStream(scratch.spin.data[0], scratch.spin.size[0], probe_planes);
    }
    if (choice.spin_planes == ChunkChoice::kNotProbed) {
      choice.spin_planes = first_plane != 0;
    }
    if (!linked) {
      section.coding = static_cast<uint8_t>(
          static_cast<uint8_t>(header.predictor) | (header.mask != V6MaskKind::None ? kColumnValidOnly : 0) |
          (first_plane != 0 ? kColumnPlanes : 0));
    }
    appendV6GeometryHeader(header, info_.version, out);
    appendByte(out, linked ? static_cast<uint8_t>(state_.spin.chosen.field + 1) : 0);
    if (linked) {
      appendUVarint(static_cast<uint64_t>(state_.spin.divisor), out);
    }
    appendByte(
        out, static_cast<uint8_t>(
                 (spin_model_written_ ? 0 : kSpinHasParameters) | (first_plane != 0 ? kSpinPlanes : 0) |
                 (grid_ ? kSpinRings : 0)));
    if (grid_) {
      appendRings(first, n, out, mark_section);
    }
    if (!spin_model_written_) {
      mark_section();
      appendBytes(out, parameters.data(), parameters.size());
      spin_model_written_ = true;
    }
    appendUVarint(scratch.spin.size[0], out);
    for (size_t k = 0; k < 3; ++k) {
      mark_section();
      appendStream(scratch.spin.data[k], scratch.spin.size[k], k == 0 ? first_plane : 0, out, mark_section);
    }
    return section;
  }

  // The validity bits of a quantized chunk of n points; empty without a mask.
  void packMask(const V6ChunkGeometry& chunk, size_t n) {
    std::vector<uint8_t>& mask_bits = state_.scratch->mask_bits;
    mask_bits.assign(chunk.mask == V6MaskKind::None ? 0 : (n + 7) / 8, 0);
    if (chunk.mask != V6MaskKind::None) {
      for (size_t i = 0; i < n; ++i) {
        mask_bits[i / 8] |= static_cast<uint8_t>(chunk.valid[i] << (i % 8));
      }
    }
  }

  // Codes the geometry of the chunk into the scratch streams: in one pass (the steady state), or in two
  // (quantize, then code) when a value needs double precision. Returns the header of the geometry section:
  // Raw when a value cannot be coded.
  V6GeometryHeader codeGeometry(const uint8_t* points, size_t n, ChunkChoice& choice) {
    V6EncoderScratch& scratch = *state_.scratch;
    std::vector<uint8_t>& mask_bits = scratch.mask_bits;
    V6GeometryHeader header;
    header.mode = V6GeometryMode::Predicted;
    header.lag = state_.lag.value_or(0);

    bool coded = false;
    if (choice.predictor != ChunkChoice::kNotProbed) {
      header.predictor = usableV6Predictor(static_cast<V6Predictor>(choice.predictor), header.lag, n);
      header.mask = static_cast<V6MaskKind>(choice.mask);
      mask_bits.assign(header.mask == V6MaskKind::None ? 0 : (n + 7) / 8, 0);
      coded = buildV6StreamsFused(
          geometry_, points, info_.point_step, n, header.predictor, header.lag, header.mask, scratch.streams,
          mask_bits.data());
    }
    if (!coded) {
      V6ChunkGeometry& chunk = scratch.chunk;
      quantizeV6Chunk(geometry_, points, info_.point_step, n, chunk);
      if (chunk.raw) {
        return V6GeometryHeader{};  // mode Raw
      }
      // the chunk was probed (it is not raw); the mask kind is the one of this cloud
      choice.mask = static_cast<uint8_t>(chunk.mask);
      header.predictor = usableV6Predictor(static_cast<V6Predictor>(choice.predictor), header.lag, n);
      header.mask = chunk.mask;
      buildV6Streams(chunk, header.predictor, header.lag, scratch.streams);
      packMask(chunk, n);
    }
    header.valid_bits = mask_bits;
    header.stream_bytes = {scratch.streams.size[0], scratch.streams.size[1]};
    return header;
  }

  // The rings of the chunk, points `first` and up of the cloud: see decodeRings.
  void appendRings(size_t first, size_t n, BufferView& out, const std::function<void()>& mark_section) {
    V6EncoderScratch& scratch = *state_.scratch;
    int32_t* const row = grid_->row.data() + first;
    const size_t lag = state_.lag.value_or(0), compared = lag < n ? std::min<size_t>(n - lag, 1024) : 0;
    const bool repeats = lag > 0 && compared > 0 && std::equal(row, row + compared, row + lag);
    const V6Predictor predictor = repeats ? V6Predictor::LagK : V6Predictor::SecondOrder;
    appendByte(out, static_cast<uint8_t>(ring_field_ + 1));
    appendByte(out, static_cast<uint8_t>(predictor));
    appendUVarint(static_cast<uint64_t>(grid_->column[first]), out);
    size_t first_plane = 0;
    const size_t size = encodeV7Column(
        row, nullptr, n, predictor, lag, /*planes=*/false, scratch.column_stream, scratch.spare, first_plane);
    mark_section();
    appendBytes(out, scratch.column_stream.data(), size);
    mark_section();
  }

  // Every other non-integer field in its own column, then the integer fields as V5 adaptive sections, except
  // for those that the spin section `spin` codes, if the chunk has one; with version 7, the fields that are smaller so
  // in column sections. The decoder uses for these the lag in the header of the chunk, `lag`: 0 for raw geometry.
  void appendOtherFields(
      const uint8_t* points, size_t n, BufferView& out, const std::function<void()>& mark_section,
      std::span<const uint8_t> valid_bits, size_t lag, const SpinSection& spin) {
    V6EncoderScratch& scratch = *state_.scratch;
    std::vector<uint8_t>& skip = scratch.skip_fields;
    skip.assign(info_.fields.size(), 0);
    for (const size_t field : {spin.linked_field, spin.ring_field}) {
      if (field != kNoField) {
        skip[field] = 1;
      }
    }
    uint64_t listed = 0;
    if (info_.version >= 7) {
      const bool choose = state_.columns.empty();
      if (choose) {
        chooseColumns(spin.linked_field);
      }
      unpackValidBits(valid_bits, n);
      for (size_t index = kV6GeometryFields; index < std::min(info_.fields.size(), kMaxListedFields); ++index) {
        if (state_.columns[index].used && !skip[index] &&
            readV7Column(info_.fields[index], points, info_.point_step, n, scratch.columns[index].ensure(n))) {
          skip[index] = 1;
          listed |= uint64_t{1} << (index - kV6GeometryFields);
          if (choose && spin.coding && SizeOf(info_.fields[index].type) == 4) {
            compareWithDistances(index, points, n, *spin.coding);
          }
        }
      }
      appendUVarint(listed, out);
    }
    for (auto& [index, encoder] : regular_) {
      if (skip[index]) {
        continue;
      }
      mark_section();
      const auto& field = info_.fields[index];
      if (!encoder) {
        encodeV6FloatColumn(
            points, info_.point_step, field.offset, *field.resolution, n, scratch.streams, scratch.column_quantized,
            scratch.column_nan, out);
        continue;
      }
      encoder->reset();
      encoder->encodePoints(points, info_.point_step, n, out);  // one call per column: copied fields in one loop
      encoder->flush(out);
    }
    scratch.adaptive->encodeChunk(points, info_.point_step, n, info_.compression_opt, out, mark_section, skip);
    for (size_t index = kV6GeometryFields; listed != 0; ++index, listed >>= 1) {
      if (listed & 1) {
        appendColumn(index, n, lag, spin.coding, out, mark_section);
      }
    }
  }

  // The validity of each point, a byte each, in the scratch; empty when all are valid.
  void unpackValidBits(std::span<const uint8_t> valid_bits, size_t n) {
    std::vector<uint8_t>& valid = state_.scratch->column_valid;
    valid.resize(valid_bits.empty() ? 0 : n);
    size_t i = 0;
    for (; i + 8 <= valid.size(); i += 8) {  // bit k of the byte to byte k, as 0x80 after the sum
      const uint64_t bits = (valid_bits[i / 8] * 0x0101010101010101u) & 0x8040201008040201u;
      const uint64_t bytes = ((bits + 0x7F7F7F7F7F7F7F7Fu) >> 7) & 0x0101010101010101u;
      std::memcpy(&valid[i], &bytes, sizeof(bytes));
    }
    for (; i < valid.size(); ++i) {
      valid[i] = (valid_bits[i / 8] >> (i % 8)) & 1u;
    }
  }

  // The section of field `index`, whose values are in the scratch. `distance_coding` is SpinSection::coding.
  void appendColumn(
      size_t index, size_t n, size_t lag, std::optional<uint8_t> distance_coding, BufferView& out,
      const std::function<void()>& mark_section) {
    V6EncoderScratch& scratch = *state_.scratch;
    const V6EncoderState::ColumnChoice& choice = state_.columns[index];
    int32_t* const values = scratch.columns[index].data();
    uint8_t coding = choice.as_distances ? distance_coding.value_or(choice.coding) : choice.coding;
    const V6Predictor predictor = usableV6Predictor(static_cast<V6Predictor>(coding & kColumnPredictor), lag, n);
    coding = static_cast<uint8_t>((coding & ~kColumnPredictor) | static_cast<uint8_t>(predictor));
    const uint8_t* valid = nullptr;
    if (coding & kColumnValidOnly) {
      if (!scratch.column_valid.empty() && isZeroWhereInvalid(values, scratch.column_valid.data(), n)) {
        valid = scratch.column_valid.data();
      } else {
        coding &= static_cast<uint8_t>(~kColumnValidOnly);
      }
    }
    size_t first_plane = 0;
    const size_t size = encodeV7Column(
        values, valid, n, predictor, lag, (coding & kColumnPlanes) != 0, scratch.column_stream, scratch.spare,
        first_plane);
    if (first_plane == 0) {
      coding &= static_cast<uint8_t>(~kColumnPlanes);
    }
    appendByte(out, static_cast<uint8_t>(index));
    appendByte(out, coding);
    mark_section();
    appendStream(scratch.column_stream, size, first_plane, out, mark_section);
    if (static_cast<double>(size) > (2.0 * choice.bytes_per_point + 0.25) * static_cast<double>(n) + 64.0) {
      columns_are_stale_ = true;  // the data has changed
    }
  }

  // A field with the distances of the spin model, but not linked to it (level 1), has nearly the same residuals when it
  // is coded in the same way: stage 2 finds them in the stream of the distances.
  void compareWithDistances(size_t index, const uint8_t* points, size_t n, uint8_t distance_coding) {
    V6EncoderScratch& scratch = *state_.scratch;
    V6EncoderState::ColumnChoice& choice = state_.columns[index];
    int32_t* const values = scratch.columns[index].data();
    const uint8_t* const valid = scratch.column_valid.empty() ? nullptr : scratch.column_valid.data();
    if (valid && !isZeroWhereInvalid(values, valid, n)) {
      return;
    }
    const size_t lag = state_.lag.value_or(0);
    const auto size_after_distances = [&](uint8_t coding) {
      const auto predictor = static_cast<V6Predictor>(coding & kColumnPredictor);
      const uint8_t* const coded = (coding & kColumnValidOnly) ? valid : nullptr;
      size_t first_plane = 0;
      const size_t size = encodeV7Column(
          values, coded, n, predictor, lag, (coding & kColumnPlanes) != 0, scratch.column_stream, scratch.spare,
          first_plane);
      readV7Column(info_.fields[index], points, info_.point_step, n, values);  // as they were
      return sizeAfterDistances({scratch.column_stream.data(), size});
    };
    choice.as_distances = size_after_distances(distance_coding) <= size_after_distances(choice.coding);
  }

  // Chooses the fields that have a column section, and its coding, on some rows of the cloud: where it is
  // smaller after stage 2 than the section of the other versions.
  void chooseColumns(size_t linked_field) {
    V6EncoderScratch& scratch = *state_.scratch;
    state_.columns.assign(info_.fields.size(), {});
    scratch.columns.resize(info_.fields.size());
    const size_t n = std::min(points_count_, 2 * kColumnProbePoints);
    const uint8_t* points = cloud_;
    if (points_count_ > n) {  // two parts of the cloud: the rows differ
      std::vector<uint8_t>& probe = scratch.probe_points;
      probe.resize(n * info_.point_step);
      for (size_t part = 0; part < 2; ++part) {
        size_t first = (1 + 2 * part) * points_count_ / 4 - kColumnProbePoints / 2;
        first -= info_.height > 1 && info_.width > 0 ? first % info_.width : 0;
        std::memcpy(
            probe.data() + part * kColumnProbePoints * info_.point_step, cloud_ + first * info_.point_step,
            kColumnProbePoints * info_.point_step);
      }
      points = probe.data();
    }
    V6ChunkGeometry& chunk = scratch.chunk;
    quantizeV6Chunk(geometry_, points, info_.point_step, n, chunk);
    const bool any_invalid = !chunk.raw && chunk.mask != V6MaskKind::None;
    std::vector<uint8_t> section(n * (kMaxVarintBytes + 2) + 1024);
    for (size_t index = kV6GeometryFields; index < std::min(info_.fields.size(), kMaxListedFields); ++index) {
      const PointField& field = info_.fields[index];
      if (index == linked_field || !isV7Column(info_, index) || sharesBytes(info_, index)) {
        continue;
      }
      int32_t* const values = scratch.columns[index].ensure(n);
      if (!readV7Column(field, points, info_.point_step, n, values)) {
        continue;
      }
      BufferView rest(section.data(), section.size());
      if (field.type == FieldType::FLOAT32) {
        encodeV6FloatColumn(
            points, info_.point_step, field.offset, *field.resolution, n, scratch.streams, scratch.column_quantized,
            scratch.column_nan, rest);
      } else {
        const std::array<size_t, 1> indexes = {index};
        AdaptiveIntSectionsEncoder(info_, indexes, n)
            .encodeChunk(points, info_.point_step, n, info_.compression_opt, rest, [] {});
      }
      const size_t other = compressedSize({section.data(), section.size() - rest.size()});
      const bool valid_only = any_invalid && isZeroWhereInvalid(values, chunk.valid.data(), n);
      V6EncoderState::ColumnChoice& choice = state_.columns[index];
      const size_t column = 4 + chooseCoding(  // the header of the section takes 4 bytes
                                    values, valid_only ? chunk.valid.data() : nullptr, n, choice);
      choice.used = column + n / kColumnMinGain < other;
    }
  }

  // The smallest coding of a column section. Returns its compressed bytes.
  size_t chooseCoding(int32_t* values, const uint8_t* valid, size_t n, V6EncoderState::ColumnChoice& choice) {
    size_t best = std::numeric_limits<size_t>::max();
    V6EncoderScratch& scratch = *state_.scratch;
    const size_t lag = state_.lag.value_or(0);
    for (const V6Predictor predictor : kV6Predictors) {
      if (usableV6Predictor(predictor, lag, n) != predictor ||
          (predictor == V6Predictor::Median && lag < kV7MinMedianRow)) {
        continue;
      }
      size_t no_planes = 0;
      const size_t size =
          encodeV7Column(values, valid, n, predictor, lag, false, scratch.column_stream, scratch.spare, no_planes);
      const auto coding = static_cast<uint8_t>(static_cast<uint8_t>(predictor) | (valid ? kColumnValidOnly : 0));
      // slower to decode than the others: for some gain
      const size_t cost = predictor == V6Predictor::Median ? best / kMedianMinGain : 0;
      const auto consider = [&](size_t bytes, uint8_t with_planes) {
        if (bytes + cost < best) {
          best = bytes;
          choice = {true, with_planes, static_cast<double>(size) / static_cast<double>(n)};
        }
      };
      const StoredSizes sizes = compareStorage(scratch.column_stream.data(), size);
      consider(sizes.plain, coding);
      if (sizes.first_plane != 0) {
        consider(sizes.planes, coding | kColumnPlanes);
      }
    }
    return best;
  }

  const EncodingInfo& info_;
  V6EncoderState& state_;
  const V6Geometry geometry_;
  const size_t points_count_;
  const size_t points_per_chunk_;
  const size_t ring_field_;   // with the ring of the points, or kNoField
  const size_t range_field_;  // an integer field that may hold the distances of the model, or kNoField
  const uint8_t* cloud_ = nullptr;
  std::vector<size_t> standard_sizes_;  // probeSpin: of x, y, z of each chunk with the standard predictors, 0: unknown
  std::vector<std::array<size_t, 4>> range_sizes_;  // likewise, of the "range" field with each predictor
  std::vector<uint8_t> spin_planes_;  // as ChunkChoice::spin_planes, of the model that a probe of this cloud chose
  bool columns_are_stale_ = false;
  bool use_spin_ = false;
  V6RingGrid* grid_ = nullptr;  // of the points in the model, null when they are stored row by row
  size_t spin_width_ = 0;       // of the model of this cloud
  size_t spin_height_ = 0;
  bool spin_model_written_ = false;  // in a chunk of this cloud
  // non-integer fields after x, y, z in field order: a float column (null encoder) or a V4 field encoder
  std::vector<std::pair<size_t, std::unique_ptr<FieldEncoder>>> regular_;
};

}  // namespace

void EncodeV6Stage1(
    const EncodingInfo& info, V6EncoderState& state, ConstBufferView cloud_data, size_t points_count,
    size_t points_per_chunk, const std::function<BufferView()>& get_stage_buffer,
    const std::function<void(size_t serialized_size, std::span<const size_t> section_starts)>& write_stage1_chunk) {
  V6CloudEncoder encoder(info, state, points_count, points_per_chunk);
  encoder.beginCloud(cloud_data.data());
  std::vector<size_t>& section_starts = encoder.sectionStarts();
  size_t chunk_index = 0;
  for (size_t first = 0; first < points_count; first += points_per_chunk, ++chunk_index) {
    const size_t n = std::min(points_per_chunk, points_count - first);
    BufferView stage_buffer = get_stage_buffer();
    BufferView out(stage_buffer.data(), stage_buffer.size());
    section_starts.clear();
    // stage 2 starts a new ZSTD block at each section
    auto mark_section = [&] { section_starts.push_back(stage_buffer.size() - out.size()); };
    encoder.encodeChunk(cloud_data.data() + first * info.point_step, n, chunk_index, out, mark_section);
    write_stage1_chunk(stage_buffer.size() - out.size(), section_starts);
  }
  encoder.endCloud();
}

//==========================================================================================
// Decoder

void BuildV6Decoders(
    const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders, size_t& min_encoded_point_bytes) {
  decoders.clear();
  min_encoded_point_bytes = 0;
  for (size_t index = kV6GeometryFields; index < info.fields.size(); ++index) {
    if (isV6RegularField(info, index) && !isV6FloatColumn(info, index)) {
      decoders.push_back(CreateCompatibleDecoder(info, info.fields[index]));
    }
  }
}

namespace {

// Reads one residual; returns false for the NaN marker. Unchecked: at least kMaxVarintBytes are readable.
// Not forced inline: with its long-varint fallback inlined too, the geometry loop decodes 1-3% slower.
template <bool Checked>
inline bool v6ReadResidual(const uint8_t*& ptr, const uint8_t* end, int64_t& residual) {
  if constexpr (Checked) {
    if (ptr == end) {
      throw std::runtime_error("V6: truncated geometry stream");
    }
  }
  if (*ptr == 0) {
    ++ptr;
    return false;
  }
  uint64_t uval;
  if (!Checked && ptr[0] < 0x80u) {
    uval = ptr[0];
    ptr += 1;
  } else if (!Checked && ptr[1] < 0x80u) {
    uval = static_cast<uint64_t>(ptr[0] & 0x7Fu) | (static_cast<uint64_t>(ptr[1]) << 7);
    ptr += 2;
  } else if (!Checked && ptr[2] < 0x80u) {
    uval = static_cast<uint64_t>(ptr[0] & 0x7Fu) | (static_cast<uint64_t>(ptr[1] & 0x7Fu) << 7) |
           (static_cast<uint64_t>(ptr[2]) << 14);
    ptr += 3;
  } else {
    ptr += Checked ? decodeVarint(ptr, static_cast<size_t>(end - ptr), residual) : decodeVarintUnchecked(ptr, residual);
    return true;
  }
  uval--;  // same zig-zag as decodeVarint (0 is the NaN marker, handled above)
  residual = static_cast<int64_t>((uval >> 1) ^ static_cast<uint64_t>(-static_cast<int64_t>(uval & 1)));
  return true;
}

// Value i of a valid point: the prediction plus the residual, NaN for the NaN marker (the history then keeps
// the prediction). The Previous predictor reads and updates only `previous`, the others `history`.
template <V6Predictor P, bool Checked, bool Interior>
CLOUDINI_FORCE_INLINE float decodeV6Value(
    const uint8_t*& ptr, const uint8_t* end, int64_t* history, int64_t& previous, double resolution, size_t i,
    size_t lag) {
  int64_t& slot = P == V6Predictor::Previous ? previous : history[i];
  const int64_t prediction = P == V6Predictor::Previous ? previous : v6Predict<P, Interior>(history, i, lag);
  int64_t residual = 0;
  if (!v6ReadResidual<Checked>(ptr, end, residual)) {
    slot = prediction;
    return std::numeric_limits<float>::quiet_NaN();
  }
  slot = wrapV6(uint64_t(prediction) + uint64_t(residual));
  return v6Reconstruct(slot, resolution);
}

CLOUDINI_FORCE_INLINE void storeV6Value(uint8_t* out, size_t i, size_t point_step, float value) {
  if (out) {
    std::memcpy(out + i * point_step, &value, sizeof(float));
  }
}

// One axis of the geometry being decoded: where its stream is, the values the predictors read, and where
// the floats go.
struct V6StreamReader {
  const uint8_t* ptr = nullptr;
  const uint8_t* end = nullptr;
  int64_t* history = nullptr;  // the spatial predictors read every reconstructed value
  int64_t previous = 0;        // the Previous predictor reads only the last one
  uint8_t* out = nullptr;      // null: kDecodeButSkipStore
  double resolution = 0.0;

  template <V6Predictor P, bool Checked, bool Interior>
  CLOUDINI_FORCE_INLINE float decode(size_t i, size_t lag) {
    return decodeV6Value<P, Checked, Interior>(ptr, end, history, previous, resolution, i, lag);
  }

  // Point i is invalid (not in the stream): it repeats the previous value.
  template <V6Predictor P>
  CLOUDINI_FORCE_INLINE void skip(size_t i) {
    if constexpr (P != V6Predictor::Previous) {
      history[i] = i >= 1 ? history[i - 1] : 0;
    }
  }

  CLOUDINI_FORCE_INLINE void store(size_t i, size_t point_step, float value) const {
    storeV6Value(out, i, point_step, value);
  }
};

// Points [first, first + count) of the geometry: `valid` has bit k set when point first + k is valid.
// Checked: the streams may end within the block. Interior: first >= lag + 2.
template <V6Predictor P, bool Checked, bool Interior>
CLOUDINI_FORCE_INLINE void decodeV6GeometryBlock(
    std::array<V6StreamReader, 3>& readers, size_t first, size_t count, uint64_t valid, bool all_valid, size_t lag,
    size_t point_step, float invalid_value) {
  // locals, so that the stream pointers stay in registers
  V6StreamReader x = readers[0], y = readers[1], z = readers[2];
  for (size_t i = first; i < first + count; ++i) {
    if (!all_valid && !((valid >> (i - first)) & 1u)) {
      x.skip<P>(i);
      y.skip<P>(i);
      z.skip<P>(i);
      x.store(i, point_step, invalid_value);
      y.store(i, point_step, invalid_value);
      z.store(i, point_step, invalid_value);
      continue;
    }
    const float vx = x.decode<P, Checked, Interior>(i, lag);
    const float vy = y.decode<P, Checked, Interior>(i, lag);
    const float vz = z.decode<P, Checked, Interior>(i, lag);
    x.store(i, point_step, vx);
    y.store(i, point_step, vy);
    z.store(i, point_step, vz);
  }
  // only the stream positions and the Previous values change
  readers[0].ptr = x.ptr;
  readers[1].ptr = y.ptr;
  readers[2].ptr = z.ptr;
  readers[0].previous = x.previous;
  readers[1].previous = y.previous;
  readers[2].previous = z.previous;
}

// The 64 bits of the validity mask from point `first` (a multiple of 64), all ones without a mask.
inline uint64_t v6ValidWord(std::span<const uint8_t> valid_bits, size_t first) {
  if (valid_bits.empty()) {
    return ~uint64_t(0);
  }
  uint64_t word = 0;
  std::memcpy(&word, valid_bits.data() + first / 8, std::min<size_t>(8, valid_bits.size() - first / 8));
  return word;
}

// The bits of a block of `count` points (1 to 64) in a word of the validity mask.
inline uint64_t v6BlockBits(size_t count) {
  return count == 64 ? ~uint64_t(0) : (uint64_t(1) << count) - 1;
}

// Number of valid points among the first n.
size_t countV6ValidPoints(std::span<const uint8_t> valid_bits, size_t n) {
  size_t count = 0;
  for (size_t bit = 0; bit < n; bit += 64) {
    const uint64_t word = v6ValidWord(valid_bits, bit) & v6BlockBits(std::min<size_t>(64, n - bit));
    count += static_cast<size_t>(std::popcount(word));
  }
  return count;
}

// Decodes x, y and z together, 64 points at a time: one word of the validity mask per block, and a block
// of valid points skips the per-point test. A block whose streams all have room for its longest varints is
// decoded unchecked.
template <V6Predictor P>
void decodeV6Geometry(
    std::array<V6StreamReader, 3>& readers, size_t n, size_t lag, std::span<const uint8_t> valid_bits,
    size_t point_step, float invalid_value) {
  for (size_t first = 0; first < n; first += 64) {
    const size_t count = std::min<size_t>(64, n - first);
    const uint64_t valid = v6ValidWord(valid_bits, first);
    const bool all_valid = (~valid & v6BlockBits(count)) == 0;
    const size_t worst = count * kMaxVarintBytes;
    const bool fast = std::all_of(readers.begin(), readers.end(), [&](const V6StreamReader& reader) {
      return static_cast<size_t>(reader.end - reader.ptr) >= worst;
    });
    if (!fast) {
      decodeV6GeometryBlock<P, true, false>(readers, first, count, valid, all_valid, lag, point_step, invalid_value);
    } else if (P != V6Predictor::Previous && first >= lag + 2) {  // Previous has no boundary tests to skip
      decodeV6GeometryBlock<P, false, true>(readers, first, count, valid, all_valid, lag, point_step, invalid_value);
    } else {
      decodeV6GeometryBlock<P, false, false>(readers, first, count, valid, all_valid, lag, point_step, invalid_value);
    }
  }
}

#if defined(CLOUDINI_SSE41)
//------------------------------------------------------------------------------------------
// Block decoder: the encoder's block coder in reverse, in phases over the chunk.
//
//   1. unpack the varints of each stream into an int32 column of residuals, up to 4 per byte shuffle; the
//      three streams advance in the same loop, so their serial pointer chains overlap,
//   2. predict in int32 with x, y, z in the lanes of one register, 64 points at a time,
//   3. in the same loop, convert each point to float and store it.
//
// It decodes the chunks whose values stay within kV6BlockMaxValue steps and whose varints have at most 4
// bytes (every chunk of the encoder's block coder, whose values stay below 2^22). It returns false, before
// consuming any input, for anything else: a NaN marker, a longer varint, a larger value or a malformed
// stream. The per-point decoder then decodes the chunk, or throws.

// Values at or beyond this magnitude leave the block decoder: below it, the int32 arithmetic of the
// predictors cannot overflow (a prediction combines three values, a residual of 4 bytes is below 2^27).
constexpr uint32_t kV6BlockMaxValue = uint32_t{1} << 29;
// Below this magnitude q is exact in a float, and float(q) * resolution has the bits of v6Reconstruct.
constexpr uint32_t kV6BlockMaxFloatExact = uint32_t{1} << 24;

// Where the decoded x, y, z of a chunk go.
struct V6XyzStore {
  std::array<uint8_t*, 3> axis{};  // field of the first point; null: kDecodeButSkipStore
  size_t point_step = 0;
  bool contiguous = false;  // the three fields are stored and adjacent

  CLOUDINI_FORCE_INLINE void store(size_t i, __m128 xyz) const {
    if (contiguous) {
      uint8_t* point = axis[0] + i * point_step;
      _mm_storel_epi64(reinterpret_cast<__m128i*>(point), _mm_castps_si128(xyz));
      const int z = _mm_extract_epi32(_mm_castps_si128(xyz), 2);
      std::memcpy(point + 8, &z, sizeof(z));
      return;
    }
    alignas(16) float lane[4];
    _mm_store_ps(lane, xyz);
    for (size_t k = 0; k < 3; ++k) {
      storeV6Value(axis[k], i, point_step, lane[k]);
    }
  }
};

// v6Reconstruct of 4 values, float(double(q) * resolution): lanes 0 and 1 at `res_lo`, lanes 2 and 3 at
// `res_hi`.
CLOUDINI_FORCE_INLINE __m128 v6ReconstructExact4(__m128i q, __m128d res_lo, __m128d res_hi) {
  const __m128 lo = _mm_cvtpd_ps(_mm_mul_pd(_mm_cvtepi32_pd(q), res_lo));
  const __m128 hi = _mm_cvtpd_ps(_mm_mul_pd(_mm_cvtepi32_pd(_mm_shuffle_epi32(q, _MM_SHUFFLE(3, 2, 3, 2))), res_hi));
  return _mm_movelh_ps(lo, hi);
}

// State of the block decoder of a chunk. The history has the reconstructed x, y, z, 0 of every point, 4
// values per point: LagK and Median keep the whole chunk in `history`, after one slot of zeros for the
// point before the first; the other predictors read only registers and keep the current block in `block`,
// to convert it again when it turns out not to be FloatExact.
struct V6BlockDecoder {
  std::array<const int32_t*, 3> residuals{};
  size_t next_residual = 0;
  int32_t* history = nullptr;
  alignas(16) int32_t block[4 * 64];
  __m128i previous = _mm_setzero_si128();   // history of the last point
  __m128i previous2 = _mm_setzero_si128();  // and of the one before
  __m128i max_abs = _mm_setzero_si128();    // largest magnitude so far, per lane
  V6XyzStore out;
  __m128 resolution = _mm_setzero_ps();
  __m128d resolution_xy = _mm_setzero_pd();
  __m128d resolution_z = _mm_setzero_pd();  // and 0 for lane 3
  __m128 invalid_value = _mm_setzero_ps();

  // The history slot of point `first`, the first of its block.
  template <V6Predictor P>
  int32_t* slots(size_t first) {
    if constexpr (v6UsesLag(P)) {
      return history + 4 * (first + 1);
    } else {
      return block;
    }
  }

  // The floats of reconstructed values q. FloatExact: q is below kV6BlockMaxFloatExact and the resolutions
  // are normal floats.
  template <bool FloatExact>
  CLOUDINI_FORCE_INLINE __m128 toFloat(__m128i q) const {
    if constexpr (FloatExact) {
      return _mm_mul_ps(_mm_cvtepi32_ps(q), resolution);
    } else {
      return v6ReconstructExact4(q, resolution_xy, resolution_z);
    }
  }

  // The history and the floats of points [first, first + count). Interior: first >= lag + 2. The caller
  // checks max_abs after the block: the floats are right only if FloatExact holds for every value.
  template <V6Predictor P, bool Interior, bool FloatExact>
  CLOUDINI_FORCE_INLINE void decode(size_t first, size_t count, uint64_t valid, bool all_valid, size_t lag) {
    const int32_t *rx = residuals[0], *ry = residuals[1], *rz = residuals[2];
    size_t k = next_residual;
    __m128i prev = previous, prev2 = previous2, largest = max_abs;
    int32_t* slot = slots<P>(first);
    for (size_t i = first; i < first + count; ++i, slot += 4) {
      if (!all_valid && !((valid >> (i - first)) & 1u)) {  // invalid: repeats the previous value
        prev2 = prev;
        if constexpr (v6UsesLag(P)) {
          _mm_storeu_si128(reinterpret_cast<__m128i*>(slot), prev);
        }
        out.store(i, invalid_value);
        continue;
      }
      __m128i prediction = prev;
      if constexpr (P == V6Predictor::LagK) {
        if (Interior || i >= lag) {
          prediction = _mm_loadu_si128(reinterpret_cast<const __m128i*>(slot - 4 * lag));
        }
      } else if constexpr (P == V6Predictor::Median) {
        if (Interior || i > lag) {
          // LOCO-I: the median of left, up and left + up - up_left
          const __m128i up = _mm_loadu_si128(reinterpret_cast<const __m128i*>(slot - 4 * lag));
          const __m128i up_left = _mm_loadu_si128(reinterpret_cast<const __m128i*>(slot - 4 * lag - 4));
          const __m128i gradient = _mm_add_epi32(prev, _mm_sub_epi32(up, up_left));
          prediction = _mm_max_epi32(_mm_min_epi32(prev, up), _mm_min_epi32(_mm_max_epi32(prev, up), gradient));
        }
      } else if constexpr (P == V6Predictor::SecondOrder) {
        if (Interior || i >= 2) {
          prediction = _mm_sub_epi32(_mm_slli_epi32(prev, 1), prev2);
        }
      }
      const __m128i residual = _mm_unpacklo_epi64(
          _mm_unpacklo_epi32(_mm_cvtsi32_si128(rx[k]), _mm_cvtsi32_si128(ry[k])), _mm_cvtsi32_si128(rz[k]));
      ++k;
      prev2 = prev;
      prev = _mm_add_epi32(prediction, residual);
      if constexpr (v6UsesLag(P) || FloatExact) {  // otherwise nothing reads it again
        _mm_storeu_si128(reinterpret_cast<__m128i*>(slot), prev);
      }
      largest = _mm_max_epu32(largest, _mm_abs_epi32(prev));
      out.store(i, toFloat<FloatExact>(prev));
    }
    next_residual = k;
    previous = prev;
    previous2 = prev2;
    max_abs = largest;
  }

  // Points [first, first + count) when none is valid: they repeat the previous value.
  template <V6Predictor P>
  void skipBlock(size_t first, size_t count) {
    if constexpr (v6UsesLag(P)) {
      int32_t* slot = slots<P>(first);
      for (size_t i = 0; i < count; ++i, slot += 4) {
        _mm_storeu_si128(reinterpret_cast<__m128i*>(slot), previous);
      }
    }
    for (size_t i = first; i < first + count; ++i) {
      out.store(i, invalid_value);
    }
    previous2 = previous;
  }

  // The floats of points [first, first + count) again, from the history, through doubles: the block that
  // turned out not to be FloatExact. Every point, in order: with a field beyond point_step the points overlap.
  template <V6Predictor P>
  void restoreExact(size_t first, size_t count, uint64_t valid, bool all_valid) {
    const int32_t* slot = slots<P>(first);
    for (size_t i = first; i < first + count; ++i, slot += 4) {
      if (all_valid || ((valid >> (i - first)) & 1u)) {
        out.store(i, toFloat<false>(_mm_loadu_si128(reinterpret_cast<const __m128i*>(slot))));
      } else {
        out.store(i, invalid_value);
      }
    }
  }
};

// The history of the block decoder: one array per thread, whatever the predictor.
int32_t* v6BlockHistory(size_t count) {
  thread_local ScratchArray<int32_t> history;
  return history.ensure(count);
}

// The geometry section of a predicted chunk, after its header (see the block decoder above). False, with
// `input` untouched, when the per-point decoder must decode it.
template <V6Predictor P>
bool decodeV6GeometryBlocks(
    const V6GeometryHeader& header, const V6Geometry& geometry, ConstBufferView& input, uint8_t* points,
    size_t point_step, size_t n) {
  const size_t lag = header.lag;
  if constexpr (v6UsesLag(P)) {
    if (lag == 0) {
      return false;  // not written by an encoder
    }
  }
  const size_t m = header.valid_bits.empty() ? n : countV6ValidPoints(header.valid_bits, n);

  int32_t* const residuals = threadVarintColumn(3 * (m + 4));

  // 1. the three streams
  const uint8_t* const section_end = input.data() + input.size();
  std::array<const uint8_t*, 3> ptr = {
      input.data(), input.data() + header.stream_bytes[0],
      input.data() + header.stream_bytes[0] + header.stream_bytes[1]};
  const std::array<const uint8_t*, 3> end = {ptr[1], ptr[2], section_end};
  const std::array<int32_t*, 3> columns = {residuals, residuals + (m + 4), residuals + 2 * (m + 4)};
  if (header.planes != 0) {
    for (size_t axis = 0; axis < 3; ++axis) {
      const ConstBufferView stream(ptr[axis], static_cast<size_t>(end[axis] - ptr[axis]));
      if (!((header.planes >> axis) & 1 ? readVarintPlanes(stream, m, columns[axis], ptr[axis])
                                        : readVarintStream(stream.data(), end[axis], m, columns[axis], ptr[axis]))) {
        return false;
      }
    }
    if (ptr[0] != end[0] || ptr[1] != end[1]) {
      return false;
    }
  } else if (!readVarintStreams<3>(ptr, end, section_end, {m, m, m}, columns) || ptr[0] != end[0] || ptr[1] != end[1]) {
    return false;
  }

  V6BlockDecoder decoder;
  decoder.residuals = {columns[0], columns[1], columns[2]};
  if constexpr (v6UsesLag(P)) {
    decoder.history = v6BlockHistory(4 * (n + 1));
    std::memset(decoder.history, 0, 4 * sizeof(int32_t));
  }
  bool float_exact = true;
  for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
    decoder.out.axis[axis] = geometry.offset[axis] == kDecodeButSkipStore ? nullptr : points + geometry.offset[axis];
    float_exact &= geometry.resolution[axis] >= std::numeric_limits<float>::min();
  }
  decoder.out.point_step = point_step;
  decoder.out.contiguous = decoder.out.axis[0] && decoder.out.axis[1] == decoder.out.axis[0] + 4 &&
                           decoder.out.axis[2] == decoder.out.axis[0] + 8;
  decoder.resolution = _mm_setr_ps(geometry.resolution[0], geometry.resolution[1], geometry.resolution[2], 0.0f);
  decoder.resolution_xy =
      _mm_setr_pd(static_cast<double>(geometry.resolution[0]), static_cast<double>(geometry.resolution[1]));
  decoder.resolution_z = _mm_setr_pd(static_cast<double>(geometry.resolution[2]), 0.0);
  decoder.invalid_value = _mm_set1_ps(header.mask == V6MaskKind::NaN ? std::numeric_limits<float>::quiet_NaN() : 0.0f);

  // 2. and 3. 64 points at a time: one word of the validity mask per block. Each block is predicted and
  // stored in one pass, as floats when the chunk has been FloatExact so far; the block that ends it is
  // stored again through doubles. Larger values leave for the per-point decoder, which writes every
  // point of the chunk again.
  for (size_t first = 0; first < n; first += 64) {
    const size_t count = std::min<size_t>(64, n - first);
    const uint64_t valid = v6ValidWord(header.valid_bits, first);
    const uint64_t block_bits = v6BlockBits(count);
    const bool all_valid = (~valid & block_bits) == 0;
    if ((valid & block_bits) == 0) {  // common in sparse clouds: nothing to predict
      decoder.skipBlock<P>(first, count);
      continue;
    }
    const bool interior = P != V6Predictor::Previous && first >= lag + 2;  // Previous has no boundary tests
    if (float_exact) {
      interior ? decoder.decode<P, true, true>(first, count, valid, all_valid, lag)
               : decoder.decode<P, false, true>(first, count, valid, all_valid, lag);
    } else {
      interior ? decoder.decode<P, true, false>(first, count, valid, all_valid, lag)
               : decoder.decode<P, false, false>(first, count, valid, all_valid, lag);
    }
    const uint32_t max_abs = maxLaneU32(decoder.max_abs);
    if (max_abs >= kV6BlockMaxValue) {
      return false;
    }
    if (float_exact && max_abs >= kV6BlockMaxFloatExact) {
      float_exact = false;
      decoder.restoreExact<P>(first, count, valid, all_valid);
    }
  }
  input.trim_front(static_cast<size_t>(ptr[2] - input.data()));
  return true;
}

// readVarintColumn, for a stream that may be stored as byte planes.
bool readV7Stream(ConstBufferView input, size_t count, bool planes, int32_t* column, const uint8_t*& stream_end) {
  if (!planes) {
    return readVarintColumn(input, count, column, stream_end);
  }
  if (!readVarintPlanes(input, count, column, stream_end)) {
    return false;
  }
  std::memset(column + count, 0, 4 * sizeof(int32_t));
  return true;
}

// A float column with the Previous predictor, after its mode byte: its stream unpacked into a column, then
// prefix sums, conversion and stores in one pass, 4 values per step. False, with `input` untouched, when the
// per-point decoder must decode it (as for decodeV6GeometryBlocks).
bool decodeV6FloatColumnBlocks(
    ConstBufferView& input, uint8_t* points, size_t point_step, uint32_t offset, float resolution, size_t n) {
  const uint8_t* stream_end = nullptr;
  int32_t* const q = threadVarintColumn(n + 4);
  if (!readVarintColumn(input, n, q, stream_end)) {
    return false;
  }
  uint8_t* const out = offset == kDecodeButSkipStore ? nullptr : points + offset;
  const __m128 res = _mm_set1_ps(resolution);
  const __m128d res_d = _mm_set1_pd(static_cast<double>(resolution));
  bool float_exact = resolution >= std::numeric_limits<float>::min();
  __m128i carry = _mm_setzero_si128();
  // Blocks of 256 values: prefix sums, conversion and stores in one pass, as floats while the column has been
  // FloatExact so far; the block that ends it is stored again through doubles, as in the geometry.
  constexpr size_t kBlock = 256;
  for (size_t first = 0; first < n; first += kBlock) {
    const size_t block_end = std::min(n, first + kBlock);
    const bool exact = float_exact;
    __m128i largest = _mm_setzero_si128();
    for (size_t i = first; i < block_end; i += 4) {  // the values beyond n are zeros
      const __m128i x = prefixSum4(_mm_loadu_si128(reinterpret_cast<const __m128i*>(q + i)), carry);
      largest = _mm_max_epu32(largest, _mm_abs_epi32(x));
      if (out) {
        const __m128 v = exact ? _mm_mul_ps(_mm_cvtepi32_ps(x), res) : v6ReconstructExact4(x, res_d, res_d);
        storeLanes<4>(out + i * point_step, point_step, _mm_castps_si128(v), std::min<size_t>(4, block_end - i));
        if (exact) {
          _mm_storeu_si128(reinterpret_cast<__m128i*>(q + i), x);  // for the store again below
        }
      }
    }
    const uint32_t max_abs = maxLaneU32(largest);
    if (max_abs >= kV6BlockMaxValue) {
      return false;
    }
    if (exact && max_abs >= kV6BlockMaxFloatExact) {
      float_exact = false;
      for (size_t i = first; out && i < block_end; i += 4) {
        const __m128 v = v6ReconstructExact4(_mm_loadu_si128(reinterpret_cast<const __m128i*>(q + i)), res_d, res_d);
        storeLanes<4>(out + i * point_step, point_step, _mm_castps_si128(v), std::min<size_t>(4, block_end - i));
      }
    }
  }
  input.trim_front(static_cast<size_t>(stream_end - input.data()));
  return true;
}
#endif

// The parameters of the spin model of a width x height cloud, checked against the limits of v6SpinPredict.
V6SpinModel decodeV6SpinModel(ConstBufferView& input, const EncodingInfo& info, bool rings) {
  const uint64_t width = readUVarint(input), height = readUVarint(input);
  // Without rings a cloud with one row has no grid. V6SpinMotionLookup has columns, and up to 3 after them, as int32.
  const bool valid = rings
                         ? width <= uint64_t{info.width} * info.height && height > 0 && height <= V6RingGrid::kMaxRings
                         : width == info.width && height == info.height && height > 1;
  if (width == 0 || width > uint64_t{std::numeric_limits<int32_t>::max()} - 4 || !valid) {
    throw std::runtime_error("V7: the lidar model does not match the cloud size");
  }
  auto read = [&input](int64_t base, int64_t limit) {
    int64_t value = 0;
    input.trim_front(decodeVarint(input.data(), input.size(), value));
    value = wrapV6(uint64_t(base) + uint64_t(value));
    if (value > limit || value < -limit) {
      throw std::runtime_error("V7: lidar model parameter out of range");
    }
    return value;
  };
  V6SpinModel model;
  uint8_t fraction = 0;
  decode(input, fraction);
  if (fraction < kSpinMinFraction || fraction > kSpinMaxFraction) {
    throw std::runtime_error("V7: lidar model precision out of range");
  }
  model.fraction = fraction;
  uint8_t scale = 0;
  decode(input, scale);
  if (scale > kSpinMaxScale) {
    throw std::runtime_error("V7: lidar model scale out of range");
  }
  model.scale = scale;
  uint8_t origin_shift = 0, direction_shift = 0, kind = 0;
  decode(input, origin_shift);
  decode(input, direction_shift);
  decode(input, kind);
  const bool has_frame = (kind & kSpinHasFrame) != 0, moves = (kind & kSpinHasMotion) != 0;
  const bool has_places = (kind & kSpinHasPlaces) != 0;
  kind &= static_cast<uint8_t>(~(kSpinHasFrame | kSpinHasMotion | kSpinHasPlaces));
  if ((moves && !has_frame) || (has_places && !rings) || origin_shift > kSpinMaxOriginShift ||
      direction_shift > kSpinMaxDirectionShift || kind > static_cast<uint8_t>(V6SpinColumns::StepResiduals)) {
    throw std::runtime_error("V7: unknown layout of the lidar model");
  }
  V6SpinColumnTable columns;
  columns.kind = static_cast<V6SpinColumns>(kind);
  // before allocating: a byte per value at least
  const size_t column_values =
      columns.kind == V6SpinColumns::CosSin ? 2 : (columns.kind == V6SpinColumns::Step ? 0 : 1);
  if ((column_values > 0 && input.size() / column_values < width) || input.size() / 6 < height) {
    throw std::runtime_error("V7: truncated lidar model");
  }
  model.cos.resize(width);
  model.sin.resize(width);
  model.rows.resize(height);
  if (columns.kind == V6SpinColumns::CosSin) {
    for (auto* values : {&model.cos, &model.sin}) {
      int64_t previous = 0, step = 0;
      for (int32_t& value : *values) {
        value = static_cast<int32_t>(read(previous + step, kSpinMaxCosSin));
        step = value - previous;
        previous = value;
      }
    }
    setV6SpinCosSin(model);
  } else {
    constexpr int64_t kAny = std::numeric_limits<int64_t>::max();  // of the angles only the low bits count
    columns.start = read(0, kAny);
    columns.step = read(0, kAny);
    if (columns.kind == V6SpinColumns::StepResiduals) {
      uint8_t shift = 0;
      decode(input, shift);
      if (shift > kSpinMaxResidualShift) {
        throw std::runtime_error("V7: unknown layout of the lidar model");
      }
      columns.shift = shift;
      columns.residuals.resize(width);
      for (int64_t& value : columns.residuals) {
        value = read(0, kAny);
      }
    }
    setV6SpinColumns(columns, model);
  }
  for (V6SpinRow& row : model.rows) {
    for (int64_t& value : row.origin) {
      value = read(0, v6SpinMaxOrigin(fraction) >> origin_shift) * (int64_t{1} << origin_shift);
    }
  }
  for (V6SpinRow& row : model.rows) {
    for (int64_t& value : row.direction) {
      value = read(0, kSpinMaxDirection >> direction_shift) * (int64_t{1} << direction_shift);
    }
  }
  if (has_frame) {
    uint8_t axis = 0;
    decode(input, axis);
    if (axis > 2) {
      throw std::runtime_error("V7: unknown axis of the lidar model");
    }
    model.axis = axis;
    for (int64_t& value : model.centre) {
      value = read(0, v6SpinMaxShift(fraction));
    }
  }
  if (moves) {
    model.has_motion = true;
    for (int64_t& value : model.motion.speed) {
      value = read(0, v6SpinMaxShift(fraction));
    }
    for (int64_t& value : model.motion.tilt) {
      value = read(0, kSpinMaxTilt);
    }
    setV6SpinMotion(model);
  }
  if (has_places) {
    std::vector<bool> used(height, false);
    const auto below_height = [&] {
      const uint64_t value = readUVarint(input);
      if (value >= height) {
        throw std::runtime_error("V7: malformed places of the rings in the lidar model");
      }
      return static_cast<int32_t>(value);
    };
    model.back_step = below_height();
    model.places.resize(height);
    for (int32_t& place : model.places) {
      place = below_height();
      if (used[static_cast<size_t>(place)]) {
        throw std::runtime_error("V7: two rings in the same place in the lidar model");
      }
      used[static_cast<size_t>(place)] = true;
    }
  }
  return model;
}

// Stores the values `first` (a multiple of 8) to `n` of a column section in the points: those of the invalid points are
// 0 when they are not coded.
void storeV7Column(
    const PointField& field, const int32_t* values, std::span<const uint8_t> valid_bits, uint8_t* points,
    size_t point_step, size_t first, size_t n) {
  if (field.offset == kDecodeButSkipStore) {
    return;
  }
  uint8_t* const out = points + field.offset;
  const bool is_float = field.type == FieldType::FLOAT32;
  const double resolution = is_float ? static_cast<double>(*field.resolution) : 0.0;
  size_t i = first;
#if defined(CLOUDINI_SSE41)
  const auto load = [&](size_t k) { return _mm_loadu_si128(reinterpret_cast<const __m128i*>(values + k)); };
  // store4(k, v) for all the values, 4 at a time
  const auto store_all = [&](auto&& store4) {
    if (valid_bits.empty()) {
      for (; i + 4 <= n; i += 4) {
        store4(out + i * point_step, load(i));
      }
      return;
    }
    const __m128i lane_bits = _mm_setr_epi32(1, 2, 4, 8);
    for (; i + 4 <= n; i += 4) {
      const __m128i bits = _mm_set1_epi32(valid_bits[i / 8] >> (i % 8));
      store4(out + i * point_step, _mm_and_si128(load(i), _mm_cmpeq_epi32(_mm_and_si128(bits, lane_bits), lane_bits)));
    }
  };
  if (is_float) {
    __m128i largest = _mm_setzero_si128();
    for (size_t k = first; k + 4 <= n; k += 4) {
      largest = _mm_max_epu32(largest, _mm_abs_epi32(load(k)));
    }
    // the values are floats, and so is the resolution: one rounding, as v6Reconstruct
    if (maxLaneU32(largest) <= kV6BlockMaxFloatExact && *field.resolution >= std::numeric_limits<float>::min()) {
      const __m128 resolution4 = _mm_set1_ps(*field.resolution);
      store_all([&](uint8_t* p, __m128i v) {
        storeLanes<4>(p, point_step, _mm_castps_si128(_mm_mul_ps(_mm_cvtepi32_ps(v), resolution4)), 4);
      });
    } else {
      const __m128d resolution2 = _mm_set1_pd(resolution);
      store_all([&](uint8_t* p, __m128i v) {
        storeLanes<4>(p, point_step, _mm_castps_si128(v6ReconstructExact4(v, resolution2, resolution2)), 4);
      });
    }
  } else if (SizeOf(field.type) == 4) {
    store_all([&](uint8_t* p, __m128i v) { storeLanes<4>(p, point_step, v, 4); });
  } else if (SizeOf(field.type) == 1) {
    store_all([&](uint8_t* p, __m128i v) { storeLanes<1>(p, point_step, v, 4); });
  } else {
    store_all([&](uint8_t* p, __m128i v) { storeLanes<2>(p, point_step, v, 4); });
  }
#endif
  for (; i < n; ++i) {
    const bool valid = valid_bits.empty() || ((valid_bits[i / 8] >> (i % 8)) & 1u);
    const int32_t value = valid ? values[i] : 0;
    if (is_float) {
      storeV6Value(out, i, point_step, v6Reconstruct(value, resolution));
    } else {
      std::memcpy(out + i * point_step, &value, static_cast<size_t>(SizeOf(field.type)));
    }
  }
}

#if defined(CLOUDINI_SSE41)
// Where the decoded points of a spin section go: x, y, z and the integer field linked to the distances, null for
// what is not stored.
struct V6SpinOutput {
  std::array<uint8_t*, 3> axis{};
  uint8_t* field = nullptr;
  size_t field_bytes = 0;
  size_t point_step = 0;
  const PointField* rings = nullptr;  // the field of a ring grid
  uint8_t* points = nullptr;
};

// Block decoder of a spin section, 4 points per step in blocks of 64: the model, the corrections, the floats and their
// stores in one pass. `distance` has a value for every point and room for 4 more, `code` one per valid
// point, `escape` starts the escaped corrections and is left at their end. False for what an encoder does not
// write (a distance out of range, a malformed correction, a huge one): the per-point decoder then
// decodes the chunk again, or throws.
template <bool Rings, bool Moves>
bool decodeV6SpinBlocks(
    const V6GeometryHeader& header, const V6Geometry& geometry, const V6SpinModel& model, int32_t divisor,
    size_t first_point, const int32_t* distance, const uint8_t* code, const uint8_t*& escape,
    const uint8_t* section_end, const V6SpinOutput& out, const V6RingGrid& grid, size_t n) {
  const size_t width = model.cos.size();
  const size_t point_step = out.point_step;
  const bool contiguous = out.axis[0] && out.axis[1] == out.axis[0] + 4 && out.axis[2] == out.axis[0] + 8;
  bool normal_resolutions = true;
  __m128 resolution[3];
  __m128d resolution_d[3];
  for (size_t axis = 0; axis < 3; ++axis) {
    const float value = geometry.resolution[v6SpinCoordinate(model.axis, axis)];
    normal_resolutions &= value >= std::numeric_limits<float>::min();
    resolution[axis] = _mm_set1_ps(value);
    resolution_d[axis] = _mm_set1_pd(static_cast<double>(value));
  }
  const __m128 invalid_value =
      _mm_set1_ps(header.mask == V6MaskKind::NaN ? std::numeric_limits<float>::quiet_NaN() : 0.0f);
  const __m128i lane_bits = _mm_setr_epi32(1, 2, 4, 8);
  const __m128i divisor4 = _mm_set1_epi32(divisor);
  const auto max_value = static_cast<uint32_t>((model.maxDistance() - 1) / divisor);

  size_t row = first_point / width, column = first_point % width;
  V6SpinRow4 row4(model, Rings ? 0 : row);
  const std::optional<V6SpinRings4> rings4 = Rings ? std::make_optional<V6SpinRings4>(model, grid) : std::nullopt;
  V6SpinMotionLookup motions(model);
  alignas(16) uint8_t codes[64 + 4] = {};  // 4 can be read from any point of the block
  // what the escaped corrections of a block add to those of their code, 0 for all others
  alignas(16) int32_t extra[3][64 + 4] = {};
  constexpr std::array<int32_t, 3> kEscapeCorrection = {-1, -1, 2};  // of kV6SpinEscape, unpacked as the other codes
  // With an escaped correction up to this one, |q| stays below 1.87 * 2^23 + 2^20 < 2^24: see v6SpinPredict.
  constexpr int64_t kMaxFloatExactEscape = int64_t{1} << 20;

  // `count` points (4, or fewer at the end of a row or of the chunk) from point i, lane k of the block's arrays.
  // `exact`: the floats need double precision.
  auto decode4 = [&]<bool Escapes>(size_t i, size_t k, size_t count, unsigned valid, bool exact)
      __attribute__((always_inline)) {
    __m128i d = _mm_mullo_epi32(_mm_loadu_si128(reinterpret_cast<const __m128i*>(distance + i)), divisor4);
    const int32_t *cos = model.cos.data() + (Rings ? 0 : column), *sin = model.sin.data() + (Rings ? 0 : column);
    int32_t cos_end[4] = {}, sin_end[4] = {};
    if (count < 4) {
      if constexpr (!Rings) {
        std::copy_n(cos, count, cos_end);
        std::copy_n(sin, count, sin_end);
        cos = cos_end;
        sin = sin_end;
      }
      d = _mm_and_si128(d, _mm_cmpgt_epi32(_mm_set1_epi32(static_cast<int>(count)), _mm_setr_epi32(0, 1, 2, 3)));
    }
    __m128i q[3];
    __m128 v[4];
    if (valid != 0) {
      const V6SpinMotion4* motion = nullptr;
      if constexpr (Moves) {
        motion = Rings ? &motions.at(grid.column.data() + i) : &motions.from(column, count);
      }
      if constexpr (Rings) {
        V6SpinRings4::Rows other;
        rings4->template predict<Moves>(rings4->locate(grid.slots() + i, grid.column.data() + i, other), d, q, motion);
      } else {
        row4.predict<Moves>(cos, sin, d, q, motion);
      }
    }
    if (valid == 0) {
      v[0] = v[1] = v[2] = invalid_value;
      d = _mm_setzero_si128();
    } else {
      // code = (ex + 1) + 3 (ey + 1) + 9 (ez + 1); x / 9 and x / 3 as products, exact for x < 27 and x < 9
      int32_t code4;
      std::memcpy(&code4, codes + k, sizeof(code4));
      const __m128i c = _mm_cvtepu8_epi32(_mm_cvtsi32_si128(code4));
      const __m128i ez = _mm_srli_epi32(_mm_mullo_epi16(c, _mm_set1_epi32(57)), 9);
      const __m128i rest = _mm_sub_epi32(c, _mm_add_epi32(ez, _mm_slli_epi32(ez, 3)));
      const __m128i ey = _mm_srli_epi32(_mm_mullo_epi16(rest, _mm_set1_epi32(11)), 5);
      const __m128i ex = _mm_sub_epi32(rest, _mm_add_epi32(ey, _mm_slli_epi32(ey, 1)));
      const __m128i one = _mm_set1_epi32(1);
      q[0] = _mm_sub_epi32(_mm_add_epi32(q[0], ex), one);
      q[1] = _mm_sub_epi32(_mm_add_epi32(q[1], ey), one);
      q[2] = _mm_sub_epi32(_mm_add_epi32(q[2], ez), one);
      if constexpr (Escapes) {
        for (size_t axis = 0; axis < 3; ++axis) {
          q[axis] = _mm_add_epi32(q[axis], _mm_loadu_si128(reinterpret_cast<const __m128i*>(extra[axis] + k)));
        }
      }
      for (size_t axis = 0; axis < 3; ++axis) {  // |q| < 2^24, exact in a float: see v6SpinPredict
        v[axis] = Escapes && exact ? v6ReconstructExact4(q[axis], resolution_d[axis], resolution_d[axis])
                                   : _mm_mul_ps(_mm_cvtepi32_ps(q[axis]), resolution[axis]);
      }
    }
    if (valid != 0xF && valid != 0) {
      const __m128i is_valid =
          _mm_cmpeq_epi32(_mm_and_si128(_mm_set1_epi32(static_cast<int>(valid)), lane_bits), lane_bits);
      for (size_t axis = 0; axis < 3; ++axis) {
        v[axis] = _mm_blendv_ps(invalid_value, v[axis], _mm_castsi128_ps(is_valid));
      }
      d = _mm_and_si128(d, is_valid);
    }
    if (model.axis != 0) {  // back to the coordinates of the cloud
      const __m128 x = v[0], y = v[1], z = v[2];
      v[0] = model.axis == 1 ? z : y, v[1] = model.axis == 1 ? x : z, v[2] = model.axis == 1 ? y : x;
    }
    if (contiguous && count == 4) {
      v[3] = _mm_setzero_ps();
      _MM_TRANSPOSE4_PS(v[0], v[1], v[2], v[3]);
      uint8_t* point = out.axis[0] + i * point_step;
      for (size_t lane = 0; lane < 4; ++lane, point += point_step) {
        const __m128i xyz = _mm_castps_si128(v[lane]);
        _mm_storel_epi64(reinterpret_cast<__m128i*>(point), xyz);
        const int z = _mm_extract_epi32(xyz, 2);
        std::memcpy(point + 8, &z, sizeof(z));
      }
    } else {
      for (size_t axis = 0; axis < 3; ++axis) {
        if (out.axis[axis]) {
          storeLanes<4>(out.axis[axis] + i * point_step, point_step, _mm_castps_si128(v[axis]), count);
        }
      }
    }
    if (out.field) {
      uint8_t* const field = out.field + i * point_step;
      if (out.field_bytes == 2) {
        storeLanes<2>(field, point_step, d, count);
      } else {
        storeLanes<4>(field, point_step, d, count);
        if (out.field_bytes == 8) {
          storeLanes<4>(field + 4, point_step, _mm_srai_epi32(d, 31), count);
        }
      }
    }
  };

  for (size_t first = 0; first < n; first += 64) {
    const size_t count = std::min<size_t>(64, n - first);
    const uint64_t block_bits = v6BlockBits(count);
    const uint64_t valid = v6ValidWord(header.valid_bits, first) & block_bits;

    // 1. the correction bytes, 0 for the invalid points
    uint64_t escaped = 0;  // the points with an escaped correction
    if (valid == block_bits) {
      std::memcpy(codes, code, count);
      code += count;
    } else if (section_end - code > 64) {  // without branches on the validity, hard to predict
      for (size_t k = 0; k < count; k += 8) {
        const auto mask = static_cast<uint8_t>(valid >> k);
        const __m128i shuffle = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(kBytePlanes.spread[mask].data()));
        const __m128i next = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(code));
        _mm_storel_epi64(reinterpret_cast<__m128i*>(codes + k), _mm_shuffle_epi8(next, shuffle));
        code += kBytePlanes.count[mask];
      }
    } else {
      for (size_t k = 0; k < count; ++k) {
        codes[k] = ((valid >> k) & 1u) ? *code++ : 0;
      }
    }
    if (count < 64) {
      std::memset(codes + count, 0, 64 - count);
    }
    if (valid != 0) {
      __m128i largest = _mm_setzero_si128(), largest_code = _mm_setzero_si128();
      for (size_t i = first; i < first + count; i += 4) {
        largest =
            _mm_max_epu32(largest, _mm_abs_epi32(_mm_loadu_si128(reinterpret_cast<const __m128i*>(distance + i))));
      }
      for (size_t k = 0; k < 64; k += 16) {
        largest_code = _mm_max_epu8(largest_code, _mm_load_si128(reinterpret_cast<const __m128i*>(codes + k)));
      }
      const __m128i escape_code = _mm_set1_epi8(static_cast<char>(kV6SpinEscape));
      if (maxLaneU32(largest) > max_value ||
          _mm_movemask_epi8(_mm_cmpeq_epi8(_mm_max_epu8(largest_code, escape_code), escape_code)) != 0xFFFF) {
        return false;
      }
      if (_mm_movemask_epi8(_mm_cmpeq_epi8(largest_code, escape_code)) != 0) {
        for (size_t k = 0; k < 64; k += 16) {
          const __m128i equal =
              _mm_cmpeq_epi8(_mm_load_si128(reinterpret_cast<const __m128i*>(codes + k)), escape_code);
          escaped |= static_cast<uint64_t>(static_cast<uint32_t>(_mm_movemask_epi8(equal))) << k;
        }
      }
    }
    bool exact = !normal_resolutions;
    for (uint64_t rest = escaped; rest != 0; rest &= rest - 1) {
      const auto k = static_cast<size_t>(std::countr_zero(rest));
      for (size_t axis = 0; axis < 3; ++axis) {
        int64_t value = 0;
        constexpr int64_t kLimit = int64_t{1} << 28;  // the sum with the prediction fits int32
        if (!v6ReadResidual<true>(escape, section_end, value) || value >= kLimit || value <= -kLimit) {
          return false;
        }
        exact |= value > kMaxFloatExactEscape || value < -kMaxFloatExactEscape;
        extra[axis][k] = static_cast<int32_t>(value) - kEscapeCorrection[axis];
      }
    }
    const bool with_extra = escaped != 0 || exact;

    // 2. the points, 4 at a time within a row
    if constexpr (Rings) {
      storeV7Column(*out.rings, grid.row.data(), {}, out.points, point_step, first, first + count);
    }
    for (size_t k = 0; k < count;) {
      if (!Rings && column == width) {
        column = 0;
        row4 = V6SpinRow4(model, ++row);
      }
      const size_t row_end = Rings ? count : std::min(count, k + width - column);
      while (k < row_end) {
        const size_t lanes = std::min<size_t>(4, row_end - k);
        const auto valid4 = static_cast<unsigned>(valid >> k) & 0xFu;
        with_extra ? decode4.template operator()<true>(first + k, k, lanes, valid4, exact)
                   : decode4.template operator()<false>(first + k, k, lanes, valid4, false);
        k += lanes;
        column += lanes;
      }
    }
    if (escaped != 0) {
      std::memset(extra, 0, sizeof(extra));
    }
  }
  return true;
}
#endif

// `count` residuals at the start of `input`, which is advanced, and 4 zeros.
void readV7Residuals(ConstBufferView& input, size_t count, bool planes, int32_t* out) {
#if defined(CLOUDINI_SSE41)
  if (g_block_decoders) {
    const uint8_t* stream_end = nullptr;
    if (readV7Stream(input, count, planes, out, stream_end)) {
      input.trim_front(static_cast<size_t>(stream_end - input.data()));
      return;
    }
  }
#endif
  thread_local std::vector<uint8_t> joined;
  ConstBufferView stream = input;
  if (planes) {
    joinVarintPlanes(input, count, joined);
    stream = ConstBufferView(joined.data(), joined.size());
  }
  const uint8_t* ptr = stream.data();
  for (size_t i = 0; i < count; ++i) {
    int64_t wide = 0;
    if (!v6ReadResidual<true>(ptr, stream.data() + stream.size(), wide)) {
      throw std::runtime_error("V7: NaN marker in a column section");
    }
    out[i] = static_cast<int32_t>(static_cast<uint32_t>(static_cast<uint64_t>(wide)));
  }
  std::fill_n(out + count, 4, 0);
  if (!planes) {
    input.trim_front(static_cast<size_t>(ptr - input.data()));
  }
}

#if defined(CLOUDINI_SSE41)
// The shuffles that bring the next values of a column to the lanes of the valid points, by 4 validity bits.
alignas(16) constexpr std::array<std::array<uint8_t, 16>, 16> kV7LaneSpreads = [] {
  std::array<std::array<uint8_t, 16>, 16> table{};
  for (size_t mask = 0; mask < 16; ++mask) {
    uint8_t next = 0;
    for (size_t lane = 0; lane < 4; ++lane) {
      const bool valid = (mask >> lane) & 1u;
      for (size_t b = 0; b < 4; ++b) {
        table[mask][4 * lane + b] = valid ? next++ : 0x80;
      }
    }
  }
  return table;
}();
#endif

// The residuals of a column section, one per valid point, spread over all the points: 0 for the others. `residual` has
// 4 values more than it needs.
void spreadV7Residuals(const int32_t* residual, std::span<const uint8_t> valid_bits, size_t n, int32_t* out) {
  size_t i = 0;
#if defined(CLOUDINI_SSE41)
  for (; i + 4 <= n; i += 4) {
    const unsigned valid = (valid_bits[i / 8] >> (i % 8)) & 0xFu;
    const __m128i next = _mm_loadu_si128(reinterpret_cast<const __m128i*>(residual));
    const __m128i shuffle = _mm_load_si128(reinterpret_cast<const __m128i*>(kV7LaneSpreads[valid].data()));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(out + i), _mm_shuffle_epi8(next, shuffle));
    residual += kBytePlanes.count[valid];
  }
#endif
  for (; i < n; ++i) {
    const uint32_t valid = (valid_bits[i / 8] >> (i % 8)) & 1u;
    out[i] = valid != 0 ? *residual : 0;
    residual += valid;
  }
}

// The values of a column section from the residuals of all its points, in place. The residual
// of a point that is not coded is 0: it has the value of its prediction for the points after it (the value before it
// for SecondOrder, which has no use for a line through points without data).
template <V6Predictor P>
void decodeV7Predictor(std::span<const uint8_t> valid_bits, size_t lag, size_t n, int32_t* h) {
  const int32_t* const residual = h;
  if constexpr (P == V6Predictor::Median) {
    v7MedianRows<false>(residual, nullptr, n, lag, h);
    return;
  }
  if (P == V6Predictor::SecondOrder && !valid_bits.empty()) {
    uint32_t value = n > 0 ? static_cast<uint32_t>(h[0]) : 0, step = 0;
    for (size_t i = 1; i < n; ++i) {  // without branches on the validity, hard to predict
      const uint32_t valid = (valid_bits[i / 8] >> (i % 8)) & 1u;
      step = (step + static_cast<uint32_t>(residual[i])) & (0u - valid);
      value += step;
      h[i] = static_cast<int32_t>(value);
    }
    return;
  }
  size_t i = 0;
  const auto decode_one = [&] {
    h[i] = v7Add(static_cast<int32_t>(static_cast<uint32_t>(v6Predict<P>(h, i, lag))), residual[i]);
  };
  for (; i < std::min(n, P == V6Predictor::LagK ? lag : 2); ++i) {
    decode_one();
  }
#if defined(CLOUDINI_SSE41)
  const auto load = [](const int32_t* p) { return _mm_loadu_si128(reinterpret_cast<const __m128i*>(p)); };
  if constexpr (P == V6Predictor::Previous || P == V6Predictor::SecondOrder) {
    if (i == 2) {
      __m128i carry = _mm_set1_epi32(h[1]);
      __m128i step = _mm_set1_epi32(static_cast<int32_t>(static_cast<uint32_t>(h[1]) - static_cast<uint32_t>(h[0])));
      for (; i + 4 <= n; i += 4) {
        __m128i x = load(residual + i);
        if constexpr (P == V6Predictor::SecondOrder) {
          x = prefixSum4(x, step);
        }
        _mm_storeu_si128(reinterpret_cast<__m128i*>(h + i), prefixSum4(x, carry));
      }
    }
  } else if constexpr (P == V6Predictor::LagK) {
    if (lag == 2 && n >= 2) {  // two chains
      __m128i carry = _mm_set_epi32(h[1], h[0], h[1], h[0]);
      for (; i + 4 <= n; i += 4) {
        const __m128i x = load(residual + i);
        carry = _mm_add_epi32(carry, _mm_add_epi32(x, _mm_slli_si128(x, 8)));
        _mm_storeu_si128(reinterpret_cast<__m128i*>(h + i), carry);
        carry = _mm_unpackhi_epi64(carry, carry);
      }
    }
    for (; lag >= 4 && i + 4 <= n; i += 4) {
      _mm_storeu_si128(reinterpret_cast<__m128i*>(h + i), _mm_add_epi32(load(residual + i), load(h + i - lag)));
    }
  }
#endif
  for (; i < n; ++i) {
    decode_one();
  }
}

// The values of n points, coded as in a column section, at the start of `input`, which is advanced. `valid_bits` tells
// the points with a residual, empty for all. `values` has room for 4 values more, which become 0.
void decodeV7Values(
    ConstBufferView& input, V6Predictor predictor, size_t lag, bool planes, std::span<const uint8_t> valid_bits,
    size_t n, int32_t* values) {
  if (valid_bits.empty()) {
    readV7Residuals(input, n, planes, values);
  } else {
    thread_local ScratchArray<int32_t> residuals;
    const size_t count = countV6ValidPoints(valid_bits, n);
    readV7Residuals(input, count, planes, residuals.ensure(count + 4));
    spreadV7Residuals(residuals.data(), valid_bits, n, values);
    std::fill_n(values + n, 4, 0);
  }
  withV6Predictor(predictor, [&](auto predictor_tag) {
    decodeV7Predictor<decltype(predictor_tag)::value>(valid_bits, lag, n, values);
  });
}

// The rings of a spin section, which the caller stores in their field: the rows of `grid`. Returns the index of the
// field, and the column of the first point.
std::pair<size_t, int32_t> decodeRings(
    const EncodingInfo& info, ConstBufferView& input, V6RingGrid& grid, size_t lag, size_t n) {
  uint8_t field = 0, predictor = 0;
  decode(input, field);
  decode(input, predictor);
  if (field <= kV6GeometryFields || field > info.fields.size() || !isV7RingField(info, field - 1u) ||
      predictor > kColumnPredictor || (v6UsesLag(static_cast<V6Predictor>(predictor)) && lag == 0)) {
    throw std::runtime_error("V7: malformed rings in a lidar model section");
  }
  const uint64_t first_column = readUVarint(input);
  if (first_column >= uint64_t{info.width} * info.height) {
    throw std::runtime_error("V7: malformed rings in a lidar model section");
  }
  V6RingGrid::resize(grid.row, n);
  decodeV7Values(input, static_cast<V6Predictor>(predictor), lag, /*planes=*/false, {}, n, grid.row.data());
  const uint32_t highest = highestRing(grid.row);
  if (highest >= V6RingGrid::kMaxRings) {
    throw std::runtime_error("V7: ring out of range in a lidar model section");
  }
  grid.height = highest + 1;
  // a cloud has less than 2^32 points: no overflow for the ones of a chunk
  if (first_column + n > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())) {
    throw std::runtime_error("V7: malformed rings in a lidar model section");
  }
  return {field - 1u, static_cast<int32_t>(first_column)};
}

// The geometry section of a chunk coded with the spin model, after its validity mask. The points of the chunk
// are points state.first_point and up of the cloud, and `output_size` is the room from `points` on, in bytes. Returns
// the fields it also decodes, or kNoField: an integer field with the distances, and one with the rings.
std::array<size_t, 2> decodeV6SpinSection(
    const V6GeometryHeader& header, const EncodingInfo& info, const V6Geometry& geometry, V6DecoderState& state,
    ConstBufferView& input, uint8_t* points, size_t output_size, size_t n) {
  uint8_t linked_field = 0;  // 1 + index
  decode(input, linked_field);
  if (linked_field != 0 && (linked_field <= kV6GeometryFields || linked_field > info.fields.size() ||
                            !IsAdaptiveIntType(info.fields[linked_field - 1].type))) {
    throw std::runtime_error("V7: the lidar model distances are linked to a field that is not an integer");
  }
  // Points are stored in blocks, not field by field: a field that shares bytes would depend on the order.
  const auto overlaps_geometry = [&info](const PointField& field) {
    return std::any_of(info.fields.begin(), info.fields.begin() + kV6GeometryFields, [&field](const PointField& axis) {
      return axis.offset != kDecodeButSkipStore && overlap(field, axis);
    });
  };
  const uint64_t divisor = linked_field != 0 ? readUVarint(input) : 1;  // g, checked when there is a model
  uint8_t* field_out = nullptr;
  size_t field_bytes = 0;
  if (linked_field != 0 && info.fields[linked_field - 1].offset != kDecodeButSkipStore) {
    const PointField& field = info.fields[linked_field - 1];
    if (overlaps_geometry(field)) {
      throw std::runtime_error("V7: the lidar model distances are linked to a field that overlaps x, y, z");
    }
    field_out = points + field.offset;
    field_bytes = static_cast<size_t>(SizeOf(field.type));
  }
  auto store_field = [&](size_t i, int64_t value) {  // the low bytes of the value
    if (field_out) {
      std::memcpy(field_out + i * info.point_step, &value, field_bytes);
    }
  };
  uint8_t flags = 0;
  decode(input, flags);
  if ((flags & ~(kSpinHasParameters | kSpinPlanes | kSpinRings)) != 0) {
    throw std::runtime_error("V7: unknown flags in a lidar model section");
  }
  const bool rings = (flags & kSpinRings) != 0;
  thread_local V6RingGrid grid;
  size_t ring_field = kNoField;
  int32_t first_column = 0;
  if (rings) {
    std::tie(ring_field, first_column) = decodeRings(info, input, grid, header.lag, n);
    if (linked_field != 0 && ring_field == size_t{linked_field} - 1) {
      throw std::runtime_error("V7: the rings of a lidar model section are its distances");
    }
    const PointField& field = info.fields[ring_field];
    if (field.offset != kDecodeButSkipStore &&
        (overlaps_geometry(field) || (field_out && overlap(field, info.fields[linked_field - 1])))) {
      throw std::runtime_error("V7: the rings of a lidar model section overlap x, y, z or the distances");
    }
  }
  if (flags & kSpinHasParameters) {
    if (!state.spin_model.empty()) {
      throw std::runtime_error("V7: a second lidar model in a cloud");
    }
    // The model takes memory for every column, which a few bytes can describe: only when the caller has room for the
    // whole cloud. Otherwise the header is not to be trusted, and the decoder would fail at a later chunk.
    const uint64_t points_left = uint64_t{info.width} * info.height - state.first_point;
    if (info.point_step == 0 || output_size / info.point_step < points_left) {
      throw std::runtime_error("V7: output buffer too small for the cloud of the lidar model");
    }
    state.spin_model = decodeV6SpinModel(input, info, rings);
    state.spin_rings = rings;
  }
  const V6SpinModel& model = state.spin_model;
  const size_t width = model.cos.size();
  if (width == 0) {
    throw std::runtime_error("V7: lidar model section without a model");
  }
  if (rings != state.spin_rings) {
    throw std::runtime_error("V7: lidar model sections with and without rings in a cloud");
  }
  if (divisor == 0 || divisor >= static_cast<uint64_t>(model.maxDistance())) {
    throw std::runtime_error("V7: divisor of the lidar model distances out of range");
  }
  // |v| up to this one: then |v * g| < maxDistance()
  const int64_t max_value = (model.maxDistance() - 1) / static_cast<int64_t>(divisor);
  bool inside =
      rings ? grid.height <= model.rows.size() : uint64_t{state.first_point} + n <= uint64_t{width} * model.rows.size();
  if (rings && inside) {
    grid.setPlaces(model.places, model.back_step);
    const auto [low, high] = grid.findColumns(n, first_column);
    inside = low >= 0 && static_cast<size_t>(high) < width;
  }
  if (!inside) {
    throw std::runtime_error("V7: lidar model section beyond the cloud");
  }

  const size_t m = header.valid_bits.empty() ? n : countV6ValidPoints(header.valid_bits, n);
  const uint64_t distance_bytes = readUVarint(input);
  if (distance_bytes > input.size() || m > input.size() - distance_bytes) {
    throw std::runtime_error("V7: lidar model stream sizes exceed the chunk");
  }
  const uint8_t* code = input.data() + distance_bytes;
  const uint8_t* escape = code + m;
  const uint8_t* const section_end = input.data() + input.size();

  std::array<uint8_t*, 3> out;
  std::array<double, 3> resolution;
  for (size_t axis = 0; axis < 3; ++axis) {
    out[axis] = geometry.offset[axis] == kDecodeButSkipStore ? nullptr : points + geometry.offset[axis];
    resolution[axis] = static_cast<double>(geometry.resolution[axis]);
  }
  const float invalid_value = header.mask == V6MaskKind::NaN ? std::numeric_limits<float>::quiet_NaN() : 0.0f;

  // the distances of all the points, coded as a column section without the invalid points
  thread_local ScratchArray<int32_t> distances;
  const int32_t* const distance = distances.ensure(n + 4);
  decodeV7Values(
      input, header.predictor, header.lag, (flags & kSpinPlanes) != 0, header.valid_bits, n, distances.data());
  if (input.data() != code) {
    throw std::runtime_error("V7: lidar model stream sizes do not match their content");
  }

  bool decoded = false;
#if defined(CLOUDINI_SSE41)
  // points that overlap, with a field beyond point_step, must be stored one by one
  bool overhang = field_out && static_cast<size_t>(field_out - points) + field_bytes > info.point_step;
  if (rings && info.fields[ring_field].offset != kDecodeButSkipStore) {
    const PointField& field = info.fields[ring_field];
    overhang |= uint64_t{field.offset} + SizeOf(field.type) > info.point_step;
  }
  for (const uint8_t* axis_out : out) {
    overhang |= axis_out && static_cast<size_t>(axis_out - points) + sizeof(float) > info.point_step;
  }
  if (g_block_decoders && !overhang) {
    const uint8_t* escape_end = escape;
    const auto decode_blocks = [&](auto with_rings, auto moves) {
      return decodeV6SpinBlocks<decltype(with_rings)::value, decltype(moves)::value>(
          header, geometry, model, static_cast<int32_t>(divisor), state.first_point, distance, code, escape_end,
          section_end,
          {out, field_out, field_bytes, info.point_step, rings ? &info.fields[ring_field] : nullptr, points}, grid, n);
    };
    if (model.has_motion) {
      decoded = rings ? decode_blocks(std::true_type{}, std::true_type{})
                      : decode_blocks(std::false_type{}, std::true_type{});
    } else {
      decoded = rings ? decode_blocks(std::true_type{}, std::false_type{})
                      : decode_blocks(std::false_type{}, std::false_type{});
    }
    if (decoded) {
      escape = escape_end;
    }
  }
#endif
  if (rings && !decoded) {
    storeV7Column(info.fields[ring_field], grid.row.data(), {}, points, info.point_step, 0, n);
  }
  size_t r = state.first_point / width, c = state.first_point % width;
  for (size_t i = 0; i < n && !decoded; ++i, ++c) {
    if (c == width) {
      c = 0;
      ++r;
    }
    if (!header.valid_bits.empty() && !((header.valid_bits[i / 8] >> (i % 8)) & 1u)) {
      for (uint8_t* axis_out : out) {
        storeV6Value(axis_out, i, info.point_step, invalid_value);
      }
      store_field(i, 0);
      continue;
    }
    const int64_t value = distance[i];
    if (value > max_value || value < -max_value) {
      throw std::runtime_error("V7: lidar model distance out of range");
    }
    const int64_t d = value * static_cast<int64_t>(divisor);
    const std::array<int64_t, 3> predicted =
        rings ? v6SpinPredict(model, static_cast<size_t>(grid.row[i]), static_cast<size_t>(grid.column[i]), d)
              : v6SpinPredict(model, r, c, d);
    std::array<int64_t, 3> correction;
    if (*code < kV6SpinEscape) {
      correction = {*code % 3 - 1, *code / 3 % 3 - 1, *code / 9 - 1};
    } else if (*code == kV6SpinEscape) {
      for (int64_t& e : correction) {
        if (!v6ReadResidual<true>(escape, section_end, e)) {
          throw std::runtime_error("V7: NaN marker in a lidar model section");
        }
      }
    } else {
      throw std::runtime_error("V7: malformed correction in a lidar model section");
    }
    ++code;
    std::array<float, 3> xyz;
    for (size_t axis = 0; axis < 3; ++axis) {
      const int64_t q = wrapV6(uint64_t(predicted[axis]) + uint64_t(correction[axis]));
      const size_t to = v6SpinCoordinate(model.axis, axis);
      xyz[to] = v6Reconstruct(q, resolution[to]);
    }
    for (size_t axis = 0; axis < 3; ++axis) {  // in the order of the cloud, as the block decoder does
      storeV6Value(out[axis], i, info.point_step, xyz[axis]);
    }
    store_field(i, d);  // after x, y, z, as the block decoder does
  }
  input.trim_front(static_cast<size_t>(escape - input.data()));
  return {linked_field == 0 ? kNoField : size_t{linked_field} - 1, ring_field};
}

// The geometry section of a chunk of n points, after its header.
void decodeV6GeometrySection(
    const V6GeometryHeader& header, const V6Geometry& geometry, ConstBufferView& input, uint8_t* points,
    size_t point_step, size_t n) {
  if (header.mode == V6GeometryMode::Raw) {
    for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
      readRawFloatColumn(input, points, point_step, geometry.offset[axis], n);
    }
    return;
  }
#if defined(CLOUDINI_SSE41)
  const bool decoded =
      g_block_decoders && withV6Predictor(header.predictor, [&](auto predictor_tag) {
        return decodeV6GeometryBlocks<decltype(predictor_tag)::value>(header, geometry, input, points, point_step, n);
      });
  if (decoded) {
    return;
  }
#endif
  const uint8_t* x_stream = input.data();
  const uint8_t* y_stream = x_stream + header.stream_bytes[0];
  const uint8_t* z_stream = y_stream + header.stream_bytes[1];
  const uint8_t* section_end = input.data() + input.size();
  std::array<const uint8_t*, 3> begin = {x_stream, y_stream, z_stream};
  std::array<const uint8_t*, 3> end = {y_stream, z_stream, section_end};
  thread_local std::array<std::vector<uint8_t>, 3> joined;
  const uint8_t* section_after_z = nullptr;  // the end of z when it is not where its reader stops
  for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
    if ((header.planes >> axis) & 1) {
      const size_t m = header.valid_bits.empty() ? n : countV6ValidPoints(header.valid_bits, n);
      ConstBufferView stream(begin[axis], static_cast<size_t>(end[axis] - begin[axis]));
      joinVarintPlanes(stream, m, joined[axis]);
      if (axis < 2 && !stream.empty()) {
        throw std::runtime_error("V6: geometry stream sizes do not match their content");
      }
      section_after_z = axis == 2 ? stream.data() : nullptr;
      begin[axis] = joined[axis].data();
      end[axis] = begin[axis] + joined[axis].size();
    }
  }

  thread_local std::vector<int64_t> history;
  history.resize(3 * n);
  std::array<V6StreamReader, 3> readers;
  for (size_t axis = 0; axis < kV6GeometryFields; ++axis) {
    readers[axis].ptr = begin[axis];
    readers[axis].end = end[axis];
    readers[axis].history = history.data() + axis * n;
    readers[axis].out = geometry.offset[axis] == kDecodeButSkipStore ? nullptr : points + geometry.offset[axis];
    readers[axis].resolution = static_cast<double>(geometry.resolution[axis]);
  }
  const float invalid_value = header.mask == V6MaskKind::NaN ? std::numeric_limits<float>::quiet_NaN() : 0.0f;
  withV6Predictor(header.predictor, [&](auto predictor_tag) {
    decodeV6Geometry<decltype(predictor_tag)::value>(
        readers, n, header.lag, header.valid_bits, point_step, invalid_value);
  });
  if (readers[0].ptr != end[0] || readers[1].ptr != end[1]) {
    throw std::runtime_error("V6: geometry stream sizes do not match their content");
  }
  input.trim_front(static_cast<size_t>((section_after_z ? section_after_z : readers[2].ptr) - input.data()));
}

// A float column with the Previous predictor, after its mode byte.
void decodeV6FloatColumn(
    ConstBufferView& input, uint8_t* points, size_t point_step, uint32_t offset, float resolution, size_t n) {
  const uint8_t* ptr = input.data();
  const uint8_t* const end = input.data() + input.size();
  uint8_t* const out = offset == kDecodeButSkipStore ? nullptr : points + offset;
  const double res = static_cast<double>(resolution);
  int64_t previous = 0;
  size_t i = 0;
  for (; i < n && static_cast<size_t>(end - ptr) >= kMaxVarintBytes; ++i) {
    storeV6Value(
        out, i, point_step, decodeV6Value<V6Predictor::Previous, false, false>(ptr, end, nullptr, previous, res, i, 0));
  }
  for (; i < n; ++i) {
    storeV6Value(
        out, i, point_step, decodeV6Value<V6Predictor::Previous, true, false>(ptr, end, nullptr, previous, res, i, 0));
  }
  input.trim_front(static_cast<size_t>(ptr - input.data()));
}

// The column sections of the fields with a flag in `listed`, one flag per field of the cloud (version 7).
void decodeV7Columns(
    const EncodingInfo& info, const V6GeometryHeader& header, ConstBufferView& input, uint8_t* points, size_t n,
    std::vector<uint8_t>& listed) {
  struct Column {
    size_t field = kNoField;
    std::span<const uint8_t> valid_bits;  // of the points with a value, empty for all
    ScratchArray<int32_t> values;
  };
  thread_local std::vector<Column> columns;
  const auto count = static_cast<size_t>(std::count(listed.begin(), listed.end(), 1));
  if (columns.size() < count) {
    columns.resize(count);
  }
  for (size_t done = 0; done < count; ++done) {
    uint8_t index = 0, coding = 0;
    decode(input, index);
    decode(input, coding);
    if (index >= listed.size() || !listed[index] || coding > kColumnCodings) {
      throw std::runtime_error("V7: malformed column section");
    }
    listed[index] = 0;
    const auto predictor = static_cast<V6Predictor>(coding & kColumnPredictor);
    if (v6UsesLag(predictor) && header.lag == 0) {
      throw std::runtime_error("V7: column section with a lag of 0");
    }
    if ((coding & kColumnValidOnly) && header.valid_bits.empty()) {
      throw std::runtime_error("V7: column section of the valid points without a mask");
    }
    const std::span<const uint8_t> valid_bits =
        (coding & kColumnValidOnly) ? header.valid_bits : std::span<const uint8_t>{};
    Column& column = columns[done];
    decodeV7Values(
        input, predictor, header.lag, (coding & kColumnPlanes) != 0, valid_bits, n, column.values.ensure(n + 4));
    column.field = index;
    column.valid_bits = valid_bits;
  }
  // all the fields of some points, then the next ones: one pass through the cloud
  constexpr size_t kBlock = 256;
  for (size_t first = 0; first < n; first += kBlock) {
    for (size_t k = 0; k < count; ++k) {
      Column& column = columns[k];
      storeV7Column(
          info.fields[column.field], column.values.data(), column.valid_bits, points, info.point_step, first,
          std::min(n, first + kBlock));
    }
  }
}

// The float columns and the V4-coded fields after x, y, z, in field order, except for those with a flag in
// `skip_fields`.
void decodeV6RegularFields(
    const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders, ConstBufferView& input,
    uint8_t* points, size_t n, std::span<const uint8_t> skip_fields) {
  size_t next_decoder = 0;
  for (size_t index = kV6GeometryFields; index < info.fields.size(); ++index) {
    if (!isV6RegularField(info, index)) {
      continue;
    }
    const bool skipped = !skip_fields.empty() && skip_fields[index];
    if (!isV6FloatColumn(info, index)) {
      if (next_decoder >= decoders.size()) {
        throw std::runtime_error("V6: decoders do not match the fields");
      }
      auto& decoder = decoders[next_decoder++];  // a skipped field has one too
      if (!skipped) {
        decoder->reset();
        decoder->decodePoints(input, points, info.point_step, n);
      }
      continue;
    }
    if (skipped) {
      continue;
    }
    const auto& field = info.fields[index];
    uint8_t mode = 0;
    decode(input, mode);
    if (mode == static_cast<uint8_t>(V6GeometryMode::Raw)) {
      readRawFloatColumn(input, points, info.point_step, field.offset, n);
    } else if (mode == static_cast<uint8_t>(V6GeometryMode::Predicted)) {
#if defined(CLOUDINI_SSE41)
      if (g_block_decoders &&
          decodeV6FloatColumnBlocks(input, points, info.point_step, field.offset, *field.resolution, n)) {
        continue;
      }
#endif
      decodeV6FloatColumn(input, points, info.point_step, field.offset, *field.resolution, n);
    } else {
      throw std::runtime_error("V6: unknown float column mode");
    }
  }
}

}  // namespace

void DecodeV6Stage1Chunk(
    const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders, V6DecoderState& state,
    ConstBufferView& encoded_view, BufferView& output_buffer, size_t expected_points) {
  const size_t n = expected_points;
  if (n == 0) {
    throw std::runtime_error("V6 chunks require an expected point count");
  }
  if (output_buffer.size() < n * info.point_step) {
    throw std::runtime_error("Output buffer is too small to hold the decoded V6 data");
  }
  uint8_t* points = output_buffer.data();

  const V6GeometryHeader header = readV6GeometryHeader(encoded_view, n, info.version);
  std::array<size_t, 2> spin_fields = {kNoField, kNoField};
  if (header.mode == V6GeometryMode::Spin) {
    spin_fields =
        decodeV6SpinSection(header, info, makeV6Geometry(info), state, encoded_view, points, output_buffer.size(), n);
  } else {
    decodeV6GeometrySection(header, makeV6Geometry(info), encoded_view, points, info.point_step, n);
  }
  if (info.version < 7) {
    decodeV6RegularFields(info, decoders, encoded_view, points, n, {});
    DecodeAdaptiveIntSections(info, encoded_view, points, info.point_step, n);
  } else {
    thread_local std::vector<uint8_t> listed, skip;  // a flag per field
    listed.assign(info.fields.size(), 0);
    uint64_t bits = readUVarint(encoded_view);
    for (size_t index = kV6GeometryFields; bits != 0; ++index, bits >>= 1) {
      if (bits & 1) {
        if (index >= info.fields.size() || index == spin_fields[0] || index == spin_fields[1] ||
            !isV7Column(info, index)) {
          throw std::runtime_error("V7: a listed field cannot have a column section");
        }
        listed[index] = 1;
      }
    }
    skip = listed;
    for (const size_t field : spin_fields) {
      if (field != kNoField) {
        skip[field] = 1;
      }
    }
    decodeV6RegularFields(info, decoders, encoded_view, points, n, skip);
    DecodeAdaptiveIntSections(info, encoded_view, points, info.point_step, n, skip);
    decodeV7Columns(info, header, encoded_view, points, n, listed);
  }
  if (!encoded_view.empty()) {
    throw std::runtime_error("V6 chunk has trailing bytes after decode");
  }
  state.first_point += n;
  output_buffer.trim_front(n * info.point_step);
}

}  // namespace Cloudini::detail
