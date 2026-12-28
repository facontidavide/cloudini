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
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "byte_planes.hpp"
#include "cloudini_lib/cloudini.hpp"
#include "codec_common.hpp"
#include "data_path.hpp"
#include "v5_codec.hpp"
#include "v6_codec.hpp"
#include "v6_spin_model.hpp"

using namespace Cloudini;

namespace {

// x, y, z, intensity, t (per column), ring, padding: an Ouster-like point
struct OusterPoint {
  float x, y, z;
  float intensity;
  uint32_t t;
  uint16_t ring;
  uint16_t reflectivity;
};

std::vector<PointField> ousterFields(float resolution) {
  return {
      {"x", offsetof(OusterPoint, x), FieldType::FLOAT32, resolution},
      {"y", offsetof(OusterPoint, y), FieldType::FLOAT32, resolution},
      {"z", offsetof(OusterPoint, z), FieldType::FLOAT32, resolution},
      {"intensity", offsetof(OusterPoint, intensity), FieldType::FLOAT32, 1.0f},
      {"t", offsetof(OusterPoint, t), FieldType::UINT32, std::nullopt},
      {"ring", offsetof(OusterPoint, ring), FieldType::UINT16, std::nullopt},
      {"reflectivity", offsetof(OusterPoint, reflectivity), FieldType::UINT16, std::nullopt}};
}

// Organized scan (rows = beams): no-return points are (0, 0, 0), as Ouster publishes them.
std::vector<OusterPoint> organizedScan(uint32_t width, uint32_t height, std::mt19937& rng) {
  std::uniform_real_distribution<float> noise(-0.01f, 0.01f);
  std::vector<OusterPoint> points(size_t(width) * height);
  for (uint32_t r = 0; r < height; ++r) {
    for (uint32_t c = 0; c < width; ++c) {
      auto& p = points[size_t(r) * width + c];
      const float az = 6.2831853f * float(c) / float(width);
      const float el = -0.3f + 0.6f * float(r) / float(height);
      const float range = 8.0f + 3.0f * std::sin(az * 3.0f) + noise(rng);
      const bool no_return = (rng() % 17) == 0;
      p.x = no_return ? 0.0f : range * std::cos(el) * std::cos(az);
      p.y = no_return ? 0.0f : range * std::cos(el) * std::sin(az);
      p.z = no_return ? 0.0f : range * std::sin(el);
      p.intensity = float(rng() % 300);
      p.t = c * 48828u;
      p.ring = uint16_t(r);
      p.reflectivity = uint16_t(rng() % 50);
    }
  }
  return points;
}

// Firing-order scan (unorganized, height 1): every laser of one firing, then the next firing.
std::vector<OusterPoint> firingOrderScan(size_t firings, size_t lasers, std::mt19937& rng) {
  std::uniform_real_distribution<float> noise(-0.005f, 0.005f);
  std::vector<OusterPoint> points(firings * lasers);
  for (size_t f = 0; f < firings; ++f) {
    for (size_t l = 0; l < lasers; ++l) {
      auto& p = points[f * lasers + l];
      const float az = 6.2831853f * float(f) / float(firings);
      const float el = -0.5f + float(l) / float(lasers);
      const float range = 5.0f + 20.0f * float(l) / float(lasers) + std::sin(az * 5.0f) + noise(rng);
      p.x = range * std::cos(el) * std::cos(az);
      p.y = range * std::cos(el) * std::sin(az);
      p.z = range * std::sin(el);
      p.intensity = float(rng() % 256);
      p.t = uint32_t(f * 55);
      p.ring = uint16_t(l);
      p.reflectivity = 0;
    }
  }
  return points;
}

// Organized scan of a real spinning lidar: beams that leave the axis at an offset, with an azimuth and an
// elevation of their own, coordinates computed from a range in whole millimetres, and a scene without any
// structure: residuals of 3 bytes, so that the model wins without stage 2 too. `invalid` coordinates (0 or NaN)
// where there is no return, and in whole columns.
std::vector<OusterPoint> spinningScan(uint32_t width, uint32_t height, float invalid, std::mt19937& rng) {
  std::vector<OusterPoint> points(size_t(width) * height);
  std::vector<double> beam_azimuth(height), distance(height);
  for (uint32_t r = 0; r < height; ++r) {
    beam_azimuth[r] = 0.05 * (double(r % 4) - 1.5);
    distance[r] = 4000.0 + double(rng() % 30000);
  }
  for (uint32_t r = 0; r < height; ++r) {
    const double el = 0.4 - 0.8 * double(r) / double(height);
    for (uint32_t c = 0; c < width; ++c) {
      auto& p = points[size_t(r) * width + c];
      p.intensity = float(rng() % 300);
      p.t = c * 48828u;
      p.ring = uint16_t(r);
      p.reflectivity = uint16_t(rng() % 50);
      if (rng() % 17 == 0 || c % 101 == 50) {
        p.x = p.y = p.z = invalid;
        continue;
      }
      distance[r] = std::clamp(distance[r] + double(int(rng() % 40001) - 20000), 2000.0, 60000.0);
      const double range = std::round(distance[r]) * 0.001;
      const double az = 0.3 - 6.283185307179586 * double(c) / double(width);
      const double beam = az + beam_azimuth[r];
      p.x = float(range * std::cos(el) * std::cos(beam) + 0.0277 * std::cos(az));
      p.y = float(range * std::cos(el) * std::sin(beam) + 0.0277 * std::sin(az));
      p.z = float(range * std::sin(el) + 0.038);
    }
  }
  return points;
}

// The points of spinningScan in the order in which the sensor fires, column by column with the rings in this order, for
// a cloud with one row. Without about one point in `drop`, 0 for none.
std::vector<OusterPoint> firedScan(
    uint32_t width, const std::vector<uint32_t>& rings, uint32_t drop, std::mt19937& rng) {
  const auto scan = spinningScan(width, uint32_t(rings.size()), 0.0f, rng);
  std::vector<OusterPoint> points;
  for (uint32_t c = 0; c < width; ++c) {
    for (const uint32_t ring : rings) {
      if (drop == 0 || rng() % drop != 0) {
        points.push_back(scan[size_t(ring) * width + c]);
      }
    }
  }
  return points;
}

std::vector<uint32_t> ringsUp(uint32_t count) {
  std::vector<uint32_t> rings(count);
  for (uint32_t r = 0; r < count; ++r) {
    rings[r] = r;
  }
  return rings;
}

std::vector<uint32_t> interleavedRings() {  // no column goes up all the way
  std::vector<uint32_t> rings;
  for (uint32_t k = 0; k < 32; ++k) {
    rings.push_back((k * 13 + 5) % 32);
  }
  return rings;
}

// 0, count / 2, 1, count / 2 + 1, ...: two blocks of lasers that fire in turn.
std::vector<uint32_t> ringsOfTwoBlocks(uint32_t count) {
  std::vector<uint32_t> rings;
  for (uint32_t k = 0; k < count; ++k) {
    rings.push_back(k / 2 + k % 2 * (count / 2));
  }
  return rings;
}

// Two sensors with 32 rings each in one cloud, whose points are stored in the order of times that are a little off, as
// in Argoverse 2: points of a firing, and of neighbouring ones, are swapped.
std::vector<OusterPoint> twoSensorsScan(uint32_t width, uint32_t drop, std::mt19937& rng) {
  const auto rings = interleavedRings();
  auto points = firedScan(width, rings, 0, rng), other = firedScan(width, rings, 0, rng);
  std::vector<std::pair<uint32_t, OusterPoint>> timed;
  for (size_t i = 0; i < points.size(); ++i) {
    other[i].ring = uint16_t(other[i].ring + 32);
    timed.emplace_back(uint32_t(i * 100 + rng() % 500), points[i]);
    timed.emplace_back(uint32_t(i * 100 + 1250 + rng() % 500), other[i]);
  }
  std::erase_if(timed, [&](const auto&) { return drop != 0 && rng() % drop == 0; });
  std::stable_sort(timed.begin(), timed.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  points.clear();
  for (const auto& [time, point] : timed) {
    points.push_back(point);
  }
  return points;
}

// The points of a scan in firing order, `rings` per column, or row by row when `rings` is 0, seen from a sensor that
// moves along the columns: by `speed` times 0.4 m and a rotation of up to 2 mrad, within the turn.
std::vector<OusterPoint> movedScan(std::vector<OusterPoint> points, size_t width, size_t rings, double speed) {
  for (size_t i = 0; i < points.size(); ++i) {
    auto& p = points[i];
    if (p.x == 0.0f || std::isnan(p.x)) {
      continue;
    }
    const double t = 2.0 * double(rings != 0 ? i / rings : i % width) / double(width) - 1.0;
    const double a = speed * (0.0004 - 0.0006 * t), b = speed * (0.001 * t), x = p.x, y = p.y, z = p.z;
    p.x = float(x + b * z + speed * (0.1 - 0.2 * t));
    p.y = float(y - a * z + speed * (0.2 * t - 0.05));
    p.z = float(z + a * y - b * x + speed * 0.01 * t);
  }
  return points;
}

// The points of a scan as seen from a frame in which the sensor turns about x (axis 1) or y (axis 2), away from the
// origin.
std::vector<OusterPoint> mountedScan(std::vector<OusterPoint> points, size_t axis) {
  for (auto& p : points) {
    if (p.x == 0.0f || std::isnan(p.x)) {
      continue;
    }
    const float still[3] = {p.x + 0.31f, p.y - 1.7f, p.z + 0.45f};
    float* const to[3] = {&p.x, &p.y, &p.z};
    for (size_t k = 0; k < 3; ++k) {
      *to[(k + axis) % 3] = still[k];
    }
  }
  return points;
}

// Where things are in the first chunk of a cloud of n points without stage 2, from its size on.
struct SpinSection {
  bool spin = false, planes = false;
  size_t rings = 0;       // 0 without them
  size_t parameters = 0;  // of the model,
  size_t kind = 0;        // the kind of its azimuths,
  size_t frame = 0;       // and its axis, centre and motion: the end of the parameters without them
  size_t places = 0;      // of the rings, after how far they may go back; 0 without them
  uint8_t geometry_planes = 0;
};
SpinSection findSpinSection(const uint8_t* data, size_t size, size_t n) {
  SpinSection found;
  ConstBufferView chunk(data, size);
  const auto at = [&] { return size - chunk.size(); };
  const auto skip_varints = [&](size_t count) {
    for (int64_t value = 0; count > 0; --count) {
      chunk.trim_front(decodeVarint(chunk.data(), chunk.size(), value));
    }
  };
  n = std::min<size_t>(n, 32768);
  chunk.trim_front(sizeof(uint32_t));
  found.spin = chunk.data()[0] == 2;
  chunk.trim_front(2);
  detail::readUVarint(chunk);  // the lag
  const bool mask = chunk.data()[0] != 0;
  chunk.trim_front(1 + (mask ? (n + 7) / 8 : 0));
  if (!found.spin) {
    found.geometry_planes = chunk.data()[0];
    return found;
  }
  const bool linked = chunk.data()[0] != 0;
  chunk.trim_front(1);
  if (linked) {
    detail::readUVarint(chunk);  // the divisor
  }
  const uint8_t flags = chunk.data()[0];
  chunk.trim_front(1);
  found.planes = (flags & 2) != 0;
  if ((flags & 4) != 0) {
    found.rings = at();
    chunk.trim_front(2);         // the field, the predictor
    detail::readUVarint(chunk);  // the first column
    skip_varints(n);
  }
  found.parameters = at();
  const uint64_t width = detail::readUVarint(chunk), height = detail::readUVarint(chunk);
  found.kind = at() + 4;
  const uint8_t kind = data[found.kind] & 3;
  chunk.trim_front(5);
  skip_varints(kind == 0 ? 2 * width : 2);
  if (kind == 2) {
    chunk.trim_front(1);
    skip_varints(width);
  }
  skip_varints(6 * height);
  found.frame = at();
  if ((data[found.kind] & 4) != 0) {
    chunk.trim_front(1);
    skip_varints((data[found.kind] & 8) != 0 ? 10 : 3);
  }
  found.places = (data[found.kind] & 16) != 0 ? at() : 0;
  return found;
}

EncodingInfo makeInfo(
    const std::vector<PointField>& fields, uint32_t width, uint32_t height, uint32_t step, uint8_t version,
    CompressionOption compression) {
  EncodingInfo info;
  info.fields = fields;
  info.width = width;
  info.height = height;
  info.point_step = step;
  info.version = version;
  info.compression_opt = compression;
  return info;
}

std::vector<uint8_t> encode(const EncodingInfo& info, const void* data, size_t size, int lidar_model = 0) {
  std::vector<uint8_t> out;
  PointcloudEncoder encoder(info);
  encoder.setLidarModel(lidar_model);
  encoder.encode(ConstBufferView(static_cast<const uint8_t*>(data), size), out);
  return out;
}

std::vector<uint8_t> decode(const std::vector<uint8_t>& encoded, EncodingInfo* header_out = nullptr) {
  ConstBufferView view(encoded.data(), encoded.size());
  EncodingInfo header = DecodeHeader(view);
  if (header_out) {
    *header_out = header;
  }
  std::vector<uint8_t> out;
  PointcloudDecoder().decode(header, view, out);
  return out;
}

// What follows the header.
std::vector<uint8_t> payload(const std::vector<uint8_t>& encoded) {
  ConstBufferView view(encoded.data(), encoded.size());
  DecodeHeader(view);
  return {view.data(), view.data() + view.size()};
}

// spinningScan of a smooth scene with some small objects. The ranges are in t.
std::vector<OusterPoint> smoothScanWithRange(uint32_t width, uint32_t height, std::mt19937& rng) {
  auto points = spinningScan(width, height, 0.0f, rng);
  for (size_t i = 0; i < points.size(); ++i) {
    auto& p = points[i];
    const double old = std::hypot(double(p.x), double(p.y), double(p.z));
    p.t = 0;
    if (old > 0.0) {
      const double range = 9.0 + 4.0 * std::sin(double(i % width) * 0.01) + 0.05 * double(i / width) +
                           0.001 * double(rng() % 12) + (rng() % 40 == 0 ? 5.0 : 0.0);
      const float scale = float(std::round(range * 1000.0) * 0.001 / old);
      p.x *= scale, p.y *= scale, p.z *= scale;
      p.t = uint32_t(std::lround(range * 1000.0));
    }
  }
  return points;
}

// The payload with every chunk after stage 2 undone, as it is without compression.
std::vector<uint8_t> withoutStage2(const std::vector<uint8_t>& encoded) {
  ConstBufferView view(encoded.data(), encoded.size());
  const EncodingInfo header = DecodeHeader(view);
  std::vector<uint8_t> out, buffer;
  while (!view.empty()) {
    uint32_t size = 0;
    Cloudini::decode(view, size);
    const ConstBufferView chunk = detail::DecompressChunk(
        header.compression_opt, ConstBufferView(view.data(), size), buffer, detail::kPointsPerChunk * 100);
    view.trim_front(size);
    const auto stage1_size = uint32_t(chunk.size());
    const auto* size_bytes = reinterpret_cast<const uint8_t*>(&stage1_size);
    out.insert(out.end(), size_bytes, size_bytes + sizeof(stage1_size));
    out.insert(out.end(), chunk.data(), chunk.data() + chunk.size());
  }
  return out;
}

// Switches g_block_decoders or g_block_encoders on or off in a scope; they are on elsewhere.
class BlockSwitch {
 public:
  BlockSwitch(bool& blocks, bool on) : blocks_(blocks) {
    blocks_ = on;
  }
  ~BlockSwitch() {
    blocks_ = true;
  }
  BlockSwitch(const BlockSwitch&) = delete;
  BlockSwitch& operator=(const BlockSwitch&) = delete;

 private:
  bool& blocks_;
};

// `decode_cloud` throws with the block decoders and with the per-value ones.
template <typename F>
void expectBothThrow(F&& decode_cloud, const std::string& what) {
  for (const bool blocks : {true, false}) {
    const BlockSwitch use(detail::g_block_decoders, blocks);
    EXPECT_THROW(decode_cloud(), std::runtime_error) << what << " blocks " << blocks;
  }
}

// The bytes of `encode_cloud` with the block coder of the spin model, which must be those of the scalar one.
template <typename F>
std::vector<uint8_t> encodeBothWays(F&& encode_cloud) {
  const std::vector<uint8_t> scalar = [&] {
    const BlockSwitch use(detail::g_block_encoders, false);
    return encode_cloud();
  }();
  std::vector<uint8_t> blocks = encode_cloud();
  EXPECT_EQ(blocks, scalar);
  return blocks;
}

// The cloud from the block decoders, which must be the one of the per-value decoders.
std::vector<uint8_t> decodeBothWays(const std::vector<uint8_t>& encoded) {
  const std::vector<uint8_t> per_value = [&] {
    const BlockSwitch use(detail::g_block_decoders, false);
    return decode(encoded);
  }();
  std::vector<uint8_t> blocks = decode(encoded);
  EXPECT_EQ(blocks, per_value);
  return blocks;
}

// x, y, z within half a resolution (NaN and exact zeros preserved); every other field identical to V5.
void expectGeometryAndFields(
    const std::vector<OusterPoint>& input, const std::vector<uint8_t>& v6, const std::vector<uint8_t>& v5,
    float resolution) {
  ASSERT_EQ(v6.size(), input.size() * sizeof(OusterPoint));
  ASSERT_EQ(v5.size(), v6.size());
  for (size_t i = 0; i < input.size(); ++i) {
    OusterPoint a, b;
    std::memcpy(&a, v6.data() + i * sizeof(OusterPoint), sizeof(OusterPoint));
    std::memcpy(&b, v5.data() + i * sizeof(OusterPoint), sizeof(OusterPoint));
    const float in[3] = {input[i].x, input[i].y, input[i].z};
    const float out[3] = {a.x, a.y, a.z};
    for (int k = 0; k < 3; ++k) {
      if (std::isnan(in[k])) {
        ASSERT_TRUE(std::isnan(out[k])) << "point " << i << " axis " << k;
      } else if (std::isinf(in[k])) {
        ASSERT_EQ(out[k], in[k]) << "point " << i;
      } else {
        ASSERT_NEAR(out[k], in[k], 0.5f * resolution * 1.001f + 1e-6f * std::fabs(in[k])) << "point " << i;
      }
    }
    ASSERT_EQ(a.intensity, b.intensity) << i;
    ASSERT_EQ(a.t, b.t) << i;
    ASSERT_EQ(a.ring, b.ring) << i;
    ASSERT_EQ(a.reflectivity, b.reflectivity) << i;
  }
}

// The value a V6 decoder returns for v: the quantized step (in float precision below 2^22 steps, in double
// precision beyond) times the resolution, see docs/v6_format.html. Not for values stored raw.
float v6Decoded(float v, float resolution) {
  if (std::isnan(v)) {
    return v;
  }
  const float scaled = std::nearbyint(v * (1.0f / resolution));
  const double q =
      std::fabs(scaled) < 4194304.0f ? double(scaled) : std::nearbyint(double(v) * (1.0 / double(resolution)));
  return float(q * double(resolution));
}

}  // namespace

TEST(V6, OrganizedScanRoundTripAndSmaller) {
  std::mt19937 rng(1);
  const uint32_t width = 1024, height = 64;
  const auto points = organizedScan(width, height, rng);
  for (auto compression : {CompressionOption::NONE, CompressionOption::LZ4, CompressionOption::ZSTD}) {
    const auto fields = ousterFields(0.001f);
    const auto v5_info = makeInfo(fields, width, height, sizeof(OusterPoint), 5, compression);
    const auto v6_info = makeInfo(fields, width, height, sizeof(OusterPoint), 6, compression);
    const auto v5 = encode(v5_info, points.data(), points.size() * sizeof(OusterPoint));
    const auto v6 = encode(v6_info, points.data(), points.size() * sizeof(OusterPoint));
    EncodingInfo header;
    const auto decoded = decode(v6, &header);
    EXPECT_EQ(header.version, 6);
    expectGeometryAndFields(points, decoded, decode(v5), 0.001f);
    if (compression == CompressionOption::ZSTD) {
      EXPECT_LT(v6.size(), v5.size()) << "V6 " << v6.size() << " vs V5 " << v5.size();
    }
  }
}

// The spin model changes how the quantized values are predicted, not the values: same decoded bytes as the
// standard predictors, smaller for a spinning lidar.
TEST(V6, SpinModelDecodesToTheSameCloud) {
  std::mt19937 rng(23);
  const auto fields = ousterFields(0.001f);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  struct Size {
    uint32_t width, height;
  };
  for (const Size size : {Size{1024, 64}, Size{1003, 41}, Size{2100, 32}, Size{40001, 2}, Size{303, 21}, Size{17, 5}}) {
    for (const float invalid : {0.0f, nan}) {
      const auto points = spinningScan(size.width, size.height, invalid, rng);
      const size_t bytes = points.size() * sizeof(OusterPoint);
      for (auto compression : {CompressionOption::NONE, CompressionOption::LZ4, CompressionOption::ZSTD}) {
        SCOPED_TRACE(
            std::to_string(size.width) + "x" + std::to_string(size.height) + " invalid " + std::to_string(invalid) +
            " compression " + std::to_string(int(compression)));
        const auto info = makeInfo(fields, size.width, size.height, sizeof(OusterPoint), 6, compression);
        const auto standard = encode(info, points.data(), bytes);
        const auto expected = decode(standard);
        const auto spin = encodeBothWays([&] { return encode(info, points.data(), bytes, 2); });
        ASSERT_EQ(decodeBothWays(spin), expected);
        if (compression == CompressionOption::ZSTD && size.height > 8) {
          EXPECT_LT(double(spin.size()), 0.9 * double(standard.size())) << spin.size() << " vs " << standard.size();
        }
      }
    }
  }
}

// The fit finds the step in which a sensor measures ranges, and the distances then count the steps. Without steps there
// is no such model.
TEST(V6, SpinModelInRangeSteps) {
  std::mt19937 rng(61);
  const uint32_t width = 1024, height = 32;
  for (const double step : {1.0, 2.5, 8.0, 0.0}) {
    SCOPED_TRACE(step);
    std::vector<float> xyz;
    double range = 0.0;
    for (uint32_t i = 0; i < width * height; ++i) {
      range = i % width == 0 ? 5000.0 + double(rng() % 20000) : range + double(rng() % 201) - 100.0;
      if (rng() % 50 == 0) {
        range = 3000.0 + double(rng() % 30000);  // another object
      }
      const double measured = 0.001 * (step > 0.0 ? step * std::round(range / step) : range + 1e-3 * (rng() % 1000));
      const double az = 6.283185307179586 * double(i % width) / width, el = 0.4 - 0.8 * double(i / width) / height;
      xyz.push_back(float(measured * std::cos(el) * std::cos(az + 0.05) + 0.0277 * std::cos(az)));
      xyz.push_back(float(measured * std::cos(el) * std::sin(az + 0.05) + 0.0277 * std::sin(az)));
      xyz.push_back(float(measured * std::sin(el) + 0.038));
    }
    const detail::V6SpinInput input{
        reinterpret_cast<const uint8_t*>(xyz.data()), 12, {0, 4, 8}, {1000.0, 1000.0, 1000.0}, width, height, {}};
    detail::V6SpinModel model, in_steps;
    ASSERT_TRUE(detail::FitV6SpinModel(input, model, &in_steps));
    EXPECT_FALSE(model.in_steps);
    ASSERT_EQ(in_steps.in_steps, step > 0.0);
    for (const auto& row : in_steps.rows) {
      const auto& d = row.direction;
      const double length = std::hypot(double(d[0]), double(d[1]), double(d[2])) * std::ldexp(0x1p-30, in_steps.scale);
      EXPECT_NEAR(length, step, 1e-3 * step);
    }
  }
}

// A sensor that is tilted by more than a model can say: the points are much nearer to that frame, but there is no model
// in it. Those in the frame of the cloud stay, also the one in range steps.
TEST(V6, SpinModelOfATiltThatIsTooLarge) {
  std::mt19937 rng(97);
  const uint32_t width = 1024, height = 32;
  const double step = 8.0, tilt = 0.04;  // the limit is 1/32
  std::vector<float> xyz;
  for (uint32_t i = 0; i < width * height; ++i) {
    const double range = 0.001 * step * std::round((2000.0 + double(rng() % 1500)) / step);
    const double az = 6.283185307179586 * double(i % width) / width, el = 0.4 - 0.8 * double(i / width) / height;
    const double x = range * std::cos(el) * std::cos(az), y = range * std::cos(el) * std::sin(az);
    const double z = range * std::sin(el);
    xyz.push_back(float(x));
    xyz.push_back(float(y * std::cos(tilt) - z * std::sin(tilt)));
    xyz.push_back(float(y * std::sin(tilt) + z * std::cos(tilt)));
  }
  const detail::V6SpinInput input{
      reinterpret_cast<const uint8_t*>(xyz.data()), 12, {0, 4, 8}, {1000.0, 1000.0, 1000.0}, width, height, {}};
  detail::V6SpinModel expected, expected_in_steps, model, in_steps, other_frame, other_in_steps;
  ASSERT_TRUE(detail::FitV6SpinModel(input, expected, &expected_in_steps));
  ASSERT_TRUE(expected_in_steps.in_steps);
  ASSERT_TRUE(detail::FitV6SpinModel(input, model, &in_steps, &other_frame, &other_in_steps));
  EXPECT_TRUE(other_frame.empty());
  EXPECT_TRUE(other_in_steps.empty());
  for (const auto& [a, b] : {std::pair{&model, &expected}, {&in_steps, &expected_in_steps}}) {
    EXPECT_EQ(a->cos, b->cos);
    EXPECT_EQ(a->sin, b->sin);
    EXPECT_EQ(a->in_steps, b->in_steps);
    ASSERT_EQ(a->rows.size(), b->rows.size());
    for (size_t r = 0; r < a->rows.size(); ++r) {
      EXPECT_EQ(a->rows[r].origin, b->rows[r].origin) << r;
      EXPECT_EQ(a->rows[r].direction, b->rows[r].direction) << r;
    }
  }
}

// With a range field the model takes its distances from it, and the field has no section of its own. It must
// decode exactly: where it is not a distance, in one chunk or everywhere, the chunk codes it as usual. Other
// integer fields choose their modes as without the model.
template <typename Range>
void checkSpinModelLinkedToRange(FieldType type) {
#pragma pack(push, 1)
  struct Point {
    float x, y, z;
    uint16_t ring;
    Range range;
    uint32_t t;
  };
#pragma pack(pop)
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f}, {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
      {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f}, {"ring", offsetof(Point, ring), FieldType::UINT16, {}},
      {"range", offsetof(Point, range), type, {}},           {"t", offsetof(Point, t), FieldType::UINT32, {}}};
  std::mt19937 rng(27);
  const uint32_t width = 1024, height = 80;  // three chunks
  const auto scan = spinningScan(width, height, 0.0f, rng);
  std::vector<Point> points(scan.size());
  for (size_t i = 0; i < scan.size(); ++i) {
    const auto& p = scan[i];
    // the range that spinningScan rounded to millimetres, without the offset of the beams
    const double az = 0.3 - 6.283185307179586 * double(i % width) / double(width);
    const bool valid = p.x != 0.0f || p.y != 0.0f || p.z != 0.0f;
    const double range =
        std::hypot(double(p.x) - 0.0277 * std::cos(az), double(p.y) - 0.0277 * std::sin(az), double(p.z) - 0.038);
    points[i] = {p.x, p.y, p.z, p.ring, valid ? Range(std::lround(range * 1000.0)) : Range(0), p.t};
  }
  const auto info = makeInfo(fields, width, height, sizeof(Point), 6, CompressionOption::ZSTD);
  PointcloudEncoder kept(info);  // the model of the first cloud, for the ones below
  kept.setLidarModel(2);
  const auto encode_kept = [&](const std::vector<Point>& cloud) {
    std::vector<uint8_t> out;
    kept.encode(ConstBufferView(reinterpret_cast<const uint8_t*>(cloud.data()), cloud.size() * sizeof(Point)), out);
    return out;
  };
  const auto encode_level = [&](const std::vector<Point>& cloud, int level) {
    return encode(info, cloud.data(), cloud.size() * sizeof(Point), level);
  };
  // without stage 2, which finds the ranges again in distances that count the same steps
  const auto plain = makeInfo(fields, width, height, sizeof(Point), 6, CompressionOption::NONE);
  const size_t linked = encode(plain, points.data(), points.size() * sizeof(Point), 2).size();
  const size_t not_linked = encode(plain, points.data(), points.size() * sizeof(Point), 1).size();
  EXPECT_LT(double(linked), 0.9 * double(not_linked)) << linked << " vs " << not_linked;

  // Not linked, stage 2 has to find the ranges again: the distances must count the same steps, coded in the same way.
  // Fields of 64 bits have no column section.
  if (sizeof(Range) == 4) {
    EXPECT_LT(double(encode_level(points, 1).size()), 1.1 * double(encode_level(points, 2).size()));
  }

  size_t invalid = 0;
  while (points[invalid].range != 0) {
    ++invalid;
  }
  auto nonzero_invalid = points;  // the first chunk cannot link: its fields choose their modes without the others
  nonzero_invalid[invalid].range = 7;
  auto last_chunk = points;
  for (size_t i = points.size() - 100; i < points.size(); ++i) {
    last_chunk[i].range = std::numeric_limits<Range>::max();
  }
  auto random = points;
  for (auto& p : random) {
    p.range = Range(rng());
  }
  for (const auto* cloud : {&points, &nonzero_invalid, &last_chunk, &random, &points}) {
    const auto expected = decode(encode_level(*cloud, 0));
    for (size_t i = 0; i < cloud->size(); ++i) {
      Point p;
      std::memcpy(&p, expected.data() + i * sizeof(Point), sizeof(Point));
      ASSERT_EQ(Range(p.range), Range((*cloud)[i].range)) << i;
    }
    ASSERT_EQ(decodeBothWays(encodeBothWays([&] { return encode_level(*cloud, 1); })), expected);
    ASSERT_EQ(decodeBothWays(encodeBothWays([&] { return encode_level(*cloud, 2); })), expected);
    ASSERT_EQ(decode(encode_kept(*cloud)), expected);
  }
}

TEST(V6, SpinModelLinkedToRange) {
  checkSpinModelLinkedToRange<uint32_t>(FieldType::UINT32);
  checkSpinModelLinkedToRange<uint16_t>(FieldType::UINT16);
  checkSpinModelLinkedToRange<int32_t>(FieldType::INT32);
  checkSpinModelLinkedToRange<int64_t>(FieldType::INT64);
  checkSpinModelLinkedToRange<uint64_t>(FieldType::UINT64);
}

// The unit of the range and the quantization steps of x, y, z are independent: a range in whole units of
// `unit` meters is linked with any of them.
TEST(V6, SpinModelLinkedToRangeInAnyUnit) {
  struct Point {
    float x, y, z;
    uint32_t range;
  };
  struct Case {
    double unit;
    float xy, z;  // resolutions
    int scale;
  };
  std::mt19937 rng(36);
  const uint32_t width = 1024, height = 64;
  const auto scan = spinningScan(width, height, 0.0f, rng);
  for (const Case& c :
       {Case{0.001, 0.001f, 0.001f, 0}, Case{0.001, 0.0005f, 0.0005f, 1}, Case{0.001, 0.0001f, 0.0001f, 3},
        Case{0.004, 0.001f, 0.001f, 2}, Case{0.004, 0.0001f, 0.0001f, 5}, Case{0.001, 0.001f, 0.0001f, 2},
        Case{0.02, 0.0001f, 0.0001f, 8}, Case{0.001, 0.002f, 0.0005f, 0}, Case{0.001, 0.005f, 0.005f, 0},
        Case{0.1, 0.0002f, 0.0002f, -1}}) {
    SCOPED_TRACE("unit " + std::to_string(c.unit) + " resolutions " + std::to_string(c.xy) + " " + std::to_string(c.z));
    std::vector<Point> points(scan.size());
    for (size_t i = 0; i < scan.size(); ++i) {
      const auto& p = scan[i];
      if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f) {
        continue;
      }
      // the beam of the point, with the range in the units of the case
      const double az = 0.3 - 6.283185307179586 * double(i % width) / double(width);
      const double ox = 0.0277 * std::cos(az), oy = 0.0277 * std::sin(az), oz = 0.038;
      const double range = std::hypot(double(p.x) - ox, double(p.y) - oy, double(p.z) - oz);
      points[i].range = uint32_t(std::lround(range / c.unit));
      const double k = points[i].range * c.unit / range;
      points[i].x = float(ox + k * (double(p.x) - ox));
      points[i].y = float(oy + k * (double(p.y) - oy));
      points[i].z = float(oz + k * (double(p.z) - oz));
    }
    const std::vector<PointField> fields = {
        {"x", offsetof(Point, x), FieldType::FLOAT32, c.xy},
        {"y", offsetof(Point, y), FieldType::FLOAT32, c.xy},
        {"z", offsetof(Point, z), FieldType::FLOAT32, c.z},
        {"range", offsetof(Point, range), FieldType::UINT32, {}}};
    const size_t bytes = points.size() * sizeof(Point);
    const auto info = makeInfo(fields, width, height, sizeof(Point), 6, CompressionOption::ZSTD);
    const auto expected = decode(encode(info, points.data(), bytes));
    const auto not_linked = encode(info, points.data(), bytes, 1);
    EXPECT_EQ(decodeBothWays(not_linked), expected);
    const auto spin = encodeBothWays([&] { return encode(info, points.data(), bytes, 2); });
    EXPECT_EQ(decodeBothWays(spin), expected);
    const auto plain = makeInfo(fields, width, height, sizeof(Point), 6, CompressionOption::NONE);
    const auto raw = payload(encode(plain, points.data(), bytes, 2));
    if (c.scale >= 0) {  // without stage 2, which finds the ranges again in distances that count the same steps
      const size_t both = payload(encode(plain, points.data(), bytes, 1)).size();
      EXPECT_LT(double(raw.size()), 0.8 * double(both)) << raw.size() << " vs " << both;
    }
    const size_t section = sizeof(uint32_t) + 5 + 32768 / 8;  // after the mask of the first chunk
    if (c.scale >= 0) {
      ASSERT_EQ(raw[section], 4);  // the linked field
      // after the divisor, the flags, the width (2 bytes), the height and the fraction
      EXPECT_EQ(raw[section + 7], c.scale);
    } else {
      EXPECT_EQ(raw[section], 0);  // beyond the format: the distances come from the points
    }
  }
}

// A sensor whose range steps are several units: the stream has the ranges divided by the step. In a cloud with a
// range that is not a multiple, that chunk and the next ones have a smaller divisor, or none.
TEST(V6, SpinModelRangesWithACommonDivisor) {
  struct Point {
    float x, y, z;
    uint32_t range;
  };
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
      {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
      {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f},
      {"range", offsetof(Point, range), FieldType::UINT32, {}}};
  std::mt19937 rng(37);
  const uint32_t width = 1024, height = 64;  // two chunks
  const auto scan_with_step = [&](uint32_t step) {
    const auto scan = spinningScan(width, height, 0.0f, rng);
    std::vector<Point> points(scan.size());
    for (size_t i = 0; i < scan.size(); ++i) {
      const auto& p = scan[i];
      const double range = std::hypot(double(p.x), double(p.y), double(p.z));
      if (range > 0.0) {
        points[i].range = uint32_t(std::lround(range * 1000.0 / step)) * step;
        const double k = points[i].range * 0.001 / range;
        points[i].x = float(k * double(p.x)), points[i].y = float(k * double(p.y)),
        points[i].z = float(k * double(p.z));
      }
    }
    return points;
  };
  const size_t bytes = size_t(width) * height * sizeof(Point);
  const auto info = makeInfo(fields, width, height, sizeof(Point), 6, CompressionOption::NONE);
  const size_t section = sizeof(uint32_t) + 5 + 32768 / 8;  // after the mask of a chunk: the linked field, the divisor
  const auto divisors = [&](const std::vector<uint8_t>& encoded) {
    const auto raw = payload(encoded);
    uint32_t first_size = 0;
    std::memcpy(&first_size, raw.data(), sizeof(first_size));
    const size_t second = sizeof(uint32_t) + first_size + section;
    EXPECT_EQ(raw[section], 4);
    EXPECT_EQ(raw[second], 4);
    return std::array<int, 2>{raw[section + 1], raw[second + 1]};
  };
  using Divisors = std::array<int, 2>;

  std::array<size_t, 2> sizes{};
  for (const uint32_t step : {1u, 8u, 25u}) {
    SCOPED_TRACE("step " + std::to_string(step));
    PointcloudEncoder kept[2] = {PointcloudEncoder(info), PointcloudEncoder(info)};
    for (auto& encoder : kept) {
      encoder.setLidarModel(2);
    }
    const auto check = [&](const std::vector<Point>& points, const Divisors& expected) {
      auto* encoder = kept;
      const auto encoded = encodeBothWays([&] {
        std::vector<uint8_t> out;
        (encoder++)->encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), out);
        return out;
      });
      EXPECT_EQ(divisors(encoded), expected);
      EXPECT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
      return encoded.size();
    };
    const int g = int(step);
    const size_t size = check(scan_with_step(step), {g, g});
    check(scan_with_step(step), {g, g});
    if (step == 1) {
      sizes[0] = size;
      continue;
    }
    if (step == 8) {
      sizes[1] = size;
    }
    auto odd = scan_with_step(step);  // one range off the step, in the second chunk, that is still a distance
    size_t i = 40000;
    while (odd[i].range == 0) {
      ++i;
    }
    odd[i].range += 1;
    check(odd, {g, 1});
    check(scan_with_step(step), {1, 1});
    for (int k = 4; k < 16; ++k) {
      check(scan_with_step(step), {1, 1});
    }
    check(scan_with_step(step), {g, g});  // the probe at cloud 16 finds it again
  }
  EXPECT_LT(sizes[1], sizes[0]);

  // divisors that no encoder writes: 0, one beyond the limit of the distances, and one that takes them beyond it
  const auto points = scan_with_step(8);
  const auto encoded = encode(info, points.data(), bytes, 2);
  const size_t at = encoded.size() - payload(encoded).size() + section + 1;
  ASSERT_EQ(encoded[at], 8);
  const auto throws = [](const std::vector<uint8_t>& message) { expectBothThrow([&] { decode(message); }, "divisor"); };
  for (const std::vector<uint8_t>& divisor : std::vector<std::vector<uint8_t>>{
           {0}, {127}, {0x80, 0x80, 0x80, 0x02}, {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01}}) {
    auto message = encoded;
    message.erase(message.begin() + std::ptrdiff_t(at));
    message.insert(message.begin() + std::ptrdiff_t(at), divisor.begin(), divisor.end());
    uint32_t chunk_size = 0;
    uint8_t* const size_at = message.data() + (encoded.size() - payload(encoded).size());
    std::memcpy(&chunk_size, size_at, sizeof(chunk_size));
    chunk_size += uint32_t(divisor.size()) - 1;
    std::memcpy(size_at, &chunk_size, sizeof(chunk_size));
    throws(message);
  }
}

// x, y, z apart from each other, a range of 16 bits with a sign in steps of 2 cm, and returns up to 240 m, for which
// the model keeps fewer fractional bits. Then a reader that does not want some of the fields.
TEST(V6, SpinModelFarPointsInAnotherLayout) {
  struct Point {
    float z;
    int16_t range;
    uint16_t ring;
    float x;
    uint32_t pad;
    float y;
  };
  std::mt19937 rng(38);
  const uint32_t width = 1024, height = 48;  // two chunks
  const auto scan = spinningScan(width, height, 0.0f, rng);
  std::vector<Point> points(scan.size());
  for (size_t i = 0; i < scan.size(); ++i) {
    const auto& p = scan[i];
    const double range = std::hypot(double(p.x), double(p.y), double(p.z));
    points[i].ring = p.ring;
    if (range > 0.0) {
      points[i].range = int16_t(std::lround(4.0 * range / 0.02));
      const double k = points[i].range * 0.02 / range;
      points[i].x = float(k * double(p.x)), points[i].y = float(k * double(p.y)), points[i].z = float(k * double(p.z));
    }
  }
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
      {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
      {"z", offsetof(Point, z), FieldType::FLOAT32, 0.002f},
      {"range", offsetof(Point, range), FieldType::INT16, {}},
      {"ring", offsetof(Point, ring), FieldType::UINT16, {}}};
  const auto info = makeInfo(fields, width, height, sizeof(Point), 6, CompressionOption::NONE);
  const size_t bytes = points.size() * sizeof(Point);
  const auto standard = encode(info, points.data(), bytes);
  for (const int level : {1, 2}) {
    SCOPED_TRACE("level " + std::to_string(level));
    const auto spin = encodeBothWays([&] { return encode(info, points.data(), bytes, level); });
    EXPECT_LT(double(spin.size()), 0.9 * double(standard.size()));
    EXPECT_EQ(decodeBothWays(spin), decode(standard));
    const size_t section = sizeof(uint32_t) + 5 + 32768 / 8;  // the linked field, [the divisor], the flags, the size
    const auto raw = payload(spin);
    ASSERT_EQ(raw[section], level == 2 ? 4 : 0);
    const int fraction = raw[section + (level == 2 ? 6 : 5)];
    EXPECT_GE(fraction, detail::kSpinMinFraction);
    EXPECT_LT(fraction, detail::kSpinMaxFraction);

    // without the range, without y, without both
    ConstBufferView view(spin.data(), spin.size());
    const EncodingInfo header = DecodeHeader(view);
    const auto all = decode(standard);
    for (const std::vector<size_t>& skipped : std::vector<std::vector<size_t>>{{3}, {1}, {0, 1, 2}, {1, 3}}) {
      auto partial = header;
      std::vector<uint8_t> expected(bytes, 0xAB);
      for (const size_t index : skipped) {
        partial.fields[index].offset = kDecodeButSkipStore;
      }
      for (const auto& field : partial.fields) {
        for (size_t i = 0; i < points.size() && field.offset != kDecodeButSkipStore; ++i) {
          const size_t at = i * sizeof(Point) + field.offset;
          std::memcpy(&expected[at], &all[at], size_t(SizeOf(field.type)));
        }
      }
      for (const bool blocks : {true, false}) {
        const BlockSwitch use(detail::g_block_decoders, blocks);
        std::vector<uint8_t> out(bytes, 0xAB);
        PointcloudDecoder().decode(partial, view, BufferView(out.data(), out.size()));
        EXPECT_EQ(out, expected) << "blocks " << blocks << " without field " << skipped[0];
      }
    }
  }
}

// Payloads made by hand with a model at the limits of the format, for every fraction and scale: the decoders in
// blocks and per value return the points of v6SpinPredict.
TEST(V6, SpinModelAtItsLimitsThroughTheDecoder) {
  using namespace detail;
  struct Point {
    float x, y, z;
    int64_t range;
  };
  const float resolution = 0.001f;
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, resolution},
      {"y", offsetof(Point, y), FieldType::FLOAT32, resolution},
      {"z", offsetof(Point, z), FieldType::FLOAT32, resolution},
      {"range", offsetof(Point, range), FieldType::INT64, {}}};
  constexpr size_t kWidth = 67, kHeight = 5, kCount = kWidth * kHeight;
  std::mt19937_64 rng(39);
  const auto draw = [&rng](int64_t limit) {  // an end more often than not
    const int64_t values[4] = {limit, -limit, int64_t(rng() % (2 * uint64_t(limit) + 1)) - limit, limit - 1};
    return values[rng() % 4];
  };
  for (int fraction = kSpinMinFraction; fraction <= kSpinMaxFraction; ++fraction) {
    for (int scale = 0; scale <= kSpinMaxScale; ++scale) {
      for (const int64_t divisor : {int64_t{1}, int64_t{7}, v6SpinMaxDistance(fraction, scale) - 1}) {
        SCOPED_TRACE(
            "fraction " + std::to_string(fraction) + " scale " + std::to_string(scale) + " divisor " +
            std::to_string(divisor));
        V6SpinModel model;
        model.fraction = fraction;
        model.scale = scale;
        model.rows.resize(kHeight);
        std::vector<uint8_t> chunk = {2, 0, kWidth, 0, 4};  // spin, Previous, lag, no mask, 1 + the linked field
        const auto append = [&chunk](int64_t value) {
          uint8_t bytes[10];
          chunk.insert(chunk.end(), bytes, bytes + encodeVarint64(value, bytes));
        };
        appendUVarint(uint64_t(divisor), chunk);
        const int layout = scale % 3;  // of the azimuths, and zero bits of the parameters of the rows
        const int origin_shift = layout * 6, direction_shift = layout * 10;
        chunk.insert(
            chunk.end(), {1, kWidth, kHeight, uint8_t(fraction), uint8_t(scale), uint8_t(origin_shift),
                          uint8_t(direction_shift), uint8_t(layout)});  // 1: the parameters
        if (layout == 0) {
          for (auto* values : {&model.cos, &model.sin}) {
            int64_t previous = 0, step = 0;
            for (size_t c = 0; c < kWidth; ++c) {
              const int64_t value = draw(kSpinMaxCosSin);
              values->push_back(int32_t(value));
              append(value - previous - step);
              step = value - previous;
              previous = value;
            }
          }
        } else {
          V6SpinColumnTable table;
          table.kind = V6SpinColumns(layout);
          append(table.start = draw(int64_t{1} << 62));
          append(table.step = draw(int64_t{1} << 62));
          if (layout == 2) {
            table.shift = int(rng() % (kSpinMaxResidualShift + 1));
            chunk.push_back(uint8_t(table.shift));
            for (size_t c = 0; c < kWidth; ++c) {
              append(table.residuals.emplace_back(draw(int64_t{1} << 62)));
            }
          }
          model.cos.resize(kWidth);
          setV6SpinColumns(table, model);
        }
        const auto draw_rows = [&](std::array<int64_t, 3> V6SpinRow::*member, int64_t limit, int shift) {
          for (V6SpinRow& row : model.rows) {
            for (int64_t& value : row.*member) {
              const int64_t stored = draw(limit >> shift);
              append(stored);
              value = stored * (int64_t{1} << shift);
            }
          }
        };
        draw_rows(&V6SpinRow::origin, v6SpinMaxOrigin(fraction), origin_shift);
        draw_rows(&V6SpinRow::direction, kSpinMaxDirection, direction_shift);
        std::vector<Point> expected(kCount);
        std::vector<uint8_t> codes, distances;
        std::swap(chunk, distances);  // append() writes to `chunk`
        std::vector<uint8_t> escapes;
        // the largest escaped correction, and the largest one that the block decoder adds in float precision
        const int64_t escape_limit = scale % 2 == 0 ? (int64_t{1} << 28) - 1 : int64_t{1} << 20;
        int64_t previous = 0;
        std::vector<std::array<int64_t, 3>> corrections(kCount);
        for (size_t i = 0; i < kCount; ++i) {
          const int64_t value = draw((model.maxDistance() - 1) / divisor);
          append(value - previous);
          previous = value;
          auto& e = corrections[i];
          if (rng() % 8 == 0) {
            codes.push_back(27);
            for (int64_t& axis : e) {
              axis = draw(escape_limit);
              uint8_t bytes[10];
              escapes.insert(escapes.end(), bytes, bytes + encodeVarint64(axis, bytes));
            }
          } else {
            codes.push_back(uint8_t(rng() % 27));
            e = {codes.back() % 3 - 1, codes.back() / 3 % 3 - 1, codes.back() / 9 - 1};
          }
          const auto q = v6SpinPredict(model, i / kWidth, i % kWidth, value * divisor);
          expected[i].range = value * divisor;
          expected[i].x = float(double(q[0] + e[0]) * double(resolution));
          expected[i].y = float(double(q[1] + e[1]) * double(resolution));
          expected[i].z = float(double(q[2] + e[2]) * double(resolution));
        }
        std::swap(chunk, distances);
        appendUVarint(distances.size(), chunk);
        for (const auto* stream : {&distances, &codes, &escapes}) {
          chunk.insert(chunk.end(), stream->begin(), stream->end());
        }
        chunk.push_back(0);  // no column sections
        const uint32_t chunk_size = uint32_t(chunk.size());
        uint8_t size_bytes[4];
        std::memcpy(size_bytes, &chunk_size, sizeof(chunk_size));
        chunk.insert(chunk.begin(), size_bytes, size_bytes + 4);

        const auto info = makeInfo(fields, kWidth, kHeight, sizeof(Point), 7, CompressionOption::NONE);
        for (const bool blocks : {true, false}) {
          const BlockSwitch use(g_block_decoders, blocks);
          std::vector<Point> out(kCount);
          PointcloudDecoder().decode(
              info, ConstBufferView(chunk.data(), chunk.size()),
              BufferView(reinterpret_cast<uint8_t*>(out.data()), kCount * sizeof(Point)));
          for (size_t i = 0; i < kCount; ++i) {
            ASSERT_EQ(out[i].x, expected[i].x) << i << " blocks " << blocks;
            ASSERT_EQ(out[i].y, expected[i].y) << i << " blocks " << blocks;
            ASSERT_EQ(out[i].z, expected[i].z) << i << " blocks " << blocks;
            ASSERT_EQ(out[i].range, expected[i].range) << i << " blocks " << blocks;
          }
        }
      }
    }
  }
}

// The integer cos and sin against those of the library, over the turn and at the entries of the table.
TEST(V6, SpinCosSinTable) {
  std::mt19937 rng(40);
  uint64_t hash = 0;
  for (uint32_t k = 0; k < 100000; ++k) {
    const uint32_t angle = k < 4096 ? k << 20 : k < 8192 ? (k << 20) - 1 : uint32_t(rng());
    const auto value = detail::v6CosSin(angle);
    const double radians = double(angle) * 6.283185307179586 / 4294967296.0;
    ASSERT_NEAR(double(value.cos) * 0x1p-24, std::cos(radians), 4e-7) << angle;
    ASSERT_NEAR(double(value.sin) * 0x1p-24, std::sin(radians), 4e-7) << angle;
    ASSERT_LE(std::max(std::abs(value.cos), std::abs(value.sin)), 1 << 24);
    if (k < 8192) {
      hash = (hash * 31 + uint32_t(value.cos)) * 31 + uint32_t(value.sin);
    }
  }
  EXPECT_EQ(hash, 0xf8afedf41a2c5540ull) << std::hex << hash;  // the same on every platform: it is a part of the format
}

// The encoder stores the azimuths as a constant step when they have one, and with residuals when they are off (cos
// and sin: SpinModelAtItsLimitsThroughTheDecoder). The parameters it could not have written are rejected.
TEST(V6, SpinModelParameterTables) {
  std::mt19937 rng(41);
  const uint32_t width = 1024, height = 32;
  const size_t kind = sizeof(uint32_t) + 5 + width * height / 8 + 2 + 3 + 4;  // its offset in the payload
  for (const int expected : {1, 2}) {
    SCOPED_TRACE(expected);
    auto points = spinningScan(width, height, 0.0f, rng);
    std::vector<double> turn(width);
    for (double& angle : turn) {
      angle = expected == 1 ? 0.0 : double(int(rng() % 2001) - 1000) * 3e-7;
    }
    for (size_t i = 0; i < points.size(); ++i) {
      auto& p = points[i];
      const double x = p.x, y = p.y, c = std::cos(turn[i % width]), s = std::sin(turn[i % width]);
      p.x = float(x * c - y * s), p.y = float(x * s + y * c);
    }
    const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::NONE);
    const size_t bytes = points.size() * sizeof(OusterPoint);
    const auto encoded = encodeBothWays([&] { return encode(info, points.data(), bytes, 2); });
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
    const size_t header = encoded.size() - payload(encoded).size();
    ASSERT_EQ(encoded[header + sizeof(uint32_t)], 2);
    EXPECT_EQ(int(encoded[header + kind]), expected);
    for (const auto& [offset, value] : {std::pair{kind, 3}, {kind - 1, 21}, {kind - 2, 13}}) {
      auto malformed = encoded;
      malformed[header + offset] = uint8_t(value);
      EXPECT_THROW(decode(malformed), std::runtime_error) << offset;
    }
  }
}

// Streams of every size and mix of lengths as byte planes: the same planes and values from the block code and value by
// value, also at the very end of a buffer (under ASan), and truncated ones rejected.
TEST(V6, BytePlanes) {
  std::mt19937 rng(42);
  for (size_t count = 0; count < 700; count += count < 70 ? 1 : 61) {
    for (const int bits : {3, 7, 13, 15, 20, 26, 30}) {
      std::vector<int32_t> values(count);
      std::vector<uint8_t> stream;
      bool fits = true;
      for (int32_t& value : values) {
        const int shift = rng() % 8 == 0 ? bits : std::min(bits, 7);
        value = int32_t(rng() % (1u << shift)) - int32_t((1u << shift) / 2);
        uint8_t bytes[10];
        const size_t size = encodeVarint64(value, bytes);
        fits &= size <= 4;
        stream.insert(stream.end(), bytes, bytes + size);
      }
      detail::ScratchArray<uint8_t> spare;
      std::vector<uint8_t> planes(stream.size() + 8), scalar(stream.size() + 8);
      const size_t first = detail::splitVarintPlanes(stream.data(), stream.size(), planes.data(), spare);
      {
        const BlockSwitch use(detail::g_block_encoders, false);
        ASSERT_EQ(detail::splitVarintPlanes(stream.data(), stream.size(), scalar.data(), spare), first);
      }
      ASSERT_EQ(first, fits ? count : 0) << count << " " << bits;
      if (!fits || count == 0) {
        continue;
      }
      planes.resize(stream.size());
      scalar.resize(stream.size());
      ASSERT_EQ(planes, scalar);
      planes.shrink_to_fit();
      ConstBufferView view(planes.data(), planes.size());
      std::vector<uint8_t> joined;
      detail::joinVarintPlanes(view, count, joined);
      ASSERT_TRUE(view.empty());
      ASSERT_EQ(joined, stream);
      ConstBufferView truncated(planes.data(), planes.size() - 1);
      ASSERT_THROW(detail::joinVarintPlanes(truncated, count, joined), std::runtime_error);
#if defined(CLOUDINI_SSE41)
      std::vector<int32_t> out(count);
      const uint8_t* end = nullptr;
      ASSERT_TRUE(detail::readVarintPlanes({planes.data(), planes.size()}, count, out.data(), end));
      ASSERT_EQ(end, planes.data() + planes.size());
      ASSERT_EQ(out, values);
      planes[rng() % count] = 0;  // the NaN marker, or a shorter varint that leaves a byte too many
      ConstBufferView damaged(planes.data(), planes.size());
      try {
        EXPECT_TRUE(!detail::readVarintPlanes(damaged, count, out.data(), end) || end != planes.data() + planes.size());
      } catch (const std::runtime_error&) {}
#endif
    }
  }
}

// Column sections with every coding, built by hand with values an encoder would not choose them for, decoded in blocks
// and value by value.
TEST(V6, ColumnSectionsThroughTheDecoder) {
  struct Point {
    float x, y, z, f;
    int32_t i32;
    uint16_t u16;
    int16_t i16;
    bool operator==(const Point& other) const {
      return std::memcmp(this, &other, sizeof(Point)) == 0;
    }
  };
  const std::vector<PointField> fields = {{"x", 0, FieldType::FLOAT32, 0.001f}, {"y", 4, FieldType::FLOAT32, 0.001f},
                                          {"z", 8, FieldType::FLOAT32, 0.001f}, {"f", 12, FieldType::FLOAT32, 0.25f},
                                          {"i32", 16, FieldType::INT32, {}},    {"u16", 20, FieldType::UINT16, {}},
                                          {"i16", 22, FieldType::INT16, {}}};
  std::mt19937 rng(43);
  for (const size_t n : {1u, 5u, 63u, 64u, 700u, 2000u}) {
    for (const size_t lag : {1u, 3u, 17u, 128u}) {
      for (int coding = 0; coding < 16; ++coding) {
        SCOPED_TRACE(std::to_string(n) + " points, lag " + std::to_string(lag) + ", coding " + std::to_string(coding));
        const int predictor = coding & 3;
        const bool valid_only = coding & 4, planes = coding & 8;
        std::vector<Point> points(n);
        std::memset(points.data(), 0, n * sizeof(Point));
        std::vector<bool> valid(n);
        std::vector<uint8_t> chunk = {1, 0};  // predicted, from the previous point
        const auto append = [&chunk](int64_t value) {
          uint8_t bytes[10];
          chunk.insert(chunk.end(), bytes, bytes + encodeVarint64(value, bytes));
        };
        detail::appendUVarint(lag, chunk);
        chunk.push_back(2);  // the zero points are not coded
        const size_t bits = chunk.size();
        chunk.resize(bits + (n + 7) / 8);
        size_t m = 0;
        for (size_t i = 0; i < n; ++i) {
          valid[i] = rng() % 5 != 0;
          chunk[bits + i / 8] |= uint8_t(valid[i] << (i % 8));
          m += valid[i];
          points[i].x = points[i].y = points[i].z = valid[i] ? float(double(1) * double(0.001f)) : 0.0f;
        }
        chunk.push_back(0);
        chunk.push_back(uint8_t(m));
        chunk.back() |= m > 127 ? 0x80 : 0;
        if (m > 127) {
          chunk.push_back(uint8_t(m >> 7));
        }
        detail::appendUVarint(m, chunk);
        for (size_t axis = 0; axis < 3; ++axis) {
          for (size_t k = 0; k < m; ++k) {
            append(k == 0 ? 1 : 0);
          }
        }
        chunk.push_back(0x0F);  // the four fields, in another order
        for (const size_t field : {5u, 3u, 6u, 4u}) {
          std::vector<int32_t> h(n);
          std::vector<uint8_t> stream;
          for (size_t i = 0; i < n; ++i) {
            const int64_t left = i >= 1 ? h[i - 1] : 0;
            int64_t prediction = left;
            if (predictor == 1 && i >= lag) {
              prediction = h[i - lag];
            } else if (predictor == 2 && i > lag) {
              const int64_t up = h[i - lag], up_left = h[i - lag - 1];
              prediction = i % lag == 0 ? up : left + up - std::clamp(up_left, std::min(left, up), std::max(left, up));
            } else if (predictor == 2 && i == lag) {
              prediction = h[0];
            } else if (predictor == 3 && i >= 2) {
              prediction = 2 * left - h[i - 2];
            }
            if (valid_only && !valid[i]) {
              h[i] = int32_t(uint32_t(uint64_t(predictor == 3 ? left : prediction)));
              continue;
            }
            // with byte planes at most 4 bytes, without them any residual
            const int64_t residual = rng() % 16 == 0 ? int32_t(rng()) >> (planes ? 5 : 0) : int64_t(rng() % 90) - 45;
            uint8_t bytes[10];
            stream.insert(stream.end(), bytes, bytes + encodeVarint64(residual, bytes));
            h[i] = int32_t(uint32_t(uint64_t(prediction + residual)));
            points[i].f = field == 3 ? float(double(h[i]) * 0.25) : points[i].f;
            points[i].i32 = field == 4 ? h[i] : points[i].i32;
            points[i].u16 = field == 5 ? uint16_t(h[i]) : points[i].u16;
            points[i].i16 = field == 6 ? int16_t(h[i]) : points[i].i16;
          }
          chunk.push_back(uint8_t(field));
          chunk.push_back(uint8_t(coding));
          if (planes && !stream.empty()) {
            std::vector<uint8_t> split(stream.size() + 8);
            detail::ScratchArray<uint8_t> spare;
            ASSERT_NE(detail::splitVarintPlanes(stream.data(), stream.size(), split.data(), spare), 0);
            std::copy_n(split.begin(), stream.size(), stream.begin());
          }
          chunk.insert(chunk.end(), stream.begin(), stream.end());
        }
        const auto info = makeInfo(fields, uint32_t(n), 1, sizeof(Point), 7, CompressionOption::NONE);
        const auto decodes = [&](const std::vector<uint8_t>& body) {
          std::vector<uint8_t> message(4 + body.size());
          const auto size = uint32_t(body.size());
          std::memcpy(message.data(), &size, 4);
          std::copy(body.begin(), body.end(), message.begin() + 4);
          std::vector<Point> out(n);
          PointcloudDecoder().decode(
              info, ConstBufferView(message.data(), message.size()),
              BufferView(reinterpret_cast<uint8_t*>(out.data()), n * sizeof(Point)));
          return out;
        };
        for (const bool blocks : {true, false}) {
          const BlockSwitch use(detail::g_block_decoders, blocks);
          const auto out = decodes(chunk);
          for (size_t i = 0; i < n; ++i) {
            ASSERT_EQ(out[i], points[i]) << i << " blocks " << blocks;
          }
          auto malformed = chunk;
          malformed.pop_back();
          EXPECT_THROW(decodes(malformed), std::runtime_error);
          malformed = chunk;
          malformed.push_back(1);
          EXPECT_THROW(decodes(malformed), std::runtime_error);
        }
      }
    }
  }
}

// What a column section may not say: a field twice, one that is not listed or not a column, reserved bits.
TEST(V6, MalformedColumnSectionsThrow) {
  const std::vector<PointField> fields = {{"x", 0, FieldType::FLOAT32, 0.001f}, {"y", 4, FieldType::FLOAT32, 0.001f},
                                          {"z", 8, FieldType::FLOAT32, 0.001f}, {"a", 12, FieldType::UINT16, {}},
                                          {"b", 14, FieldType::UINT8, {}},      {"c", 16, FieldType::UINT64, {}}};
  const auto info = makeInfo(fields, 1, 1, 24, 7, CompressionOption::NONE);
  const auto decodes = [&](uint8_t lag, uint8_t listed, std::vector<uint8_t> sections) {
    // geometry, listed fields, the copied byte of b, the delta-varint section of c, column sections
    std::vector<uint8_t> chunk = {0, 0, 0, 0, 1, 0, lag, 0, 0, 1, 1, 5, 5, 5, listed, 7, 0, 9};
    chunk.insert(chunk.end(), sections.begin(), sections.end());
    chunk[0] = uint8_t(chunk.size() - 4);
    std::vector<uint8_t> out(24);
    PointcloudDecoder().decode(info, ConstBufferView(chunk.data(), chunk.size()), BufferView(out.data(), out.size()));
    return out;
  };
  EXPECT_EQ(decodes(2, 1, {3, 0, 21})[12], 10);
  EXPECT_EQ(decodes(2, 1, {3, 1, 21})[12], 10);
  EXPECT_THROW(decodes(0, 1, {3, 1, 21}), std::runtime_error);            // from the point 0 back
  EXPECT_THROW(decodes(2, 1, {3, 64, 21}), std::runtime_error);           // a reserved bit
  EXPECT_THROW(decodes(2, 1, {3, 4, 21}), std::runtime_error);            // only the valid points, without a mask
  EXPECT_THROW(decodes(2, 1, {4, 0, 21}), std::runtime_error);            // not listed
  EXPECT_THROW(decodes(2, 1, {200, 0, 21}), std::runtime_error);          // no such field
  EXPECT_THROW(decodes(2, 1, {3, 0, 0}), std::runtime_error);             // a NaN marker
  EXPECT_THROW(decodes(2, 2, {4, 0, 21}), std::runtime_error);            // not a column: 1 byte,
  EXPECT_THROW(decodes(2, 4, {5, 0, 21}), std::runtime_error);            // or 8
  EXPECT_THROW(decodes(2, 8, {6, 0, 21}), std::runtime_error);            // no such field
  EXPECT_THROW(decodes(2, 1, {3, 0, 21, 3, 0, 21}), std::runtime_error);  // twice
}

// The bits of the validity mask after the last point are 0 in version 7; version 6 ignores them.
TEST(V6, ValidityBitsBeyondTheChunkThrow) {
  const std::vector<PointField> fields = {
      {"x", 0, FieldType::FLOAT32, 0.001f}, {"y", 4, FieldType::FLOAT32, 0.001f}, {"z", 8, FieldType::FLOAT32, 0.001f}};
  const auto decode_with = [&](uint8_t version, uint8_t mask) {
    // size, geometry mode, predictor, lag, mask kind, mask, [planes], stream sizes, x, y, z of point 0, [listed fields]
    std::vector<uint8_t> chunk = {0, 0, 0, 0, 1, 0, 0, 1, mask};
    const std::vector<uint8_t> streams = {1, 1, 5, 5, 5};
    chunk.insert(chunk.end(), version == 7 ? 1 : 0, 0);
    chunk.insert(chunk.end(), streams.begin(), streams.end());
    chunk.insert(chunk.end(), version == 7 ? 1 : 0, 0);
    chunk[0] = uint8_t(chunk.size() - 4);
    std::vector<float> out(9);
    PointcloudDecoder().decode(
        makeInfo(fields, 3, 1, 12, version, CompressionOption::NONE), ConstBufferView(chunk.data(), chunk.size()),
        BufferView(reinterpret_cast<uint8_t*>(out.data()), 36));
    return out[0];
  };
  for (const uint8_t version : {6, 7}) {
    EXPECT_FLOAT_EQ(decode_with(version, 1), 0.002f);
  }
  for (const uint8_t bit : {3, 4, 7}) {
    const auto mask = uint8_t(1 | (1 << bit));
    EXPECT_FLOAT_EQ(decode_with(6, mask), 0.002f);
    expectBothThrow([&] { decode_with(7, mask); }, "bit " + std::to_string(bit));
  }
}

// Clouds made with integer arithmetic only, the same on every platform: an organized scan and one without rows,
// with points without a return, of a size that changes, through two probes of the choices of the encoder.
uint64_t hashOfFrozenStream(
    bool organized,
    const std::function<void(const EncodingInfo&, ConstBufferView, std::vector<uint8_t>&)>& encode_cloud) {
  struct Point {
    float x, y, z, intensity;
    uint32_t range;
    uint16_t ring, reflectivity;
  };
  uint32_t state = 12345;
  const auto draw = [&state](uint32_t limit) {
    state = state * 1664525u + 1013904223u;
    return (state >> 8) % limit;
  };
  uint64_t hash = 14695981039346656037ull;
  for (uint32_t k = 0; k < 20; ++k) {
    EncodingInfo info;
    info.width = organized ? 512 : 34000 - 700 * k;
    info.height = organized ? 72 : 1;
    info.point_step = sizeof(Point);
    info.version = 6;
    info.compression_opt = CompressionOption::NONE;
    info.fields = {
        {"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
        {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
        {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f},
        {"intensity", offsetof(Point, intensity), FieldType::FLOAT32, 1.0f},
        {"range", offsetof(Point, range), FieldType::UINT32, {}},
        {"ring", offsetof(Point, ring), FieldType::UINT16, {}},
        {"reflectivity", offsetof(Point, reflectivity), FieldType::UINT16, {}}};
    std::vector<Point> points(size_t{info.width} * info.height);
    int32_t x = 5000, y = -3000;
    for (size_t i = 0; i < points.size(); ++i) {
      Point& p = points[i];
      const auto row = static_cast<int32_t>(organized ? i / info.width : i % 32);
      p.intensity = static_cast<float>(draw(200));
      p.ring = static_cast<uint16_t>(row);
      p.reflectivity = static_cast<uint16_t>(draw(3) * 10);
      if (draw(15) == 0) {
        continue;  // zeros
      }
      x += static_cast<int32_t>(draw(41)) - 20;
      y += static_cast<int32_t>(draw(41)) - 20;
      const int32_t z = 40 * row + static_cast<int32_t>(draw(5));
      p.x = static_cast<float>(x) * 0.001f;
      p.y = static_cast<float>(y) * 0.001f;
      p.z = static_cast<float>(z) * 0.001f;
      p.range = static_cast<uint32_t>(std::abs(x) + std::abs(y));
    }
    std::vector<uint8_t> encoded;
    encode_cloud(
        info, ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), points.size() * sizeof(Point)), encoded);
    for (const uint8_t byte : encoded) {
      hash = (hash ^ byte) * 1099511628211ull;
    }
  }
  return hash;
}

// Without the lidar model the encoder writes the same bytes as before it, also after clouds with it: the hashes are of
// what commit d8d90e8 wrote. They change only when the version 6 encoder is changed on purpose.
TEST(V6, BytesWithoutLidarModelAreFrozen) {
  const uint64_t expected[2] = {0x39f15664acfe5119ull, 0x802f7be50c835287ull};
  for (const bool organized : {true, false}) {
    PointcloudEncoderCache cache;
    const auto plain = [&](const EncodingInfo& info, ConstBufferView cloud, std::vector<uint8_t>& out) {
      cache.get(info).encode(cloud, out);
    };
    EXPECT_EQ(hashOfFrozenStream(organized, plain), expected[organized]);
    hashOfFrozenStream(organized, [&](const EncodingInfo& info, ConstBufferView cloud, std::vector<uint8_t>& out) {
      cache.get(info, 2).encode(cloud, out);
    });
    EXPECT_EQ(hashOfFrozenStream(organized, plain), expected[organized]);
  }
}

// A cloud whose fields are x, y, z and an integer range, linked, at any offsets: the encoder does not link a range
// that shares bytes with another field, and the decoder does not accept one that shares them with x, y or z.
TEST(V6, SpinModelLinkedFieldThatOverlaps) {
  std::mt19937 rng(32);
  const uint32_t width = 1024, height = 32, step = 32;
  const auto scan = spinningScan(width, height, 0.0f, rng);
  std::vector<uint8_t> data(scan.size() * step);
  for (size_t i = 0; i < scan.size(); ++i) {
    const auto& p = scan[i];
    const auto range = uint32_t(std::lround(1000.0 * std::hypot(double(p.x), double(p.y), double(p.z))));
    std::memcpy(&data[i * step], &p.x, 12);
    std::memcpy(&data[i * step + 16], &range, 4);
  }
  const auto info_with = [&](std::vector<PointField> more) {
    std::vector<PointField> fields = {
        {"x", 0, FieldType::FLOAT32, 0.001f},
        {"y", 4, FieldType::FLOAT32, 0.001f},
        {"z", 8, FieldType::FLOAT32, 0.001f}};
    fields.insert(fields.end(), more.begin(), more.end());
    return makeInfo(fields, width, height, step, 6, CompressionOption::NONE);
  };
  const auto linked = [&](const std::vector<uint8_t>& encoded) {  // the byte after the mask of the first chunk
    return payload(encoded)[sizeof(uint32_t) + 5 + 32768 / 8];
  };
  const PointField range{"range", 16, FieldType::UINT32, {}};
  const auto encoded = encode(info_with({range}), data.data(), data.size(), 2);
  ASSERT_EQ(payload(encoded)[sizeof(uint32_t)], 2);
  EXPECT_EQ(linked(encoded), 4);
  EXPECT_EQ(decodeBothWays(encoded), decode(encode(info_with({range}), data.data(), data.size())));

  const PointField other{"other", 18, FieldType::UINT8, {}};
  const auto shared = encode(info_with({range, other}), data.data(), data.size(), 2);
  ASSERT_EQ(payload(shared)[sizeof(uint32_t)], 2);
  EXPECT_EQ(linked(shared), 0);
  EXPECT_EQ(decodeBothWays(shared), decode(encode(info_with({range, other}), data.data(), data.size())));

  ConstBufferView view(encoded.data(), encoded.size());
  EncodingInfo header = DecodeHeader(view);
  std::vector<uint8_t> out;
  for (const uint32_t offset : {5u, 11u, 0u}) {
    header.fields[3].offset = offset;
    expectBothThrow([&] { PointcloudDecoder().decode(header, view, out); }, "offset " + std::to_string(offset));
  }
}

// The model is kept for the next clouds of a stream. Other clouds in the stream, that it does not describe or
// cannot code (another size, points it was not fitted to, one NaN axis, huge and infinite values), still
// decode to the cloud of the standard predictors.
TEST(V6, SpinModelKeptAcrossClouds) {
  std::mt19937 rng(24);
  const auto fields = ousterFields(0.001f);
  const uint32_t width = 1024, height = 64;
  auto partial_nan = spinningScan(width, height, 0.0f, rng);
  partial_nan[5000].y = std::numeric_limits<float>::quiet_NaN();
  auto far = spinningScan(width, height, 0.0f, rng);
  far[100].x = 30000.0f;  // 3e7 steps: beyond what the model codes
  far[40000].z = std::numeric_limits<float>::infinity();
  auto noise = spinningScan(width, height, 0.0f, rng);
  for (auto& p : noise) {
    p.x = float(rng() % 200000) * 0.001f - 100.0f, p.y = float(rng() % 200000) * 0.001f - 100.0f;
  }
  const std::vector<OusterPoint> empty(size_t(width) * height);
  const auto first = spinningScan(width, height, 0.0f, rng), second = spinningScan(width, height, 0.0f, rng);
  const auto other_size = spinningScan(512, height, 0.0f, rng);
  const std::vector<const std::vector<OusterPoint>*> stream = {&first, &second, &partial_nan, &far,
                                                               &noise, &empty,  &other_size,  &first};
  PointcloudEncoderCache caches[2];          // of the block coder and of the scalar one
  for (int round = 0; round < 5; ++round) {  // through re-probes that start at every one of the clouds
    for (size_t k = 0; k < stream.size(); ++k) {
      SCOPED_TRACE("round " + std::to_string(round) + " cloud " + std::to_string(k));
      if (round == int(k)) {
        continue;
      }
      const auto& cloud = *stream[k];
      const auto info =
          makeInfo(fields, uint32_t(cloud.size() / height), height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
      auto* cache = caches;
      const auto encoded = encodeBothWays([&] {
        std::vector<uint8_t> out;
        (cache++)->get(info, 2).encode(
            ConstBufferView(reinterpret_cast<const uint8_t*>(cloud.data()), cloud.size() * sizeof(OusterPoint)), out);
        return out;
      });
      const auto expected = decode(encode(info, cloud.data(), cloud.size() * sizeof(OusterPoint)));
      ASSERT_EQ(decode(encoded), expected);
    }
  }
}

#if defined(CLOUDINI_SSE41)
// The SSE4.1 prediction gives the integers of the scalar one over all that the limits allow, extremes included.
TEST(V6, SpinPredictionInBlocks) {
  using namespace detail;
  std::mt19937_64 rng(29);
  const auto draw = [&rng](int64_t limit) {  // in [-limit, limit], often near an end or 0
    const auto any = int64_t(rng() % (2 * uint64_t(limit) + 1)) - limit;
    const auto small = int64_t(rng() % 3);
    const int64_t values[8] = {any, any, any, limit - small, small - limit, small - 1, limit, -limit};
    return values[rng() % 8];
  };
  for (int k = 0; k < 200000; ++k) {
    V6SpinModel model;
    model.rows.resize(1);
    model.fraction = kSpinMinFraction + k % (kSpinMaxFraction - kSpinMinFraction + 1);
    model.scale = k / 5 % (kSpinMaxScale + 1);
    for (size_t axis = 0; axis < 3; ++axis) {
      model.rows[0].origin[axis] = draw(v6SpinMaxOrigin(model.fraction));
      model.rows[0].direction[axis] = draw(kSpinMaxDirection);
    }
    if (k % 2 == 0) {
      for (int64_t& value : model.centre) {
        value = draw(v6SpinMaxShift(model.fraction));
      }
    }
    std::array<int32_t, 4> d;
    for (int32_t& value : d) {
      value = int32_t(draw(model.maxDistance() - 1));
      model.cos.push_back(int32_t(draw(kSpinMaxCosSin)));
      model.sin.push_back(int32_t(draw(kSpinMaxCosSin)));
    }
    __m128i predicted[3];
    V6SpinRow4(model, 0).predict(
        model.cos.data(), model.sin.data(), _mm_loadu_si128(reinterpret_cast<const __m128i*>(d.data())), predicted);
    for (size_t axis = 0; axis < 3; ++axis) {
      std::array<int32_t, 4> lanes;
      _mm_storeu_si128(reinterpret_cast<__m128i*>(lanes.data()), predicted[axis]);
      for (size_t lane = 0; lane < 4; ++lane) {
        ASSERT_EQ(int64_t{lanes[lane]}, v6SpinPredict(model, 0, lane, d[lane])[axis]) << k;
        // M as v6SpinPredict computes it fits int32, with room for the half of the shift of z
        const int64_t origin = v6SpinRoundedOrigin(model.rows[0].origin[axis], model.fraction, model.scale);
        const int64_t m = (d[lane] * model.rows[0].direction[axis] + origin) >> (30 - model.fraction - model.scale);
        const int64_t add = v6SpinShiftZ(model.centre[2], model.fraction);
        ASSERT_LE(std::llabs(m) + std::llabs(add), int64_t{std::numeric_limits<int32_t>::max()}) << k;
        ASSERT_LT(std::abs(lanes[lane]), 1 << 24) << k;  // exact as a float
      }
    }
    // with a motion too
    model.has_motion = true;
    if (k % 16 != 3) {  // a motion of 0 is one too
      for (int64_t& value : model.motion.speed) {
        value = draw(v6SpinMaxShift(model.fraction));
      }
      for (int64_t& value : model.motion.tilt) {
        value = draw(kSpinMaxTilt);
      }
    }
    setV6SpinMotion(model);
    const int32_t columns[4] = {0, 1, 2, 3};
    V6SpinMotionLookup motions(model);
    V6SpinRow4(model, 0).predict<true>(
        model.cos.data(), model.sin.data(), _mm_loadu_si128(reinterpret_cast<const __m128i*>(d.data())), predicted,
        &motions.at(columns));
    for (size_t axis = 0; axis < 3; ++axis) {
      std::array<int32_t, 4> lanes;
      _mm_storeu_si128(reinterpret_cast<__m128i*>(lanes.data()), predicted[axis]);
      for (size_t lane = 0; lane < 4; ++lane) {
        ASSERT_EQ(int64_t{lanes[lane]}, v6SpinPredict(model, 0, lane, d[lane])[axis]) << k;
        ASSERT_LT(std::abs(lanes[lane]), 1 << 24) << k;  // exact as a float
      }
    }
  }
}
#endif

// A sensor whose columns have other azimuths, and whose clouds have another width, every time: the model is fitted
// once, and only the azimuths again.
TEST(V6, SpinModelWithMovingAzimuths) {
  const uint32_t height = 64;
  std::mt19937 rng(77);
  PointcloudEncoderCache cache;
  for (uint32_t cloud = 0; cloud < 8; ++cloud) {
    SCOPED_TRACE(cloud);
    const uint32_t width = 900 + cloud % 3 * 2;
    auto points = spinningScan(width, height, 0.0f, rng);
    // the rows of spinningScan are the same in every cloud
    for (size_t i = 0; i < points.size(); ++i) {
      const double angle = 0.002 * std::sin(0.01 * double(i % width) + cloud) + 0.004 * cloud;
      const double x = points[i].x, y = points[i].y;
      points[i].x = float(x * std::cos(angle) - y * std::sin(angle));
      points[i].y = float(x * std::sin(angle) + y * std::cos(angle));
    }
    const size_t bytes = points.size() * sizeof(OusterPoint);
    const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
    std::vector<uint8_t> encoded;
    cache.get(info, 1).encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
    const auto standard = encode(info, points.data(), bytes);
    ASSERT_EQ(decodeBothWays(encoded), decode(standard));
    if (cloud != 1) {  // which shows that the azimuths move
      const auto fresh = encode(info, points.data(), bytes, 1);
      EXPECT_LT(double(encoded.size()), 1.02 * double(fresh.size())) << encoded.size() << " vs " << fresh.size();
      EXPECT_LT(double(encoded.size()), 0.95 * double(standard.size())) << encoded.size() << " vs " << standard.size();
    }
  }
}

// The model is fitted again when the sensor changes in a stream of the same size, and only then: afterwards the
// clouds are as small as with a new encoder, the first one of the new sensor is not.
TEST(V6, SpinModelFittedAgainForAnotherSensor) {
  std::mt19937 rng(28);
  const uint32_t width = 1024, height = 64;
  const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  PointcloudEncoder kept(info);
  kept.setLidarModel(2);
  for (int k = 0; k < 40; ++k) {
    auto points = spinningScan(width, height, 0.0f, rng);
    if (k >= 20) {  // turned about z, and lower
      for (auto& p : points) {
        if (p.x != 0.0f || p.y != 0.0f || p.z != 0.0f) {
          const float x = p.x, y = p.y;
          p.x = x * std::cos(0.5f) - y * std::sin(0.5f), p.y = x * std::sin(0.5f) + y * std::cos(0.5f), p.z -= 0.3f;
        }
      }
    }
    const ConstBufferView view(reinterpret_cast<const uint8_t*>(points.data()), points.size() * sizeof(OusterPoint));
    std::vector<uint8_t> encoded;
    kept.encode(view, encoded);
    const auto fresh = encode(info, points.data(), view.size(), 2);
    const auto standard = encode(info, points.data(), view.size());
    ASSERT_EQ(decode(encoded), decode(standard)) << k;
    if (k == 20) {  // with the standard predictors
      EXPECT_GT(double(encoded.size()), 1.1 * double(fresh.size()));
      EXPECT_LT(double(encoded.size()), 1.02 * double(standard.size()));
    } else {
      EXPECT_LT(double(encoded.size()), 1.03 * double(fresh.size())) << k;
    }
  }
}

// What the encoder of a stream does with clouds that its model does not describe, or cannot code. The chunks are
// probed at clouds 0, 16, 32...
TEST(V6, SpinModelInUnsteadyStreams) {
  std::mt19937 rng(34);
  const uint32_t width = 1024, height = 64;  // two chunks
  const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  enum Kind {
    kModel,
    kStandard,
    kBetween
  };  // as small as with a new encoder, or as without the model (the column
      // sections alone take 9% off these clouds)
  struct Cloud {
    std::vector<OusterPoint> points;
    uint32_t width, height;
  };
  const auto scan = [&](uint32_t w) { return Cloud{spinningScan(w, height, 0.0f, rng), w, height}; };
  const auto run = [&](int clouds, auto&& cloud_at) {
    PointcloudEncoderCache cache, standard_cache;
    std::vector<Kind> kinds;
    for (int k = 0; k < clouds; ++k) {
      const Cloud cloud = cloud_at(k);
      auto cloud_info = info;
      cloud_info.width = cloud.width;
      cloud_info.height = cloud.height;
      const ConstBufferView view(
          reinterpret_cast<const uint8_t*>(cloud.points.data()), cloud.points.size() * sizeof(OusterPoint));
      std::vector<uint8_t> encoded, standard;
      cache.get(cloud_info, 2).encode(view, encoded);
      standard_cache.get(cloud_info).encode(view, standard);
      const auto fresh = encode(cloud_info, view.data(), view.size(), 2);
      EXPECT_EQ(decode(encoded), decode(standard)) << k;
      EXPECT_LT(double(encoded.size()), 1.02 * double(standard.size())) << k;
      kinds.push_back(
          double(encoded.size()) > 0.90 * double(standard.size()) ? kStandard
          : double(encoded.size()) < 1.03 * double(fresh.size())  ? kModel
                                                                  : kBetween);
    }
    return kinds;
  };
  const auto count = [](const std::vector<Kind>& kinds, Kind kind) {
    return std::count(kinds.begin(), kinds.end(), kind);
  };

  {
    SCOPED_TRACE("turned between the clouds: the azimuths of each one");
    const auto kinds = run(40, [&](int k) {
      Cloud cloud = scan(width);
      const float cos = std::cos(0.5f * float(k)), sin = std::sin(0.5f * float(k));
      for (auto& p : cloud.points) {
        const float x = p.x, y = p.y;
        p.x = x * cos - y * sin, p.y = x * sin + y * cos;
      }
      return cloud;
    });
    EXPECT_GE(count(kinds, kModel), 39);
  }
  {
    SCOPED_TRACE("two sensors of different size in turn");
    const auto kinds = run(40, [&](int k) { return scan(k % 2 == 0 ? width : width / 2); });
    EXPECT_GE(count(kinds, kModel), 39);  // they have the same rows
  }
  {
    SCOPED_TRACE("a blank cloud when the model is compared");
    const auto kinds = run(36, [&](int k) {
      return k == 16 ? Cloud{std::vector<OusterPoint>(size_t(width) * height), width, height} : scan(width);
    });
    EXPECT_EQ(kinds[15], kModel);
    EXPECT_EQ(kinds[17], kStandard);
    for (int k = 32; k < 36; ++k) {
      EXPECT_EQ(kinds[k], kModel) << k;
    }
  }
  {
    SCOPED_TRACE("other clouds in between");
    const auto unorganized = firingOrderScan(500, 32, rng);
    const auto kinds = run(24, [&](int k) {
      return k % 12 == 10   ? scan(width / 4)
             : k % 12 == 11 ? Cloud{unorganized, uint32_t(unorganized.size()), 1}
                            : scan(width);
    });
    for (int k : {0, 1, 9, 12, 13, 21}) {
      EXPECT_EQ(kinds[k], kModel) << k;
    }
  }
  {
    SCOPED_TRACE("a point the model cannot code");
    const auto kinds = run(20, [&](int k) {
      Cloud cloud = scan(width);
      if (k == 5) {
        cloud.points[40000].y = std::numeric_limits<float>::quiet_NaN();
      }
      return cloud;
    });
    EXPECT_EQ(kinds[4], kModel);
    EXPECT_EQ(kinds[5], kModel);    // a new encoder cannot code it either
    EXPECT_EQ(kinds[6], kBetween);  // one of the two chunks is not tried again before the next probe
    EXPECT_EQ(kinds[16], kModel);
    EXPECT_EQ(kinds[19], kModel);
  }
}

// Clouds the model does not describe keep the standard predictors, and the same bytes after the header.
TEST(V6, SpinModelOnlyWhereItFits) {
  std::mt19937 rng(25);
  const auto fields = ousterFields(0.001f);
  const uint32_t width = 640, height = 128;
  std::vector<OusterPoint> depth_camera(size_t(width) * height);
  for (uint32_t r = 0; r < height; ++r) {
    for (uint32_t c = 0; c < width; ++c) {
      auto& p = depth_camera[size_t(r) * width + c];
      p.z = 2.0f + 0.3f * std::sin(float(c) * 0.02f) + 0.2f * std::cos(float(r) * 0.05f);
      p.x = (float(c) - 320.0f) / 500.0f * p.z;
      p.y = (float(r) - 64.0f) / 500.0f * p.z;
      p.intensity = float(rng() % 100);
    }
  }
  auto unorganized = firingOrderScan(1000, 32, rng);
  for (auto& p : unorganized) {
    p.ring = 0;  // which would tell the rows
  }
  const auto check = [&](const std::vector<OusterPoint>& cloud, uint32_t w, uint32_t h) {
    for (const auto compression : {CompressionOption::ZSTD, CompressionOption::LZ4, CompressionOption::NONE}) {
      const auto info = makeInfo(fields, w, h, sizeof(OusterPoint), 6, compression);
      const auto standard = encode(info, cloud.data(), cloud.size() * sizeof(OusterPoint));
      const auto spin = encode(info, cloud.data(), cloud.size() * sizeof(OusterPoint), 2);
      EXPECT_LE(spin.size(), standard.size() + 8 * ((cloud.size() + 32767) / 32768));  // the header of each chunk
      EXPECT_EQ(decodeBothWays(spin), decode(standard));
      if (compression == CompressionOption::NONE) {
        EXPECT_EQ(payload(spin)[sizeof(uint32_t)], 1);  // the standard predictors
      }
    }
  };
  check(depth_camera, width, height);
  check(unorganized, uint32_t(unorganized.size()), 1);
}

// Chunks after the first have no parameters of their own: without the first they must be rejected.
TEST(V6, SpinChunkWithoutModelThrows) {
  std::mt19937 rng(26);
  const auto points = spinningScan(1024, 64, 0.0f, rng);  // two chunks of the same size
  const auto decode_second_chunk = [&](int lidar_model) {
    const auto encoded = encode(
        makeInfo(ousterFields(0.001f), 1024, 64, sizeof(OusterPoint), 6, CompressionOption::ZSTD), points.data(),
        points.size() * sizeof(OusterPoint), lidar_model);
    ConstBufferView view(encoded.data(), encoded.size());
    EncodingInfo header = DecodeHeader(view);
    uint32_t first_size = 0;
    std::memcpy(&first_size, view.data(), sizeof(first_size));
    view.trim_front(sizeof(first_size) + first_size);
    header.height = 32;
    std::vector<uint8_t> out(points.size() / 2 * sizeof(OusterPoint));
    PointcloudDecoder().decode(header, view, BufferView(out.data(), out.size()));
  };
  EXPECT_NO_THROW(decode_second_chunk(0));  // the standard chunks do not depend on each other
  EXPECT_THROW(decode_second_chunk(2), std::runtime_error);
}

// The column sections of a chunk use the lag in the header of its geometry section. There is none when the geometry is
// raw: then no predictor of a section may need it.
TEST(V6, ColumnSectionsAfterRawGeometry) {
  struct Point {
    float x, y, z;
    uint32_t value;
  };
  std::mt19937 rng(71);
  for (const bool organized : {true, false}) {
    const uint32_t row = organized ? 1024 : 32, count = 65536;
    std::vector<uint32_t> base(row);
    for (uint32_t& value : base) {
      value = rng() % 1000000;
    }
    std::vector<Point> points(count);
    for (uint32_t i = 0; i < count; ++i) {
      const float jitter = float(rng() % 10) * 0.001f;
      const uint32_t c = i % row, r = i / row;
      points[i] = {float(base[c] % 5000) * 0.01f + jitter, float(c) * 0.05f + float(r) * 0.02f, jitter, base[c] + r};
    }
    const std::vector<PointField> fields = {
        {"x", 0, FieldType::FLOAT32, 0.001f},
        {"y", 4, FieldType::FLOAT32, 0.001f},
        {"z", 8, FieldType::FLOAT32, 0.001f},
        {"value", 12, FieldType::UINT32, {}}};
    const size_t bytes = count * sizeof(Point);
    for (const auto compression : {CompressionOption::NONE, CompressionOption::ZSTD}) {
      const auto info =
          makeInfo(fields, organized ? row : count, organized ? count / row : 1, sizeof(Point), 6, compression);
      if (compression == CompressionOption::NONE) {  // LagK is the choice for the field: the last section of the cloud
        std::vector<uint8_t> section = {3, 1};
        for (uint32_t i = 32768; i < count; ++i) {
          const uint32_t previous = i == 32768 ? 0 : points[i - (i < 32768 + row ? 1 : row)].value;
          uint8_t varint[10];
          section.insert(section.end(), varint, varint + encodeVarint64(int64_t{points[i].value} - previous, varint));
        }
        const auto encoded = encode(info, points.data(), bytes, 1);
        ASSERT_GT(encoded.size(), section.size());
        ASSERT_TRUE(std::equal(section.begin(), section.end(), encoded.end() - std::ptrdiff_t(section.size())));
      }
      for (const size_t infinite : {100u, 40000u}) {  // in the first chunk, in the second one
        for (const int level : {1, 2}) {
          SCOPED_TRACE(std::to_string(organized) + " " + std::to_string(infinite) + " level " + std::to_string(level));
          auto cloud = points;
          cloud[infinite].y = std::numeric_limits<float>::infinity();
          const auto encoded = encodeBothWays([&] { return encode(info, cloud.data(), bytes, level); });
          ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, cloud.data(), bytes)));
        }
      }
    }
  }
}

// The range of a chunk is coded as its distances only when it has some: a chunk without the model does not depend on
// whether the chunk before it had it.
TEST(V6, RangeOfAChunkWithoutTheModel) {
  std::mt19937 rng(72);
  const uint32_t width = 1024, height = 64;  // two chunks
  auto points = smoothScanWithRange(width, height, rng);
  auto fields = ousterFields(0.001f);
  fields[4].name = "range";
  const auto info = makeInfo(fields, width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  const auto add_nan = [&](size_t i) {  // which the model cannot code, in a point that no probe of the fields reads
    for (; points[i].x == 0.0f; ++i) {}
    points[i].y = std::numeric_limits<float>::quiet_NaN();
  };
  const auto chunks = [&] {
    const auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 1);
    EXPECT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), points.size() * sizeof(OusterPoint))));
    const std::vector<uint8_t> stage1 = withoutStage2(encoded);
    uint32_t first = 0;
    std::memcpy(&first, stage1.data(), sizeof(first));
    const auto second = stage1.begin() + 4 + first;
    return std::pair{std::vector<uint8_t>(stage1.begin() + 4, second), std::vector<uint8_t>(second, stage1.end())};
  };
  add_nan(60000);
  const auto [spin, after_spin] = chunks();
  add_nan(100);
  const auto [standard, after_standard] = chunks();
  ASSERT_EQ(spin[0], 2);
  ASSERT_EQ(standard[0], 1);
  ASSERT_EQ(after_spin[4], 1);
  EXPECT_EQ(after_spin, after_standard);
}

// A height without a width: the points are then as many as the buffer holds.
TEST(V6, LidarModelWithoutAWidth) {
  std::mt19937 rng(73);
  const auto points = organizedScan(1024, 32, rng);
  const auto info = makeInfo(ousterFields(0.001f), 0, 2, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  EXPECT_NO_THROW(encode(info, points.data(), points.size() * sizeof(OusterPoint), 1));
  // Rings tell the rows of these, but the header has no size to check the model against: coded without it.
  const auto fired = firedScan(1024, ringsUp(32), 0, rng);
  const auto encoded = encode(info, fired.data(), fired.size() * sizeof(OusterPoint), 1);
  EXPECT_NE(withoutStage2(encoded)[sizeof(uint32_t)], 2);
}

// The choices of a stream of clouds with rings do not depend on what the encoder left in its buffers either. With a
// "range" field too: the distances link to it at level 2.
TEST(V6, SameRingCloudSameBytesAfterProbes) {
  std::mt19937 rng(79);
  const auto smooth = smoothScanWithRange(1024, 64, rng);
  std::vector<OusterPoint> points;
  for (size_t c = 0; c < 1024; ++c) {
    for (size_t r = 0; r < 64; ++r) {
      points.push_back(smooth[r * 1024 + c]);
      points.back().ring = uint16_t(r);
    }
  }
  auto fields = ousterFields(0.001f);
  fields[4].name = "range";
  const size_t bytes = points.size() * sizeof(OusterPoint);
  const auto info = makeInfo(fields, uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  const ConstBufferView view(reinterpret_cast<const uint8_t*>(points.data()), bytes);
  const auto standard = decode(encode(info, points.data(), bytes));
  for (const int level : {1, 2}) {
    PointcloudEncoder encoder(info);
    encoder.setLidarModel(level);
    std::vector<uint8_t> first, encoded;
    for (int k = 0; k < 36; ++k) {
      encoder.encode(view, encoded);
      if (k == 0) {
        first = encoded;
        ASSERT_EQ(withoutStage2(encoded)[sizeof(uint32_t)], 2);  // the model
        ASSERT_EQ(decodeBothWays(encoded), standard);
      }
      ASSERT_TRUE(encoded == first) << "level " << level << " cloud " << k;
    }
  }
}

// The choices of a stream do not depend on what the encoder left in its buffers: clouds with the same points have the
// same bytes, also after the choices are made again (clouds 16 and 32).
TEST(V6, SameCloudSameBytesAfterProbes) {
  std::mt19937 rng(74);
  const uint32_t width = 1024, height = 64;
  const auto points = smoothScanWithRange(width, height, rng);
  auto fields = ousterFields(0.001f);
  fields[4].name = "range";
  const auto info = makeInfo(fields, width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  const ConstBufferView view(reinterpret_cast<const uint8_t*>(points.data()), points.size() * sizeof(OusterPoint));
  for (const int level : {1, 2}) {
    PointcloudEncoder encoder(info);
    encoder.setLidarModel(level);
    std::vector<uint8_t> first, encoded;
    for (int k = 0; k < 36; ++k) {
      encoder.encode(view, encoded);
      if (k == 0) {
        first = encoded;
        ASSERT_EQ(withoutStage2(encoded)[sizeof(uint32_t)], 2);  // the model
      }
      ASSERT_TRUE(encoded == first) << "level " << level << " cloud " << k;
    }
  }
}

// A few bytes can describe the azimuths of any number of columns: no memory for them unless the caller has room for the
// cloud. And only the first chunk with the model has its parameters.
TEST(V6, SpinModelParametersOnlyWhereTheyBelong) {
  const auto error_of = [](const EncodingInfo& header, const std::vector<uint8_t>& chunks, size_t output_size) {
    std::vector<uint8_t> out(output_size);
    try {
      PointcloudDecoder().decode(
          header, ConstBufferView(chunks.data(), chunks.size()), BufferView(out.data(), out.size()));
    } catch (const std::runtime_error& error) {
      return std::string(error.what());
    }
    return std::string();
  };
  {
    const uint32_t width = 300000000;  // 2.4 GB of cos and sin
    const auto one_row = [](uint32_t columns, uint8_t rows = 1) {
      std::vector<uint8_t> bytes = {2, 0, 1, 0, 0, 1};  // spin, Previous, lag, no mask, no linked field, the parameters
      detail::appendUVarint(columns, bytes);
      // the rows, fraction, scale, shifts, a constant step: the azimuths and the rows
      bytes.insert(bytes.end(), {rows, 12, 0, 0, 0, 1, 1, 1});
      bytes.insert(bytes.end(), size_t(6) * rows, 1);
      bytes.insert(bytes.begin(), {uint8_t(bytes.size()), 0, 0, 0});
      return bytes;
    };
    const std::vector<uint8_t> chunk = one_row(width);
    const std::vector<PointField> fields = {
        {"x", 0, FieldType::FLOAT32, 0.001f},
        {"y", 4, FieldType::FLOAT32, 0.001f},
        {"z", 8, FieldType::FLOAT32, 0.001f}};
    for (const uint32_t point_step : {12u, 0u}) {
      const auto header = makeInfo(fields, width, 1, point_step, 7, CompressionOption::NONE);
      EXPECT_NE(error_of(header, chunk, 40000 * 12).find("output buffer too small"), std::string::npos) << point_step;
    }
    // a few bytes do not describe the columns of a cloud that has no rows
    EXPECT_NE(
        error_of(makeInfo(fields, 100000, 1, 12, 7, CompressionOption::NONE), one_row(100000), 100000 * 12)
            .find("does not match the cloud"),
        std::string::npos);
    // columns beyond int32: the decoder must throw before it writes, there is no such buffer
    uint8_t byte = 0;
    const auto wide = one_row(std::numeric_limits<int32_t>::max() - 3, 2);
    const auto header = makeInfo(fields, std::numeric_limits<int32_t>::max() - 3, 2, 12, 7, CompressionOption::NONE);
    EXPECT_THROW(
        PointcloudDecoder().decode(
            header, ConstBufferView(wide.data(), wide.size()), BufferView(&byte, size_t{1} << 40)),
        std::runtime_error);
    static_assert(sizeof(detail::V6SpinMotionColumn) == 40);  // what a column of a model that moves takes, and 8
  }
  std::mt19937 rng(75);
  const uint32_t width = 1024, height = 64;  // two chunks
  const auto points = spinningScan(width, height, 0.0f, rng);
  const size_t bytes = points.size() * sizeof(OusterPoint);
  const auto encoded = encode(
      makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::NONE), points.data(),
      bytes, 1);
  EncodingInfo header;
  decode(encoded, &header);
  auto chunks = payload(encoded);
  EXPECT_EQ(error_of(header, chunks, bytes), "");
  uint32_t first_size = 0, second_size = 0;
  std::memcpy(&first_size, chunks.data(), 4);
  std::memcpy(&second_size, &chunks[4 + first_size], 4);
  // in both: mode, predictor, lag (2 bytes), mask kind, mask, linked field, flags
  const size_t flags = 4 + 5 + 32768 / 8 + 1, second_flags = 4 + first_size + flags;
  ASSERT_EQ(chunks[flags], 1);
  ASSERT_EQ(chunks[second_flags], 0);
  size_t end = flags + 1 + 3 + 5;  // after the width, the height and five bytes, the last of them the constant step
  ASSERT_EQ(chunks[end - 1], 1);
  for (size_t values = 2 + 6 * height; values > 0; ++end) {
    values -= chunks[end] < 0x80 ? 1 : 0;
  }
  const std::vector<uint8_t> parameters(&chunks[flags + 1], &chunks[end]);
  chunks[second_flags] = 1;
  chunks.insert(chunks.begin() + std::ptrdiff_t(second_flags) + 1, parameters.begin(), parameters.end());
  second_size += uint32_t(parameters.size());
  std::memcpy(&chunks[4 + first_size], &second_size, 4);
  EXPECT_NE(error_of(header, chunks, bytes).find("second lidar model"), std::string::npos);
}

// Column sections count modulo 2^32: a value that passes 2^31 has the same small residual from the block coder and from
// the scalar one.
TEST(V6, ColumnSectionAcrossTheSignBit) {
  struct Point {
    float x, y, z;
    uint32_t stamp;
  };
  std::mt19937 rng(76);
  const uint32_t width = 1024, height = 48;
  std::vector<Point> points(width * height);
  for (uint32_t i = 0; i < points.size(); ++i) {  // passes 2^31 and 2^32
    points[i] = {float(rng() % 5000) * 0.001f, float(i % width) * 0.01f, 1.0f, i * 100000u + uint32_t(rng() % 50)};
  }
  const std::vector<PointField> fields = {
      {"x", 0, FieldType::FLOAT32, 0.001f},
      {"y", 4, FieldType::FLOAT32, 0.001f},
      {"z", 8, FieldType::FLOAT32, 0.001f},
      {"stamp", 12, FieldType::UINT32, {}}};
  const size_t bytes = points.size() * sizeof(Point);
  for (const auto compression : {CompressionOption::NONE, CompressionOption::ZSTD}) {
    const auto info = makeInfo(fields, width, height, sizeof(Point), 6, compression);
    const auto encoded = encodeBothWays([&] { return encode(info, points.data(), bytes, 1); });
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
  }
}

// What the encoder keeps of the model from cloud to cloud.
TEST(V6, SpinModelStateOfAStream) {
  std::mt19937 rng(77);
  const uint32_t height = 64;
  detail::V6EncoderState state;
  const auto encode_next = [&](const std::vector<OusterPoint>& points) {
    const uint32_t width = uint32_t(points.size() / height);
    const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 7, CompressionOption::ZSTD);
    const ConstBufferView view(reinterpret_cast<const uint8_t*>(points.data()), points.size() * sizeof(OusterPoint));
    std::vector<uint8_t> stage(detail::V6StageBufferSize(info, detail::kPointsPerChunk));
    detail::EncodeV6Stage1(
        info, state, view, points.size(), detail::kPointsPerChunk,
        [&] { return BufferView(stage.data(), stage.size()); }, [](size_t, std::span<const size_t>) {});
  };
  const auto turned = [&](uint32_t width, float angle, float lower) {
    auto points = spinningScan(width, height, 0.0f, rng);
    for (auto& p : points) {
      if (p.x != 0.0f || p.y != 0.0f || p.z != 0.0f) {
        const float x = p.x, y = p.y;
        p.x = x * std::cos(angle) - y * std::sin(angle), p.y = x * std::sin(angle) + y * std::cos(angle);
        p.z -= lower * std::hypot(x, y);  // other directions of the rows
      }
    }
    return points;
  };
  {
    SCOPED_TRACE("one cloud of another sensor and width: the model stays");
    state = {};
    state.lidar_model = 1;
    for (int k = 0; k < 10; ++k) {
      encode_next(turned(1024, 0.0f, 0.0f));
    }
    const auto before = state.spin.chosen.model.cos;
    ASSERT_EQ(before.size(), 1024);
    encode_next(turned(900, 0.0f, 0.2f));
    EXPECT_EQ(state.spin.chosen.model.cos, before);
    EXPECT_EQ(state.spin.width, 1024);
    encode_next(turned(1024, 0.0f, 0.0f));
    EXPECT_EQ(state.spin.chosen.model.cos, before);
    EXPECT_FALSE(state.spin.refit_every_cloud);
  }
  {
    SCOPED_TRACE("azimuths that move, then another sensor that does not");
    state = {};
    state.lidar_model = 1;
    for (int k = 0; k < 12; ++k) {
      encode_next(turned(1024, 0.5f * float(k), 0.0f));
    }
    EXPECT_TRUE(state.spin.refit_every_cloud);
    for (int k = 0; k < 12; ++k) {
      encode_next(turned(1024, 0.0f, 0.2f));
    }
    EXPECT_FALSE(state.spin.chosen.model.empty());
    EXPECT_FALSE(state.spin.refit_every_cloud);
  }
  {
    SCOPED_TRACE("more noise twice: the azimuths alone are fitted at most once for each model");
    state = {};
    state.lidar_model = 1;
    int fits = 0, others = 0;
    for (int k = 0; k < 10; ++k) {
      const int percent = k == 0 ? 0 : k < 4 ? 13 : 60;
      auto points = turned(1024, 0.0f, 0.0f);
      for (auto& p : points) {
        if (p.x != 0.0f && int(rng() % 100) < percent) {
          p.z += (rng() & 1) != 0 ? 0.01f : -0.01f;
        }
      }
      const auto columns = state.spin.chosen.model.cos;
      const uint32_t interval = state.spin.fit.interval;
      encode_next(points);
      const bool fitted = state.spin.fit.interval > interval;
      fits += fitted;
      others += !fitted && state.spin.chosen.model.cos != columns && !state.spin.chosen.model.empty();
    }
    EXPECT_GE(fits, 3);
    EXPECT_GE(others, 1);
    EXPECT_LT(others, fits);
  }
}

// A row with too few points for a line says nothing about the azimuths of the next cloud.
TEST(V6, SpinAzimuthsWithoutTheRowsThatHaveNoLine) {
  std::mt19937 rng(78);
  const uint32_t width = 1024, height = 16;
  const auto input_of = [&](const std::vector<OusterPoint>& points) {
    return detail::V6SpinInput{
        reinterpret_cast<const uint8_t*>(points.data()),
        sizeof(OusterPoint),
        {0, 4, 8},
        {1000.0, 1000.0, 1000.0},
        width,
        height,
        {}};
  };
  auto without_row = spinningScan(width, height, 0.0f, rng);
  std::fill_n(without_row.begin(), width - 5, OusterPoint{});
  detail::V6SpinModel model;
  ASSERT_TRUE(detail::FitV6SpinModel(input_of(without_row), model));
  EXPECT_FALSE(model.rows[0].fitted);
  EXPECT_TRUE(model.rows[1].fitted);
  auto cloud = spinningScan(width, height, 0.0f, rng);
  auto refitted = model, expected = model;
  ASSERT_TRUE(detail::RefitV6SpinColumns(input_of(cloud), refitted));
  std::fill_n(cloud.begin(), width, OusterPoint{});
  ASSERT_TRUE(detail::RefitV6SpinColumns(input_of(cloud), expected));
  EXPECT_EQ(refitted.cos, expected.cos);
  EXPECT_EQ(refitted.sin, expected.sin);
}

// A missing return, (0, 0, 0), is not seen by a sensor away from the origin: it says no more about the azimuths than a
// NaN.
TEST(V6, SpinAzimuthsWithoutTheMissingReturns) {
  std::mt19937 rng(85);
  const uint32_t width = 1024, height = 16;
  const auto input_of = [&](const std::vector<OusterPoint>& points) {
    return detail::V6SpinInput{
        reinterpret_cast<const uint8_t*>(points.data()),
        sizeof(OusterPoint),
        {0, 4, 8},
        {1000.0, 1000.0, 1000.0},
        width,
        height,
        {}};
  };
  detail::V6SpinModel still;
  ASSERT_TRUE(detail::FitV6SpinModel(input_of(spinningScan(width, height, 0.0f, rng)), still));
  still.centre[0] = 2000 << 12;  // 2 m
  for (const bool moves : {false, true}) {
    auto zeros = spinningScan(width, height, 0.0f, rng);
    for (auto& p : zeros) {
      if (p.x == 0.0f || rng() % 4 != 0) {  // columns with few points
        p.x = p.y = p.z = 0.0f;
      } else {
        p.x += 2.0f;
      }
    }
    auto nans = zeros;
    for (auto& p : nans) {
      if (p.x == 0.0f) {
        p.x = p.y = p.z = std::numeric_limits<float>::quiet_NaN();
      }
    }
    auto model = still;
    model.has_motion = moves;
    detail::setV6SpinMotion(model);
    auto expected = model;
    ASSERT_TRUE(detail::RefitV6SpinColumns(input_of(zeros), model));
    ASSERT_TRUE(detail::RefitV6SpinColumns(input_of(nans), expected));
    EXPECT_EQ(model.motion, expected.motion);
    EXPECT_EQ(model.cos, expected.cos);
    EXPECT_EQ(model.sin, expected.sin);
  }
}

// A cloud without rows whose ring field tells them, in chunks that start anywhere in a column.
TEST(V6, SpinModelOnRings) {
  std::mt19937 rng(41);
  for (const auto& rings : {ringsUp(32), ringsUp(5), interleavedRings(), ringsOfTwoBlocks(32)}) {
    for (const uint32_t drop : {0u, 100u, 10u}) {
      auto fired = firedScan(2100, rings, drop, rng);
      if (drop != 0) {
        fired.erase(fired.begin(), fired.begin() + 7);  // the cloud, too, starts within a firing
      }
      const size_t bytes = fired.size() * sizeof(OusterPoint);
      for (const FieldType type :
           {FieldType::UINT16, FieldType::UINT8, FieldType::INT8, FieldType::INT16, FieldType::INT32,
            FieldType::UINT32}) {
        auto points = fired;
        for (auto& p : points) {
          p.reflectivity = SizeOf(type) == 4 ? 0 : p.reflectivity;  // the upper half of such a ring
        }
        for (auto compression : {CompressionOption::NONE, CompressionOption::LZ4, CompressionOption::ZSTD}) {
          SCOPED_TRACE(
              std::to_string(rings.size()) + " rings from " + std::to_string(rings[0]) + " drop " +
              std::to_string(drop) + " type " + std::to_string(int(type)) + " compression " +
              std::to_string(int(compression)));
          auto fields = ousterFields(0.001f);
          fields[5].type = type;
          if (SizeOf(type) == 4) {
            fields.pop_back();
          }
          const auto info = makeInfo(fields, uint32_t(points.size()), 1, sizeof(OusterPoint), 6, compression);
          const auto standard = encode(info, points.data(), bytes);
          const auto spin = encodeBothWays([&] { return encode(info, points.data(), bytes, 1); });
          ASSERT_EQ(decodeBothWays(spin), decode(standard));
          const auto plain = withoutStage2(spin);
          const auto first = findSpinSection(plain.data(), plain.size(), points.size());
          ASSERT_TRUE(first.spin);
          ASSERT_NE(first.rings, 0);
          if (rings.size() == 32 && compression == CompressionOption::ZSTD) {
            EXPECT_LT(double(spin.size()), 0.9 * double(standard.size())) << spin.size() << " vs " << standard.size();
            EXPECT_EQ(plain[first.kind] & 12, 0);  // the frame of the sensor, and no motion
          }
        }
      }
    }
  }
}

// A ring of 8 bits has a V4 decoder, which the fields after it must not get when the spin section has the rings.
TEST(V6, SpinModelOnRingsBeforeOtherV4Fields) {
  struct Point {
    float x, y, z;
    uint8_t ring, tag;
    double time;
  };
  std::mt19937 rng(101);
  std::vector<Point> points;
  for (const auto& p : firedScan(1100, ringsUp(32), 0, rng)) {
    points.push_back({p.x, p.y, p.z, uint8_t(p.ring), uint8_t(rng()), 1.7e9 + 1e-6 * double(points.size())});
  }
  const size_t bytes = points.size() * sizeof(Point);
  for (const FieldType ring : {FieldType::UINT8, FieldType::INT8}) {
    for (const PointField& other :
         {PointField{"tag", offsetof(Point, tag), FieldType::UINT8, {}},
          PointField{"time", offsetof(Point, time), FieldType::FLOAT64, {}}}) {
      SCOPED_TRACE(other.name);
      const auto info = makeInfo(
          {{"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
           {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
           {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f},
           {"ring", offsetof(Point, ring), ring, {}},
           other},
          uint32_t(points.size()), 1, sizeof(Point), 6, CompressionOption::NONE);
      const auto encoded = encode(info, points.data(), bytes, 1);
      const auto plain = payload(encoded);
      ASSERT_EQ(plain[sizeof(uint32_t)], 2);
      ASSERT_NE(findSpinSection(plain.data(), plain.size(), points.size()).rings, 0);
      EXPECT_TRUE(decode(encoded) == decode(encode(info, points.data(), bytes)));
    }
  }
}

// Points of a firing that are swapped, but not in the part of the cloud that tells the places of the rings: the places
// are those of the model, but its columns are not.
TEST(V6, SpinModelOnRingsThatStepBack) {
  std::mt19937 rng(102);
  PointcloudEncoder encoder(
      makeInfo(ousterFields(0.001f), 2048 * 32, 1, sizeof(OusterPoint), 6, CompressionOption::NONE));
  encoder.setLidarModel(1);
  std::vector<uint8_t> encoded;
  for (const bool swapped : {false, true, false, true, true, true, true}) {
    auto points = firedScan(2048, interleavedRings(), 0, rng);
    for (size_t i = detail::kPointsPerChunk; swapped && i < points.size(); i += 2) {
      std::swap(points[i], points[i + 1]);
    }
    const size_t bytes = points.size() * sizeof(OusterPoint);
    encoder.encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
    std::vector<uint8_t> decoded;
    EXPECT_NO_THROW(decoded = decode(encoded));
    EXPECT_TRUE(decoded == decode(encode(encoder.getEncodingInfo(), points.data(), bytes)));
  }
  EXPECT_EQ(payload(encoded)[sizeof(uint32_t)], 2);  // with a model of its own in the end
}

// The places of the rings, and the columns that they give: those of the firings, for each ring from some firing on.
TEST(V6, RingPlacesAndColumns) {
  std::mt19937 rng(90);
  std::vector<uint32_t> any(128);
  std::iota(any.begin(), any.end(), 0);
  std::shuffle(any.begin(), any.end(), rng);
  const std::vector<uint32_t> orders[] = {ringsUp(32), interleavedRings(), ringsOfTwoBlocks(16), any, {}};
  for (const auto& rings : orders) {  // none: two sensors
    for (const uint32_t drop : {0u, 100u, 10u, 3u}) {
      for (const size_t start : {0, 11}) {
        SCOPED_TRACE(std::to_string(rings.size()) + " rings, drop " + std::to_string(drop));
        auto points = rings.empty() ? twoSensorsScan(1200, drop, rng) : firedScan(1200, rings, drop, rng);
        points.erase(points.begin(), points.begin() + std::ptrdiff_t(start));
        const size_t n = points.size(), height = rings.empty() ? 64 : rings.size();
        detail::V6RingGrid grid;
        grid.row.assign(n + 4, 0);
        for (size_t i = 0; i < n; ++i) {
          grid.row[i] = points[i].ring;
        }
        grid.setPlaces(detail::findRingPlaces({grid.row.data(), n}, height), rings.empty() ? 16 : 0);
        ASSERT_EQ(grid.places[points[0].ring], 0);
        const auto [low, high] = grid.findColumns(n, 0);
        EXPECT_NEAR(high - low, 1200, 2);
        std::vector<std::map<int, size_t>> offsets(height);  // of the columns from the firings
        int32_t column = 0, lowest = 0, highest = 0;
        for (size_t i = 0; i < n; ++i) {
          if (i > 0) {  // the rule, point by point
            const int32_t step = grid.places[points[i].ring] - grid.places[points[i - 1].ring];
            column += step <= -grid.back_step ? 1 : step >= int32_t(height) - grid.back_step ? -1 : 0;
          }
          ASSERT_EQ(grid.column[i], column) << i;
          lowest = std::min(lowest, column), highest = std::max(highest, column);
          ++offsets[points[i].ring][column - int(points[i].t / 48828)];
        }
        EXPECT_EQ(low, lowest);
        EXPECT_EQ(high, highest);
        size_t off = 0;
        for (const auto& of_ring : offsets) {
          size_t all = 0, most = 0;
          for (const auto& [offset, count] : of_ring) {
            all += count, most = std::max(most, count);
          }
          off += all - most;
        }
        EXPECT_EQ(off, 0) << "of " << n;
      }
    }
  }
}

// Two sensors in one cloud, in the order of times that are a little off, through the encoder; the places stay when the
// next clouds start with another ring.
TEST(V6, SpinModelOnRingsOfTwoSensors) {
  std::mt19937 rng(91);
  PointcloudEncoderCache cache;
  std::vector<uint8_t> places;
  for (int cloud = 0; cloud < 4; ++cloud) {
    SCOPED_TRACE(cloud);
    auto points = twoSensorsScan(1100, cloud % 2 == 0 ? 100 : 10, rng);
    points.erase(points.begin(), points.begin() + 5 * cloud);
    const size_t bytes = points.size() * sizeof(OusterPoint);
    const auto info =
        makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
    const auto standard = encode(info, points.data(), bytes);
    const auto fresh = encodeBothWays([&] { return encode(info, points.data(), bytes, 1); });
    ASSERT_EQ(decodeBothWays(fresh), decode(standard));
    std::vector<uint8_t> kept;
    cache.get(info, 1).encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), kept);
    ASSERT_EQ(decodeBothWays(kept), decode(standard));
    const auto plain = withoutStage2(fresh);
    const auto first = findSpinSection(plain.data(), plain.size(), points.size());
    ASSERT_TRUE(first.spin);
    ASSERT_NE(first.places, 0);
    EXPECT_EQ(plain[first.places], 16);  // the step back
    EXPECT_LT(double(fresh.size()), 0.95 * double(standard.size()));
  }
}

// The table of the places: how far they may go back, then a permutation.
TEST(V6, SpinModelWithMalformedPlacesThrows) {
  std::mt19937 rng(92);
  const auto points = firedScan(1000, interleavedRings(), 0, rng);  // one chunk
  const auto info =
      makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
  const auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 1);
  const size_t body = encoded.size() - payload(encoded).size();
  const auto first = findSpinSection(encoded.data() + body, encoded.size() - body, points.size());
  ASSERT_NE(first.places, 0);
  const size_t at = body + first.places;
  ASSERT_EQ(encoded[at], 0);
  EXPECT_NO_THROW(decode(encoded));
  const auto expect_throws = [&](size_t where, uint8_t value) {
    auto changed = encoded;
    changed[where] = value;
    expectBothThrow([&] { decode(changed); }, std::to_string(where - at) + " " + std::to_string(value));
  };
  expect_throws(at, 32);
  expect_throws(at, 255);
  for (const size_t k : {1, 2, 32}) {
    expect_throws(at + k, 32);
    expect_throws(at + k, 127);
    expect_throws(at + k, encoded[at + (k == 5 ? 6 : 5)]);  // twice the same
  }
  expect_throws(at, 31);  // nearly every step up is then one back: columns before the first
  expect_throws(body + first.kind, encoded[body + first.kind] & ~16);  // the places are then read as distances

  const auto organized = spinningScan(1000, 32, 0.0f, rng);
  auto without_rings = encode(
      makeInfo(ousterFields(0.001f), 1000, 32, sizeof(OusterPoint), 6, CompressionOption::NONE), organized.data(),
      organized.size() * sizeof(OusterPoint), 1);
  const auto section = findSpinSection(without_rings.data() + body, without_rings.size() - body, organized.size());
  ASSERT_TRUE(section.spin);
  without_rings[body + section.kind] |= 16;
  EXPECT_THROW(decode(without_rings), std::runtime_error);
}

// The same grid of columns and rings, in clouds with one chunk and with two.
TEST(V6, SpinModelOnRingsWithAnotherNumberOfChunks) {
  std::mt19937 rng(80);
  const auto all = firedScan(1040, ringsUp(32), 0, rng);
  std::vector<OusterPoint> fewer;
  for (size_t i = 0; i < all.size(); ++i) {
    if (i % 64 != 5) {
      fewer.push_back(all[i]);
    }
  }
  ASSERT_LE(fewer.size(), detail::kPointsPerChunk);
  ASSERT_GT(all.size(), detail::kPointsPerChunk);
  PointcloudEncoderCache cache;
  for (const std::vector<OusterPoint>* points : {&std::as_const(fewer), &all, &std::as_const(fewer), &all}) {
    const size_t bytes = points->size() * sizeof(OusterPoint);
    const auto info =
        makeInfo(ousterFields(0.001f), uint32_t(points->size()), 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
    std::vector<uint8_t> encoded;
    cache.get(info, 1).encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points->data()), bytes), encoded);
    EXPECT_EQ(payload(encoded)[sizeof(uint32_t)], 2);
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points->data(), bytes)));
  }
}

// A header that puts two coordinates at the same offset: the last of x, y, z stays, whatever the axis of the model. A
// ring field that shares bytes with a coordinate or with the distances is rejected.
TEST(V6, SpinModelWithFieldsThatOverlap) {
  std::mt19937 rng(81);
  for (const size_t axis : {0, 1, 2}) {
    for (const bool rings : {false, true}) {
      SCOPED_TRACE("axis " + std::to_string(axis) + (rings ? " rings" : ""));
      const auto points =
          mountedScan(rings ? firedScan(1000, ringsUp(32), 0, rng) : spinningScan(1000, 32, 0.0f, rng), axis);
      const auto info = makeInfo(
          ousterFields(0.001f), rings ? uint32_t(points.size()) : 1000, rings ? 1 : 32, sizeof(OusterPoint), 6,
          CompressionOption::NONE);
      const auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 1);
      ConstBufferView view(encoded.data(), encoded.size());
      const EncodingInfo header = DecodeHeader(view);
      ASSERT_EQ(view.data()[sizeof(uint32_t)], 2);
      const auto decode_with = [&](size_t field, uint32_t offset, bool blocks) {
        auto changed = header;
        changed.fields[field].offset = offset;
        std::vector<uint8_t> out;
        const BlockSwitch use(detail::g_block_decoders, blocks);
        PointcloudDecoder().decode(changed, view, out);
        return out;
      };
      for (const auto& [field, offset] : {std::pair{1, 0}, {2, 0}, {2, 4}, {0, 6}}) {
        EXPECT_EQ(
            decode_with(size_t(field), uint32_t(offset), true), decode_with(size_t(field), uint32_t(offset), false))
            << field << " at " << offset;
      }
      for (const uint32_t offset : {0u, 5u, 10u}) {
        for (const bool blocks : {true, false}) {
          if (rings) {
            EXPECT_THROW(decode_with(5, offset, blocks), std::runtime_error) << offset;
          }
        }
      }
    }
  }
}

// The highest ring often has no return at all: it is still the same sensor.
TEST(V6, SpinModelOnRingsWithoutTheHighest) {
  std::mt19937 rng(82);
  for (const uint32_t spare : {0u, 1u}) {  // columns more in every cloud: the azimuths are fitted again
    PointcloudEncoderCache cache;
    for (uint32_t cloud = 0; cloud < 6; ++cloud) {
      SCOPED_TRACE(cloud);
      auto points = firedScan(1000 + cloud * spare, ringsUp(32), 0, rng);
      if (cloud % 2 == 1) {
        std::erase_if(points, [](const OusterPoint& p) { return p.ring >= 30; });
      }
      const size_t bytes = points.size() * sizeof(OusterPoint);
      const auto info =
          makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
      std::vector<uint8_t> encoded;
      cache.get(info, 1).encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
      EXPECT_EQ(payload(encoded)[sizeof(uint32_t)], 2);
      ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
    }
  }
}

// One encoder for organized clouds and clouds in firing order: each is as small as from an encoder of its own.
TEST(V6, SpinModelOnRingsAfterOrganizedClouds) {
  std::mt19937 rng(83);
  auto fields = ousterFields(0.001f);
  fields[4].name = "range";
  const uint32_t width = 1000;
  const auto scan = smoothScanWithRange(width, 32, rng);
  std::vector<OusterPoint> fired;
  for (uint32_t c = 0; c < width; ++c) {
    for (uint32_t r = 0; r < 32; ++r) {
      fired.push_back(scan[r * width + c]);
    }
  }
  for (const bool organized_first : {true, false}) {
    for (const int level : {1, 2}) {
      PointcloudEncoderCache cache;
      for (int cloud = 0; cloud < 12; ++cloud) {
        const bool organized = (cloud < 6) == organized_first;
        SCOPED_TRACE(std::to_string(cloud) + (organized ? " organized" : " fired") + " level " + std::to_string(level));
        const auto& points = organized ? scan : fired;
        const size_t bytes = points.size() * sizeof(OusterPoint);
        const auto info = makeInfo(
            fields, organized ? width : uint32_t(points.size()), organized ? 32 : 1, sizeof(OusterPoint), 6,
            CompressionOption::ZSTD);
        std::vector<uint8_t> encoded;
        cache.get(info, level).encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
        ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
        // the first cloud after the change has the standard predictors: a new model waits for the next
        const auto fresh = encode(info, points.data(), bytes, cloud == 6 ? 0 : level);
        EXPECT_LT(double(encoded.size()), 1.01 * double(fresh.size())) << encoded.size() << " vs " << fresh.size();
      }
    }
  }
}

// A chunk without any return has no use for the model: the first chunk that has points stores it.
TEST(V6, SpinModelNotInAChunkWithoutPoints) {
  std::mt19937 rng(86);
  const uint32_t width = 1024, height = 96;  // three chunks
  const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::NONE);
  PointcloudEncoder encoder(info);
  encoder.setLidarModel(1);
  for (const int empty : {-1, 0, 1, -1}) {
    SCOPED_TRACE(empty);
    auto points = spinningScan(width, height, 0.0f, rng);
    for (size_t i = 0; empty >= 0 && i < detail::kPointsPerChunk; ++i) {
      auto& p = points[size_t(empty) * detail::kPointsPerChunk + i];
      p.x = p.y = p.z = 0.0f;
    }
    const size_t bytes = points.size() * sizeof(OusterPoint);
    std::vector<uint8_t> encoded;
    encoder.encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
    const auto chunks = payload(encoded);
    bool stored = false;
    for (size_t at = 0, k = 0; at < chunks.size(); ++k) {
      EXPECT_EQ(chunks[at + 4], int(k) == empty ? 1 : 2) << k;
      if (chunks[at + 4] == 2) {
        EXPECT_EQ(chunks[at + 4 + 5 + detail::kPointsPerChunk / 8 + 1] & 1, stored ? 0 : 1) << k;  // the flags
        stored = true;
      }
      uint32_t size = 0;
      std::memcpy(&size, &chunks[at], sizeof(size));
      at += sizeof(size) + size;
    }
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
  }
}

// The range field gives the distances of the sensor, but its model has no other frame and no motion: when most points
// are off it, the distances come from the points as without the field.
TEST(V6, SpinModelWithARangeFieldInAnotherFrame) {
  std::mt19937 rng(87);
  const uint32_t width = 1024, height = 32;
  auto fields = ousterFields(0.001f);
  fields[4].name = "range";
  const auto info = makeInfo(fields, width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  const auto still = smoothScanWithRange(width, height, rng);
  for (const double speed : {0.0, 0.02, 0.1, 1.0}) {
    for (const bool mounted : {false, true}) {
      SCOPED_TRACE(std::to_string(speed) + (mounted ? " mounted" : ""));
      const auto moved = movedScan(still, width, 0, speed);
      const auto points = mounted ? mountedScan(moved, 1) : moved;
      const size_t bytes = points.size() * sizeof(OusterPoint);
      const auto one = encode(info, points.data(), bytes, 1), two = encode(info, points.data(), bytes, 2);
      EXPECT_LT(double(two.size()), 1.01 * double(one.size())) << two.size() << " vs " << one.size();
      ASSERT_EQ(decodeBothWays(two), decode(encode(info, points.data(), bytes)));
    }
  }
}

// A field that is 0 where there is no return, in a cloud whose probe for the coding of the columns has none of these
// points: that coding, tried against the one of the distances of the model, is measured with the zeros it has to code.
TEST(V6, ColumnTriedAsTheDistancesWithItsZeros) {
  std::mt19937 rng(29);
  const uint32_t width = 1024, height = 128;
  auto points = smoothScanWithRange(width, height, rng);
  for (size_t i = 0; i < points.size(); ++i) {
    const size_t row = i / width;
    const bool probed = (row >= 27 && row < 37) || (row >= 91 && row < 101);
    auto& p = points[i];
    if (probed && p.x == 0.0f) {
      p = points[i - 1];
    } else if (!probed && rng() % 100 < 40) {
      p.x = p.y = p.z = 0.0f, p.t = 0;
    }
    if (p.x != 0.0f) {  // the same noise of 8 bits in every row
      p.t = 1000000 + (uint32_t(i % width) * 2654435761u >> 24);
    }
  }
  const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  const size_t bytes = points.size() * sizeof(OusterPoint);
  const auto encoded = encode(info, points.data(), bytes, 1);
  EXPECT_LT(encoded.size(), 550000);  // 589582 with the values that the zeros had for the coding tried before
  ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
}

// A sensor that moves during its turn, in firing order and row by row.
TEST(V6, SpinModelWithMotion) {
  std::mt19937 rng(45);
  const uint32_t width = 1100;
  for (const size_t rings : {size_t(32), size_t(33), size_t(0)}) {  // up, interleaved, row by row
    const auto order = rings == 33 ? interleavedRings() : ringsUp(32);
    const auto still = rings == 0 ? spinningScan(width, 32, 0.0f, rng) : firedScan(width, order, 0, rng);
    const auto points = movedScan(still, width, rings == 0 ? 0 : 32, 1.0);
    const size_t bytes = points.size() * sizeof(OusterPoint);
    for (const float resolution : {0.001f, 0.02f}) {
      for (auto compression : {CompressionOption::NONE, CompressionOption::LZ4, CompressionOption::ZSTD}) {
        SCOPED_TRACE(
            std::to_string(rings) + " rings, resolution " + std::to_string(resolution) + " compression " +
            std::to_string(int(compression)));
        const auto info = makeInfo(
            ousterFields(resolution), rings == 0 ? width : uint32_t(points.size()), rings == 0 ? 32 : 1,
            sizeof(OusterPoint), 6, compression);
        const auto standard = encode(info, points.data(), bytes);
        const auto spin = encodeBothWays([&] { return encode(info, points.data(), bytes, 1); });
        ASSERT_EQ(decodeBothWays(spin), decode(standard));
        if (compression == CompressionOption::ZSTD) {
          EXPECT_LT(double(spin.size()), 0.9 * double(standard.size())) << spin.size() << " vs " << standard.size();
          const auto plain = withoutStage2(spin);
          const auto first = findSpinSection(plain.data(), plain.size(), points.size());
          ASSERT_TRUE(first.spin);
          EXPECT_EQ(plain[first.kind] & 12, 12);  // smaller than with a model that does not move
        }
      }
    }
  }
}

// A sensor that is mounted along another axis and away from the origin of the frame of the cloud, which may move too.
TEST(V6, SpinModelInAnotherFrame) {
  std::mt19937 rng(48);
  const uint32_t width = 1100;
  for (const size_t axis : {0, 1, 2}) {
    for (const bool rings : {false, true}) {
      for (const bool moves : {false, true}) {
        const auto still = rings ? firedScan(width, ringsUp(32), 0, rng) : spinningScan(width, 32, 0.0f, rng);
        const auto points = mountedScan(moves ? movedScan(still, width, rings ? 32 : 0, 1.0) : still, axis);
        const size_t bytes = points.size() * sizeof(OusterPoint);
        for (auto compression : {CompressionOption::NONE, CompressionOption::ZSTD}) {
          SCOPED_TRACE(
              "axis " + std::to_string(axis) + (rings ? " rings" : "") + (moves ? " moves" : "") + " compression " +
              std::to_string(int(compression)));
          const auto info = makeInfo(
              ousterFields(0.001f), rings ? uint32_t(points.size()) : width, rings ? 1 : 32, sizeof(OusterPoint), 6,
              compression);
          const auto standard = encode(info, points.data(), bytes);
          const auto spin = encodeBothWays([&] { return encode(info, points.data(), bytes, 1); });
          ASSERT_EQ(decodeBothWays(spin), decode(standard));
          if (compression == CompressionOption::ZSTD) {
            EXPECT_LT(double(spin.size()), 0.9 * double(standard.size())) << spin.size() << " vs " << standard.size();
            const auto plain = withoutStage2(spin);
            const auto first = findSpinSection(plain.data(), plain.size(), points.size());
            ASSERT_TRUE(first.spin);
            EXPECT_EQ(plain[first.kind] & 12, moves ? 12 : 4);
            EXPECT_EQ(plain[first.frame], axis);
          }
        }
      }
    }
  }
}

// Clouds of a sensor on a vehicle, whose speed and number of columns change: the rows stay, the motion is found again.
TEST(V6, SpinModelWithAnotherMotionInEveryCloud) {
  std::mt19937 rng(46);
  PointcloudEncoderCache cache;
  for (uint32_t cloud = 0; cloud < 20; ++cloud) {
    SCOPED_TRACE(cloud);
    const uint32_t width = 1000 + cloud * 7 % 5;
    const auto points = movedScan(firedScan(width, ringsUp(32), 0, rng), width, 32, 1.0 + 0.1 * double(cloud % 13));
    const size_t bytes = points.size() * sizeof(OusterPoint);
    const auto info =
        makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
    std::vector<uint8_t> encoded;
    cache.get(info, 1).encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
    const auto fresh = encode(info, points.data(), bytes, 1);
    EXPECT_LT(double(encoded.size()), 1.02 * double(fresh.size())) << encoded.size() << " vs " << fresh.size();
  }
}

// A vehicle that stands still for some clouds: the model keeps its motion, and finds it again when the vehicle moves.
TEST(V6, SpinModelOfAVehicleThatStops) {
  std::mt19937 rng(89);
  PointcloudEncoderCache cache;
  const uint32_t width = 1000;
  for (int cloud = 0; cloud < 16; ++cloud) {
    SCOPED_TRACE(cloud);
    const bool stopped = cloud >= 4 && cloud < 9;
    const auto points = movedScan(firedScan(width, ringsUp(32), 0, rng), width, 32, stopped ? 0.0 : 1.0);
    const size_t bytes = points.size() * sizeof(OusterPoint);
    const auto info =
        makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
    std::vector<uint8_t> encoded;
    cache.get(info, 1).encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
    const auto plain = withoutStage2(encoded);
    const auto first = findSpinSection(plain.data(), plain.size(), points.size());
    if (cloud == 4) {
      continue;  // the first other motion: until now it was the same in every cloud, and was not fitted again
    }
    ASSERT_TRUE(first.spin);
    EXPECT_EQ(plain[first.kind] & 12, 12);
    EXPECT_LT(double(encoded.size()), 1.03 * double(encode(info, points.data(), bytes, 1).size()));
  }
}

TEST(V6, SpinModelWithMalformedFrameThrows) {
  std::mt19937 rng(47);
  const auto points = movedScan(firedScan(1000, ringsUp(32), 0, rng), 1000, 32, 1.0);  // one chunk
  const auto info =
      makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
  const auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 1);
  const size_t body = encoded.size() - payload(encoded).size();
  const auto first = findSpinSection(encoded.data() + body, encoded.size() - body, points.size());
  ASSERT_TRUE(first.spin);
  const size_t kind = body + first.kind;
  ASSERT_EQ(encoded[kind] & 12, 12);
  for (const auto& [at, value] :
       {std::pair{kind, encoded[kind] & ~4},
        {kind, encoded[kind] | 32},
        {body + first.frame, 3},
        {body + first.frame, 255}}) {
    auto changed = encoded;
    changed[at] = uint8_t(value);
    EXPECT_THROW(decode(changed), std::runtime_error) << at - kind << " " << value;
  }
  size_t at = body + first.frame + 1;
  for (int k = 0; k < 10; ++k) {  // each of the numbers just within its limit, and just beyond
    int64_t old = 0;
    const size_t old_size = decodeVarint(encoded.data() + at, encoded.size() - at, old);
    const uint8_t fraction = encoded[kind - 4];
    const int64_t limit = k < 6 ? int64_t{1} << (38 - fraction) : int64_t{1} << 25;
    for (const int64_t value : {limit, -limit, limit + 1, -limit - 1, std::numeric_limits<int64_t>::max()}) {
      uint8_t bytes[kMaxVarintBytes];
      const size_t size = encodeVarint64(value, bytes);
      auto changed = encoded;
      changed.erase(changed.begin() + std::ptrdiff_t(at), changed.begin() + std::ptrdiff_t(at + old_size));
      changed.insert(changed.begin() + std::ptrdiff_t(at), bytes, bytes + size);
      uint32_t chunk_size = 0;
      std::memcpy(&chunk_size, changed.data() + body, sizeof(chunk_size));
      chunk_size += uint32_t(size) - uint32_t(old_size);
      std::memcpy(changed.data() + body, &chunk_size, sizeof(chunk_size));
      if (std::abs(value) <= limit) {
        EXPECT_NO_THROW(decodeBothWays(changed)) << k << " " << value;
      } else {
        EXPECT_THROW(decode(changed), std::runtime_error) << k << " " << value;
      }
    }
    at += old_size;
  }
}

// One encoder for more clouds than between two probes: the lag, which Median needs for the distances of this smooth
// scene, is found again while the model stays.
TEST(V6, SpinModelOnRingsKeptAcrossProbes) {
  std::mt19937 rng(42);
  const auto info = makeInfo(ousterFields(0.001f), 1000 * 32, 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  PointcloudEncoder encoder(info);
  encoder.setLidarModel(1);
  for (int cloud = 0; cloud < 40; ++cloud) {
    SCOPED_TRACE(cloud);
    std::vector<OusterPoint> points;
    for (int c = 0; c < 1000; ++c) {
      for (int r = 0; r < 32; ++r) {
        const double el = 0.4 - 0.025 * r, az = 0.3 - 6.283185307179586 * c / 1000.0;
        const double range = 12.0 + 3.0 * std::sin(0.02 * c) + 4.0 * std::sin(0.9 * r) + 0.001 * double(rng() % 8);
        OusterPoint p{};
        p.x = float(range * std::cos(el) * std::cos(az)), p.y = float(range * std::cos(el) * std::sin(az));
        p.z = float(range * std::sin(el));
        p.intensity = float(40 + 3 * (r % 5) + int(rng() % 3));
        p.t = uint32_t(c * 48828 + r * 100);
        p.ring = uint16_t(r);
        points.push_back(p);
      }
    }
    const size_t bytes = points.size() * sizeof(OusterPoint);
    std::vector<uint8_t> encoded;
    encoder.encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), bytes), encoded);
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
    EXPECT_LT(double(encoded.size()), 1.03 * double(encode(info, points.data(), bytes, 1).size()));
  }
}

// Rings that give no grid, or that are out of range: coded as without the model.
TEST(V6, SpinModelOnRingsFallsBack) {
  std::mt19937 rng(43);
  const auto good = firedScan(1100, ringsUp(32), 0, rng);
  const std::function<void(std::vector<OusterPoint>&)> changes[] = {
      [&](auto& points) { std::shuffle(points.begin(), points.end(), rng); },
      [&](auto& points) { points[points.size() - 1].ring = 1024; },
      [&](auto& points) {
        for (auto& p : points) {
          p.ring = 7;
        }
      }};
  for (size_t k = 0; k < std::size(changes); ++k) {
    SCOPED_TRACE(k);
    auto points = good;
    changes[k](points);
    const size_t bytes = points.size() * sizeof(OusterPoint);
    const auto info =
        makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
    const auto encoded = encode(info, points.data(), bytes, 1);
    EXPECT_EQ(payload(encoded)[sizeof(uint32_t)], 1);  // the geometry mode of the first chunk: no model
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), bytes)));
  }
}

// Rings that are floats with a resolution, as in nuScenes: the quantized values are the rows, when all are rings.
TEST(V6, SpinModelOnRingsThatAreFloats) {
  std::mt19937 rng(43);
  const auto scan = firedScan(1100, ringsUp(32), 30, rng);
  struct Case {
    float resolution, one_ring;  // the last ring is replaced, unless it is 0
    bool model;
  };
  for (const Case& c :
       {Case{1.0f, 0.0f, true},
        {0.5f, 0.0f, true},
        {1.0f, -1.0f, false},
        {1.0f, 1024.0f, false},
        {1.0f, 1e30f, false},
        {1.0f, std::numeric_limits<float>::quiet_NaN(), false}}) {
    SCOPED_TRACE(std::to_string(c.resolution) + " " + std::to_string(c.one_ring));
    std::vector<std::array<float, 4>> points;
    for (const auto& p : scan) {
      points.push_back({p.x, p.y, p.z, float(p.ring) * c.resolution});
    }
    if (c.one_ring != 0.0f) {
      points.back()[3] = c.one_ring;
    }
    const auto info = makeInfo(
        {{"x", 0, FieldType::FLOAT32, 0.001f},
         {"y", 4, FieldType::FLOAT32, 0.001f},
         {"z", 8, FieldType::FLOAT32, 0.001f},
         {"ring", 12, FieldType::FLOAT32, c.resolution}},
        uint32_t(points.size()), 1, 16, 6, CompressionOption::NONE);
    const auto encoded = encodeBothWays([&] { return encode(info, points.data(), points.size() * 16, 1); });
    ASSERT_EQ(payload(encoded)[sizeof(uint32_t)], c.model ? 2 : 1);  // the geometry mode of the first chunk
    if (c.model) {
      const auto plain = payload(encoded);
      EXPECT_NE(findSpinSection(plain.data(), plain.size(), points.size()).rings, 0);
    }
    ASSERT_EQ(decodeBothWays(encoded), decode(encode(info, points.data(), points.size() * 16)));
  }
}

// The head of the rings in a spin section: field, predictor, first column.
TEST(V6, SpinSectionWithMalformedRingsThrows) {
  std::mt19937 rng(44);
  const auto points = firedScan(1000, ringsUp(32), 0, rng);  // one chunk
  const auto info =
      makeInfo(ousterFields(0.001f), uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
  const auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 1);
  const size_t mode = encoded.size() - payload(encoded).size() + sizeof(uint32_t);
  ASSERT_EQ(encoded[mode], 2);
  // mode, predictor, lag, mask kind, mask, linked field, flags
  const size_t lag_bytes = (encoded[mode + 2] & 0x80) ? 2 : 1;
  const size_t flags = mode + 2 + lag_bytes + 1 + points.size() / 8 + 1;
  ASSERT_EQ(encoded[flags] & 5, 5);
  ASSERT_EQ(encoded[flags + 1], 6);  // 1 + the index of the field
  EXPECT_NO_THROW(decode(encoded));
  const auto expect_throws = [&](size_t at, std::initializer_list<uint8_t> values) {
    auto changed = encoded;
    std::copy(values.begin(), values.end(), changed.begin() + std::ptrdiff_t(at));
    expectBothThrow([&] { decode(changed); }, std::to_string(at - flags) + " " + std::to_string(*values.begin()));
  };
  for (const uint8_t field : {0, 1, 3, 8, 255}) {
    expect_throws(flags + 1, {field});
  }
  for (const uint8_t predictor : {4, 8, 255}) {
    expect_throws(flags + 2, {predictor});
  }
  expect_throws(flags + 3, {127});         // the columns end after those of the model
  expect_throws(flags + 4, {0x80, 0x20});  // a residual of 2047: a ring beyond 1023
}

// The rows come from the rings in all the chunks with the model, or in none: here the second chunk has the same rings
// in a column section instead.
TEST(V6, SpinSectionsWithAndWithoutRingsThrow) {
  std::mt19937 rng(103);
  const auto points = firedScan(2048, ringsUp(32), 0, rng);  // two chunks
  std::vector<PointField> fields = ousterFields(0.001f);
  fields = {fields[0], fields[1], fields[2], fields[5]};
  const auto info = makeInfo(fields, uint32_t(points.size()), 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
  const auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 1);
  const auto chunks = payload(encoded);
  uint32_t first_size = 0;
  std::memcpy(&first_size, chunks.data(), sizeof(first_size));
  const size_t start = encoded.size() - chunks.size() + sizeof(uint32_t) + first_size;  // of the second chunk
  ConstBufferView view(encoded.data() + start, encoded.size() - start);
  const auto at = [&] { return encoded.size() - view.size(); };
  view.trim_front(sizeof(uint32_t));
  ASSERT_EQ(view.data()[0], 2);
  view.trim_front(2);
  detail::readUVarint(view);                                                         // the lag
  view.trim_front(1 + (view.data()[0] != 0 ? detail::kPointsPerChunk / 8 : 0) + 1);  // the mask, the linked field
  const size_t flags = at();
  ASSERT_EQ(encoded[flags] & 5, 4);
  const uint8_t predictor = encoded[flags + 2];
  view.trim_front(3);
  detail::readUVarint(view);  // the first column
  const size_t rings = at();
  for (size_t i = 0; i < detail::kPointsPerChunk; ++i) {
    int64_t value = 0;
    view.trim_front(decodeVarint(view.data(), view.size(), value));
  }
  const auto stream = encoded.begin() + std::ptrdiff_t(rings), stream_end = encoded.begin() + std::ptrdiff_t(at());
  ASSERT_EQ(encoded.back(), 0);  // no listed fields

  std::vector<uint8_t> changed(encoded.begin(), encoded.begin() + std::ptrdiff_t(flags));
  changed.push_back(encoded[flags] & ~4);
  changed.insert(changed.end(), stream_end, encoded.end() - 1);
  changed.insert(changed.end(), {1, 3, predictor});  // listed: field 3; its section
  changed.insert(changed.end(), stream, stream_end);
  const auto size = uint32_t(changed.size() - start - sizeof(uint32_t));
  std::memcpy(changed.data() + start, &size, sizeof(size));
  EXPECT_NO_THROW(decode(encoded));
  expectBothThrow([&] { decode(changed); }, "without rings");
}

// With a lag of 0 a point would be its own neighbour, which is whatever the previous cloud left in the buffer.
TEST(V6, SpinSectionWithLagZeroThrows) {
  std::mt19937 rng(33);
  const auto points = spinningScan(1024, 16, 0.0f, rng);
  const auto info = makeInfo(ousterFields(0.001f), 1024, 16, sizeof(OusterPoint), 6, CompressionOption::NONE);
  auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 2);
  const size_t mode = encoded.size() - payload(encoded).size() + sizeof(uint32_t);
  ASSERT_EQ(encoded[mode], 2);
  ASSERT_EQ(encoded[mode + 2] | (encoded[mode + 3] << 8), 0x0880);  // the lag, 1024
  encoded[mode + 3] = 0;
  for (const uint8_t predictor : {1, 2}) {  // LagK, Median
    encoded[mode + 1] = predictor;
    expectBothThrow([&] { decode(encoded); }, "predictor " + std::to_string(predictor));
  }
}

// The same for the geometry of version 6.
TEST(V6, GeometryWithLagZeroThrows) {
  std::mt19937 rng(88);
  const auto points = organizedScan(256, 16, rng);
  const auto info = makeInfo(ousterFields(0.001f), 256, 16, sizeof(OusterPoint), 6, CompressionOption::NONE);
  auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint));
  const size_t mode = encoded.size() - payload(encoded).size() + sizeof(uint32_t);
  ASSERT_EQ(encoded[mode], 1);
  ASSERT_EQ(encoded[mode + 2] | (encoded[mode + 3] << 8), 0x0280);  // the lag, 256
  encoded[mode + 3] = 0;
  for (const uint8_t predictor : {1, 2}) {  // LagK, Median
    encoded[mode + 1] = predictor;
    expectBothThrow([&] { decode(encoded); }, "predictor " + std::to_string(predictor));
  }
}

// The bits of the flags that have no meaning yet are for later formats.
TEST(V6, SpinSectionWithReservedFlagsThrows) {
  std::mt19937 rng(35);
  const auto points = spinningScan(1024, 16, 0.0f, rng);
  const auto info = makeInfo(ousterFields(0.001f), 1024, 16, sizeof(OusterPoint), 6, CompressionOption::NONE);
  auto encoded = encode(info, points.data(), points.size() * sizeof(OusterPoint), 2);
  const size_t mode = encoded.size() - payload(encoded).size() + sizeof(uint32_t);
  // mode, predictor, lag (2 bytes), mask kind, mask, linked field, flags
  uint8_t& flags = encoded[mode + 5 + points.size() / 8 + 1];
  ASSERT_EQ(flags, 1);
  EXPECT_NO_THROW(decode(encoded));
  for (int bit = 3; bit < 8; ++bit) {  // bit 1: d as byte planes, bit 2: rows from the rings
    flags = uint8_t(1 | (1 << bit));
    EXPECT_THROW(decode(encoded), std::runtime_error) << bit;
  }
}

// The level belongs to the encoder. After a change of level nothing is left of the other one: the bytes are those
// of a new encoder, and a cache never hands out an encoder with another level.
TEST(V6, LidarModelLevelOfTheEncoder) {
  std::mt19937 rng(31);
  const uint32_t width = 1024, height = 64;
  const auto info = makeInfo(ousterFields(0.001f), width, height, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  PointcloudEncoder encoder(info);
  PointcloudEncoderCache cache;
  std::vector<uint8_t> out;
  for (const int level : {0, 2, 0, 1, 2, 0}) {
    for (int k = 0; k < 2; ++k) {
      SCOPED_TRACE("level " + std::to_string(level) + " cloud " + std::to_string(k));
      const auto points = spinningScan(width, height, 0.0f, rng);
      const size_t bytes = points.size() * sizeof(OusterPoint);
      const ConstBufferView view(reinterpret_cast<const uint8_t*>(points.data()), bytes);
      const auto fresh = encode(info, points.data(), bytes, level);
      encoder.setLidarModel(level);
      encoder.encode(view, out);
      if (k == 0) {
        ASSERT_EQ(out, fresh);
      }
      std::vector<uint8_t> from_cache;
      (level == 0 ? cache.get(info) : cache.get(info, level)).encode(view, from_cache);
      ASSERT_EQ(from_cache, out);
    }
  }
  EXPECT_THROW(encoder.setLidarModel(3), std::runtime_error);

  // The model is version 7: a cloud that claims version 6 cannot use it. Version 7 without the model is written as 6.
  const auto points = spinningScan(width, height, 0.0f, rng);
  const auto spin = encode(info, points.data(), points.size() * sizeof(OusterPoint), 2);
  const auto standard = encode(info, points.data(), points.size() * sizeof(OusterPoint));
  ConstBufferView view(spin.data(), spin.size());
  EncodingInfo header = DecodeHeader(view);
  EXPECT_EQ(header.version, 7);
  EXPECT_EQ(encode(header, points.data(), points.size() * sizeof(OusterPoint)), standard);
  std::vector<uint8_t> decoded;
  EXPECT_NO_THROW(PointcloudDecoder().decode(header, view, decoded));
  header.version = 6;
  EXPECT_THROW(PointcloudDecoder().decode(header, view, decoded), std::runtime_error);
  ConstBufferView standard_view(standard.data(), standard.size());
  EXPECT_EQ(DecodeHeader(standard_view).version, 6);

  auto old = info;
  old.version = 5;
  PointcloudEncoder old_encoder(old);
  EXPECT_NO_THROW(old_encoder.setLidarModel(0));
  EXPECT_THROW(old_encoder.setLidarModel(1), std::runtime_error);
}

TEST(V6, FiringOrderScanUsesTheLaserOneFiringBack) {
  std::mt19937 rng(2);
  const auto points = firingOrderScan(2000, 32, rng);  // 64000 points: two chunks
  const auto fields = ousterFields(0.001f);
  const uint32_t n = uint32_t(points.size());
  for (bool threads : {false, true}) {
    auto v5_info = makeInfo(fields, n, 1, sizeof(OusterPoint), 5, CompressionOption::ZSTD);
    auto v6_info = makeInfo(fields, n, 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
    v5_info.use_threads = v6_info.use_threads = threads;
    const auto v5 = encode(v5_info, points.data(), points.size() * sizeof(OusterPoint));
    const auto v6 = encode(v6_info, points.data(), points.size() * sizeof(OusterPoint));
    expectGeometryAndFields(points, decode(v6), decode(v5), 0.001f);
    // predicting from the same laser one firing back must beat the previous point by a wide margin
    EXPECT_LT(double(v6.size()), 0.8 * double(v5.size())) << "V6 " << v6.size() << " vs V5 " << v5.size();
  }
}

TEST(V6, NaNPointsPartialNaNAndHugeValues) {
  std::mt19937 rng(3);
  auto points = firingOrderScan(300, 16, rng);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (size_t i = 0; i < points.size(); i += 7) {
    points[i].x = points[i].y = points[i].z = nan;  // no-return points published as NaN
  }
  points[5].y = nan;  // one NaN axis
  points[6].z = nan;
  const auto fields = ousterFields(0.01f);
  const uint32_t n = uint32_t(points.size());
  for (auto compression : {CompressionOption::NONE, CompressionOption::ZSTD}) {
    const auto v5 = decode(encode(
        makeInfo(fields, n, 1, sizeof(OusterPoint), 5, compression), points.data(),
        points.size() * sizeof(OusterPoint)));
    const auto v6 = decode(encode(
        makeInfo(fields, n, 1, sizeof(OusterPoint), 6, compression), points.data(),
        points.size() * sizeof(OusterPoint)));
    expectGeometryAndFields(points, v6, v5, 0.01f);
  }

  // a value too large for the integer streams: that chunk stores its geometry raw, bit-exact
  auto huge = points;
  huge[10].x = 3.0e30f;
  huge[11].y = std::numeric_limits<float>::infinity();
  const auto encoded = encode(
      makeInfo(fields, n, 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD), huge.data(),
      huge.size() * sizeof(OusterPoint));
  const auto decoded = decode(encoded);
  for (size_t i = 0; i < huge.size(); ++i) {
    OusterPoint p;
    std::memcpy(&p, decoded.data() + i * sizeof(OusterPoint), sizeof(OusterPoint));
    ASSERT_EQ(std::memcmp(&p.x, &huge[i].x, 3 * sizeof(float)), 0) << i;
  }
}

TEST(V6, SmallCloudsAndMultiChunk) {
  std::mt19937 rng(4);
  const auto fields = ousterFields(0.001f);
  for (size_t count : {size_t(1), size_t(2), size_t(7), size_t(32768), size_t(32769), size_t(70001)}) {
    auto points = firingOrderScan(count / 32 + 1, 32, rng);
    points.resize(count);
    const uint32_t n = uint32_t(count);
    const auto v5 = decode(encode(
        makeInfo(fields, n, 1, sizeof(OusterPoint), 5, CompressionOption::ZSTD), points.data(),
        count * sizeof(OusterPoint)));
    const auto v6 = decode(encode(
        makeInfo(fields, n, 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD), points.data(),
        count * sizeof(OusterPoint)));
    expectGeometryAndFields(points, v6, v5, 0.001f);
  }
}

TEST(V6, OtherLayoutsFallBackOrRoundTrip) {
  // x, y, z only; packed 26-byte point with a FLOAT64 timestamp; no resolution (not V6: falls back)
#pragma pack(push, 1)
  struct Packed {
    float x, y, z, intensity;
    uint16_t ring;
    double timestamp;
  };
#pragma pack(pop)
  static_assert(sizeof(Packed) == 26);
  std::vector<Packed> points(5000);
  for (size_t i = 0; i < points.size(); ++i) {
    points[i] = {0.01f * float(i % 97), -0.02f * float(i % 31), 1.0f + 0.001f * float(i % 13),
                 float(i % 200) * 0.5f, uint16_t(i % 16),       1.7e9 + double(i) * 1e-5};
  }
  const std::vector<PointField> fields = {
      {"x", 0, FieldType::FLOAT32, 0.001f},          {"y", 4, FieldType::FLOAT32, 0.001f},
      {"z", 8, FieldType::FLOAT32, 0.001f},          {"intensity", 12, FieldType::FLOAT32, 0.5f},
      {"ring", 16, FieldType::UINT16, std::nullopt}, {"timestamp", 18, FieldType::FLOAT64, std::nullopt}};
  const uint32_t n = uint32_t(points.size());
  const auto v6 = decode(encode(
      makeInfo(fields, n, 1, sizeof(Packed), 6, CompressionOption::ZSTD), points.data(),
      points.size() * sizeof(Packed)));
  const auto v5 = decode(encode(
      makeInfo(fields, n, 1, sizeof(Packed), 5, CompressionOption::ZSTD), points.data(),
      points.size() * sizeof(Packed)));
  ASSERT_EQ(v6.size(), v5.size());
  for (size_t i = 0; i < points.size(); ++i) {
    Packed a, b;
    std::memcpy(&a, v6.data() + i * sizeof(Packed), sizeof(Packed));
    std::memcpy(&b, v5.data() + i * sizeof(Packed), sizeof(Packed));
    ASSERT_NEAR(a.x, points[i].x, 0.0006f);
    ASSERT_NEAR(a.z, points[i].z, 0.0006f);
    // copies: ASSERT_EQ binds references, and the members of a packed struct are not aligned
    ASSERT_EQ(float(a.intensity), float(b.intensity));
    ASSERT_EQ(uint16_t(a.ring), uint16_t(b.ring));
    ASSERT_EQ(double(a.timestamp), double(b.timestamp));
  }

  // lossless x, y, z: V6 does not apply, the cloud is encoded with the V5 / V4 codec and still decodes
  auto lossless = fields;
  for (auto& f : lossless) {
    f.resolution.reset();
  }
  auto info = makeInfo(lossless, n, 1, sizeof(Packed), 6, CompressionOption::ZSTD);
  info.encoding_opt = EncodingOptions::LOSSLESS;
  const auto decoded = decode(encode(info, points.data(), points.size() * sizeof(Packed)));
  ASSERT_EQ(std::memcmp(decoded.data(), points.data(), decoded.size()), 0);
}

TEST(V6, TruncatedOrCorruptedPayloadThrows) {
  std::mt19937 rng(5);
  const auto points = organizedScan(256, 16, rng);
  const auto fields = ousterFields(0.001f);
  const auto encoded = encode(
      makeInfo(fields, 256, 16, sizeof(OusterPoint), 6, CompressionOption::NONE), points.data(),
      points.size() * sizeof(OusterPoint));
  ConstBufferView view(encoded.data(), encoded.size());
  const EncodingInfo header = DecodeHeader(view);
  const size_t header_size = encoded.size() - view.size();
  for (size_t len = header_size; len < encoded.size(); len += 3) {
    std::vector<uint8_t> truncated(encoded.begin(), encoded.begin() + std::ptrdiff_t(len));
    std::vector<uint8_t> out(points.size() * sizeof(OusterPoint));
    EXPECT_THROW(
        PointcloudDecoder().decode(
            header, ConstBufferView(truncated.data() + header_size, len - header_size),
            BufferView(out.data(), out.size())),
        std::runtime_error)
        << len;
  }
  std::mt19937 flip(6);
  for (int it = 0; it < 2000; ++it) {
    auto mutated = encoded;
    mutated[header_size + flip() % (mutated.size() - header_size)] = uint8_t(flip());
    std::vector<uint8_t> out(points.size() * sizeof(OusterPoint));
    try {
      PointcloudDecoder().decode(
          header, ConstBufferView(mutated.data() + header_size, mutated.size() - header_size),
          BufferView(out.data(), out.size()));
    } catch (const std::runtime_error&) {}
  }
}

TEST(V6, FloatColumnsNaNFractionalAndHuge) {
  // intensity with a fractional resolution, some NaN, and (second cloud) one value too large to quantize
  std::mt19937 rng(7);
  auto points = firingOrderScan(500, 16, rng);
  for (size_t i = 0; i < points.size(); ++i) {
    points[i].intensity = (i % 11 == 0) ? std::numeric_limits<float>::quiet_NaN() : 0.37f * float(i % 400);
  }
  auto fields = ousterFields(0.001f);
  fields[3].resolution = 0.01f;
  const uint32_t n = uint32_t(points.size());
  for (bool huge : {false, true}) {
    auto cloud = points;
    if (huge) {
      cloud[100].intensity = 1.0e30f;
    }
    const auto decoded = decode(encode(
        makeInfo(fields, n, 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD), cloud.data(),
        cloud.size() * sizeof(OusterPoint)));
    for (size_t i = 0; i < cloud.size(); ++i) {
      OusterPoint p;
      std::memcpy(&p, decoded.data() + i * sizeof(OusterPoint), sizeof(OusterPoint));
      if (std::isnan(cloud[i].intensity)) {
        ASSERT_TRUE(std::isnan(p.intensity)) << i;
      } else if (huge) {
        ASSERT_EQ(p.intensity, cloud[i].intensity) << i;  // raw column: bit-exact
      } else {
        ASSERT_NEAR(p.intensity, cloud[i].intensity, 0.005f * 1.001f + 1e-6f * cloud[i].intensity) << i;
      }
    }
  }
}

// A float column with a resolution below 1 / FLT_MAX: the inverse is infinite in float precision and
// 0 * inf is NaN, which is not the NaN of a value. Such a column takes the double-precision path.
TEST(V6, FloatColumnResolutionWithInfiniteFloatInverse) {
  struct Point {
    float x, y, z, w;
  };
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float resolution = 1e-40f;
  ASSERT_TRUE(std::isinf(1.0f / resolution));
  std::vector<Point> points(1000);  // a multiple of 4: no value is left to the scalar loop
  for (size_t i = 0; i < points.size(); ++i) {
    points[i] = {0.01f * float(i % 50), 0.02f * float(i / 50), 1.0f, (i % 7 == 3) ? nan : 0.0f};
  }
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
      {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
      {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f},
      {"w", offsetof(Point, w), FieldType::FLOAT32, resolution}};
  const uint32_t n = uint32_t(points.size());
  PointcloudEncoder encoder(makeInfo(fields, n, 1, sizeof(Point), 6, CompressionOption::ZSTD));
  for (int round = 0; round < 2; ++round) {
    std::vector<uint8_t> encoded;
    encoder.encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), n * sizeof(Point)), encoded);
    const auto decoded = decode(encoded);
    ASSERT_EQ(decoded.size(), n * sizeof(Point));
    for (size_t i = 0; i < points.size(); ++i) {
      Point out;
      std::memcpy(&out, decoded.data() + i * sizeof(Point), sizeof(Point));
      if (std::isnan(points[i].w)) {
        ASSERT_TRUE(std::isnan(out.w)) << "round " << round << " point " << i;
      } else {
        ASSERT_EQ(out.w, 0.0f) << "round " << round << " point " << i;
      }
    }
  }
}

// The SSE4.1 block coder (4 values per step) with every predictor, mask kind and size modulo 4, and the
// clouds it leaves to the other coders: points with some NaN axes, values beyond 2^22 steps. The block
// decoder reads all of them but the ones with NaN axes, with long varints or beyond 2^29 steps, and every
// decoded value is exactly the quantized step times the resolution, whichever decoder returned it.
TEST(V6, BlockCoderPredictorsMasksAndTails) {
  struct Point {
    float x, y, z, w;
  };
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float resolution = 0.001f, w_resolution = 0.01f;
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, resolution},
      {"y", offsetof(Point, y), FieldType::FLOAT32, resolution},
      {"z", offsetof(Point, z), FieldType::FLOAT32, resolution},
      {"w", offsetof(Point, w), FieldType::FLOAT32, w_resolution}};
  enum Pattern { kWalk, kSegments, kPeriodic, kPlanes };  // Previous, SecondOrder, LagK, Median
  enum Mask { kNoMask, kNaNMask, kZeroMask };
  constexpr uint32_t kPeriod = 48;
  for (int pattern = kWalk; pattern <= kPlanes; ++pattern) {
    for (int mask = kNoMask; mask <= kZeroMask; ++mask) {
      for (uint32_t tail = 0; tail < 4; ++tail) {
        SCOPED_TRACE(
            "pattern " + std::to_string(pattern) + " mask " + std::to_string(mask) + " tail " + std::to_string(tail));
        std::mt19937 rng(100 + 16 * uint32_t(pattern) + 4 * uint32_t(mask) + tail);
        std::uniform_real_distribution<float> noise(-1.0f, 1.0f);
        // organized for the planes (the lag is the width): 48 x 105, 49 x 105, ... have sizes 0, 1, 2, 3 mod 4
        const uint32_t width = pattern == kPlanes ? kPeriod + tail : 5000 + tail;
        const uint32_t height = pattern == kPlanes ? 105 : 1;
        const uint32_t n = width * height;
        ASSERT_EQ(n % 4, tail);
        std::vector<float> profile(3 * kPeriod);
        for (float& value : profile) {
          value = 20.0f * noise(rng);
        }
        PointcloudEncoder encoder(makeInfo(fields, width, height, sizeof(Point), 6, CompressionOption::ZSTD));
        for (int round = 0; round < 9; ++round) {
          std::vector<Point> points(n);
          float x = 1.0f, y = 2.0f, z = 3.0f;
          for (uint32_t i = 0; i < n; ++i) {
            Point& p = points[i];
            if (pattern == kWalk) {
              x += 0.004f * noise(rng), y += 0.004f * noise(rng), z += 0.004f * noise(rng);
              p = {x, y, z, 0.0f};
            } else if (pattern == kSegments) {  // long steps along straight segments
              if (i % 500 == 0) {
                x = 5.0f * noise(rng), y = 5.0f * noise(rng), z = noise(rng);
              }
              x += 0.137f, y -= 0.211f, z += 0.093f;
              p = {x + 0.0002f * noise(rng), y + 0.0002f * noise(rng), z, 0.0f};
            } else if (pattern == kPeriodic) {  // the same profile every kPeriod points
              const float* base = &profile[3 * (i % kPeriod)];
              p = {
                  base[0] + 0.0015f * noise(rng), base[1] + 0.0015f * noise(rng), base[2] + 0.0015f * noise(rng), 0.0f};
            } else {  // two tilted planes on a grid, more than a one-byte residual apart from row to row
              const float row = float(i / width), col = float(i % width), step = (i % width > width / 2) ? 3.0f : 0.0f;
              p = {
                  4.0f + 0.031f * col + 0.117f * row + step + 0.0004f * noise(rng),
                  -2.0f + 0.023f * col - 0.111f * row + step, 0.5f + 0.007f * col + 0.129f * row - step, 0.0f};
            }
            p.w = 20.0f + 20.0f * noise(rng);
          }
          // Round 0 is probed: it sets the mask kind. Without a mask, NaN points only come in round 5.
          const float invalid_value = mask == kZeroMask ? 0.0f : nan;
          auto invalidate = [&](size_t i) { points[i].x = points[i].y = points[i].z = invalid_value; };
          if (mask == kNoMask ? round == 5 : round != 1) {
            for (size_t i = 0; i < n; ++i) {
              if (rng() % 40 == 0) {
                invalidate(i);
              }
            }
          }
          if (mask != kNoMask && round >= 2) {  // runs of invalid points, also at both ends
            for (size_t i = 0; i < 9; ++i) {
              invalidate(i);
            }
            for (size_t i = n - 6; i < n; ++i) {
              invalidate(i);
            }
            for (int run = 0; run < 20; ++run) {
              const size_t start = rng() % (n - 40);
              const size_t length = 5 + rng() % 30;
              for (size_t i = start; i < start + length; ++i) {
                invalidate(i);
              }
            }
          }
          if (round == 3) {  // some but not all axes NaN: the point-by-point coder
            points[n - 1].y = nan;
            points[rng() % n].x = nan;
            points[rng() % n].z = nan;
            points[rng() % n].w = nan;
          }
          if (round == 4) {  // beyond 2^22 steps: the double-precision path, also from the last values
            points[tail == 0 ? rng() % n : n - 1].x = 5000.0f;
            points[n - 1].w = 50000.0f;
          }
          if (round == 6) {  // beyond 2^24 steps: not exact in a float
            points[rng() % n].y = -20000.0f;
            points[rng() % n].w = 400000.0f;
          }
          if (round == 7) {  // beyond 2^29 steps, a residual of 5 bytes: the point-by-point decoder
            points[rng() % n].z = 700000.0f;
            points[rng() % n].w = -7.0e6f;
          }
          if (round == 8) {  // up to the last point, beyond 2^29 and 2^31 steps in residuals of 4 bytes
            for (size_t k = 0; k < 20; ++k) {
              points[n - 20 + k].x = 120000.0f * float(k + 1);
              points[n - 20 + k].w = 1.2e6f * float(k + 1);
            }
          }

          std::vector<uint8_t> encoded;
          encoder.encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), n * sizeof(Point)), encoded);
          const auto decoded = decode(encoded);
          ASSERT_EQ(decoded.size(), n * sizeof(Point));
          for (size_t i = 0; i < n; ++i) {
            Point out;
            std::memcpy(&out, decoded.data() + i * sizeof(Point), sizeof(Point));
            const float expected[4] = {points[i].x, points[i].y, points[i].z, points[i].w};
            const float actual[4] = {out.x, out.y, out.z, out.w};
            for (int k = 0; k < 4; ++k) {
              if (std::isnan(expected[k])) {
                ASSERT_TRUE(std::isnan(actual[k])) << "round " << round << " point " << i << " field " << k;
              } else {
                const float step = k < 3 ? resolution : w_resolution;
                ASSERT_NEAR(actual[k], expected[k], 0.5f * step * 1.001f + 1e-6f * std::fabs(expected[k]))
                    << "round " << round << " point " << i << " field " << k;
                ASSERT_EQ(actual[k], v6Decoded(expected[k], step))
                    << "round " << round << " point " << i << " field " << k;
              }
            }
            if (mask == kZeroMask && points[i].x == 0.0f && points[i].y == 0.0f && points[i].z == 0.0f) {
              ASSERT_TRUE(out.x == 0.0f && out.y == 0.0f && out.z == 0.0f) << "round " << round << " point " << i;
            }
          }
        }
      }
    }
  }
}

// The block decoder with x, y, z apart from each other, padding, another resolution per axis and a float
// column: every value is exact, and the bytes of no field stay as they were. With a subnormal z resolution
// (the double path), then with normal ones and values beyond 2^24 steps (floats, then the block again).
TEST(V6, BlockDecoderLayoutsAndResolutions) {
  struct Point {
    float y;
    uint8_t pad0[3];
    uint8_t flag;
    float x;
    float w;
    uint8_t pad1[8];
    float z;
    uint8_t pad2[4];
  };
  static_assert(sizeof(Point) == 32);
  for (const float z_resolution : {1.0e-40f, 0.001f}) {
    const float resolutions[4] = {0.002f, 0.0005f, z_resolution, 0.25f};  // x, y, z, w
    const std::vector<PointField> fields = {
        {"x", offsetof(Point, x), FieldType::FLOAT32, resolutions[0]},
        {"y", offsetof(Point, y), FieldType::FLOAT32, resolutions[1]},
        {"z", offsetof(Point, z), FieldType::FLOAT32, resolutions[2]},
        {"w", offsetof(Point, w), FieldType::FLOAT32, resolutions[3]},
        {"flag", offsetof(Point, flag), FieldType::UINT8, std::nullopt}};
    std::mt19937 rng(21);
    std::uniform_real_distribution<float> noise(-1.0f, 1.0f);
    for (uint32_t n : {1u, 3u, 4u, 63u, 64u, 65u, 130u, 5001u, 40003u}) {
      SCOPED_TRACE("points " + std::to_string(n));
      std::vector<Point> points(n);
      float x = 0.0f, y = 0.0f;
      for (uint32_t i = 0; i < n; ++i) {
        x += 0.01f * noise(rng), y += 0.01f * noise(rng);
        points[i] = Point{};
        points[i].x = x;
        points[i].y = y;
        points[i].z = 1000.0f * z_resolution * noise(rng);  // some 1000 steps
        points[i].w = 100.0f * noise(rng);
        points[i].flag = uint8_t(i % 3);
      }
      points[n / 2].x = 40000.0f;  // 2e7 steps
      const auto encoded =
          encode(makeInfo(fields, n, 1, sizeof(Point), 6, CompressionOption::ZSTD), points.data(), n * sizeof(Point));
      ConstBufferView view(encoded.data(), encoded.size());
      const EncodingInfo header = DecodeHeader(view);
      std::vector<uint8_t> decoded(n * sizeof(Point), 0xAB);
      PointcloudDecoder().decode(header, view, BufferView(decoded.data(), decoded.size()));
      for (uint32_t i = 0; i < n; ++i) {
        Point out;
        std::memcpy(&out, decoded.data() + i * sizeof(Point), sizeof(Point));
        ASSERT_EQ(out.x, v6Decoded(points[i].x, resolutions[0])) << i;
        ASSERT_EQ(out.y, v6Decoded(points[i].y, resolutions[1])) << i;
        ASSERT_EQ(out.z, v6Decoded(points[i].z, resolutions[2])) << i;
        ASSERT_EQ(out.w, v6Decoded(points[i].w, resolutions[3])) << i;
        ASSERT_EQ(out.flag, points[i].flag) << i;
        for (uint8_t byte : out.pad0) {
          ASSERT_EQ(byte, 0xAB) << i;
        }
        for (uint8_t byte : out.pad1) {
          ASSERT_EQ(byte, 0xAB) << i;
        }
        for (uint8_t byte : out.pad2) {
          ASSERT_EQ(byte, 0xAB) << i;
        }
      }
    }
  }
}

// A crafted header can make z overhang point_step, so that the points overlap: the values must be written
// point after point, as the per-point decoder does, also when a block is stored again through doubles.
TEST(V6, OverlappingPointsAreWrittenInOrder) {
  constexpr uint32_t kPoints = 300, kStep = 10;  // z at offset 8 overhangs a point by 2 bytes
  const float resolution = 0.001f;
  std::vector<float> xyz(3 * kPoints, 0.0f);  // the odd points are zero: invalid with a zero mask
  for (uint32_t i = 0; i < kPoints; i += 2) {
    xyz[3 * i] = 20000.0f + 0.01f * float(i);  // 2e7 steps: beyond 2^24
    xyz[3 * i + 1] = -3.0f + 0.002f * float(i);
    xyz[3 * i + 2] = 1.5f;
  }
  const std::vector<PointField> fields = {
      {"x", 0, FieldType::FLOAT32, resolution},
      {"y", 4, FieldType::FLOAT32, resolution},
      {"z", 8, FieldType::FLOAT32, resolution}};
  EncodingInfo info = makeInfo(fields, kPoints, 1, 12, 6, CompressionOption::NONE);
  const auto encoded = encode(info, xyz.data(), xyz.size() * sizeof(float));
  ConstBufferView payload(encoded.data(), encoded.size());
  DecodeHeader(payload);
  info.point_step = kStep;

  std::vector<uint8_t> expected(kPoints * kStep + 2, 0);
  for (uint32_t i = 0; i < kPoints; ++i) {
    for (uint32_t k = 0; k < 3; ++k) {
      const float value = v6Decoded(xyz[3 * i + k], resolution);
      std::memcpy(expected.data() + i * kStep + 4 * k, &value, sizeof(value));
    }
  }
  expected.resize(kPoints * kStep);
  std::vector<uint8_t> decoded(kPoints * kStep, 0xAB);
  PointcloudDecoder().decode(info, payload, BufferView(decoded.data(), decoded.size()));
  for (uint32_t i = 0; i < kPoints * kStep; ++i) {
    ASSERT_EQ(decoded[i], expected[i]) << "point " << i / kStep << " byte " << i % kStep;
  }
}

// Delta-varint sections of 16- and 32-bit fields, which are decoded in blocks: sizes around the block
// sizes, small and negative steps, wrap-around, and steps of more than 4 bytes (decoded value by value).
TEST(V6, DeltaVarintSectionsOfEverySize) {
#pragma pack(push, 1)
  struct Point {
    float x, y, z;
    uint16_t a;
    uint32_t b;
    int32_t c;
    uint32_t d;
    int16_t e;
  };
#pragma pack(pop)
  const std::vector<PointField> fields = {{"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
                                          {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
                                          {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f},
                                          {"a", offsetof(Point, a), FieldType::UINT16, std::nullopt},
                                          {"b", offsetof(Point, b), FieldType::UINT32, std::nullopt},
                                          {"c", offsetof(Point, c), FieldType::INT32, std::nullopt},
                                          {"d", offsetof(Point, d), FieldType::UINT32, std::nullopt},
                                          {"e", offsetof(Point, e), FieldType::INT16, std::nullopt}};
  std::mt19937 rng(22);
  for (uint32_t n : {1u, 2u, 3u, 4u, 5u, 15u, 16u, 17u, 63u, 64u, 65u, 66u, 67u, 255u, 257u, 1000u, 4099u, 40001u}) {
    for (int variant = 0; variant < 2; ++variant) {
      SCOPED_TRACE("points " + std::to_string(n) + " variant " + std::to_string(variant));
      std::vector<Point> points(n);
      uint32_t a = 65000, b = 4000000000u, c = 0, d = 0, e = 0;
      for (uint32_t i = 0; i < n; ++i) {
        a += rng() % 601 - 300;        // wraps around 16 bits
        b += rng() % 200001 - 100000;  // wraps around 32 bits
        c += rng() % 2097153 - 1048576;
        d += rng() % 1001;
        if (variant == 1 && rng() % 50 == 0) {
          d += 3000000000u;  // a step of 5 bytes
        }
        e += rng() % 60001 - 30000;  // 3-byte steps
        points[i] = {0.001f * float(i), 1.0f, 2.0f, uint16_t(a), b, int32_t(c), d, int16_t(e)};
      }
      const auto decoded = decode(
          encode(makeInfo(fields, n, 1, sizeof(Point), 6, CompressionOption::NONE), points.data(), n * sizeof(Point)));
      ASSERT_EQ(decoded.size(), n * sizeof(Point));
      for (uint32_t i = 0; i < n; ++i) {
        ASSERT_EQ(
            std::memcmp(
                decoded.data() + i * sizeof(Point) + 12, reinterpret_cast<const uint8_t*>(&points[i]) + 12,
                sizeof(Point) - 12),
            0)
            << "point " << i;
      }
    }
  }
}

// Integer fields of every type keep their mode after the probe and are coded in blocks, with every mode.
TEST(V6, CommittedIntegerRangesOfEveryTypeAndMode) {
  const FieldType types[6] = {FieldType::INT16,  FieldType::UINT16, FieldType::INT32,
                              FieldType::UINT32, FieldType::INT64,  FieldType::UINT64};
  std::vector<PointField> fields = {
      {"x", 0, FieldType::FLOAT32, 0.001f}, {"y", 4, FieldType::FLOAT32, 0.001f}, {"z", 8, FieldType::FLOAT32, 0.001f}};
  uint32_t point_step = 12;
  for (int t = 0; t < 6; ++t) {
    for (int pattern = 0; pattern < 4; ++pattern) {
      fields.push_back({"f" + std::to_string(t) + "_" + std::to_string(pattern), point_step, types[t], std::nullopt});
      point_step += uint32_t(SizeOf(types[t]));
    }
  }
  std::mt19937_64 rng(12);
  // 62 bits: the difference of two values fits in an int64
  auto random_value = [&] { return static_cast<uint64_t>(static_cast<int64_t>(rng()) >> 2); };
  std::vector<uint64_t> palette(8);
  for (auto& value : palette) {
    value = random_value();
  }
  const uint32_t n = 40000;  // more than a chunk, and than the 4096 points the modes are chosen on
  PointcloudEncoder encoder(makeInfo(fields, n, 1, point_step, 6, CompressionOption::ZSTD));
  for (int round = 0; round < 3; ++round) {  // the modes are chosen in round 0 and kept afterwards
    std::vector<uint8_t> cloud(size_t(n) * point_step);
    uint64_t run_value = 0;
    for (uint32_t i = 0; i < n; ++i) {
      uint8_t* point = cloud.data() + size_t(i) * point_step;
      const float xyz[3] = {0.01f * float(i % 200), 0.01f * float(i / 200), 0.001f * float(round)};
      std::memcpy(point, xyz, sizeof(xyz));
      if (i % 900 == 0) {
        run_value = random_value();
      }
      uint32_t offset = 12;
      for (int t = 0; t < 6; ++t) {
        const size_t size = size_t(SizeOf(types[t]));
        const uint64_t values[4] = {
            random_value(),                                                 // noise: delta-varint
            palette[rng() % palette.size()],                                // a few values: palette
            run_value + uint64_t(t),                                        // runs: RLE
            static_cast<uint64_t>(int64_t(i) * (17 + t) - 300000 + round),  // ramp: delta-RLE
        };
        for (const uint64_t value : values) {
          std::memcpy(point + offset, &value, size);  // the low bytes (little endian)
          offset += uint32_t(size);
        }
      }
    }
    std::vector<uint8_t> encoded;
    encoder.encode(ConstBufferView(cloud.data(), cloud.size()), encoded);
    const auto decoded = decode(encoded);
    ASSERT_EQ(decoded.size(), cloud.size());
    for (uint32_t i = 0; i < n; ++i) {
      // everything after x, y, z is an integer field: exact
      ASSERT_EQ(
          std::memcmp(
              decoded.data() + size_t(i) * point_step + 12, cloud.data() + size_t(i) * point_step + 12,
              point_step - 12),
          0)
          << "round " << round << " point " << i;
    }
  }
}

// The modes of the integer fields are kept from cloud to cloud. When the data changes (here: fields that
// are 0 in the first cloud, as from a sensor that is starting), the modes are chosen again on the next
// cloud instead of staying wrong until the next re-probe.
TEST(V6, KeptIntegerModesAreChosenAgainWhenTheDataChanges) {
  struct Point {
    float x, y, z;
    uint16_t ring, reflectivity;
    uint32_t t;
  };
  static_assert(sizeof(Point) == 20);
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
      {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
      {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f},
      {"ring", offsetof(Point, ring), FieldType::UINT16, std::nullopt},
      {"reflectivity", offsetof(Point, reflectivity), FieldType::UINT16, std::nullopt},
      {"t", offsetof(Point, t), FieldType::UINT32, std::nullopt}};
  const uint32_t n = 20000;
  const auto info = makeInfo(fields, n, 1, sizeof(Point), 6, CompressionOption::ZSTD);
  std::mt19937 rng(13);
  PointcloudEncoder encoder(info);
  std::vector<size_t> sizes, fresh_sizes;
  for (int round = 0; round < 6; ++round) {
    std::vector<Point> points(n);
    for (uint32_t i = 0; i < n; ++i) {
      auto& p = points[i];
      p.x = 0.02f * float(i % 300), p.y = 0.02f * float(i / 300), p.z = 0.001f * float(rng() % 20);
      p.ring = round == 0 ? 0 : uint16_t(i % 40);
      p.reflectivity = round == 0 ? 0 : uint16_t(rng() % 4000);
      p.t = round == 0 ? 0 : i * 55u + rng() % 8;
    }
    const ConstBufferView view(reinterpret_cast<const uint8_t*>(points.data()), n * sizeof(Point));
    std::vector<uint8_t> encoded;
    encoder.encode(view, encoded);
    const auto decoded = decode(encoded);
    ASSERT_EQ(decoded.size(), n * sizeof(Point));
    for (uint32_t i = 0; i < n; ++i) {
      Point out;
      std::memcpy(&out, decoded.data() + i * sizeof(Point), sizeof(Point));
      ASSERT_EQ(out.ring, points[i].ring) << "round " << round << " point " << i;
      ASSERT_EQ(out.reflectivity, points[i].reflectivity) << "round " << round << " point " << i;
      ASSERT_EQ(out.t, points[i].t) << "round " << round << " point " << i;
    }
    sizes.push_back(encoded.size());
    fresh_sizes.push_back(encode(info, points.data(), n * sizeof(Point)).size());  // modes chosen on this cloud
  }
  // Cloud 1 is coded with the modes of cloud 0; from cloud 2 on they fit the data again.
  for (size_t round = 2; round < sizes.size(); ++round) {
    EXPECT_LE(double(sizes[round]), 1.05 * double(fresh_sizes[round])) << "round " << round;
  }
}

TEST(V6, EncoderReuse) {
  std::mt19937 rng(8);
  const auto fields = ousterFields(0.001f);
  // organized scan with (0, 0, 0) no-return points, and a firing-order scan whose size is not a multiple of 64
  const auto organized = organizedScan(512, 32, rng);
  auto firing = firingOrderScan(1001, 32, rng);
  firing.resize(firing.size() - 5);
  for (size_t i = 0; i < firing.size(); i += 13) {
    firing[i].x = firing[i].y = firing[i].z = std::numeric_limits<float>::quiet_NaN();
  }
  // one encoder reused for several clouds: same size (cached lag and predictors), then another content
  PointcloudEncoder encoder(makeInfo(fields, 512, 32, sizeof(OusterPoint), 6, CompressionOption::ZSTD));
  for (int round = 0; round < 3; ++round) {
    auto cloud = organized;
    for (auto& p : cloud) {
      p.x += 0.01f * float(round);
    }
    std::vector<uint8_t> encoded;
    encoder.encode(
        ConstBufferView(reinterpret_cast<const uint8_t*>(cloud.data()), cloud.size() * sizeof(OusterPoint)), encoded);
    const auto v5 = decode(encode(
        makeInfo(fields, 512, 32, sizeof(OusterPoint), 5, CompressionOption::ZSTD), cloud.data(),
        cloud.size() * sizeof(OusterPoint)));
    expectGeometryAndFields(cloud, decode(encoded), v5, 0.001f);
  }
  PointcloudEncoder firing_encoder(
      makeInfo(fields, uint32_t(firing.size()), 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD));
  for (int round = 0; round < 2; ++round) {
    std::vector<uint8_t> encoded;
    firing_encoder.encode(
        ConstBufferView(reinterpret_cast<const uint8_t*>(firing.data()), firing.size() * sizeof(OusterPoint)), encoded);
    const auto v5 = decode(encode(
        makeInfo(fields, uint32_t(firing.size()), 1, sizeof(OusterPoint), 5, CompressionOption::ZSTD), firing.data(),
        firing.size() * sizeof(OusterPoint)));
    expectGeometryAndFields(firing, decode(encoded), v5, 0.001f);
  }
}

TEST(V6, SteadyStateEncodeMatchesFirstEncode) {
  // The first encode of a cloud size quantizes the chunk, then probes; later encodes reuse the choices and
  // quantize while coding. Same cloud -> same bytes; changed content (mask kind, far or infinite values)
  // still round-trips.
  std::mt19937 rng(9);
  const auto fields = ousterFields(0.001f);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  auto with_nan = firingOrderScan(1100, 32, rng);  // > one 32768-point chunk
  for (size_t i = 0; i < with_nan.size(); i += 11) {
    with_nan[i].x = with_nan[i].y = with_nan[i].z = nan;
  }
  with_nan[3].y = nan;
  auto with_zero = with_nan;
  for (size_t i = 0; i < with_zero.size(); ++i) {
    if (std::isnan(with_zero[i].x) && std::isnan(with_zero[i].z)) {
      with_zero[i].x = with_zero[i].y = with_zero[i].z = 0.0f;
    }
  }
  auto far = with_nan;
  far[100].x = 5000.0f;     // 5e6 steps: quantized in double precision
  far[34000].z = -7000.0f;  // in the second chunk
  auto infinite = with_nan;
  infinite[200].y = std::numeric_limits<float>::infinity();  // raw geometry for its chunk

  const uint32_t n = uint32_t(with_nan.size());
  const auto info = makeInfo(fields, n, 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
  auto encode_with = [&](PointcloudEncoder& encoder, const std::vector<OusterPoint>& cloud) {
    std::vector<uint8_t> encoded;
    encoder.encode(
        ConstBufferView(reinterpret_cast<const uint8_t*>(cloud.data()), cloud.size() * sizeof(OusterPoint)), encoded);
    return encoded;
  };
  auto check = [&](const std::vector<OusterPoint>& cloud, const std::vector<uint8_t>& encoded) {
    const auto v5 = decode(encode(
        makeInfo(fields, n, 1, sizeof(OusterPoint), 5, CompressionOption::ZSTD), cloud.data(),
        cloud.size() * sizeof(OusterPoint)));
    expectGeometryAndFields(cloud, decode(encoded), v5, 0.001f);
  };

  for (const auto* cloud : {&with_nan, &with_zero, &far, &infinite}) {
    PointcloudEncoder encoder(info);
    const auto first = encode_with(encoder, *cloud);
    check(*cloud, first);
    for (int round = 0; round < 3; ++round) {
      ASSERT_EQ(encode_with(encoder, *cloud), first) << round;
    }
  }

  PointcloudEncoder encoder(info);
  for (const auto* cloud : {&with_nan, &with_zero, &far, &infinite, &with_nan, &with_zero}) {
    check(*cloud, encode_with(encoder, *cloud));
  }
}

// The common divisor of a FLOAT32 field is searched 4 values at a time: the same resolution as value by value,
// which is how the same numbers are handled in a FLOAT64 field.
TEST(V6, RefinedResolutionOfFloat32MatchesFloat64) {
  struct Point {
    double d;
    float f;
    float pad;
  };
  std::mt19937 rng(22);
  size_t refined_count = 0;
  for (int trial = 0; trial < 2000; ++trial) {
    std::vector<Point> points(1 + rng() % 70);
    const uint32_t steps[] = {1, 2, 6, 10, 250};
    const uint32_t step = steps[rng() % 5];
    for (auto& p : points) {
      p.f = float(int(rng() % 2001) - 1000) * float(step) * 0.001f;
    }
    // sometimes one odd value anywhere: another divisor, a NaN, a zero, a huge value, an infinity
    const float odd[] = {0.004f, std::nanf(""), 0.0f, -1.0e20f, 9.1e12f, std::numeric_limits<float>::infinity()};
    if (rng() % 2) {
      points[rng() % points.size()].f = odd[rng() % 6];
    }
    for (auto& p : points) {
      p.d = double(p.f);
    }
    EncodingInfo info;
    info.fields = {
        {"d", offsetof(Point, d), FieldType::FLOAT64, 0.001f}, {"f", offsetof(Point, f), FieldType::FLOAT32, 0.001f}};
    info.width = uint32_t(points.size());
    info.height = 1;
    info.point_step = sizeof(Point);
    RefineResolutionsToData(
        info, ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), points.size() * sizeof(Point)));
    ASSERT_EQ(*info.fields[1].resolution, *info.fields[0].resolution) << "trial " << trial;
    refined_count += *info.fields[1].resolution != 0.001f;
  }
  EXPECT_GT(refined_count, 500u);
}

// V6 codes the integer fields in blocks, V5 value by value: the same bytes. Not a round trip, which a difference
// that wraps around the same way in both directions would pass.
TEST(V6, IntegerSectionsMatchV5ByteForByte) {
#pragma pack(push, 1)
  struct Point {
    uint32_t u32_sign;    // around 2^31
    uint32_t u32_wrap;    // 4294967290 -> 5 and back
    int32_t i32_extreme;  // minimum <-> maximum
    int32_t i32_large;    // steps of 2^26 and one less or more, both ways
    uint16_t u16;
    int16_t i16;
    int64_t i64;
    uint64_t u64;
    uint32_t rle32;
    uint16_t rle16;
    uint32_t ramp32;
    uint16_t ramp16;
    uint32_t palette32;
    int16_t palette16;
  };
#pragma pack(pop)
  const std::vector<PointField> fields = {
      {"u32_sign", offsetof(Point, u32_sign), FieldType::UINT32, std::nullopt},
      {"u32_wrap", offsetof(Point, u32_wrap), FieldType::UINT32, std::nullopt},
      {"i32_extreme", offsetof(Point, i32_extreme), FieldType::INT32, std::nullopt},
      {"i32_large", offsetof(Point, i32_large), FieldType::INT32, std::nullopt},
      {"u16", offsetof(Point, u16), FieldType::UINT16, std::nullopt},
      {"i16", offsetof(Point, i16), FieldType::INT16, std::nullopt},
      {"i64", offsetof(Point, i64), FieldType::INT64, std::nullopt},
      {"u64", offsetof(Point, u64), FieldType::UINT64, std::nullopt},
      {"rle32", offsetof(Point, rle32), FieldType::UINT32, std::nullopt},
      {"rle16", offsetof(Point, rle16), FieldType::UINT16, std::nullopt},
      {"ramp32", offsetof(Point, ramp32), FieldType::UINT32, std::nullopt},
      {"ramp16", offsetof(Point, ramp16), FieldType::UINT16, std::nullopt},
      {"palette32", offsetof(Point, palette32), FieldType::UINT32, std::nullopt},
      {"palette16", offsetof(Point, palette16), FieldType::INT16, std::nullopt}};
  // the modes this data is made for (AdaptiveIntMode)
  const std::vector<uint8_t> expected_modes = {0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 3, 3, 1, 1};

  std::mt19937 rng(31);
  auto noise = [&](int range) { return int32_t(rng() % (2 * range + 1)) - range; };
  constexpr size_t kChunk = 32768;
  // more than the 4096 points the modes are chosen on; the last block of 512 with 1, 2, 3 and 0 values over a
  // multiple of 4
  for (size_t n : {size_t(4097), size_t(4096 + 512 + 2), size_t(4096 + 1023), 2 * kChunk + 4608}) {
    SCOPED_TRACE("points " + std::to_string(n));
    std::vector<Point> points(n);
    const int32_t steps[] = {(1 << 26) - 1, 1 << 26, (1 << 26) + 1};
    const uint32_t palette[7] = {5, 4294967290u, 70000, 12, 900, 1u << 31, 33};
    int64_t large = 0;
    uint32_t rle = 0, ramp = 0, ramp_step = 1;
    for (size_t i = 0; i < n; ++i) {
      Point& p = points[i];
      const bool rare = rng() % 11 == 0;
      p.u32_sign = (1u << 31) + uint32_t(noise(5000));
      p.u32_wrap = rare ? (rng() % 2 ? 4294967290u : 5u) : (i / 40 % 2 ? 4294900000u : 60000u) + uint32_t(noise(5000));
      p.i32_extreme =
          rare ? (rng() % 2 ? std::numeric_limits<int32_t>::min() : std::numeric_limits<int32_t>::max()) : noise(5000);
      if (rng() % 5 == 0) {
        const int64_t step = steps[rng() % 3];
        large += large > 0 ? -step : step;
      } else {
        large += noise(3000);
      }
      p.i32_large = int32_t(large);
      p.u16 = rare ? uint16_t(rng() % 2 ? 0 : 65535) : uint16_t(rng() % 3000);
      p.i16 = rare ? int16_t(rng() % 2 ? -32768 : 32767) : int16_t(noise(1500));
      p.i64 = rare ? int64_t(rng()) << 30 : noise(5000);
      p.u64 = rare ? ~uint64_t{0} - rng() % 9 : uint64_t(rng() % 9000);
      if (i % 700 == 0) {  // runs across the blocks of 512 points
        rle = rng();
        ramp = rng();
        ramp_step = 1 + rng() % 1000;
      }
      p.rle32 = rle;
      p.rle16 = uint16_t(rle);
      p.ramp32 = ramp += ramp_step;  // also over 2^32
      p.ramp16 = uint16_t(i * 3);    // wraps around
      p.palette32 = palette[rng() % 7];
      p.palette16 = int16_t(palette[rng() % 7]);
    }

    const auto v5 = encode(
        makeInfo(fields, uint32_t(n), 1, sizeof(Point), 5, CompressionOption::NONE), points.data(), n * sizeof(Point));
    ConstBufferView v5_chunks(v5.data(), v5.size());
    DecodeHeader(v5_chunks);

    std::vector<size_t> indexes(fields.size());
    std::iota(indexes.begin(), indexes.end(), size_t{0});
    const auto info = makeInfo(fields, uint32_t(n), 1, sizeof(Point), 6, CompressionOption::NONE);
    detail::AdaptiveIntSectionsEncoder encoder(info, indexes, kChunk);
    for (size_t first = 0; first < n; first += kChunk) {
      const size_t count = std::min(kChunk, n - first);
      std::vector<uint8_t> bytes(detail::V5StageBufferSize(info, kChunk));
      BufferView out(bytes.data(), bytes.size());
      std::vector<size_t> starts;
      encoder.encodeChunk(
          reinterpret_cast<const uint8_t*>(points.data() + first), sizeof(Point), count, CompressionOption::NONE, out,
          [&] { starts.push_back(bytes.size() - out.size()); });
      bytes.resize(bytes.size() - out.size());

      uint32_t v5_size = 0;
      Cloudini::decode(v5_chunks, v5_size);
      ASSERT_EQ(starts.size(), fields.size());
      for (size_t k = 0; k < starts.size(); ++k) {
        EXPECT_EQ(bytes[starts[k]], expected_modes[k]) << fields[k].name;
        const size_t end = k + 1 < starts.size() ? starts[k + 1] : bytes.size();
        ASSERT_LE(end, v5_size) << fields[k].name;
        ASSERT_EQ(std::memcmp(bytes.data() + starts[k], v5_chunks.data() + starts[k], end - starts[k]), 0)
            << fields[k].name << " from point " << first;
      }
      ASSERT_EQ(bytes.size(), v5_size);
      v5_chunks.trim_front(v5_size);
    }
    EXPECT_TRUE(v5_chunks.empty());
  }
}

// The prediction of version 7 is a part of the format: a model with everything (azimuths from a table, places of the
// rings, a frame, and a motion or not) gives these numbers, computed once. They must never change.
TEST(V6, SpinPredictionIsFrozen) {
  using namespace detail;
  V6SpinModel model;
  model.fraction = 9;
  model.scale = 2;
  model.axis = 1;
  model.rows.resize(4);
  for (int64_t r = 0; r < 4; ++r) {
    model.rows[size_t(r)].origin = {113456 + 7001 * r, -20011 * r, 155648 - 90007 * r};
    model.rows[size_t(r)].direction = {260046848 - 1000003 * r, 13421773 * (r - 1), 67108864 - 44040193 * r};
  }
  model.centre = {1269761, -6963201, 1843203};
  model.cos.resize(4);
  setV6SpinColumns({V6SpinColumns::StepResiduals, 205000001, -271000000001, 12, {3, -40, 0, 17}}, model);
  EXPECT_EQ(model.cos, (std::vector<int32_t>{16028297, 5306509, -15793048, -6011822}));
  EXPECT_EQ(model.sin, (std::vector<int32_t>{4956661, -15915899, -5661664, 15663107}));
  const int64_t distance[4] = {4001, 27, -390, 61234};
  // of the point in row k and column 3 - k: x, y, z without a motion, with a motion of zeros, and with one
  const int64_t expected[3][4][3] = {
      {{-902, 2016, 1488}, {256, -1714, 468}, {173, -1383, 475}, {54555, 21469, -14408}},
      {{-902, 2016, 1488}, {256, -1714, 468}, {173, -1383, 475}, {54555, 21469, -14408}},
      {{-827, 1977, 1501}, {281, -1727, 471}, {148, -1371, 472}, {54543, 21516, -14171}}};
  V6RingGrid grid;
  grid.setPlaces({2, 0, 3, 1}, 0);
  for (int moves = 0; moves < 3; ++moves) {
    model.has_motion = moves != 0;
    if (moves == 2) {
      model.motion = {{409601, -204803, 40961}, {1073741, -2147483, 536870, 3221225}};
    }
    setV6SpinMotion(model);
    std::vector<int32_t> slots, columns, distances;
    for (size_t k = 0; k < 4; ++k) {
      const auto p = v6SpinPredict(model, k, 3 - k, distance[k]);
      for (size_t axis = 0; axis < 3; ++axis) {
        EXPECT_EQ(p[axis], expected[moves][k][axis]) << moves << " " << k << " " << axis;
      }
      slots.push_back(grid.places[k]), columns.push_back(int32_t(3 - k)), distances.push_back(int32_t(distance[k]));
    }
#if defined(CLOUDINI_SSE41)
    const V6SpinRings4 rings(model, grid);
    V6SpinRings4::Rows other;
    const auto at = rings.locate(slots.data(), columns.data(), other);
    V6SpinMotionLookup motions(model);
    __m128i out[3];
    const __m128i d = _mm_loadu_si128(reinterpret_cast<const __m128i*>(distances.data()));
    moves != 0 ? rings.predict<true>(at, d, out, &motions.at(columns.data()))
               : rings.predict<false>(at, d, out, nullptr);
    for (size_t axis = 0; axis < 3; ++axis) {
      int32_t lanes[4];
      _mm_storeu_si128(reinterpret_cast<__m128i*>(lanes), out[axis]);
      for (size_t k = 0; k < 4; ++k) {
        EXPECT_EQ(lanes[k], expected[moves][k][axis]) << moves << " " << k << " " << axis;
      }
    }
#endif
  }
}

// Writes the messages of SpinModelMessagesAreFrozen that test/data does not have: to add one, append it here.
// It is how they were made, by the first encoder of this layout. Run it with --gtest_also_run_disabled_tests
// --gtest_filter='*WriteSpinModelMessages'. A later encoder may write other bytes for the same clouds.
TEST(V6, DISABLED_WriteSpinModelMessages) {
  struct Point {
    float x, y, z;
    uint32_t range;  // or the ring as a float
    uint16_t ring, pad;
  };
  enum class Extra { None, Range, Ring, FloatRing };
  std::mt19937 rng(1);
  const auto write = [](const std::string& name, const std::vector<uint8_t>& message) {
    const std::string path = tests::DATA_PATH + "../test/data/v7_" + name + ".bin";
    if (!std::ifstream(path)) {
      std::ofstream(path, std::ios::binary)
          .write(reinterpret_cast<const char*>(message.data()), std::streamsize(message.size()));
    }
  };
  const auto make = [&](const std::string& name, const std::vector<OusterPoint>& scan, uint32_t width, uint32_t height,
                        Extra extra) {
    std::vector<Point> points;
    for (const auto& p : scan) {
      const double range = std::hypot(double(p.x), double(p.y), double(p.z));
      points.push_back({p.x, p.y, p.z, uint32_t(std::lround(1000.0 * range)), p.ring, 0});
      if (extra == Extra::FloatRing) {
        const float ring = p.ring;
        std::memcpy(&points.back().range, &ring, sizeof(ring));
      }
    }
    std::vector<PointField> fields = {
        {"x", 0, FieldType::FLOAT32, 0.001f},
        {"y", 4, FieldType::FLOAT32, 0.001f},
        {"z", 8, FieldType::FLOAT32, 0.001f}};
    if (extra == Extra::Range) {
      fields.push_back({"range", 12, FieldType::UINT32, {}});
    } else if (extra == Extra::Ring) {
      fields.push_back({"ring", 16, FieldType::UINT16, {}});
    } else if (extra == Extra::FloatRing) {
      fields.push_back({"ring", 12, FieldType::FLOAT32, 1.0f});
    }
    const auto stage2 = extra == Extra::Range ? CompressionOption::ZSTD : CompressionOption::NONE;  // for byte planes
    const auto info = makeInfo(fields, width, height, sizeof(Point), 6, stage2);
    const size_t bytes = points.size() * sizeof(Point);
    const auto message = encode(info, points.data(), bytes, extra == Extra::Range ? 2 : 1);
    ASSERT_EQ(decode(message), decode(encode(info, points.data(), bytes)));
    write(name, message);
  };
  // The encoder does not choose cos and sin for such clouds: the message with residuals, with its azimuths as those.
  const auto with_cos_sin = [&](uint32_t width, uint32_t height) {
    std::ifstream file(tests::DATA_PATH + "../test/data/v7_step_residuals.bin", std::ios::binary);
    const std::vector<uint8_t> message{std::istreambuf_iterator<char>(file), {}};
    const size_t head = message.size() - payload(message).size();
    const size_t kind = head + findSpinSection(&message[head], message.size() - head, size_t{width} * height).kind;
    ConstBufferView rest(&message[kind + 1], message.size() - kind - 1);
    const auto read = [&rest] {
      int64_t value = 0;
      rest.trim_front(decodeVarint(rest.data(), rest.size(), value));
      return value;
    };
    detail::V6SpinColumnTable table;
    table.start = read();
    table.step = read();
    table.shift = rest.data()[0];
    rest.trim_front(1);
    for (uint32_t c = 0; c < width; ++c) {
      table.residuals.push_back(read());
    }
    detail::V6SpinModel model;
    model.cos.resize(width);
    detail::setV6SpinColumns(table, model);
    std::vector<uint8_t> out(message.begin(), message.begin() + std::ptrdiff_t(kind));
    out.push_back(0);
    for (const auto* values : {&model.cos, &model.sin}) {
      int64_t previous = 0, step = 0;
      for (const int64_t value : *values) {
        uint8_t varint[10];
        out.insert(out.end(), varint, varint + encodeVarint64(value - previous - step, varint));
        step = value - previous;
        previous = value;
      }
    }
    out.insert(out.end(), rest.data(), rest.data() + rest.size());
    const auto chunk_size = uint32_t(out.size() - head - sizeof(uint32_t));
    std::memcpy(&out[head], &chunk_size, sizeof(chunk_size));
    ASSERT_EQ(decode(out), decode(message));
    write("cos_sin", out);
  };

  // the order counts: they share the random numbers
  make("step", spinningScan(128, 16, 0.0f, rng), 128, 16, Extra::None);
  auto uneven = spinningScan(128, 16, 0.0f, rng);
  std::vector<double> turn(128);
  for (double& angle : turn) {
    angle = double(int(rng() % 2001) - 1000) * 3e-6;
  }
  for (size_t i = 0; i < uneven.size(); ++i) {
    auto& p = uneven[i];
    const double x = p.x, y = p.y, c = std::cos(turn[i % 128]), s = std::sin(turn[i % 128]);
    p.x = float(x * c - y * s), p.y = float(x * s + y * c);
  }
  make("step_residuals", uneven, 128, 16, Extra::None);
  with_cos_sin(128, 16);
  make("linked_range", spinningScan(512, 16, 0.0f, rng), 512, 16, Extra::Range);
  const auto fired = [&](const std::string& name, const std::vector<OusterPoint>& scan, Extra ring) {
    make(name, scan, uint32_t(scan.size()), 1, ring);
  };
  fired("rings_up", firedScan(256, ringsUp(16), 20, rng), Extra::Ring);
  fired("rings_places", firedScan(256, ringsOfTwoBlocks(16), 20, rng), Extra::Ring);
  fired("rings_two_sensors", twoSensorsScan(128, 20, rng), Extra::Ring);
  make("axis_x", mountedScan(spinningScan(128, 16, 0.0f, rng), 1), 128, 16, Extra::None);
  make("motion", movedScan(spinningScan(256, 16, 0.0f, rng), 256, 0, 1.0), 256, 16, Extra::None);
  fired("rings_motion", movedScan(firedScan(256, ringsUp(16), 0, rng), 256, 16, 1.0), Extra::Ring);
  fired("rings_float", firedScan(256, ringsOfTwoBlocks(16), 20, rng), Extra::FloatRing);
}

// Messages of version 7 as they were when its layout was fixed, one for each kind of model: every later decoder must
// decode them to the same bytes. New messages may be added, these not changed.
TEST(V6, SpinModelMessagesAreFrozen) {
  struct Golden {
    const char* name;
    int kind;  // that of the azimuths, plus 4 with a frame, 8 with a motion, 16 with places of the rings
    bool rings;
    uint64_t hash;  // FNV-1a of the decoded cloud
  };
  const Golden messages[] = {
      {"cos_sin", 0, false, 0x53a2ad801e1daa96ull},
      {"step", 1, false, 0xe5908d899b7f3f23ull},
      {"step_residuals", 2, false, 0x53a2ad801e1daa96ull},
      {"linked_range", 1, false, 0x763a42e36ed78300ull},  // and byte planes
      {"rings_up", 1, true, 0xf844f3c4ced00baeull},
      {"rings_places", 17, true, 0x5fde39e6b8b9bfb2ull},
      {"rings_two_sensors", 17, true, 0xe9185b0909be0ca4ull},
      {"axis_x", 5, false, 0xf05c8bec3ee0a16full},
      {"motion", 13, false, 0x1b91ef4b6771693aull},
      {"rings_motion", 13, true, 0x125fdfdb5a4de704ull},
      {"rings_float", 17, true, 0x042793ca01e0bbf2ull}};
  for (const Golden& golden : messages) {
    SCOPED_TRACE(golden.name);
    std::ifstream file(tests::DATA_PATH + "../test/data/v7_" + golden.name + ".bin", std::ios::binary);
    const std::vector<uint8_t> message{std::istreambuf_iterator<char>(file), {}};
    ASSERT_FALSE(message.empty());
    EncodingInfo info;
    decode(message, &info);
    ASSERT_EQ(info.version, 7);
    const auto plain = withoutStage2(message);
    const auto first = findSpinSection(plain.data(), plain.size(), size_t{info.width} * info.height);
    ASSERT_TRUE(first.spin);
    EXPECT_EQ(int(plain[first.kind]), golden.kind);
    EXPECT_EQ(first.rings != 0, golden.rings);
    EXPECT_EQ(first.planes, info.compression_opt != CompressionOption::NONE);
    uint64_t hash = 14695981039346656037ull;
    for (const uint8_t byte : decodeBothWays(message)) {
      hash = (hash ^ byte) * 1099511628211ull;
    }
    EXPECT_EQ(hash, golden.hash) << std::hex << "0x" << hash;
  }
}

// Corrupted payloads (byte flips, bursts of 0xFF / 0x80, long varints, truncation) of real V4, V5 and V6
// messages: the decoder either throws or decodes, and never reads or writes out of bounds nor hits
// undefined behaviour (run under ASan/UBSan). With and without the SIMD block decoders, the outcome is the
// same: both throw, or both write the same bytes. The first payload of each message is not mutated.
// CLOUDINI_FUZZ_ITERATIONS raises the iteration count.
TEST(V6, MutatedPayloadsNeverCrash) {
  size_t iterations = 150;
  if (const char* env = std::getenv("CLOUDINI_FUZZ_ITERATIONS")) {
    iterations = std::strtoul(env, nullptr, 10);
  }
  std::mt19937 rng(10);
  // an OusterPoint and a FLOAT64 without resolution (Gorilla)
  constexpr uint32_t kStep = sizeof(OusterPoint) + sizeof(double);
  auto fields = ousterFields(0.001f);
  fields.push_back({"stamp", sizeof(OusterPoint), FieldType::FLOAT64, std::nullopt});
  auto organized = organizedScan(256, 16, rng);
  auto firing = firingOrderScan(300, 16, rng);
  for (size_t i = 0; i < firing.size(); i += 9) {
    firing[i].x = firing[i].y = firing[i].z = std::numeric_limits<float>::quiet_NaN();
  }
  firing[4].y = std::numeric_limits<float>::quiet_NaN();
  auto huge = firing;
  huge[7].x = 3.0e30f;          // raw geometry
  huge[8].intensity = 1.0e30f;  // raw float column

  const auto spinning = spinningScan(253, 17, 0.0f, rng);
  const auto spinning_nan = spinningScan(1024, 40, std::numeric_limits<float>::quiet_NaN(), rng);  // two chunks

  auto spinning_range = spinningScan(1024, 40, 0.0f, rng);  // t is the range
  for (auto& p : spinning_range) {
    p.t = uint32_t(std::lround(1000.0 * std::hypot(double(p.x), double(p.y), double(p.z))));
  }
  auto linked_fields = fields;
  linked_fields[4].name = "range";
  auto firing_long = firingOrderScan(1200, 32, rng);  // two chunks
  for (auto& p : firing_long) {
    p.ring = uint16_t(p.t % 7);  // no rows
  }
  // two chunks with the rows from the rings, which go up in each column or not
  const auto fired = firedScan(1100, ringsUp(32), 30, rng);
  const auto fired_any_order = firedScan(1100, interleavedRings(), 0, rng);
  const auto fired_moved = movedScan(firedScan(1100, ringsUp(32), 0, rng), 1100, 32, 1.0);
  const auto spinning_mounted = mountedScan(spinningScan(1024, 40, 0.0f, rng), 1);
  const auto spinning_moved = movedScan(spinningScan(1024, 40, 0.0f, rng), 1024, 0, 1.0);

  struct Case {
    const std::vector<OusterPoint>* points;
    uint32_t width, height;
    bool spin = false;
    bool linked = false;
    bool columns = false;  // lidar model on, for a cloud that it does not fit: column sections and byte planes
  };
  auto spinning_uneven = spinningScan(1024, 40, 0.0f, rng);  // azimuths without a constant step
  for (size_t i = 0; i < spinning_uneven.size(); ++i) {
    auto& p = spinning_uneven[i];
    const double turn = 3e-4 * std::sin(double(i % 1024) * 2.4), x = p.x, y = p.y;
    p.x = float(x * std::cos(turn) - y * std::sin(turn)), p.y = float(x * std::sin(turn) + y * std::cos(turn));
  }
  const Case cases[] = {
      {&firing_long, uint32_t(firing_long.size()), 1, true, false, true},
      {&spinning_nan, uint32_t(spinning_nan.size()), 1, true, false, true},
      {&organized, 256, 16},
      {&firing, uint32_t(firing.size()), 1},
      {&huge, uint32_t(huge.size()), 1},
      {&spinning, 253, 17, true},
      {&spinning_nan, 1024, 40, true},
      {&spinning_range, 1024, 40, true, true},
      {&spinning_uneven, 1024, 40, true},
      {&fired, uint32_t(fired.size()), 1, true},
      {&fired_any_order, uint32_t(fired_any_order.size()), 1, true},
      {&fired_moved, uint32_t(fired_moved.size()), 1, true},
      {&spinning_moved, 1024, 40, true},
      {&spinning_mounted, 1024, 40, true}};
  // Byte planes are written only with stage 2, which most edits do not get past. So the edits are also made in the
  // stage-1 bytes that were compressed: the same message without stage 2.
  enum class Stage2 { None, LZ4, ZSTD, Undone };
  size_t geometry_planes = 0, spin_planes = 0, step_tables = 0, residual_tables = 0;
  size_t rings_up = 0, rings_any_order = 0, frames = 0, motions = 0;
  size_t decoded_ok = 0, rejected = 0;
  for (const auto& c : cases) {
    std::vector<uint8_t> cloud(c.points->size() * kStep);
    for (size_t i = 0; i < c.points->size(); ++i) {
      const double stamp = 1703600000.0 + 1e-6 * double(i / 3) + (i % 50 == 0 ? 0.25 : 0.0);
      std::memcpy(cloud.data() + i * kStep, &(*c.points)[i], sizeof(OusterPoint));
      std::memcpy(cloud.data() + i * kStep + sizeof(OusterPoint), &stamp, sizeof(stamp));
    }
    for (uint8_t version : {uint8_t(4), uint8_t(5), uint8_t(6)}) {
      for (const Stage2 stage2 : {Stage2::None, Stage2::LZ4, Stage2::ZSTD, Stage2::Undone}) {
        if (c.spin ? version != 6 : stage2 == Stage2::Undone) {
          continue;
        }
        const auto compression = stage2 == Stage2::None  ? CompressionOption::NONE
                                 : stage2 == Stage2::LZ4 ? CompressionOption::LZ4
                                                         : CompressionOption::ZSTD;
        const auto info = makeInfo(c.linked ? linked_fields : fields, c.width, c.height, kStep, version, compression);
        auto original = encode(info, cloud.data(), cloud.size(), c.spin ? 2 : 0);
        ConstBufferView header_view(original.data(), original.size());
        EncodingInfo header = DecodeHeader(header_view);
        if (stage2 == Stage2::Undone) {
          original = withoutStage2(original);
          header.compression_opt = CompressionOption::NONE;
          header_view = ConstBufferView(original.data(), original.size());
          // what the first chunk has, to be sure that there is something of each kind to edit
          const SpinSection first = findSpinSection(original.data(), original.size(), c.points->size());
          geometry_planes += first.geometry_planes != 0;
          if (first.spin) {
            const uint8_t kind = original[first.kind];
            spin_planes += first.planes;
            rings_up += first.rings != 0 && first.places == 0;
            rings_any_order += first.places != 0;
            step_tables += (kind & 3) == 1;
            residual_tables += (kind & 3) == 2;
            frames += (kind & 12) == 4;
            motions += (kind & 8) != 0;
          }
        }
        // the starts of the tables of a spin section, for some of the edits
        std::vector<size_t> tables;
        if (c.spin && !c.columns && (stage2 == Stage2::None || stage2 == Stage2::Undone)) {
          const SpinSection first = findSpinSection(header_view.data(), header_view.size(), c.points->size());
          for (const size_t table : {first.rings, first.parameters, first.frame, first.places}) {
            if (table != 0) {
              tables.push_back(table);
            }
          }
        }
        if (c.spin && compression == CompressionOption::NONE) {
          ASSERT_EQ(header_view.data()[sizeof(uint32_t)], c.columns ? 1 : 2);  // the geometry mode of the first chunk
          if (c.linked) {  // after the mode, the predictor, the lag (2 bytes), the mask kind and the mask
            ASSERT_EQ(header_view.data()[sizeof(uint32_t) + 5 + 32768 / 8], 5);  // 1 + the index of the field
          }
        }
        const size_t body = original.size() - header_view.size();
        std::vector<uint8_t> out(cloud.size());
        std::vector<uint8_t> out_per_value(out.size());
        for (size_t it = 0; it < iterations; ++it) {
          auto msg = original;
          const int edits = it == 0 ? 0 : 1 + int(rng() % 4);
          for (int e = 0; e < edits; ++e) {
            const size_t len = msg.size() - body;  // current size: an earlier edit may have truncated msg
            // half of the edits of a spin payload in its first bytes: the header and the parameters of the model
            size_t pos = body + rng() % (c.spin && (rng() & 1) ? std::min<size_t>(len, 4000) : len);
            if (!tables.empty() && rng() % 4 == 0) {
              pos = std::min(msg.size() - 1, body + tables[rng() % tables.size()] + rng() % 24);
            }
            switch (rng() % 5) {
              case 0:
                msg[pos] ^= uint8_t(1u << (rng() % 8));
                break;
              case 1:
                msg[pos] = uint8_t(rng());
                break;
              case 2:  // burst of 0xFF or 0x80: long or overlong varints
                for (size_t k = pos; k < std::min(msg.size(), pos + 1 + rng() % 12); ++k) {
                  msg[k] = (rng() & 1) ? 0xFF : 0x80;
                }
                break;
              case 3: {  // a 10-byte varint: the largest residual / run length / size
                const uint8_t v[10] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01};
                for (size_t k = 0; k < 10 && pos + k < msg.size(); ++k) {
                  msg[pos + k] = v[k];
                }
              } break;
              default:
                msg.resize(body + rng() % len);
                break;
            }
            if (msg.size() <= body) {
              break;
            }
          }
          const auto decodes = [&](std::vector<uint8_t>& points, bool block_decoders) {
            const BlockSwitch use(detail::g_block_decoders, block_decoders);
            std::fill(points.begin(), points.end(), uint8_t{0xAB});
            ConstBufferView payload(msg.data() + body, msg.size() - body);
            try {
              PointcloudDecoder().decode(header, payload, BufferView(points.data(), points.size()));
              return true;
            } catch (const std::exception&) {
              return false;
            }
          };
          const bool ok = decodes(out, true);
          const bool ok_per_value = decodes(out_per_value, false);
          ASSERT_EQ(ok, ok_per_value) << "version " << int(version) << " " << int(stage2) << " iteration " << it;
          ASSERT_TRUE(!ok || out == out_per_value) << "version " << int(version) << " iteration " << it;
          ASSERT_TRUE(ok || it > 0) << "version " << int(version);
          ok ? ++decoded_ok : ++rejected;
        }
      }
    }
  }
  EXPECT_GT(rejected, 0u);
  EXPECT_GT(geometry_planes, 0u);
  EXPECT_GT(spin_planes, 0u);
  EXPECT_GT(step_tables, 0u);
  EXPECT_GT(residual_tables, 0u);
  EXPECT_GT(rings_up, 0u);
  EXPECT_GT(rings_any_order, 0u);
  EXPECT_GT(frames, 0u);
  EXPECT_GT(motions, 1u);  // with and without rings
  std::cout << "mutated payloads: " << decoded_ok << " decoded, " << rejected << " rejected\n";
}

// One encoder for a stream of unorganized clouds of varying size: the cache keeps the encoder (and the V6
// choices), the header carries each cloud's size, and every cloud round-trips.
TEST(V6, EncoderCacheAcrossCloudSizes) {
  std::mt19937 rng(11);
  const auto fields = ousterFields(0.001f);
  const auto full = firingOrderScan(1100, 32, rng);  // two chunks at full size
  PointcloudEncoderCache cache;
  const PointcloudEncoder* first = nullptr;
  for (size_t points : {size_t(35200), size_t(34000), size_t(20000), size_t(35000), size_t(64)}) {
    std::vector<OusterPoint> cloud(full.begin(), full.begin() + points);
    const auto info = makeInfo(fields, uint32_t(points), 1, sizeof(OusterPoint), 6, CompressionOption::ZSTD);
    auto& encoder = cache.get(info);
    if (!first) {
      first = &encoder;
    }
    ASSERT_EQ(&encoder, first) << points;  // reused
    std::vector<uint8_t> encoded;
    encoder.encode(
        ConstBufferView(reinterpret_cast<const uint8_t*>(cloud.data()), cloud.size() * sizeof(OusterPoint)), encoded);
    EncodingInfo header;
    const auto decoded = decode(encoded, &header);
    ASSERT_EQ(header.width, points);
    const auto v5 = decode(encode(
        makeInfo(fields, uint32_t(points), 1, sizeof(OusterPoint), 5, CompressionOption::ZSTD), cloud.data(),
        cloud.size() * sizeof(OusterPoint)));
    expectGeometryAndFields(cloud, decoded, v5, 0.001f);
  }
  // another version (or other fields) needs another encoder
  auto v5_info = makeInfo(fields, 64, 1, sizeof(OusterPoint), 5, CompressionOption::ZSTD);
  EXPECT_EQ(cache.get(v5_info).getEncodingInfo().version, 5);
}

TEST(V6, EncoderCacheComparesTheLaterCompression) {
  auto info = makeInfo(ousterFields(0.001f), 64, 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
  PointcloudEncoderCache cache;
  for (const auto later : {CompressionOption::NONE, CompressionOption::ZSTD, CompressionOption::LZ4}) {
    info.later_compression = later;
    EXPECT_EQ(cache.get(info, 1).getEncodingInfo().later_compression, later);
  }
}

TEST(V6, EncoderCacheRejectsVersionsNoDecoderReads) {
  auto info = makeInfo(ousterFields(0.001f), 64, 1, sizeof(OusterPoint), 6, CompressionOption::NONE);
  PointcloudEncoderCache cache;
  cache.get(info);
  for (const uint8_t version : {0, 1, kMaxEncodingVersion + 1, 255}) {
    info.version = version;
    EXPECT_THROW(PointcloudEncoderCache().get(info), std::runtime_error) << int(version);
    EXPECT_THROW(cache.get(info), std::runtime_error) << int(version);
  }
}

TEST(V6, EncoderRejectsVersionsNoDecoderReads) {
  // the version goes into the header as two digits: writing one the decoders reject would only fail downstream
  const auto fields = ousterFields(0.001f);
  for (uint8_t version : {uint8_t(0), uint8_t(1), uint8_t(kMaxEncodingVersion + 1), uint8_t(255)}) {
    EXPECT_THROW(
        PointcloudEncoder(makeInfo(fields, 64, 1, sizeof(OusterPoint), version, CompressionOption::ZSTD)),
        std::runtime_error)
        << int(version);
  }
}

// A resolution below 1 / FLT_MAX has an infinite inverse in float precision, and 0 times infinity is NaN:
// such a value takes the double-precision path, where it quantizes to 0.
TEST(V6, ResolutionWithInfiniteFloatInverse) {
  struct Point {
    float x, y, z, w;
  };
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float resolution = 1e-40f;
  ASSERT_TRUE(std::isinf(1.0f / resolution));
  // more NaN points than zero points: the mask kind is NaN, so the zero points are coded
  std::vector<Point> points(1000);
  for (size_t i = 0; i < points.size(); ++i) {
    points[i] = (i % 3 == 0) ? Point{0.0f, 0.0f, 0.0f, 0.0f} : Point{nan, nan, nan, 0.0f};
  }
  points[7] = {0.0f, nan, 0.0f, 0.0f};
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, resolution},
      {"y", offsetof(Point, y), FieldType::FLOAT32, resolution},
      {"z", offsetof(Point, z), FieldType::FLOAT32, resolution},
      {"w", offsetof(Point, w), FieldType::FLOAT32, resolution}};
  const uint32_t n = uint32_t(points.size());
  PointcloudEncoder encoder(makeInfo(fields, n, 1, sizeof(Point), 6, CompressionOption::ZSTD));
  for (int round = 0; round < 3; ++round) {  // the probing encode, then the one-pass encodes
    std::vector<uint8_t> encoded;
    encoder.encode(ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), n * sizeof(Point)), encoded);
    const auto decoded = decode(encoded);
    ASSERT_EQ(decoded.size(), n * sizeof(Point));
    for (size_t i = 0; i < points.size(); ++i) {
      Point out;
      std::memcpy(&out, decoded.data() + i * sizeof(Point), sizeof(Point));
      const float expected[4] = {points[i].x, points[i].y, points[i].z, points[i].w};
      const float actual[4] = {out.x, out.y, out.z, out.w};
      for (int k = 0; k < 4; ++k) {
        if (std::isnan(expected[k])) {
          ASSERT_TRUE(std::isnan(actual[k])) << "round " << round << " point " << i << " field " << k;
        } else {
          ASSERT_EQ(actual[k], expected[k]) << "round " << round << " point " << i << " field " << k;
        }
      }
    }
  }
}

// The difference of two 64-bit values can need 65 bits: the encoders wrap around, as the decoders do
// (no signed overflow, checked by UBSan).
TEST(V6, IntegerDeltasWrapAround) {
  struct Point {
    float x, y, z;
    uint32_t count;
    int64_t noise;
    uint64_t ramp;
    int64_t alternating;
  };
  static_assert(sizeof(Point) == 40);
  std::mt19937_64 rng(11);
  std::vector<Point> points(10000);  // more than the 4096 points the integer modes are probed on
  for (size_t i = 0; i < points.size(); ++i) {
    auto& p = points[i];
    p.x = 0.01f * float(i % 100);
    p.y = 0.01f * float(i / 100);
    p.z = 1.0f;
    p.count = uint32_t(i);
    p.noise = static_cast<int64_t>(rng());
    p.ramp = uint64_t(i) * 0x3000000000000001ULL;  // a constant step that wraps around
    p.alternating = (i % 2) ? std::numeric_limits<int64_t>::max() - int64_t(i)
                            : std::numeric_limits<int64_t>::min() + 1 + int64_t(i);
  }
  const std::vector<PointField> fields = {
      {"x", offsetof(Point, x), FieldType::FLOAT32, 0.001f},
      {"y", offsetof(Point, y), FieldType::FLOAT32, 0.001f},
      {"z", offsetof(Point, z), FieldType::FLOAT32, 0.001f},
      {"count", offsetof(Point, count), FieldType::UINT32, std::nullopt},
      {"noise", offsetof(Point, noise), FieldType::INT64, std::nullopt},
      {"ramp", offsetof(Point, ramp), FieldType::UINT64, std::nullopt},
      {"alternating", offsetof(Point, alternating), FieldType::INT64, std::nullopt}};
  const uint32_t n = uint32_t(points.size());
  for (const uint8_t version : {uint8_t(4), uint8_t(5), uint8_t(6)}) {
    for (const auto compression : {CompressionOption::NONE, CompressionOption::ZSTD}) {
      const auto decoded =
          decode(encode(makeInfo(fields, n, 1, sizeof(Point), version, compression), points.data(), n * sizeof(Point)));
      ASSERT_EQ(decoded.size(), n * sizeof(Point));
      for (size_t i = 0; i < points.size(); ++i) {
        Point out;
        std::memcpy(&out, decoded.data() + i * sizeof(Point), sizeof(Point));
        ASSERT_EQ(out.count, points[i].count) << "version " << int(version) << " point " << i;
        ASSERT_EQ(out.noise, points[i].noise) << "version " << int(version) << " point " << i;
        ASSERT_EQ(out.ramp, points[i].ramp) << "version " << int(version) << " point " << i;
        ASSERT_EQ(out.alternating, points[i].alternating) << "version " << int(version) << " point " << i;
      }
    }
  }
}

// The encoded and decoded bytes do not depend on the platform: hashes from the x86-64 build. The values are
// built without libm; they include rounding ties, infinities, NaN and values out of the int32 and int64 ranges.
TEST(V6, SameBytesOnEveryPlatform) {
  struct Point {
    float x, y, z, intensity;
    double range;
    uint32_t t;
    float gain;
  };
  constexpr float kInf = std::numeric_limits<float>::infinity();
  constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
  auto make_cloud = [&](bool special) {
    std::mt19937 rng(7);
    auto value = [&](uint32_t steps, float unit) { return (float(rng() % steps) - float(steps / 2)) * unit; };
    std::vector<Point> points(5000);
    for (size_t i = 0; i < points.size(); ++i) {
      auto& p = points[i];
      p = {float(i % 640) * 0.0117f + value(64, 0x1p-11f),
           value(4096, 0x1p-6f),
           value(1 << 20, 0x1p-10f),
           float(rng() % 255),
           double(value(1 << 22, 0x1p-9f)) * 1.1,
           uint32_t(i * 55),
           value(1000, 0.0137f)};
      if (special && i % 97 == 0) {
        const float specials[] = {kInf, -kInf, kNaN, 3e6f, -3e15f, 1e30f, -0.0f, 0x1p-12f};
        const float s = specials[rng() % 8];
        (i % 2 ? p.x : p.gain) = s;
        p.intensity = s;
        p.range = double(s);
      }
    }
    return points;
  };
  uint64_t hash = 14695981039346656037ull;  // FNV-1a
  auto add = [&hash](const std::vector<uint8_t>& bytes) {
    for (const uint8_t byte : bytes) {
      hash = (hash ^ byte) * 1099511628211ull;
    }
  };
  std::vector<uint64_t> hashes;
  for (const uint8_t version : {uint8_t(4), uint8_t(5), uint8_t(6)}) {
    for (const bool special : {false, true}) {
      hash = 14695981039346656037ull;
      const auto points = make_cloud(special);
      const size_t size = points.size() * sizeof(Point);
      for (const float resolution : {0.001f, 0x1p-9f}) {  // a power of 2 has many ties
        const std::vector<PointField> fields = {
            {"x", offsetof(Point, x), FieldType::FLOAT32, resolution},
            {"y", offsetof(Point, y), FieldType::FLOAT32, resolution},
            {"z", offsetof(Point, z), FieldType::FLOAT32, resolution},
            {"intensity", offsetof(Point, intensity), FieldType::FLOAT32, resolution},
            {"range", offsetof(Point, range), FieldType::FLOAT64, resolution},
            {"t", offsetof(Point, t), FieldType::UINT32, std::nullopt},
            {"gain", offsetof(Point, gain), FieldType::FLOAT32, resolution}};
        for (const bool refine : {false, true}) {
          auto info = makeInfo(fields, uint32_t(points.size()), 1, sizeof(Point), version, CompressionOption::NONE);
          if (refine) {
            RefineResolutionsToData(info, ConstBufferView(reinterpret_cast<const uint8_t*>(points.data()), size));
          }
          const auto encoded = encode(info, points.data(), size);
          add(encoded);
          add(decode(encoded));
        }
      }
      hashes.push_back(hash);
    }
  }
  const std::vector<uint64_t> expected = {10291309145279895670ull, 15801542487809498073ull, 3743626780513127252ull,
                                          3649789223992122926ull,  747898691760763723ull,   5770573253923214830ull};
  EXPECT_EQ(hashes, expected);
}
