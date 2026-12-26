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

#include "cloudini_lib/cloudini.hpp"

#if defined(__SSE4_1__)
#include <immintrin.h>
#endif

#if defined(__linux__)
#include <sched.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <future>
#include <iomanip>
#include <limits>
#include <locale>
#include <numeric>
#include <span>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <vector>

#include "chunk_writer.hpp"
#include "cloudini_lib/encoding_utils.hpp"
#include "cloudini_lib/yaml_parser.hpp"
#include "codec_common.hpp"
#include "v4_codec.hpp"
#include "v5_codec.hpp"
#include "v6_codec.hpp"

namespace Cloudini {

namespace {

void ensureScratchBuffer(std::unique_ptr<uint8_t[]>& buffer, size_t& capacity, size_t required_capacity) {
  if (capacity >= required_capacity) {
    return;
  }
  buffer.reset(new uint8_t[required_capacity]);
  capacity = required_capacity;
}

// The YAML header is part of the wire format: numbers must always be written and
// parsed with '.' as decimal separator and without thousands grouping, whatever
// the C locale (setlocale) or the global C++ locale (std::locale::global) is.
// We use streams imbued with the classic locale rather than std::to_chars /
// std::from_chars for floats, because those are not available on every
// standard library we support (e.g. older libc++ used by Emscripten / macOS).

// Parses a number in the classic locale; trailing whitespace is allowed. False when `str` is not a number
// or is too large for a float.
bool ParseFloat(const std::string& str, float& value) {
  std::istringstream iss(str);
  iss.imbue(std::locale::classic());
  iss >> value;
  if (iss.fail()) {
    // libc++ (macOS, Emscripten) also fails when the value is a subnormal float, which libstdc++ reads:
    // parse it as a double, where it is a normal number.
    iss = std::istringstream(str);
    iss.imbue(std::locale::classic());
    double wide = 0.0;
    iss >> wide;
    if (iss.fail() || !(std::fabs(wide) < static_cast<double>(std::numeric_limits<float>::min()))) {
      return false;
    }
    value = static_cast<float>(wide);
  }
  iss >> std::ws;
  return iss.eof();
}

// Shortest representation that parses back to exactly the same float.
std::string FloatToString(float value) {
  std::string out;
  for (int precision = 6; precision <= std::numeric_limits<float>::max_digits10; ++precision) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::setprecision(precision) << value;
    out = oss.str();

    float parsed = 0.0F;
    if (ParseFloat(out, parsed) && parsed == value) {
      break;
    }
  }
  return out;
}

float FloatFromString(const std::string& str) {
  float value = 0.0F;
  if (!ParseFloat(str, value)) {
    throw std::runtime_error("Failed to parse float value: " + str);
  }
  return value;
}

}  // namespace

const char* ToString(const FieldType& type) {
  switch (type) {
    case FieldType::INT8:
      return "INT8";
    case FieldType::UINT8:
      return "UINT8";
    case FieldType::INT16:
      return "INT16";
    case FieldType::UINT16:
      return "UINT16";
    case FieldType::INT32:
      return "INT32";
    case FieldType::UINT32:
      return "UINT32";
    case FieldType::FLOAT32:
      return "FLOAT32";
    case FieldType::FLOAT64:
      return "FLOAT64";
    case FieldType::INT64:
      return "INT64";
    case FieldType::UINT64:
      return "UINT64";

    case FieldType::UNKNOWN:
    default:
      return "UNKNOWN";
  }
}

const char* ToString(const EncodingOptions& opt) {
  switch (opt) {
    case EncodingOptions::NONE:
      return "NONE";
    case EncodingOptions::LOSSY:
      return "LOSSY";
    case EncodingOptions::LOSSLESS:
      return "LOSSLESS";
    default:
      return "UNKNOWN";
  }
}

const char* ToString(const CompressionOption& opt) {
  switch (opt) {
    case CompressionOption::NONE:
      return "NONE";
    case CompressionOption::LZ4:
      return "LZ4";
    case CompressionOption::ZSTD:
      return "ZSTD";
    default:
      return "UNKNOWN";
  }
}

EncodingOptions EncodingOptionsFromString(std::string_view str) {
  if (str == "NONE") {
    return EncodingOptions::NONE;
  } else if (str == "LOSSY") {
    return EncodingOptions::LOSSY;
  } else if (str == "LOSSLESS") {
    return EncodingOptions::LOSSLESS;
  } else {
    int val = std::stoi(std::string(str));
    if (val >= static_cast<int>(EncodingOptions::NONE) && val <= static_cast<int>(EncodingOptions::LOSSLESS)) {
      return static_cast<EncodingOptions>(val);
    }
  }
  throw std::runtime_error("Invalid EncodingOptions string: " + std::string(str));
}

FieldType FieldTypeFromString(std::string_view str) {
  if (str == "INT8") {
    return FieldType::INT8;
  } else if (str == "UINT8") {
    return FieldType::UINT8;
  } else if (str == "INT16") {
    return FieldType::INT16;
  } else if (str == "UINT16") {
    return FieldType::UINT16;
  } else if (str == "INT32") {
    return FieldType::INT32;
  } else if (str == "UINT32") {
    return FieldType::UINT32;
  } else if (str == "FLOAT32") {
    return FieldType::FLOAT32;
  } else if (str == "FLOAT64") {
    return FieldType::FLOAT64;
  } else if (str == "INT64") {
    return FieldType::INT64;
  } else if (str == "UINT64") {
    return FieldType::UINT64;
  } else {
    int val = std::stoi(std::string(str));
    if (val >= static_cast<int>(FieldType::UNKNOWN) && val <= static_cast<int>(FieldType::UINT64)) {
      return static_cast<FieldType>(val);
    }
  }
  throw std::runtime_error("Invalid FieldType string: " + std::string(str));
}

CompressionOption CompressionOptionFromString(std::string_view str) {
  if (str == "NONE") {
    return CompressionOption::NONE;
  } else if (str == "LZ4") {
    return CompressionOption::LZ4;
  } else if (str == "ZSTD") {
    return CompressionOption::ZSTD;
  } else {
    int val = std::stoi(std::string(str));
    if (val >= static_cast<int>(CompressionOption::NONE) && val <= static_cast<int>(CompressionOption::ZSTD)) {
      return static_cast<CompressionOption>(val);
    }
  }
  throw std::runtime_error("Invalid CompressionOption string: " + std::string(str));
}

std::string EncodingInfoToYAML(const EncodingInfo& info) {
  std::ostringstream yaml;
  yaml.imbue(std::locale::classic());  // no thousands grouping in integers
  yaml << "version: " << static_cast<int>(info.version) << "\n";
  yaml << "width: " << info.width << "\n";
  yaml << "height: " << info.height << "\n";
  yaml << "point_step: " << info.point_step << "\n";
  yaml << "encoding_opt: " << ToString(info.encoding_opt) << "\n";
  yaml << "compression_opt: " << ToString(info.compression_opt) << "\n";
  if (!info.encoding_config.empty()) {
    yaml << "encoding_config: " << info.encoding_config << "\n";
  }

  yaml << "fields:\n";

  for (const auto& field : info.fields) {
    yaml << "  - name: " << field.name << "\n";
    yaml << "    offset: " << field.offset << "\n";
    yaml << "    type: " << ToString(field.type) << "\n";
    if (field.resolution.has_value()) {
      yaml << "    resolution: " << FloatToString(field.resolution.value()) << "\n";
    } else {
      yaml << "    resolution: null\n";
    }
  }
  return yaml.str();
}

EncodingInfo EncodingInfoFromYAML(std::string_view yaml) {
  EncodingInfo info;

  // Parse YAML using the new parser
  auto root = YAML::parse(yaml);

  // Read top-level fields
  info.version = root["version"].as<uint8_t>();
  info.width = root["width"].as<uint32_t>();
  info.height = root["height"].as<uint32_t>();
  info.point_step = root["point_step"].as<uint32_t>();
  info.encoding_opt = EncodingOptionsFromString(root["encoding_opt"].as<std::string_view>());
  info.compression_opt = CompressionOptionFromString(root["compression_opt"].as<std::string_view>());

  // encoding_config might be empty in older versions
  if (!root["encoding_config"].isNull() && root["encoding_config"].isString()) {
    info.encoding_config = root["encoding_config"].as<std::string>();
  }

  // Parse fields array
  const auto& fields_node = root["fields"];
  if (fields_node.isSequence()) {
    for (size_t i = 0; i < fields_node.size(); ++i) {
      const auto& field_node = fields_node[i];
      PointField field;
      field.name = field_node["name"].as<std::string>();
      field.offset = field_node["offset"].as<uint32_t>();
      field.type = FieldTypeFromString(field_node["type"].as<std::string_view>());

      std::string res_str = field_node["resolution"].as<std::string>();
      if (res_str != "null") {
        field.resolution = FloatFromString(res_str);
      }
      info.fields.push_back(field);
    }
  }

  return info;
}

size_t ComputeHeaderSize(const std::vector<PointField>& fields) {
  size_t header_size = kMagicHeaderLength + 2;       // 2 bytes for version number
  header_size += sizeof(uint32_t);                   // width
  header_size += sizeof(uint32_t);                   // height
  header_size += sizeof(uint32_t);                   // point_step
  header_size += sizeof(uint8_t) + sizeof(uint8_t);  // encoding and compression stage options
  header_size += sizeof(uint16_t);                   // fields count

  for (const auto& field : fields) {
    header_size += field.name.size() + sizeof(uint16_t);  // name
    header_size += sizeof(uint32_t);                      // offset
    header_size += sizeof(uint8_t);                       // type
    header_size += sizeof(float);                         // resolution
  }
  return header_size;
}

namespace {

double readFloatField(const uint8_t* ptr, FieldType type) {
  if (type == FieldType::FLOAT32) {
    float value;
    memcpy(&value, ptr, sizeof(value));
    return value;
  }
  double value;
  memcpy(&value, ptr, sizeof(value));
  return value;
}

// A refined grid may add at most this fraction of the original resolution to the decoding error.
constexpr double kRefinementTolerance = 1e-3;

// Coarsest resolution (a multiple of `resolution`) whose grid contains every value of the field.
float refinedResolution(const PointField& field, float resolution, ConstBufferView cloud_data, size_t point_step) {
  const size_t points = cloud_data.size() / point_step;
  auto value_at = [&](size_t i) {
    return readFloatField(cloud_data.data() + i * point_step + field.offset, field.type);
  };

  // Integer values: stored exactly with resolution 1.
  bool all_integers = true;
  bool any_value = false;
  size_t first = 0;
#if defined(__SSE4_1__)
  // FLOAT32, 4 values per step: the same answers as the loop below (an infinity returns `resolution`
  // wherever it is, so the order of the checks does not matter).
  if (field.type == FieldType::FLOAT32) {
    const uint8_t* base = cloud_data.data() + field.offset;
    const __m128 sign = _mm_set1_ps(-0.0f), infinity = _mm_set1_ps(INFINITY);
    int any_value_bits = 0;
    for (; first + 4 <= points; first += 4) {
      // built in registers: a 16-byte load of 4 separate 4-byte stores would miss store-to-load forwarding
      const uint8_t* p = base + first * point_step;
      float f0, f1, f2, f3;
      memcpy(&f0, p, sizeof(float));
      memcpy(&f1, p + point_step, sizeof(float));
      memcpy(&f2, p + 2 * point_step, sizeof(float));
      memcpy(&f3, p + 3 * point_step, sizeof(float));
      const __m128 v = _mm_setr_ps(f0, f1, f2, f3);
      const __m128 is_value = _mm_cmpord_ps(v, v);
      if (_mm_movemask_ps(_mm_cmpeq_ps(_mm_andnot_ps(sign, v), infinity)) != 0) {
        return resolution;
      }
      any_value_bits |= _mm_movemask_ps(is_value);
      const __m128 is_integer = _mm_cmpeq_ps(_mm_round_ps(v, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC), v);
      if (_mm_movemask_ps(_mm_andnot_ps(is_integer, is_value)) != 0) {
        break;  // a fraction among these 4 values: the loop below stops at it
      }
    }
    any_value = any_value_bits != 0;
  }
#endif
  for (size_t i = first; i < points; ++i) {
    const double value = value_at(i);
    if (std::isnan(value)) {
      continue;
    }
    if (!std::isfinite(value)) {
      return resolution;
    }
    any_value = true;
    if (value != std::nearbyint(value)) {
      all_integers = false;
      break;
    }
  }
  if (!any_value) {
    return resolution;
  }
  if (all_integers) {
    return std::max(resolution, 1.0F);
  }

  // Otherwise: greatest common divisor g of the quantized values. With round(v / r) = k * g, v is within
  // r / 2 of k * (g * r), so the coarser resolution g * r keeps the original error bound.
  const double inv_resolution = 1.0 / static_cast<double>(resolution);
  double max_abs_value = 0.0;
  double max_quantized = 0.0;
  uint64_t gcd = 0;
  double gcd_value = 0.0;
  double inv_gcd = 0.0;
  size_t next = 0;
#if defined(__SSE4_1__)
  // FLOAT32, 4 values per step while they are all multiples of the divisor found so far: the arithmetic of the
  // loop below. Returns how many of the values from `i` it has handled; the loop takes over at the first group
  // with a NaN, a value out of range or a new divisor.
  auto skip_multiples = [&](size_t i) {
    const size_t start = i;
    const __m128d abs_mask = _mm_castsi128_pd(_mm_set1_epi64x(std::numeric_limits<int64_t>::max()));
    const __m128d inv_res = _mm_set1_pd(inv_resolution), limit = _mm_set1_pd(9.0e15);
    const __m128d g = _mm_set1_pd(gcd_value), inv_g = _mm_set1_pd(inv_gcd);
    __m128d largest_value = _mm_setzero_pd(), largest_quantized = _mm_setzero_pd();
    const uint8_t* p = cloud_data.data() + i * point_step + field.offset;
    for (; i + 4 <= points; i += 4, p += 4 * point_step) {
      float f0, f1, f2, f3;
      memcpy(&f0, p, sizeof(float));
      memcpy(&f1, p + point_step, sizeof(float));
      memcpy(&f2, p + 2 * point_step, sizeof(float));
      memcpy(&f3, p + 3 * point_step, sizeof(float));
      const __m128d v[2] = {
          _mm_and_pd(_mm_cvtps_pd(_mm_setr_ps(f0, f1, 0.0F, 0.0F)), abs_mask),
          _mm_and_pd(_mm_cvtps_pd(_mm_setr_ps(f2, f3, 0.0F, 0.0F)), abs_mask)};
      __m128d q[2], ok = _mm_castsi128_pd(_mm_set1_epi32(-1));
      for (int k = 0; k < 2; ++k) {
        q[k] = _mm_round_pd(_mm_mul_pd(v[k], inv_res), _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
        const __m128d steps = _mm_round_pd(_mm_mul_pd(q[k], inv_g), _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
        // false for NaN and infinity
        ok = _mm_and_pd(ok, _mm_and_pd(_mm_cmplt_pd(q[k], limit), _mm_cmpeq_pd(_mm_mul_pd(steps, g), q[k])));
      }
      if (_mm_movemask_pd(ok) != 3) {
        break;
      }
      largest_value = _mm_max_pd(largest_value, _mm_max_pd(v[0], v[1]));
      largest_quantized = _mm_max_pd(largest_quantized, _mm_max_pd(q[0], q[1]));
    }
    auto fold = [](double current, __m128d lanes) {
      return std::max({current, _mm_cvtsd_f64(lanes), _mm_cvtsd_f64(_mm_unpackhi_pd(lanes, lanes))});
    };
    max_abs_value = fold(max_abs_value, largest_value);
    max_quantized = fold(max_quantized, largest_quantized);
    return i - start;
  };
#endif
  for (size_t i = 0; i < points; ++i) {
#if defined(__SSE4_1__)
    if (i >= next && gcd != 0 && field.type == FieldType::FLOAT32) {
      i += skip_multiples(i);
      next = i + 4;  // not again before the group it stopped at is done
      if (i >= points) {
        break;
      }
    }
#endif
    const double value = value_at(i);
    if (std::isnan(value)) {
      continue;
    }
    if (!std::isfinite(value)) {
      return resolution;
    }
    const double quantized = std::fabs(std::nearbyint(value * inv_resolution));
    if (quantized >= 9.0e15) {  // beyond the exact integers of a double
      return resolution;
    }
    max_abs_value = std::max(max_abs_value, std::fabs(value));
    max_quantized = std::max(max_quantized, quantized);
    // cheap divisibility test first; a real gcd only when it fails
    if (gcd != 0 && std::nearbyint(quantized * inv_gcd) * gcd_value == quantized) {
      continue;
    }
    gcd = std::gcd(gcd, static_cast<uint64_t>(quantized));
    if (gcd == 1) {
      return resolution;
    }
    gcd_value = static_cast<double>(gcd);
    inv_gcd = 1.0 / gcd_value;
  }
  if (gcd <= 1) {
    return resolution;
  }

  // The header stores the new resolution as a float R, which is not exactly g * r, and the decoder
  // multiplies in the precision of the field: for large values k * R can land further from v than
  // the original q * r. Decode every value both ways, as the decoder does, and keep R only if no
  // value decodes further than r / 2 + kRefinementTolerance * r from the original. The bound is absolute:
  // for large values the float path of V4 is itself further than r / 2, but V6 quantizes those in double
  // precision and stays within r / 2, so "no worse than the float path" would loosen V6's bound.
  const double exact = static_cast<double>(resolution) * static_cast<double>(gcd);
  const float refined = static_cast<float>(exact);
  const double tolerance = kRefinementTolerance * static_cast<double>(resolution);

  // Cheap sufficient condition first, typical of small values (a reflectance in [0, 1]): while the steps
  // k = q / g stay small, the encoders compute exactly k (v / R is within 1 / (2g) + float rounding of it),
  // and k * R differs from q * r by at most k * |R - g * r| plus the rounding of the product at |v|.
  const bool is_float = field.type == FieldType::FLOAT32;
  const double max_steps = max_quantized / static_cast<double>(gcd);
  const double drift = max_steps * std::fabs(static_cast<double>(refined) - exact);
  const double product_rounding =
      is_float ? static_cast<double>(
                     std::nextafter(static_cast<float>(max_abs_value), INFINITY) - static_cast<float>(max_abs_value))
               : std::nextafter(max_abs_value, INFINITY) - max_abs_value;
  if (max_steps < (is_float ? 0x1p20 : 0x1p50) && drift + product_rounding <= tolerance) {
    return refined;
  }

  // Otherwise check every value:
  // Worst decoding error of `value` with resolution `res`, computed as the encoders and decoders do.
  auto decode_error = [&field](double value, float res) {
    if (field.type == FieldType::FLOAT64) {
      // FieldEncoderFloat_Lossy<double>: round(v * (1 / r)), decoded as steps * r
      const double steps = std::round(value * (1.0 / static_cast<double>(res)));
      return std::fabs(steps * static_cast<double>(res) - value);
    }
    // FLOAT32, in float arithmetic: FieldEncoderFloatN_Lossy multiplies by 1.0F / r and rounds to
    // nearest even (SSE) or away from zero; FieldEncoderFloat_Lossy<float> multiplies by
    // float(1.0 / r). The product is rounded to float precision before the rounding to an integer.
    const float v = static_cast<float>(value);
    double worst = 0.0;
    for (const float multiplier : {1.0F / res, static_cast<float>(1.0 / static_cast<double>(res))}) {
      const float scaled = v * multiplier;
      for (const float steps : {std::nearbyint(scaled), std::round(scaled)}) {
        worst = std::max(worst, std::fabs(static_cast<double>(steps * res) - value));
      }
    }
    return worst;
  };
  const double half_resolution = 0.5 * static_cast<double>(resolution);
  for (size_t i = 0; i < points; ++i) {
    const double value = value_at(i);
    if (std::isnan(value)) {
      continue;
    }
    const double refined_error = decode_error(value, refined);
    if (refined_error > half_resolution + tolerance) {
      return resolution;
    }
  }
  return refined;
}

}  // namespace

void ExpandArrayFields(std::vector<PointField>& fields, const std::vector<uint32_t>& counts, uint32_t point_step) {
  if (fields.size() != counts.size()) {
    throw std::runtime_error("ExpandArrayFields: fields and counts must have the same size");
  }
  if (std::all_of(counts.begin(), counts.end(), [](uint32_t count) { return count <= 1; })) {
    return;
  }
  // The header stores the number of fields as uint16. Checked before adding each element: the counts of a
  // corrupted message can be huge.
  constexpr size_t kMaxFields = std::numeric_limits<uint16_t>::max();
  auto check_size = [](size_t size) {
    if (size > kMaxFields) {
      throw std::runtime_error("ExpandArrayFields: too many elements in the fields");
    }
  };
  check_size(fields.size());
  std::vector<PointField> expanded;
  for (size_t i = 0; i < fields.size(); ++i) {
    const PointField& first = fields[i];
    expanded.push_back(first);
    const auto element_size = static_cast<uint64_t>(SizeOf(first.type));
    if (counts[i] <= 1 || element_size == 0) {  // 0: unknown type
      continue;
    }
    uint64_t end = point_step;
    for (const auto& other : fields) {
      if (other.offset > first.offset) {
        end = std::min<uint64_t>(end, other.offset);
      }
    }
    for (uint32_t k = 1; k < counts[i] && first.offset + (k + uint64_t{1}) * element_size <= end; ++k) {
      PointField element = first;
      element.name += "[" + std::to_string(k) + "]";
      element.offset += static_cast<uint32_t>(k * element_size);
      expanded.push_back(std::move(element));
      check_size(expanded.size());
    }
  }
  fields = std::move(expanded);
}

std::vector<uint32_t> JoinArrayFields(std::vector<PointField>& fields) {
  std::vector<PointField> joined;
  std::vector<uint32_t> counts;
  for (auto& field : fields) {
    if (!joined.empty()) {
      const PointField& first = joined.back();
      const uint32_t index = counts.back();
      if (field.type == first.type &&
          field.offset == first.offset + uint64_t{index} * static_cast<uint64_t>(SizeOf(first.type)) &&
          field.name == first.name + "[" + std::to_string(index) + "]") {
        ++counts.back();
        continue;
      }
    }
    joined.push_back(std::move(field));
    counts.push_back(1);
  }
  fields = std::move(joined);
  return counts;
}

void RefineResolutionsToData(EncodingInfo& info, ConstBufferView cloud_data) {
  if (info.encoding_opt != EncodingOptions::LOSSY || info.point_step == 0) {
    return;
  }
  for (auto& field : info.fields) {
    const bool is_float = field.type == FieldType::FLOAT32 || field.type == FieldType::FLOAT64;
    if (!is_float || !field.resolution || *field.resolution <= 0.0F ||
        static_cast<uint64_t>(field.offset) + SizeOf(field.type) > info.point_step) {
      continue;
    }
    field.resolution = refinedResolution(field, *field.resolution, cloud_data, info.point_step);
  }
}

size_t MaxCompressedSize(const EncodingInfo& info, size_t points_count, bool include_header) {
  if (info.point_step == 0) {
    throw std::runtime_error("point_step cannot be 0");
  }

  constexpr size_t chunk_points = detail::kPointsPerChunk;
  const size_t chunks_count = (points_count / chunk_points) + ((points_count % chunk_points) ? 1 : 0);

  const size_t max_serialized_point_size = detail::MaxSerializedPointSize(info);
  size_t total_size = include_header ? (kMagicHeaderLength + 2 + 1 + EncodingInfoToYAML(info).size() + 1) : 0;

  size_t points_left = points_count;
  for (size_t chunk_idx = 0; chunk_idx < chunks_count; ++chunk_idx) {
    const size_t points_in_chunk = std::min(points_left, chunk_points);
    points_left -= points_in_chunk;
    size_t max_chunk_input_size = points_in_chunk * max_serialized_point_size;
    if (detail::UsesV6Codec(info)) {
      // V6: section headers, the validity mask and the adaptive integer sections
      max_chunk_input_size += info.fields.size() * 32u + 1024u + points_in_chunk / 8 + 64u;
    } else if (detail::UsesV5Codec(info)) {
      // V5 adaptive integer sections add mode/header bytes. Adaptive sections
      // compete using their full encoded size, so any selected mode remains
      // bounded by the delta-varint section plus this fixed slack.
      max_chunk_input_size += info.fields.size() * 32u + 1024u;
    }

    total_size += sizeof(uint32_t);  // chunk size prefix
    total_size += detail::CompressBound(info.compression_opt, max_chunk_input_size);
  }

  return total_size;
}

void EncodeHeader(const EncodingInfo& header, std::vector<uint8_t>& output, HeaderEncoding encoding) {
  output.clear();

  auto write_magic = [&header](BufferView& output_buffer) {
    memcpy(output_buffer.data(), kMagicHeader, kMagicHeaderLength);
    output_buffer.trim_front(kMagicHeaderLength);
    // version as two ASCII digits. Respects header.version so callers can request
    // an older wire format (e.g. v3) for backward compatibility with old readers.
    const uint8_t v = header.version;
    encode<char>('0' + (v / 10), output_buffer);
    encode<char>('0' + (v % 10), output_buffer);
  };

  if (encoding == HeaderEncoding::YAML) {
    const auto yaml_str = EncodingInfoToYAML(header);
    // magic + \n + yaml + \0
    output.resize(yaml_str.size() + 2 + kMagicHeaderLength + 2);
    BufferView output_buffer(output.data(), output.size());

    write_magic(output_buffer);
    encode('\n', output_buffer);  // newline
    memcpy(output_buffer.data(), yaml_str.data(), yaml_str.size());
    output_buffer.trim_front(yaml_str.size());
    encode('\0', output_buffer);  // null terminator
  } else {
    // Binary encoding
    output.resize(ComputeHeaderSize(header.fields));
    BufferView output_buffer(output.data(), output.size());
    write_magic(output_buffer);

    encode(header.width, output_buffer);
    encode(header.height, output_buffer);
    encode(header.point_step, output_buffer);

    encode(static_cast<uint8_t>(header.encoding_opt), output_buffer);
    encode(static_cast<uint8_t>(header.compression_opt), output_buffer);
    encode(static_cast<uint16_t>(header.fields.size()), output_buffer);

    for (const auto& field : header.fields) {
      encode(field.name, output_buffer);
      encode(field.offset, output_buffer);
      encode(static_cast<uint8_t>(field.type), output_buffer);
      if (field.resolution) {
        encode(*field.resolution, output_buffer);
      } else {
        const float res = -1.0;
        encode(res, output_buffer);
      }
    }
  }
}

auto char_to_num = [](char c) -> uint8_t {
  if (c >= '0' && c <= '9') {
    return c - '0';
  }
  return 0;
};

EncodingInfo DecodeHeader(ConstBufferView& input) {
  if (input.size() < static_cast<size_t>(kMagicHeaderLength + 2)) {
    throw std::runtime_error("Input too small to contain Cloudini header");
  }
  const uint8_t* buff = input.data();

  if (memcmp(buff, kMagicHeader, kMagicHeaderLength) != 0) {
    std::string fist_bytes = std::string(reinterpret_cast<const char*>(buff), kMagicHeaderLength);
    throw std::runtime_error(std::string("Invalid magic header. Expected 'CLOUDINI_V', got: ") + fist_bytes);
  }
  input.trim_front(kMagicHeaderLength);

  // next 2 bytes contain the version number as string
  const uint8_t version = char_to_num(input.data()[0]) * 10 + char_to_num(input.data()[1]);
  input.trim_front(2);

  if (version > kMaxEncodingVersion) {
    throw std::runtime_error(
        "Cloudini encoding version " + std::to_string(version) + " is newer than this build reads (up to " +
        std::to_string(kMaxEncodingVersion) + "): update Cloudini (library, ROS package or Foxglove extension)");
  }
  if (version < 2) {
    throw std::runtime_error("Unsupported encoding version: " + std::to_string(version));
  }
  // Note: version 4 adds Gorilla bit-packing for lossless FLOAT32/FLOAT64 XOR residuals.
  // Versions 2 and 3 keep the raw-XOR path (8 bytes per double, 4 bytes per float).

  // YAML payload starts with newline followed by a non-brace; legacy binary
  // payload starts with the brace of an inline schema.
  if (input.size() >= 2 && input.data()[0] == '\n' && input.data()[1] != '{') {
    input.trim_front(1);  // consume newline
    std::string_view yaml_str(reinterpret_cast<const char*>(input.data()), input.size());
    size_t null_pos = yaml_str.find('\0');
    if (null_pos == std::string::npos) {
      throw std::runtime_error("Malformed YAML header: missing null terminator");
    }
    yaml_str = yaml_str.substr(0, null_pos);
    input.trim_front(null_pos + 1);  // consume header + null terminator
    EncodingInfo yaml_header = EncodingInfoFromYAML(yaml_str);
    // The magic-header version is authoritative.
    yaml_header.version = version;
    return yaml_header;
  }

  // Binary encoded header
  EncodingInfo header;
  header.version = version;

  decode(input, header.width);
  decode(input, header.height);
  decode(input, header.point_step);

  uint8_t stage;
  decode(input, stage);
  header.encoding_opt = static_cast<EncodingOptions>(stage);

  decode(input, stage);
  header.compression_opt = static_cast<CompressionOption>(stage);

  uint16_t fields_count = 0;
  decode(input, fields_count);

  for (int i = 0; i < fields_count; ++i) {
    PointField field;
    decode(input, field.name);
    decode(input, field.offset);
    uint8_t type = 0;
    decode(input, type);
    field.type = static_cast<FieldType>(type);
    float res = 0.0;
    decode(input, res);
    if (res > 0) {
      field.resolution = res;
    }
    header.fields.push_back(std::move(field));
  }
  return header;
}

PointcloudEncoder::PointcloudEncoder(const EncodingInfo& info) : info_(info) {
  // Same range as DecodeHeader: a version no decoder reads would only fail on the receiving side.
  if (info_.version < 2 || info_.version > kMaxEncodingVersion) {
    throw std::runtime_error(
        "PointcloudEncoder: unsupported encoding version " + std::to_string(info_.version) + " (valid: 2 to " +
        std::to_string(kMaxEncodingVersion) + ")");
  }
  // The field encoders read SizeOf(type) bytes at field.offset inside every point:
  // a field that does not fit in point_step would read past the end of the cloud.
  for (const auto& field : info_.fields) {
    if (static_cast<uint64_t>(field.offset) + static_cast<uint64_t>(SizeOf(field.type)) > info_.point_step) {
      throw std::runtime_error("PointcloudEncoder: field '" + field.name + "' does not fit in point_step");
    }
  }
  EncodeHeader(info_, header_);

  if (!detail::UsesV6Codec(info_) && !detail::UsesV5Codec(info_)) {
    detail::BuildV4Encoders(info_, encoders_);
  }

  if (info_.compression_opt != CompressionOption::NONE && info_.use_threads) {
    compressing_thread_ = std::thread(&PointcloudEncoder::compressionWorker, this);
  }
}

void PointcloudEncoder::setCloudSize(uint32_t width, uint32_t height) {
  if (width == info_.width && height == info_.height) {
    return;
  }
  info_.width = width;
  info_.height = height;
  header_.clear();
  EncodeHeader(info_, header_);
}

PointcloudEncoder& PointcloudEncoderCache::get(const EncodingInfo& info) {
  if (encoder_) {
    const EncodingInfo& current = encoder_->getEncodingInfo();
    EncodingInfo resized = info;
    resized.width = current.width;
    resized.height = current.height;
    // operator== compares fields, sizes and options, not the version, the configuration or the threading
    if (resized == current && info.version == current.version && info.encoding_config == current.encoding_config &&
        info.use_threads == current.use_threads) {
      encoder_->setCloudSize(info.width, info.height);
      return *encoder_;
    }
  }
  encoder_ = std::make_unique<PointcloudEncoder>(info);
  return *encoder_;
}

PointcloudEncoder::~PointcloudEncoder() {
  if (compressing_thread_.joinable()) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      should_exit_ = true;
    }
    cv_ready_to_compress_.notify_one();
    compressing_thread_.join();
  }
}

void PointcloudEncoder::compressionWorker() {
  try {
    while (true) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_ready_to_compress_.wait(lock, [this] { return has_data_to_compress_ || should_exit_; });

        if (should_exit_) {
          break;
        }
        has_data_to_compress_ = false;
      }

      uint8_t* compressed_chunk_size_ptr = output_view_.data();
      output_view_.trim_front(sizeof(uint32_t));

      ConstBufferView stage1_data(buffer_compressing_.get(), buffer_compressing_size_);
      BufferView compressed_output(output_view_.data(), output_view_.size());
      const uint32_t chunk_size =
          detail::CompressChunk(info_.compression_opt, stage1_data, compressed_output, block_starts_compressing_);
      output_view_ = compressed_output;
      memcpy(compressed_chunk_size_ptr, &chunk_size, sizeof(uint32_t));

      {
        std::lock_guard<std::mutex> lock(mutex_);
        compressed_size_ += chunk_size + sizeof(uint32_t);
        compression_done_ = true;
      }

      cv_done_compressing_.notify_one();
    }
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      worker_failed_ = true;
      worker_exception_ = std::current_exception();
    }
    cv_done_compressing_.notify_all();
  }
}

void PointcloudEncoder::waitForCompressionComplete() {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_done_compressing_.wait(lock, [this] { return compression_done_ || worker_failed_; });
  if (worker_failed_) {
    std::rethrow_exception(worker_exception_);
  }
}

size_t PointcloudEncoder::encode(ConstBufferView cloud_data, std::vector<uint8_t>& output) {
  if (info_.point_step == 0) {
    throw std::runtime_error("point_step cannot be 0");
  }
  if (cloud_data.size() % info_.point_step != 0) {
    throw std::runtime_error("Input cloud_data size is not a multiple of point_step");
  }

  const size_t points_count = cloud_data.size() / info_.point_step;
  // Encode into a scratch buffer and copy out only the bytes produced: growing `output`
  // to the worst-case bound would zero-fill a buffer 2-3x larger than the input on every call.
  const size_t max_size = MaxCompressedSize(info_, points_count, false) + header_.size();
  ensureScratchBuffer(output_scratch_, output_scratch_capacity_, max_size);
  BufferView output_view(output_scratch_.get(), max_size);
  const size_t new_size = encode(cloud_data, output_view, true);
  output.assign(output_scratch_.get(), output_scratch_.get() + new_size);
  return new_size;
}

size_t PointcloudEncoder::encode(ConstBufferView cloud_data, BufferView& output, bool write_header) {
  if (info_.point_step == 0) {
    throw std::runtime_error("point_step cannot be 0");
  }
  if (cloud_data.size() % info_.point_step != 0) {
    throw std::runtime_error("Input cloud_data size is not a multiple of point_step");
  }
  const size_t points_count = cloud_data.size() / info_.point_step;
  // Use header_.size() directly to avoid redundant YAML serialization inside MaxCompressedSize
  const size_t required_capacity = MaxCompressedSize(info_, points_count, false) + (write_header ? header_.size() : 0);
  if (output.size() < required_capacity) {
    throw std::runtime_error("Output buffer too small for worst-case compressed size");
  }

  if (info_.compression_opt != CompressionOption::NONE && info_.use_threads) {
    bool need_respawn = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      need_respawn = worker_failed_;
    }
    if (need_respawn) {
      if (compressing_thread_.joinable()) {
        compressing_thread_.join();
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        worker_failed_ = false;
        worker_exception_ = nullptr;
      }
      compressing_thread_ = std::thread(&PointcloudEncoder::compressionWorker, this);
    }
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    compressed_size_ = 0;
    should_exit_ = false;
    has_data_to_compress_ = false;
    compression_done_ = true;
    buffer_compressing_size_ = 0;
  }
  output_view_ = output;

  // Copy the header at the beginning of the output
  if (write_header) {
    memcpy(output_view_.data(), header_.data(), header_.size());
    compressed_size_ += header_.size();
    output_view_.trim_front(header_.size());
  }

  auto write_stage1_chunk = [&](size_t serialized_size, std::span<const size_t> block_starts) {
    ConstBufferView stage1_data(buffer_.get(), serialized_size);
    if (info_.compression_opt == CompressionOption::NONE || !info_.use_threads) {
      compressed_size_ += detail::WriteStage1Chunk(info_, stage1_data, output_view_, block_starts);
      return;
    }
    waitForCompressionComplete();
    {
      std::unique_lock<std::mutex> lock(mutex_);
      buffer_compressing_size_ = serialized_size;
      block_starts_compressing_.assign(block_starts.begin(), block_starts.end());
      std::swap(buffer_, buffer_compressing_);
      std::swap(buffer_capacity_, buffer_compressing_capacity_);
      has_data_to_compress_ = true;
      compression_done_ = false;
    }
    cv_ready_to_compress_.notify_one();
  };

  const bool v6 = detail::UsesV6Codec(info_);
  const bool v5 = !v6 && detail::UsesV5Codec(info_);
  const size_t stage_capacity =
      v6   ? detail::V6StageBufferSize(info_, detail::kPointsPerChunk)
      : v5 ? detail::V5StageBufferSize(info_, detail::kPointsPerChunk)
           : detail::kPointsPerChunk * std::max<size_t>(info_.point_step, detail::MaxSerializedPointSize(info_));
  ensureScratchBuffer(buffer_, buffer_capacity_, stage_capacity);
  if (info_.compression_opt != CompressionOption::NONE && info_.use_threads) {
    ensureScratchBuffer(buffer_compressing_, buffer_compressing_capacity_, stage_capacity);
  }
  auto get_stage_buffer = [this] { return BufferView(buffer_.get(), buffer_capacity_); };

  if (v6) {
    if (!v6_state_) {
      v6_state_ = std::make_unique<detail::V6EncoderState>();
    }
    detail::EncodeV6Stage1(
        info_, *v6_state_, cloud_data, points_count, detail::kPointsPerChunk, get_stage_buffer, write_stage1_chunk);
  } else if (v5) {
    detail::EncodeV5Stage1(
        info_, cloud_data, points_count, detail::kPointsPerChunk, get_stage_buffer, write_stage1_chunk);
  } else {
    ConstBufferView remaining = cloud_data;
    while (!remaining.empty()) {
      BufferView stage_view(buffer_.get(), buffer_capacity_);
      const size_t serialized_size =
          detail::EncodeV4Stage1Chunk(info_, encoders_, remaining, detail::kPointsPerChunk, stage_view);
      write_stage1_chunk(serialized_size, {});
    }
  }

  if (info_.use_threads && info_.compression_opt != CompressionOption::NONE) {
    waitForCompressionComplete();
  }

  // Return 0 as the actual size is handled by the vector version
  return compressed_size_;
}

//------------------------------------------------------------------------------------------

void PointcloudDecoder::updateDecoders(const EncodingInfo& info) {
  if (detail::UsesV6Codec(info)) {
    detail::BuildV6Decoders(info, decoders_, min_encoded_point_bytes_);
  } else if (detail::UsesV5Codec(info)) {
    detail::BuildV5Decoders(info, decoders_, min_encoded_point_bytes_);
  } else {
    detail::BuildV4Decoders(info, decoders_, min_encoded_point_bytes_);
  }
}

namespace {
// Largest overhang (bytes past point_step) reproduced as older decoders did; see PointcloudDecoder::decode.
constexpr uint64_t kMaxFieldOverhang = 4096;
}  // namespace

void PointcloudDecoder::decode(const EncodingInfo& info, ConstBufferView compressed_data, BufferView output) {
  // The header comes from the message, and encoders before 1.3.1 accepted fields that do not fit in
  // point_step (e.g. a FLOAT32 at offset 12 with point_step 14). The field decoders write SizeOf(type)
  // bytes at field.offset in every point: such a field spills into the next point, which is decoded
  // after it, and past the output buffer for the last point.
  uint64_t overhang = 0;
  for (const auto& field : info.fields) {
    if (field.offset != kDecodeButSkipStore) {
      const uint64_t end = static_cast<uint64_t>(field.offset) + static_cast<uint64_t>(SizeOf(field.type));
      overhang = std::max(overhang, end > info.point_step ? end - info.point_step : 0);
    }
  }
  if (overhang == 0) {
    decodeImpl(info, compressed_data, output);
    return;
  }

  const uint64_t cloud_size = static_cast<uint64_t>(info.width) * info.height * info.point_step;
  if (overhang <= kMaxFieldOverhang && output.size() >= cloud_size) {
    // Decode exactly as older decoders did (same writes, in the same order) into a buffer with room for
    // the overhang of the last point, then keep the points: the output is the same as before, without
    // writing past the caller's buffer.
    std::vector<uint8_t> padded(static_cast<size_t>(cloud_size + overhang));
    decodeImpl(info, compressed_data, BufferView(padded.data(), padded.size()));
    memcpy(output.data(), padded.data(), static_cast<size_t>(cloud_size));
    return;
  }

  // Otherwise (a corrupted or crafted header), such fields are decoded but not stored.
  EncodingInfo in_bounds_info = info;
  for (auto& field : in_bounds_info.fields) {
    if (field.offset != kDecodeButSkipStore &&
        static_cast<uint64_t>(field.offset) + static_cast<uint64_t>(SizeOf(field.type)) > info.point_step) {
      field.offset = kDecodeButSkipStore;
    }
  }
  decodeImpl(in_bounds_info, compressed_data, output);
}

#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
// False when the thread is pinned to one CPU: a second thread would only add its own cost.
static bool hasSecondCpu() {
#if defined(__linux__)
  cpu_set_t allowed;
  if (sched_getaffinity(0, sizeof(allowed), &allowed) == 0) {
    return CPU_COUNT(&allowed) > 1;
  }
#endif
  return std::thread::hardware_concurrency() > 1;
}
#endif

void PointcloudDecoder::decodeImpl(const EncodingInfo& info, ConstBufferView compressed_data, BufferView output) {
  // read the header
  updateDecoders(info);

  // check if the first bytes are the magic header. if they are, skip them
  if (compressed_data.size() >= static_cast<size_t>(kMagicHeaderLength) &&
      memcmp(compressed_data.data(), kMagicHeader, kMagicHeaderLength) == 0) {
    throw std::runtime_error("compressed_data contains the header. You should use DecodeHeader first");
  }

  if (info.version >= 3) {
    // The chunks are independent: find them all first.
    std::vector<ConstBufferView> chunks;
    const size_t points = static_cast<size_t>(info.width) * static_cast<size_t>(info.height);
    while (!compressed_data.empty()) {
      if (chunks.size() * detail::kPointsPerChunk >= points) {
        throw std::runtime_error("Encoded data contains more chunks than declared points");
      }
      uint32_t chunk_size = 0;
      Cloudini::decode(compressed_data, chunk_size);
      if (chunk_size > compressed_data.size()) {
        throw std::runtime_error("Invalid chunk size found while decoding");
      }
      chunks.emplace_back(compressed_data.data(), chunk_size);
      compressed_data.trim_front(chunk_size);
    }
    if (chunks.size() * detail::kPointsPerChunk < points) {
      throw std::runtime_error("Encoded data ended before all declared points were decoded");
    }

    auto decode_chunks = [&](PointcloudDecoder& decoder, size_t first, size_t last) {
      for (size_t k = first; k < last; ++k) {
        const size_t first_point = k * detail::kPointsPerChunk;
        const size_t offset = std::min(output.size(), first_point * info.point_step);
        BufferView chunk_output(output.data() + offset, output.size() - offset);
        decoder.decodeChunk(info, chunks[k], chunk_output, std::min(points - first_point, detail::kPointsPerChunk));
      }
    };
#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
    // The second half of the chunks on another thread, with a decoder of its own, when it is worth a thread.
    // Not when the points overlap (a field ends beyond point_step): those are written in order.
    const size_t half = (chunks.size() + 1) / 2;
    const bool overlap = std::any_of(info.fields.begin(), info.fields.end(), [&](const PointField& field) {
      return field.offset != kDecodeButSkipStore &&
             uint64_t{field.offset} + static_cast<uint64_t>(SizeOf(field.type)) > info.point_step;
    });
    if (info.use_threads && !overlap && points >= half * detail::kPointsPerChunk + detail::kPointsPerChunk / 2 &&
        hasSecondCpu()) {
      // The thread lives inside this call: get() joins it, or the destructor of the future when this half throws.
      std::future<void> second_half;
      try {
        second_half = std::async(std::launch::async, [&] {
          PointcloudDecoder decoder;
          decoder.updateDecoders(info);
          decode_chunks(decoder, half, chunks.size());
        });
      } catch (const std::system_error&) {
        // no thread to be had: decode everything here
      }
      if (second_half.valid()) {
        decode_chunks(*this, 0, half);
        second_half.get();
        return;
      }
    }
#endif
    decode_chunks(*this, 0, chunks.size());
  } else {
    decodeChunk(info, compressed_data, output, /*expected_points=*/0);
  }
}

void PointcloudDecoder::decodeChunk(
    const EncodingInfo& info, ConstBufferView chunk_data, BufferView& output_buffer, size_t expected_points) {
  const size_t points_in_chunk =
      expected_points != 0 ? expected_points : static_cast<size_t>(info.width) * static_cast<size_t>(info.height);
  const size_t max_decompressed_size =
      detail::UsesV6Codec(info) ? detail::V6StageBufferSize(info, points_in_chunk)
      : detail::UsesV5Codec(info)
          ? detail::V5StageBufferSize(info, points_in_chunk)
          : points_in_chunk * std::max<size_t>(info.point_step, detail::MaxSerializedPointSize(info));
  ConstBufferView encoded_view =
      detail::DecompressChunk(info.compression_opt, chunk_data, decompressed_buffer_, max_decompressed_size);

  if (detail::UsesV6Codec(info)) {
    detail::DecodeV6Stage1Chunk(info, decoders_, encoded_view, output_buffer, expected_points);
  } else if (detail::UsesV5Codec(info)) {
    detail::DecodeV5Stage1Chunk(info, decoders_, encoded_view, output_buffer, expected_points);
  } else {
    detail::DecodeV4Stage1Chunk(
        decoders_, min_encoded_point_bytes_, encoded_view, output_buffer, info.point_step, expected_points);
  }
}

}  // namespace Cloudini
