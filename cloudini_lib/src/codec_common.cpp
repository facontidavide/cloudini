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

#include "codec_common.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>

#include "lz4.h"
#include "zstd.h"

#ifdef CLOUDINI_HAS_MISA77
#include <misa77/misa77.h>
#endif

namespace Cloudini::detail {

bool g_block_decoders = true;

#ifdef CLOUDINI_HAS_MISA77
namespace {
constexpr int kMisa77Level = 3;
}
#endif

namespace {

// ZSTD_compress / ZSTD_decompress allocate and initialize a fresh context on every call, which
// costs more than compressing a small input. Contexts are reused per thread instead: the output
// is identical, and no context is ever shared between threads.
struct ZstdContexts {
  struct CCtxDeleter {
    void operator()(ZSTD_CCtx* ctx) const {
      ZSTD_freeCCtx(ctx);
    }
  };
  struct DCtxDeleter {
    void operator()(ZSTD_DCtx* ctx) const {
      ZSTD_freeDCtx(ctx);
    }
  };
  std::unique_ptr<ZSTD_CCtx, CCtxDeleter> cctx;
  std::unique_ptr<ZSTD_DCtx, DCtxDeleter> dctx;
};

ZstdContexts& threadZstdContexts() {
  thread_local ZstdContexts contexts;
  return contexts;
}

ZSTD_CCtx* threadCCtx() {
  auto& contexts = threadZstdContexts();
  if (!contexts.cctx) {
    contexts.cctx.reset(ZSTD_createCCtx());
    if (!contexts.cctx) {
      throw std::runtime_error("ZSTD_createCCtx failed");
    }
  }
  return contexts.cctx.get();
}

ZSTD_DCtx* threadDCtx() {
  auto& contexts = threadZstdContexts();
  if (!contexts.dctx) {
    contexts.dctx.reset(ZSTD_createDCtx());
    if (!contexts.dctx) {
      throw std::runtime_error("ZSTD_createDCtx failed");
    }
  }
  return contexts.dctx.get();
}

}  // namespace

size_t MaxSerializedFieldSize(const PointField& field, EncodingOptions encoding_opt) {
  switch (field.type) {
    case FieldType::INT16:
    case FieldType::UINT16:
    case FieldType::INT32:
    case FieldType::UINT32:
    case FieldType::INT64:
    case FieldType::UINT64:
      return 10;  // worst-case signed varint64 size
    case FieldType::FLOAT32:
      if (encoding_opt == EncodingOptions::LOSSY && field.resolution.has_value()) {
        return 10;  // quantized int64 delta as varint
      }
      // Gorilla worst-case bits: 1 (flag) + 1 (control) + 5 (leading) + 6 (length) + 32 (bits) = 45 bits.
      // With byte-alignment slop from other fields + final flush, 7 bytes is a safe upper bound per value.
      return 7;
    case FieldType::FLOAT64:
      if (encoding_opt == EncodingOptions::LOSSY && field.resolution.has_value()) {
        return 10;  // quantized int64 delta as varint
      }
      // Gorilla worst-case bits: 1 + 1 + 5 + 6 + 64 = 77 bits.
      return 11;  // XOR residual or Gorilla bit-pack, rounded up
    case FieldType::INT8:
    case FieldType::UINT8:
      return 1;
    default:
      throw std::runtime_error(
          "Unsupported field type '" + field.name + "' (type=" + std::to_string(static_cast<int>(field.type)) +
          ") in MaxSerializedFieldSize");
  }
}

size_t MaxSerializedPointSize(const EncodingInfo& info) {
  size_t max_point_size = 0;
  for (const auto& field : info.fields) {
    max_point_size += MaxSerializedFieldSize(field, info.encoding_opt);
  }
  return max_point_size;
}

size_t LeadingLossyFloatFieldCount(const EncodingInfo& info) {
  if (info.encoding_opt != EncodingOptions::LOSSY) {
    return 0;
  }

  size_t floats_count = 0;
  for (const auto& field : info.fields) {
    if (field.type != FieldType::FLOAT32 || !field.resolution.has_value()) {
      break;
    }
    ++floats_count;
  }
  return (floats_count == 3 || floats_count == 4) ? floats_count : 0;
}

size_t AppendLeadingLossyFloatEncoder(const EncodingInfo& info, std::vector<std::unique_ptr<FieldEncoder>>& encoders) {
  const size_t floats_count = LeadingLossyFloatFieldCount(info);
  if (floats_count == 0) {
    return 0;
  }

  std::vector<FieldEncoderFloatN_Lossy::FieldData> field_data;
  field_data.reserve(floats_count);
  for (size_t i = 0; i < floats_count; ++i) {
    field_data.emplace_back(info.fields[i].offset, info.fields[i].resolution.value());
  }
  encoders.push_back(std::make_unique<FieldEncoderFloatN_Lossy>(field_data));
  return floats_count;
}

size_t AppendLeadingLossyFloatDecoder(const EncodingInfo& info, std::vector<std::unique_ptr<FieldDecoder>>& decoders) {
  const size_t floats_count = LeadingLossyFloatFieldCount(info);
  if (floats_count == 0) {
    return 0;
  }

  std::vector<FieldDecoderFloatN_Lossy::FieldData> field_data;
  field_data.reserve(floats_count);
  for (size_t i = 0; i < floats_count; ++i) {
    field_data.emplace_back(info.fields[i].offset, info.fields[i].resolution.value());
  }
  decoders.push_back(std::make_unique<FieldDecoderFloatN_Lossy>(field_data));
  return floats_count;
}

std::unique_ptr<FieldEncoder> CreateCompatibleEncoder(const EncodingInfo& info, const PointField& field) {
  const auto offset = field.offset;
  switch (field.type) {
    case FieldType::FLOAT32:
      if (info.encoding_opt == EncodingOptions::LOSSY && field.resolution.has_value()) {
        return std::make_unique<FieldEncoderFloat_Lossy<float>>(offset, *field.resolution);
      } else if (info.encoding_opt == EncodingOptions::LOSSLESS) {
        return std::make_unique<FieldEncoderFloat_XOR<float>>(offset);
      }
      return std::make_unique<FieldEncoderCopy>(offset, field.type);

    case FieldType::FLOAT64:
      if (info.encoding_opt == EncodingOptions::LOSSY && field.resolution.has_value()) {
        return std::make_unique<FieldEncoderFloat_Lossy<double>>(offset, *field.resolution);
      } else if (!field.resolution.has_value() && info.version >= 4) {
        return std::make_unique<FieldEncoderFloat_Gorilla<double>>(offset);
      }
      return std::make_unique<FieldEncoderFloat_XOR<double>>(offset);

    case FieldType::INT16:
      return std::make_unique<FieldEncoderInt<int16_t>>(offset);
    case FieldType::INT32:
      return std::make_unique<FieldEncoderInt<int32_t>>(offset);
    case FieldType::UINT16:
      return std::make_unique<FieldEncoderInt<uint16_t>>(offset);
    case FieldType::UINT32:
      return std::make_unique<FieldEncoderInt<uint32_t>>(offset);
    case FieldType::UINT64:
      return std::make_unique<FieldEncoderInt<uint64_t>>(offset);
    case FieldType::INT64:
      return std::make_unique<FieldEncoderInt<int64_t>>(offset);
    case FieldType::INT8:
    case FieldType::UINT8:
      return std::make_unique<FieldEncoderCopy>(offset, field.type);
    default:
      throw std::runtime_error("Unsupported field type:" + std::to_string(static_cast<int>(field.type)));
  }
}

std::unique_ptr<FieldDecoder> CreateCompatibleDecoder(const EncodingInfo& info, const PointField& field) {
  const auto offset = field.offset;
  switch (field.type) {
    case FieldType::FLOAT32:
      if (info.encoding_opt == EncodingOptions::LOSSY && field.resolution) {
        return std::make_unique<FieldDecoderFloat_Lossy<float>>(offset, *field.resolution);
      } else if (info.encoding_opt == EncodingOptions::LOSSLESS) {
        return std::make_unique<FieldDecoderFloat_XOR<float>>(offset);
      } else if (field.resolution) {
        // Legacy compatibility: if resolution is set but encoding_opt is not LOSSY.
        return std::make_unique<FieldDecoderFloat_Lossy<float>>(offset, *field.resolution);
      }
      return std::make_unique<FieldDecoderCopy>(field.offset, field.type);

    case FieldType::FLOAT64:
      if (info.encoding_opt == EncodingOptions::LOSSY && field.resolution) {
        return std::make_unique<FieldDecoderFloat_Lossy<double>>(offset, *field.resolution);
      } else if (field.resolution && info.encoding_opt != EncodingOptions::LOSSLESS) {
        return std::make_unique<FieldDecoderFloat_Lossy<double>>(offset, *field.resolution);
      } else if (!field.resolution && info.version >= 4) {
        // FLOAT64 without a resolution is treated as lossless regardless of encoding_opt.
        return std::make_unique<FieldDecoderFloat_Gorilla<double>>(offset);
      }
      return std::make_unique<FieldDecoderFloat_XOR<double>>(offset);

    case FieldType::INT16:
      return std::make_unique<FieldDecoderInt<int16_t>>(offset);
    case FieldType::INT32:
      return std::make_unique<FieldDecoderInt<int32_t>>(offset);
    case FieldType::UINT16:
      return std::make_unique<FieldDecoderInt<uint16_t>>(offset);
    case FieldType::UINT32:
      return std::make_unique<FieldDecoderInt<uint32_t>>(offset);
    case FieldType::UINT64:
      return std::make_unique<FieldDecoderInt<uint64_t>>(offset);
    case FieldType::INT64:
      return std::make_unique<FieldDecoderInt<int64_t>>(offset);
    case FieldType::INT8:
    case FieldType::UINT8:
      return std::make_unique<FieldDecoderCopy>(field.offset, field.type);
    default:
      throw std::runtime_error("Unsupported field type");
  }
}

void ResetEncoders(std::vector<std::unique_ptr<FieldEncoder>>& encoders) {
  for (auto& encoder : encoders) {
    encoder->reset();
  }
}

namespace {
// The unchecked part of DecodePoints(). Kept out of line: inlined into DecodePoints() it compiled to a
// slower loop (V4 decode -6% on Ouster, -10% on nuScenes). Aligned so that its speed does not depend on
// where unrelated code moves it (up to -6% on nuScenes otherwise). Returns the number of points decoded.
#if defined(__GNUC__)
__attribute__((noinline, aligned(64)))
#elif defined(_MSC_VER)
__declspec(noinline)
#endif
size_t
decodePointsUnchecked(
    std::vector<std::unique_ptr<FieldDecoder>>& decoders, ConstBufferView& input, uint8_t* output, size_t point_step,
    size_t count, size_t max_point_bytes) {
  const uint8_t* ptr = input.data();
  const uint8_t* const end = input.data() + input.size();
  size_t p = 0;
  for (; p < count && static_cast<size_t>(end - ptr) >= max_point_bytes; ++p) {
    uint8_t* point = output + p * point_step;
    for (auto& decoder : decoders) {
      decoder->decodeUnchecked(ptr, point);
    }
  }
  input.trim_front(static_cast<size_t>(ptr - input.data()));
  return p;
}
}  // namespace

void DecodePoints(
    std::vector<std::unique_ptr<FieldDecoder>>& decoders, ConstBufferView& input, uint8_t* output, size_t point_step,
    size_t count) {
  if (decoders.size() == 1) {
    decoders.front()->decodePoints(input, output, point_step, count);
    return;
  }
  size_t min_point_bytes = 0;
  size_t max_point_bytes = 0;
  bool unchecked = true;
  for (const auto& decoder : decoders) {
    min_point_bytes += decoder->minInputBytes();
    max_point_bytes += decoder->maxInputBytes();
    unchecked = unchecked && decoder->maxInputBytes() != 0;
  }
  size_t p = unchecked ? decodePointsUnchecked(decoders, input, output, point_step, count, max_point_bytes) : 0;
  for (; p < count; ++p) {
    if (input.size() < min_point_bytes) {
      throw std::runtime_error("Truncated encoded data: not enough bytes for a complete point");
    }
    BufferView point_view(output + p * point_step, point_step);
    for (auto& decoder : decoders) {
      decoder->decode(input, point_view);
    }
  }
}

void ResetDecoders(std::vector<std::unique_ptr<FieldDecoder>>& decoders) {
  for (auto& decoder : decoders) {
    decoder->reset();
  }
}

size_t FlushEncoders(std::vector<std::unique_ptr<FieldEncoder>>& encoders, BufferView& output) {
  size_t serialized_size = 0;
  for (auto& encoder : encoders) {
    serialized_size += encoder->flush(output);
  }
  return serialized_size;
}

size_t CompressBound(CompressionOption compression, size_t input_size) {
  switch (compression) {
    case CompressionOption::NONE:
      return input_size;
    case CompressionOption::LZ4:
      if (input_size > static_cast<size_t>(std::numeric_limits<int>::max())) {
        throw std::runtime_error("Chunk size too large for LZ4");
      }
      return static_cast<size_t>(LZ4_compressBound(static_cast<int>(input_size)));
    case CompressionOption::ZSTD:
      return ZSTD_compressBound(input_size);
#ifdef CLOUDINI_HAS_MISA77
    case CompressionOption::MISA77:
      return misa77::compress_bound(input_size, misa77::config(kMisa77Level));
#endif
    default:
      throw std::runtime_error("Unsupported compression option in CompressBound");
  }
}

namespace {

// One ZSTD frame, ending a block at every offset in `block_starts`. ZSTD entropy-codes literals with one
// set of statistics per block: starting a block where the data changes nature (e.g. a V5 adaptive
// section after the per-point stream) keeps the statistics of the two regions apart.
size_t compressZstdWithBlockStarts(ConstBufferView input, BufferView output, std::span<const size_t> block_starts) {
  ZSTD_CCtx* cctx = threadCCtx();
  auto check = [](size_t ret) {
    if (ZSTD_isError(ret)) {
      throw std::runtime_error(std::string("ZSTD compression failed: ") + ZSTD_getErrorName(ret));
    }
    return ret;
  };
  check(ZSTD_CCtx_reset(cctx, ZSTD_reset_session_and_parameters));
  check(ZSTD_CCtx_setParameter(cctx, ZSTD_c_compressionLevel, 1));
  check(ZSTD_CCtx_setPledgedSrcSize(cctx, input.size()));

  ZSTD_outBuffer out = {output.data(), output.size(), 0};
  auto compress_until = [&](size_t start, size_t end, ZSTD_EndDirective directive) {
    ZSTD_inBuffer in = {input.data() + start, end - start, 0};
    while (true) {
      const size_t remaining = check(ZSTD_compressStream2(cctx, &out, &in, directive));
      if (remaining == 0 && in.pos == in.size) {
        return;
      }
      if (out.pos == out.size) {
        throw std::runtime_error("ZSTD compression failed: output buffer too small");
      }
    }
  };
  size_t start = 0;
  for (const size_t block_start : block_starts) {
    if (block_start > start && block_start < input.size()) {
      compress_until(start, block_start, ZSTD_e_flush);
      start = block_start;
    }
  }
  compress_until(start, input.size(), ZSTD_e_end);
  return out.pos;
}

}  // namespace

uint32_t CompressChunk(
    CompressionOption compression, ConstBufferView input, BufferView& output, std::span<const size_t> block_starts) {
  if (input.size() > std::numeric_limits<uint32_t>::max()) {
    throw std::runtime_error("Chunk too large");
  }

  uint32_t chunk_size = 0;
  switch (compression) {
    case CompressionOption::LZ4: {
      if (input.size() > static_cast<size_t>(std::numeric_limits<int>::max()) ||
          output.size() > static_cast<size_t>(std::numeric_limits<int>::max())) {
        throw std::runtime_error("Chunk size too large for LZ4");
      }
      const int cs = LZ4_compress_default(
          reinterpret_cast<const char*>(input.data()), reinterpret_cast<char*>(output.data()),
          static_cast<int>(input.size()), static_cast<int>(output.size()));
      if (cs <= 0) {
        throw std::runtime_error("LZ4 compression failed");
      }
      chunk_size = static_cast<uint32_t>(cs);
    } break;

    case CompressionOption::ZSTD: {
      const size_t cs =
          !block_starts.empty()
              ? compressZstdWithBlockStarts(input, output, block_starts)
              : ZSTD_compressCCtx(threadCCtx(), output.data(), output.size(), input.data(), input.size(), 1);
      if (ZSTD_isError(cs)) {
        throw std::runtime_error("ZSTD compression failed");
      }
      if (cs > std::numeric_limits<uint32_t>::max()) {
        throw std::runtime_error("Compressed chunk too large");
      }
      chunk_size = static_cast<uint32_t>(cs);
    } break;

#ifdef CLOUDINI_HAS_MISA77
    case CompressionOption::MISA77: {
      const uint64_t cs =
          misa77::compress(input.data(), input.size(), output.data(), output.size(), misa77::config(kMisa77Level));
      if (cs == 0 || cs > std::numeric_limits<uint32_t>::max()) {
        throw std::runtime_error("misa77 compression failed");
      }
      chunk_size = static_cast<uint32_t>(cs);
    } break;
#endif

    default:
      throw std::runtime_error("Unsupported compression option");
  }

  output.trim_front(chunk_size);
  return chunk_size;
}

ConstBufferView DecompressChunk(
    CompressionOption compression, ConstBufferView chunk_data, std::vector<uint8_t>& large_buffer,
    size_t max_decompressed_size) {
  // A chunk of kPointsPerChunk points fits the buffer of the thread, unless its points are very large.
  auto buffer = [&](size_t capacity) -> uint8_t* {
    if (capacity <= kThreadScratchBytes) {
      thread_local ScratchArray<uint8_t> thread_buffer;
      thread_buffer.ensure(capacity);
      return thread_buffer.data();
    }
    if (large_buffer.size() < capacity) {
      large_buffer.resize(capacity);
    }
    return large_buffer.data();
  };
  switch (compression) {
    case CompressionOption::NONE:
      return chunk_data;

    case CompressionOption::LZ4: {
      if (chunk_data.size() > static_cast<size_t>(std::numeric_limits<int>::max()) ||
          max_decompressed_size > static_cast<size_t>(std::numeric_limits<int>::max())) {
        throw std::runtime_error("Chunk size too large for LZ4");
      }
      uint8_t* const decompressed = buffer(max_decompressed_size);
      const int decompressed_size = LZ4_decompress_safe(
          reinterpret_cast<const char*>(chunk_data.data()), reinterpret_cast<char*>(decompressed),
          static_cast<int>(chunk_data.size()), static_cast<int>(max_decompressed_size));
      if (decompressed_size < 0) {
        throw std::runtime_error("LZ4 decompression failed");
      }
      return ConstBufferView(decompressed, static_cast<size_t>(decompressed_size));
    }

    case CompressionOption::ZSTD: {
      uint8_t* const decompressed = buffer(max_decompressed_size);
      const size_t decompressed_size =
          ZSTD_decompressDCtx(threadDCtx(), decompressed, max_decompressed_size, chunk_data.data(), chunk_data.size());
      if (ZSTD_isError(decompressed_size)) {
        throw std::runtime_error("ZSTD decompression failed: " + std::string(ZSTD_getErrorName(decompressed_size)));
      }
      return ConstBufferView(decompressed, decompressed_size);
    }

#ifdef CLOUDINI_HAS_MISA77
    case CompressionOption::MISA77: {
      if (chunk_data.size() < 8 || misa77::decompressed_size(chunk_data.data()) > max_decompressed_size) {
        throw std::runtime_error("misa77 decompression failed: invalid chunk");
      }
      // the decoder writes past the end of the output (wild copies): it needs a larger buffer
      const size_t capacity = misa77::decompressed_buffer_bound(max_decompressed_size);
      uint8_t* const decompressed = buffer(capacity);
      const uint64_t decompressed_size =
          misa77::decompress(chunk_data.data(), chunk_data.size(), decompressed, capacity);
      if (decompressed_size == 0 && misa77::decompressed_size(chunk_data.data()) != 0) {
        throw std::runtime_error("misa77 decompression failed");
      }
      return ConstBufferView(decompressed, decompressed_size);
    }
#endif

    default:
      break;
  }

  throw std::runtime_error("Unsupported compression option");
}

}  // namespace Cloudini::detail
