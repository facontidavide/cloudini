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

// The WebAssembly exports, built natively (test/wasm_shim stands in for emscripten.h): pointers are uintptr_t either
// way.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/ros_msg_utils.hpp"
#include "cloudini_lib/wasm_functions.h"

namespace {

// A bare Cloudini blob (what CompressedPointCloud2::compressed_data or a protobuf bytes field holds): 100 points of
// x, y, z FLOAT32 at 1 mm, organized as 25 x 4.
std::vector<uint8_t> encodeBlob() {
  Cloudini::EncodingInfo info;
  for (const char* name : {"x", "y", "z"}) {
    Cloudini::PointField field;
    field.name = name;
    field.offset = static_cast<uint32_t>(info.fields.size() * sizeof(float));
    field.type = Cloudini::FieldType::FLOAT32;
    field.resolution = 0.001F;
    info.fields.push_back(field);
  }
  info.width = 25;
  info.height = 4;
  info.point_step = 3 * sizeof(float);
  std::vector<float> points(100 * 3);
  for (size_t i = 0; i < points.size(); ++i) {
    points[i] = 0.01F * static_cast<float>(i);
  }
  std::vector<uint8_t> blob;
  Cloudini::PointcloudEncoder(info).encode(
      Cloudini::ConstBufferView(points.data(), points.size() * sizeof(float)), blob);
  return blob;
}

uintptr_t address(const void* data) {
  return reinterpret_cast<uintptr_t>(data);
}

}  // namespace

TEST(WasmFunctions, GetDataInfoReadsTheHeaderOfABareBlob) {
  const auto blob{encodeBlob()};
  std::array<uint32_t, 4> info{};
  ASSERT_EQ(cldn_GetDataInfo(address(blob.data()), static_cast<uint32_t>(blob.size()), address(info.data())), 1u);
  EXPECT_EQ(info[0], 25u);  // width
  EXPECT_EQ(info[1], 4u);   // height
  EXPECT_EQ(info[2], 12u);  // point_step
  EXPECT_EQ(info[3], 3u);   // number of fields
}

TEST(WasmFunctions, GetDecodedDataSizeIsTheBufferDecodeCompressedDataFills) {
  const auto blob{encodeBlob()};
  const uint32_t size{cldn_GetDecodedDataSize(address(blob.data()), static_cast<uint32_t>(blob.size()))};
  EXPECT_EQ(size, 100u * 12u);
  std::vector<uint8_t> decoded(size);
  EXPECT_EQ(
      cldn_DecodeCompressedData(address(blob.data()), static_cast<uint32_t>(blob.size()), address(decoded.data())),
      size);
}

// A spinning lidar: smaller with the lidar model, the same decoded cloud, and as before when it is off again.
TEST(WasmFunctions, LidarModelOfTheNextEncodedClouds) {
  Cloudini::EncodingInfo info;
  info.width = 1024;
  info.height = 32;
  info.point_step = 3 * sizeof(float);
  info.compression_opt = Cloudini::CompressionOption::ZSTD;
  std::vector<float> points;
  uint32_t state = 1;
  for (int i = 0; i < 1024 * 32; ++i) {
    state = state * 1664525u + 1013904223u;
    const double distance = 5.0 + 1e-3 * double((state >> 8) % 45000), up = 0.01 * (i / 1024 - 16);
    const double azimuth = -6.283185307179586 * (i % 1024) / 1024.0;
    points.push_back(float(distance * std::cos(up) * std::cos(azimuth)));
    points.push_back(float(distance * std::cos(up) * std::sin(azimuth)));
    points.push_back(float(distance * std::sin(up)));
  }
  const auto bytes = static_cast<uint32_t>(points.size() * sizeof(float));
  const auto encode = [&](uint8_t version) {
    info.version = version;
    info.fields.clear();
    for (const char* name : {"x", "y", "z"}) {
      info.fields.push_back({name, uint32_t(info.fields.size() * sizeof(float)), Cloudini::FieldType::FLOAT32, 0.001F});
    }
    std::vector<uint8_t> out(bytes);
    out.resize(cldn_EncodePointcloudData(
        Cloudini::EncodingInfoToYAML(info).c_str(), address(points.data()), bytes, address(out.data())));
    return out;
  };
  const auto decode = [&](const std::vector<uint8_t>& blob) {
    std::vector<uint8_t> out(bytes);
    EXPECT_EQ(cldn_DecodeCompressedData(address(blob.data()), uint32_t(blob.size()), address(out.data())), bytes);
    return out;
  };
  const auto plain = encode(6), old = encode(5), older = encode(4);
  ASSERT_FALSE(plain.empty());
  ASSERT_EQ(cldn_SetLidarModel(1), 1u);
  const auto modelled = encode(6);
  EXPECT_FALSE(old.empty());
  EXPECT_EQ(encode(5), old);  // older versions as they were
  EXPECT_EQ(encode(4), older);
  EXPECT_EQ(cldn_SetLidarModel(3), 0u);
  EXPECT_EQ(encode(6), modelled);
  ASSERT_EQ(cldn_SetLidarModel(0), 1u);
  EXPECT_EQ(encode(6), plain);
  EXPECT_LT(modelled.size(), plain.size() * 8 / 10);
  EXPECT_EQ(decode(modelled), decode(plain));
}

TEST(WasmFunctions, AHeaderThatDoesNotParseGivesZero) {
  const auto blob{encodeBlob()};
  std::array<uint32_t, 4> info{7, 7, 7, 7};
  EXPECT_EQ(cldn_GetDataInfo(address(blob.data()), 3, address(info.data())), 0u);
  EXPECT_EQ(info, (std::array<uint32_t, 4>{7, 7, 7, 7}));  // left untouched
  EXPECT_EQ(cldn_GetDecodedDataSize(address(blob.data()), 3), 0u);
}

// The DDS message of an empty cloud has no payload, so the header comes from the fields of the message.
TEST(WasmFunctions, HeaderOfAnEmptyCloudFromDDS) {
  cloudini_ros::RosPointCloud2 cloud;
  cloud.height = 1;
  cloud.point_step = 12;
  cloud.fields = {
      {"x", 0, Cloudini::FieldType::FLOAT32, std::nullopt}, {"stamp", 4, Cloudini::FieldType::UINT64, std::nullopt}};
  std::vector<uint8_t> msg;
  cloudini_ros::convertPointCloud2ToCompressedCloud(cloud, cloudini_ros::toEncodingInfo(cloud), msg);

  std::string yaml(4096, '\0');
  yaml.resize(
      cldn_GetHeaderAsYAMLFromDDS(address(msg.data()), static_cast<uint32_t>(msg.size()), address(yaml.data())));
  ASSERT_FALSE(yaml.empty());
  const auto info = Cloudini::EncodingInfoFromYAML(yaml);
  EXPECT_EQ(info.width, 0u);
  EXPECT_EQ(info.height, 1u);
  EXPECT_EQ(info.point_step, 12u);
  ASSERT_EQ(info.fields.size(), 2u);
  EXPECT_EQ(info.fields[1].name, "stamp");
  EXPECT_EQ(info.fields[1].offset, 4u);
  EXPECT_EQ(info.fields[1].type, Cloudini::FieldType::UINT64);
}
