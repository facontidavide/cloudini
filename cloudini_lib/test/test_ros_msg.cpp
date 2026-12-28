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
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <random>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/encoding_utils.hpp"
#include "cloudini_lib/ros_message_definitions.hpp"  // also included by test_header.cpp: must not break the link
#include "cloudini_lib/ros_msg_utils.hpp"
#include "data_path.hpp"

using namespace Cloudini;

template <typename TypeA, typename TypeB>
void CompareInfos(const TypeA& a, const TypeB& b) {
  ASSERT_EQ(a.width, b.width);
  ASSERT_EQ(a.height, b.height);
  ASSERT_EQ(a.point_step, b.point_step);
  ASSERT_EQ(a.point_step, b.point_step);
  ASSERT_EQ(a.fields.size(), b.fields.size());

  for (size_t i = 0; i < a.fields.size(); ++i) {
    ASSERT_EQ(a.fields[i].name, b.fields[i].name);
    ASSERT_EQ(a.fields[i].type, b.fields[i].type);
    ASSERT_EQ(a.fields[i].offset, b.fields[i].offset);
  }
}

void VerifyRoundTrip(const EncodingInfo& encoding_info, const std::vector<uint8_t>& original_data, float resolution) {
  // Encode the point cloud data

  PointcloudEncoder pc_encoder(encoding_info);
  std::vector<uint8_t> compressed_data;
  pc_encoder.encode(original_data, compressed_data);

  // Decode the point cloud data
  PointcloudDecoder pc_decoder;
  std::vector<uint8_t> decoded_data;
  ConstBufferView compressed_view(compressed_data.data(), compressed_data.size());
  auto recovered_header = DecodeHeader(compressed_view);
  pc_decoder.decode(recovered_header, compressed_view, decoded_data);

  CompareInfos(encoding_info, recovered_header);
  const uint8_t* original_data_ptr = original_data.data();
  const uint8_t* decoded_data_ptr = decoded_data.data();
  int offset = 0;

  const auto& fields = encoding_info.fields;

  // memcpy: the fields of this packed 26-byte point layout are not naturally aligned
  auto load = [](const uint8_t* ptr, auto& value) { memcpy(&value, ptr, sizeof(value)); };

  for (size_t i = 0; i < encoding_info.width * encoding_info.height; ++i) {
    float original_x, original_y, original_z, original_intensity;
    float decoded_x, decoded_y, decoded_z, decoded_intensity;
    uint16_t original_ring, decoded_ring;
    double original_timestamp, decoded_timestamp;
    load(original_data_ptr + offset + fields[0].offset, original_x);
    load(original_data_ptr + offset + fields[1].offset, original_y);
    load(original_data_ptr + offset + fields[2].offset, original_z);
    load(original_data_ptr + offset + fields[3].offset, original_intensity);
    load(original_data_ptr + offset + fields[4].offset, original_ring);
    load(original_data_ptr + offset + fields[5].offset, original_timestamp);
    load(decoded_data_ptr + offset + fields[0].offset, decoded_x);
    load(decoded_data_ptr + offset + fields[1].offset, decoded_y);
    load(decoded_data_ptr + offset + fields[2].offset, decoded_z);
    load(decoded_data_ptr + offset + fields[3].offset, decoded_intensity);
    load(decoded_data_ptr + offset + fields[4].offset, decoded_ring);
    load(decoded_data_ptr + offset + fields[5].offset, decoded_timestamp);

    ASSERT_NEAR(original_x, decoded_x, resolution) << "Point index: " << i;
    ASSERT_NEAR(original_y, decoded_y, resolution) << "Point index: " << i;
    ASSERT_NEAR(original_z, decoded_z, resolution) << "Point index: " << i;
    ASSERT_NEAR(original_intensity, decoded_intensity, resolution) << "Point index: " << i;
    ASSERT_EQ(original_ring, decoded_ring) << "Point index: " << i;
    ASSERT_EQ(original_timestamp, decoded_timestamp) << "Point index: " << i;

    offset += recovered_header.point_step;
  }
}

TEST(Cloudini, DDS_Roundtrip) {
  const std::string filepath = Cloudini::tests::DATA_PATH + "dds_message.bin";

  std::vector<uint8_t> dds_pointcloud_msg;
  {
    std::ifstream file(filepath, std::ios::binary);
    ASSERT_TRUE(file.is_open()) << "Failed to open file: " << filepath;

    file.seekg(0, std::ios::end);
    dds_pointcloud_msg.resize(file.tellg());
    file.seekg(0, std::ios::beg);
    file.read(reinterpret_cast<char*>(dds_pointcloud_msg.data()), dds_pointcloud_msg.size());
    file.close();
  }

  const float resolution = 0.001f;

  using namespace Cloudini;

  const EncodingInfo expected_infos = {
      .fields =
          {
              {"x", 0, FieldType::FLOAT32, resolution},
              {"y", 4, FieldType::FLOAT32, resolution},
              {"z", 8, FieldType::FLOAT32, resolution},
              {"intensity", 12, FieldType::FLOAT32, resolution},
              {"ring", 16, FieldType::UINT16},
              {"timestamp", 18, FieldType::FLOAT64},
          },
      .width = 64000,
      .height = 1,
      .point_step = 26,
      .encoding_opt = EncodingOptions::LOSSY,
      .compression_opt = CompressionOption::ZSTD,
      .version = kEncodingVersion};

  //-----------------------------------------------------------------------------
  // read the DDS message
  const auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(dds_pointcloud_msg);
  EncodingInfo encoding_info = cloudini_ros::toEncodingInfo(pc_info);

  CompareInfos(pc_info, expected_infos);
  CompareInfos(encoding_info, expected_infos);

  encoding_info.fields[0].resolution = resolution;  // Set resolution for x
  encoding_info.fields[1].resolution = resolution;  // Set resolution for y
  encoding_info.fields[2].resolution = resolution;  // Set resolution for z
  encoding_info.fields[3].resolution = resolution;  // Set resolution for intensity

  //-----------------------------------------------------------------------------
  const std::vector<uint8_t> original_data(pc_info.data.data(), pc_info.data.data() + pc_info.data.size());

  VerifyRoundTrip(encoding_info, original_data, resolution);
}

TEST(Cloudini, RosPointCloud2CopyRebindsOwnedDataView) {
  cloudini_ros::RosPointCloud2 original;
  original.owned_data = {1, 2, 3, 4};
  original.data = ConstBufferView(original.owned_data.data(), original.owned_data.size());

  const cloudini_ros::RosPointCloud2 copied = original;

  ASSERT_EQ(copied.owned_data, original.owned_data);
  EXPECT_EQ(copied.data.data(), copied.owned_data.data());
  EXPECT_EQ(copied.data.size(), copied.owned_data.size());
}

namespace {
std::vector<uint8_t> loadSampleDDSMessage() {
  std::ifstream file(Cloudini::tests::DATA_PATH + "dds_message.bin", std::ios::binary);
  EXPECT_TRUE(file.is_open());
  return std::vector<uint8_t>((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}
}  // namespace

// A PointCloud2 can come from any DDS peer. Metadata that disagrees with the
// payload must be rejected, not encoded: the field encoders read at
// field.offset inside every point, and the header repeats width/height.
TEST(Cloudini, InconsistentPointCloud2IsRejected) {
  const auto dds_msg = loadSampleDDSMessage();
  std::vector<uint8_t> output;

  {
    auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(dds_msg);
    pc_info.fields.back().offset = pc_info.point_step;  // field lies past the end of the point
    const auto info = cloudini_ros::toEncodingInfo(pc_info);
    EXPECT_THROW(cloudini_ros::convertPointCloud2ToCompressedCloud(pc_info, info, output), std::runtime_error);
  }
  {
    auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(dds_msg);
    pc_info.width *= 2;  // header would promise twice the points that are encoded
    const auto info = cloudini_ros::toEncodingInfo(pc_info);
    EXPECT_THROW(cloudini_ros::convertPointCloud2ToCompressedCloud(pc_info, info, output), std::runtime_error);
  }
  {
    auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(dds_msg);
    const auto info = cloudini_ros::toEncodingInfo(pc_info);
    EXPECT_NO_THROW(cloudini_ros::convertPointCloud2ToCompressedCloud(pc_info, info, output));
  }
}

// sensor_msgs/PointCloud2 allows padding at the end of each row (row_step > width * point_step).
TEST(Cloudini, RowPaddingIsRemoved) {
  constexpr uint32_t kHeight = 4;
  constexpr uint32_t kWidth = 50;
  constexpr uint32_t kPointStep = 12;

  // Padding that is, and is not, a multiple of point_step; its bytes are never points.
  for (const uint32_t padding : {24u, 5u}) {
    cloudini_ros::RosPointCloud2 pc_info;
    pc_info.height = kHeight;
    pc_info.width = kWidth;
    pc_info.point_step = kPointStep;
    pc_info.row_step = kWidth * kPointStep + padding;
    pc_info.fields = {
        {"x", 0, FieldType::FLOAT32, std::nullopt},
        {"y", 4, FieldType::FLOAT32, std::nullopt},
        {"z", 8, FieldType::FLOAT32, std::nullopt}};

    std::vector<uint8_t> padded(pc_info.row_step * kHeight, 0xAB);
    std::vector<uint8_t> expected(kWidth * kPointStep * kHeight);
    for (uint32_t row = 0; row < kHeight; ++row) {
      for (uint32_t col = 0; col < kWidth; ++col) {
        const float xyz[3] = {static_cast<float>(row), static_cast<float>(col), 0.5f};
        std::memcpy(padded.data() + row * pc_info.row_step + col * kPointStep, xyz, sizeof(xyz));
        std::memcpy(expected.data() + (row * kWidth + col) * kPointStep, xyz, sizeof(xyz));
      }
    }
    pc_info.data = ConstBufferView(padded);
    cloudini_ros::applyResolutionProfile({}, pc_info.fields, 0.001f);

    std::vector<uint8_t> compressed_msg;
    std::vector<uint8_t> restored_msg;
    cloudini_ros::convertPointCloud2ToCompressedCloud(pc_info, cloudini_ros::toEncodingInfo(pc_info), compressed_msg);
    cloudini_ros::convertCompressedCloudToPointCloud2(
        cloudini_ros::getDeserializedPointCloudMessage(compressed_msg), restored_msg);
    const auto restored = cloudini_ros::getDeserializedPointCloudMessage(restored_msg);

    EXPECT_EQ(restored.row_step, kWidth * kPointStep);
    ASSERT_EQ(restored.data.size(), expected.size());
    EXPECT_EQ(std::memcmp(restored.data.data(), expected.data(), expected.size()), 0) << "padding: " << padding;

    // --viz: every point is distinct, so all of them are kept, and the cloud stays organized
    cloudini_ros::applyVizLossyPreprocessing(pc_info);
    EXPECT_EQ(pc_info.width, kWidth);
    EXPECT_EQ(pc_info.height, kHeight);
    EXPECT_EQ(pc_info.row_step, kWidth * kPointStep);
    ASSERT_EQ(pc_info.data.size(), expected.size());
    EXPECT_EQ(std::memcmp(pc_info.data.data(), expected.data(), expected.size()), 0) << "padding: " << padding;
  }
}

namespace {
struct VizTestPoint {
  float x, y, z;
  uint16_t ring;
  uint16_t intensity;
};

cloudini_ros::RosPointCloud2 makeVizCloud(const std::vector<VizTestPoint>& points, uint32_t height = 1) {
  cloudini_ros::RosPointCloud2 pc_info;
  pc_info.height = height;
  pc_info.width = static_cast<uint32_t>(points.size()) / height;
  pc_info.point_step = sizeof(VizTestPoint);
  pc_info.row_step = pc_info.width * pc_info.point_step;
  pc_info.fields = {
      {"x", 0, FieldType::FLOAT32, 0.001f},
      {"y", 4, FieldType::FLOAT32, 0.001f},
      {"z", 8, FieldType::FLOAT32, 0.001f},
      {"ring", 12, FieldType::UINT16, std::nullopt},
      {"intensity", 14, FieldType::UINT16, std::nullopt}};
  const auto* bytes = reinterpret_cast<const uint8_t*>(points.data());
  pc_info.owned_data.assign(bytes, bytes + points.size() * sizeof(VizTestPoint));
  pc_info.data = ConstBufferView(pc_info.owned_data.data(), pc_info.owned_data.size());
  return pc_info;
}

size_t encodedCloudSize(const cloudini_ros::RosPointCloud2& pc_info) {
  std::vector<uint8_t> msg;
  cloudini_ros::convertPointCloud2ToCompressedCloud(pc_info, cloudini_ros::toEncodingInfo(pc_info), msg);
  return msg.size();
}

// 1000 firings of 32 lasers, stored firing by firing: each laser sees a surface at its own distance. A laser has
// no return for 20 firings at a time, 1 time out of 9: a point at `missing` (e.g. the sensor position).
std::vector<VizTestPoint> makeFiringGrid(float missing) {
  std::mt19937 rng(42);
  std::normal_distribution<float> noise(0.0f, 0.005f);
  std::array<float, 32> distance;
  std::array<bool, 32> no_return;
  for (float& d : distance) {
    d = 5.0f + 0.1f * static_cast<float>(rng() % 200);
  }
  std::vector<VizTestPoint> points;
  for (int firing = 0; firing < 1000; ++firing) {
    const float azimuth = static_cast<float>(firing) * 0.00628f;
    if (firing % 20 == 0) {
      std::generate(no_return.begin(), no_return.end(), [&] { return rng() % 9 == 0; });
    }
    for (int laser = 0; laser < 32; ++laser) {
      VizTestPoint p{missing, missing, missing, static_cast<uint16_t>(laser), 0};
      if (!no_return[laser]) {
        const float elevation = (static_cast<float>(laser) - 16.0f) * 0.02f;
        const float range = distance[laser] + noise(rng);
        p.x = range * std::cos(elevation) * std::cos(azimuth);
        p.y = range * std::cos(elevation) * std::sin(azimuth);
        p.z = range * std::sin(elevation);
        p.intensity = static_cast<uint16_t>(rng() % 64);
      }
      points.push_back(p);
    }
  }
  return points;
}

// 8000 points in different voxels
std::vector<VizTestPoint> makeUniquePoints() {
  std::mt19937 rng(42);
  std::vector<VizTestPoint> points;
  VizTestPoint p{0, 0, 0, 0, 0};
  for (int i = 0; i < 8000; ++i) {
    p.x += 0.002f + 0.001f * static_cast<float>(rng() % 50);
    p.y = 0.001f * static_cast<float>(rng() % 1000);
    p.intensity = static_cast<uint16_t>(rng() % 256);
    points.push_back(p);
  }
  return points;
}

// Every point 4 times, the copies with another intensity
std::vector<VizTestPoint> repeatPoints(const std::vector<VizTestPoint>& unique) {
  std::mt19937 rng(43);
  std::vector<VizTestPoint> points;
  for (const auto& point : unique) {
    points.push_back(point);
    for (int copy = 0; copy < 3; ++copy) {
      points.push_back(point);
      points.back().intensity = static_cast<uint16_t>(rng() % 256);
    }
  }
  return points;
}
}  // namespace

// Removing the missing returns of a complete firing grid breaks its period: the encoded cloud gets larger.
TEST(Cloudini, VizKeepsPointsOfFiringGrid) {
  for (const float missing : {0.25f, std::numeric_limits<float>::quiet_NaN()}) {
    const auto points = makeFiringGrid(missing);
    const auto original = makeVizCloud(points);

    std::vector<VizTestPoint> without_missing;
    std::copy_if(points.begin(), points.end(), std::back_inserter(without_missing), [](const auto& p) {
      return p.x != 0.25f && !std::isnan(p.x);
    });
    ASSERT_LT(without_missing.size(), points.size());
    ASSERT_GT(encodedCloudSize(makeVizCloud(without_missing)), encodedCloudSize(original) * 1.05);

    auto processed = original;
    cloudini_ros::applyVizLossyPreprocessing(processed);
    EXPECT_EQ(processed.width, original.width);
    EXPECT_EQ(processed.data.size(), original.data.size());
    EXPECT_LE(encodedCloudSize(processed), encodedCloudSize(original));
  }
}

// The duplicates cost more than they help
TEST(Cloudini, VizRemovesDuplicates) {
  const auto unique = makeUniquePoints();
  const auto points = repeatPoints(unique);
  for (const uint32_t height : {1u, 32u}) {
    const auto original = makeVizCloud(points, height);
    auto processed = original;
    cloudini_ros::applyVizLossyPreprocessing(processed);
    EXPECT_EQ(processed.height, 1u);
    ASSERT_EQ(processed.width, unique.size());
    EXPECT_EQ(processed.data.size(), unique.size() * sizeof(VizTestPoint));
    EXPECT_EQ(std::memcmp(processed.data.data(), unique.data(), processed.data.size()), 0);  // the first ones, in order
    EXPECT_LT(encodedCloudSize(processed), encodedCloudSize(original));
  }
}

// With a state, the decision of one cloud holds for the next 15
// With the lidar model the decision is taken with the model, on the whole cloud
TEST(Cloudini, VizDecidesWithTheLidarModel) {
  cloudini_ros::VizPreprocessingState state;
  state.lidar_model = 2;
  const auto unique = makeUniquePoints();
  auto duplicates = makeVizCloud(repeatPoints(unique));
  cloudini_ros::applyVizLossyPreprocessing(duplicates, &state);
  EXPECT_EQ(duplicates.width, unique.size());  // the duplicates cost more than they help, also with the model

  state = {};
  state.lidar_model = 2;
  const auto original = makeVizCloud(makeFiringGrid(0.25f));
  auto grid = original;
  cloudini_ros::applyVizLossyPreprocessing(grid, &state);
  // whatever it decides for a grid, the cloud is not larger with the model than without the preprocessing
  const auto with_model = [](const cloudini_ros::RosPointCloud2& cloud) {
    Cloudini::PointcloudEncoderCache encoder;
    std::vector<uint8_t> msg;
    for (int pass = 0; pass < 2; ++pass) {  // the second cloud of the encoder, as in a stream
      cloudini_ros::convertPointCloud2ToCompressedCloud(
          cloud, cloudini_ros::toEncodingInfo(cloud), msg, &encoder, /*refine_resolutions=*/true, /*lidar_model=*/2);
    }
    return msg.size();
  };
  EXPECT_LE(with_model(grid), with_model(original));
}

TEST(Cloudini, VizStateReusesDecision) {
  const auto grid = makeVizCloud(makeFiringGrid(0.25f));
  const auto unique = makeUniquePoints();
  const auto repeated = makeVizCloud(repeatPoints(unique));
  cloudini_ros::VizPreprocessingState state;

  auto cloud = grid;
  cloudini_ros::applyVizLossyPreprocessing(cloud, &state);
  EXPECT_EQ(cloud.width, grid.width);
  for (int i = 1; i < 32; ++i) {
    cloud = repeated;
    cloudini_ros::applyVizLossyPreprocessing(cloud, &state);
    ASSERT_EQ(cloud.width, i < 16 ? repeated.width : unique.size()) << i;
  }
}

// A cloud without any point to keep says nothing about the next ones: they are not flattened because of it.
TEST(Cloudini, VizDoesNotDecideOnACloudWithoutPoints) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const auto points = makeFiringGrid(0.25f);
  const auto grid = makeVizCloud(points, 1000);
  const auto empty = makeVizCloud(std::vector<VizTestPoint>(points.size(), {nan, nan, nan, 0, 0}), 1000);
  cloudini_ros::VizPreprocessingState state;
  for (int i = 0; i < 40; ++i) {
    const bool no_points = i < 2 || i == 18;  // on the first decision, and on the second one
    auto cloud = no_points ? empty : grid;
    cloudini_ros::applyVizLossyPreprocessing(cloud, &state);
    if (!no_points) {
      ASSERT_EQ(cloud.width, grid.width) << i;
      ASSERT_EQ(cloud.height, grid.height) << i;
    }
  }
}

// PointField::count > 1: every element must be encoded, and the decoded message must have the same fields
TEST(Cloudini, ArrayFieldsRoundTrip) {
  constexpr uint32_t kWidth = 200;
  constexpr uint32_t kPointStep = 40;
  struct Field {
    std::string name;
    uint32_t offset;
    FieldType type;
    uint32_t count;
  };
  const std::vector<Field> fields = {{"x", 0, FieldType::FLOAT32, 1},    {"y", 4, FieldType::FLOAT32, 1},
                                     {"z", 8, FieldType::FLOAT32, 1},    {"normal", 12, FieldType::FLOAT32, 3},
                                     {"echo", 24, FieldType::UINT16, 4}, {"tag", 32, FieldType::UINT8, 8}};

  std::vector<uint8_t> points(kWidth * kPointStep);
  for (uint32_t i = 0; i < kWidth; ++i) {
    uint8_t* point = points.data() + i * kPointStep;
    const float f = static_cast<float>(i);
    const float floats[6] = {f, f + 1, f + 2, -f - 1, 2 * f, 7};  // integers: exact also with a resolution
    std::memcpy(point, floats, sizeof(floats));
    for (uint32_t k = 0; k < 4; ++k) {
      const auto value = static_cast<uint16_t>(i * 7 + k * 1000);
      std::memcpy(point + 24 + 2 * k, &value, sizeof(value));
    }
    for (uint32_t k = 0; k < 8; ++k) {
      point[32 + k] = static_cast<uint8_t>(i + 13 * k);
    }
  }

  std::vector<uint8_t> msg;
  nanocdr::Encoder cdr({}, msg);
  cdr.encode(int32_t{12});
  cdr.encode(uint32_t{34});
  cdr.encode(std::string("lidar"));
  cdr.encode(uint32_t{1});
  cdr.encode(kWidth);
  cdr.encode(static_cast<uint32_t>(fields.size()));
  for (const auto& field : fields) {
    cdr.encode(field.name);
    cdr.encode(field.offset);
    cdr.encode(static_cast<uint8_t>(field.type));
    cdr.encode(field.count);
  }
  cdr.encode(false);
  cdr.encode(kPointStep);
  cdr.encode(kWidth * kPointStep);
  cdr.encode(static_cast<uint32_t>(points.size()));
  msg.insert(msg.end(), points.begin(), points.end());
  cdr.encode(true);

  for (const int version : {4, 5, 6}) {
    auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(msg);
    ASSERT_EQ(pc_info.fields.size(), 18u);
    EXPECT_EQ(pc_info.fields[5].name, "normal[2]");
    EXPECT_EQ(pc_info.fields[5].offset, 20u);
    cloudini_ros::applyResolutionProfile({}, pc_info.fields, 0.001f);
    auto info = cloudini_ros::toEncodingInfo(pc_info);
    info.version = static_cast<uint8_t>(version);

    std::vector<uint8_t> compressed;
    std::vector<uint8_t> restored;
    cloudini_ros::convertPointCloud2ToCompressedCloud(pc_info, info, compressed);
    cloudini_ros::convertCompressedCloudToPointCloud2(
        cloudini_ros::getDeserializedPointCloudMessage(compressed), restored);
    EXPECT_EQ(restored, msg) << "version " << version;
  }

  // the name of the array in a profile applies to all its elements
  auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(msg);
  cloudini_ros::applyResolutionProfile({{"tag", 0.0f}, {"normal", 0.5f}}, pc_info.fields, 0.001f);
  ASSERT_EQ(pc_info.fields.size(), 10u);
  EXPECT_EQ(pc_info.fields[2].resolution, 0.001f);
  EXPECT_EQ(pc_info.fields[3].resolution, 0.5f);
  EXPECT_EQ(pc_info.fields[5].resolution, 0.5f);
}

// Some drivers do not fill `count` correctly: these clouds must be encoded as before
TEST(Cloudini, WrongFieldCountIsIgnored) {
  const std::vector<PointField> original = {
      {"x", 0, FieldType::FLOAT32, std::nullopt},
      {"id", 4, FieldType::UINT16, std::nullopt},
      {"other", 6, static_cast<FieldType>(42), std::nullopt}};
  constexpr uint32_t kMax = std::numeric_limits<uint32_t>::max();
  auto fields = original;
  ExpandArrayFields(fields, {0, 0, 0}, 8);
  EXPECT_EQ(fields, original);
  ExpandArrayFields(fields, {kMax, kMax, kMax}, 8);  // no space: next field, end of the point, unknown type
  EXPECT_EQ(fields, original);
  EXPECT_THROW(ExpandArrayFields(fields, {1}, 8), std::runtime_error);

  // a corrupted message must not allocate billions of fields
  std::vector<PointField> huge = {{"a", 0, FieldType::UINT8, std::nullopt}};
  EXPECT_THROW(ExpandArrayFields(huge, {kMax}, kMax), std::runtime_error);

  // names that look like elements, but are not
  std::vector<PointField> names = {
      {"a", 0, FieldType::UINT8, std::nullopt},
      {"a[1]", 2, FieldType::UINT8, std::nullopt},
      {"[1]", 3, FieldType::UINT8, std::nullopt},
      {"b[]", 4, FieldType::UINT8, std::nullopt}};
  const auto before = names;
  EXPECT_EQ(JoinArrayFields(names), std::vector<uint32_t>(4, 1));
  EXPECT_EQ(names, before);
  EXPECT_EQ(arrayFieldName("a[12]"), "a");
  EXPECT_EQ(arrayFieldName("[1]"), "[1]");
  EXPECT_EQ(arrayFieldName("b[]"), "b[]");
}

// The encoder itself must refuse a field that does not fit in point_step,
// whoever the caller is (PCL, Python, WASM bindings).
TEST(Cloudini, EncoderRejectsFieldOutsidePointStep) {
  Cloudini::EncodingInfo info;
  info.fields = {{"x", 0, Cloudini::FieldType::FLOAT32, 0.001f}, {"y", 6, Cloudini::FieldType::FLOAT32, 0.001f}};
  info.point_step = 8;  // y would span bytes 6..9
  info.width = 10;
  EXPECT_THROW(Cloudini::PointcloudEncoder encoder(info), std::runtime_error);
}

// Issue #135: many ROS drivers store packed RGB(A) as uint32 bits reinterpreted into a
// FLOAT32 field named "rgb" / "rgba". Such fields must never be quantized by default.
TEST(Cloudini, PackedColorFieldName) {
  EXPECT_TRUE(Cloudini::isPackedColorField("rgb"));
  EXPECT_TRUE(Cloudini::isPackedColorField("rgba"));
  EXPECT_TRUE(Cloudini::isPackedColorField("RGB"));
  EXPECT_TRUE(Cloudini::isPackedColorField("Rgba"));
  EXPECT_TRUE(Cloudini::isPackedColorField("bgra"));
  EXPECT_TRUE(Cloudini::isPackedColorField("argb"));
  EXPECT_FALSE(Cloudini::isPackedColorField("x"));
  EXPECT_FALSE(Cloudini::isPackedColorField("intensity"));
  EXPECT_FALSE(Cloudini::isPackedColorField("rgb_x"));
  EXPECT_FALSE(Cloudini::isPackedColorField(""));
}

TEST(Cloudini, ResolutionProfileKeepsPackedColorLossless) {
  std::vector<Cloudini::PointField> fields = {
      {"x", 0, FieldType::FLOAT32, std::nullopt},     {"y", 4, FieldType::FLOAT32, std::nullopt},
      {"z", 8, FieldType::FLOAT32, std::nullopt},     {"rgb", 12, FieldType::FLOAT32, std::nullopt},
      {"RGBA", 16, FieldType::FLOAT32, std::nullopt}, {"intensity", 20, FieldType::FLOAT32, std::nullopt},
  };
  cloudini_ros::applyResolutionProfile({}, fields, 0.001f);
  EXPECT_EQ(fields[0].resolution, std::optional<float>(0.001f));
  EXPECT_EQ(fields[1].resolution, std::optional<float>(0.001f));
  EXPECT_EQ(fields[2].resolution, std::optional<float>(0.001f));
  EXPECT_FALSE(fields[3].resolution.has_value());
  EXPECT_FALSE(fields[4].resolution.has_value());
  EXPECT_EQ(fields[5].resolution, std::optional<float>(0.001f));

  // An explicit profile entry still wins.
  std::vector<Cloudini::PointField> fields2 = {{"rgb", 0, FieldType::FLOAT32, std::nullopt}};
  cloudini_ros::applyResolutionProfile({{"rgb", 0.5f}}, fields2, 0.001f);
  EXPECT_EQ(fields2[0].resolution, std::optional<float>(0.5f));
}

// x,y,z,rgb (all FLOAT32) encoded with a default resolution: xyz is quantized, rgb must be
// bit-exact (and must not be swallowed into the 4-float SIMD lossy group).
TEST(Cloudini, PackedRgbRoundtripIsBitExact) {
  constexpr size_t kNumPoints = 1000;
  constexpr float kResolution = 0.001f;

  EncodingInfo info;
  info.width = kNumPoints;
  info.height = 1;
  info.point_step = 16;
  info.encoding_opt = EncodingOptions::LOSSY;
  info.compression_opt = CompressionOption::ZSTD;
  info.fields = {
      {"x", 0, FieldType::FLOAT32, std::nullopt},
      {"y", 4, FieldType::FLOAT32, std::nullopt},
      {"z", 8, FieldType::FLOAT32, std::nullopt},
      {"rgb", 12, FieldType::FLOAT32, std::nullopt},
  };
  cloudini_ros::applyResolutionProfile({}, info.fields, kResolution);

  // Includes patterns that are NaN when viewed as float (alpha = 0xFF).
  const uint32_t colors[] = {0x00FF8040, 0x00000001, 0x0012AB34, 0xFFFF8040, 0xFF0000FF, 0x7F7F7F7F, 0x00000000};
  constexpr size_t kNumColors = sizeof(colors) / sizeof(colors[0]);

  std::vector<uint8_t> data(kNumPoints * info.point_step);
  for (size_t i = 0; i < kNumPoints; ++i) {
    uint8_t* pt = data.data() + i * info.point_step;
    const float xyz[3] = {0.01f * i, -0.02f * i + 3.0f, 0.5f + 0.003f * (i % 17)};
    std::memcpy(pt, xyz, sizeof(xyz));
    const uint32_t color = colors[i % kNumColors];
    std::memcpy(pt + 12, &color, sizeof(color));
  }

  std::vector<uint8_t> compressed;
  PointcloudEncoder encoder(info);
  encoder.encode(ConstBufferView(data.data(), data.size()), compressed);

  ConstBufferView compressed_view(compressed.data(), compressed.size());
  const auto header = DecodeHeader(compressed_view);
  ASSERT_EQ(header.fields.size(), 4u);
  EXPECT_FALSE(header.fields[3].resolution.has_value());

  std::vector<uint8_t> decoded;
  PointcloudDecoder decoder;
  decoder.decode(header, compressed_view, decoded);
  ASSERT_EQ(decoded.size(), data.size());

  for (size_t i = 0; i < kNumPoints; ++i) {
    const uint8_t* orig = data.data() + i * info.point_step;
    const uint8_t* dec = decoded.data() + i * info.point_step;
    for (int k = 0; k < 3; ++k) {
      float a = 0;
      float b = 0;
      std::memcpy(&a, orig + 4 * k, 4);
      std::memcpy(&b, dec + 4 * k, 4);
      ASSERT_NEAR(a, b, kResolution) << "point " << i << " axis " << k;
    }
    uint32_t color_orig = 0;
    uint32_t color_dec = 0;
    std::memcpy(&color_orig, orig + 12, 4);
    std::memcpy(&color_dec, dec + 12, 4);
    ASSERT_EQ(color_orig, color_dec) << "point " << i;
  }
}
