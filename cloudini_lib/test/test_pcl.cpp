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
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <sstream>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/pcl_conversion.hpp"
#include "data_path.hpp"

using namespace Cloudini;

TEST(Cloudini, PCD_Encode) {
  pcl::PointCloud<pcl::PointXYZI> cloud;
  const std::string filepath = Cloudini::tests::DATA_PATH + "lidar.pcd";
  if (pcl::io::loadPCDFile<pcl::PointXYZI>(filepath, cloud) == -1) {
    throw std::runtime_error(std::string("Failed to load PCD file:") + filepath);
  }

  const float resolution = 0.001f;

  EncodingInfo info;
  info.width = cloud.width;
  info.height = cloud.height;
  info.point_step = sizeof(pcl::PointXYZI);
  info.encoding_opt = EncodingOptions::LOSSY;
  info.compression_opt = CompressionOption::ZSTD;
  info.fields.push_back({"x", 0, FieldType::FLOAT32, resolution});
  info.fields.push_back({"y", 4, FieldType::FLOAT32, resolution});
  info.fields.push_back({"z", 8, FieldType::FLOAT32, resolution});
  info.fields.push_back({"intensity", 16, FieldType::FLOAT32, resolution});

  std::vector<uint8_t> compressed_data;

  {
    PointcloudEncoder encoder(info);
    ConstBufferView cloud_points_view(cloud.points.data(), cloud.points.size() * sizeof(pcl::PointXYZI));
    encoder.encode(cloud_points_view, compressed_data);

    auto ratio = static_cast<float>(compressed_data.size()) / static_cast<float>(cloud_points_view.size());
    std::cout << "Compressed data size: " << compressed_data.size() << " percent:" << 100.0 * ratio << std::endl;
  }

  ConstBufferView compressed_view(compressed_data.data(), compressed_data.size());
  auto info_decoded = DecodeHeader(compressed_view);

  ASSERT_EQ(info_decoded.width, info.width);
  ASSERT_EQ(info_decoded.height, info.height);
  ASSERT_EQ(info_decoded.point_step, info.point_step);
  ASSERT_EQ(info_decoded.encoding_opt, info.encoding_opt);
  ASSERT_EQ(info_decoded.compression_opt, info.compression_opt);
  ASSERT_EQ(info_decoded.fields.size(), info.fields.size());
  for (size_t i = 0; i < info.fields.size(); ++i) {
    ASSERT_EQ(info_decoded.fields[i].name, info.fields[i].name);
    ASSERT_EQ(info_decoded.fields[i].offset, info.fields[i].offset);
    ASSERT_EQ(info_decoded.fields[i].type, info.fields[i].type);
    ASSERT_EQ(info_decoded.fields[i].resolution, info.fields[i].resolution);
  }

  pcl::PointCloud<pcl::PointXYZI> cloud_out;
  cloud_out.resize(info_decoded.width * info_decoded.height);

  {
    PointcloudDecoder decoder;
    BufferView cloud_points_view(cloud_out.points.data(), cloud_out.points.size() * sizeof(pcl::PointXYZI));
    decoder.decode(info_decoded, compressed_view, cloud_points_view);
  }

  ASSERT_EQ(cloud.points.size(), cloud_out.points.size());

  auto tolerance = resolution * 1.01F;

  for (size_t i = 0; i < cloud.points.size(); ++i) {
    ASSERT_NEAR(cloud.points[i].x, cloud_out.points[i].x, tolerance) << "i:" << i;
    ASSERT_NEAR(cloud.points[i].y, cloud_out.points[i].y, tolerance) << "i:" << i;
    ASSERT_NEAR(cloud.points[i].z, cloud_out.points[i].z, tolerance) << "i:" << i;
    ASSERT_NEAR(cloud.points[i].intensity, cloud_out.points[i].intensity, tolerance) << "i:" << i;
  }
}

TEST(Cloudini, PCL_Conversion) {
  pcl::PointCloud<pcl::PointXYZI> cloud;
  const std::string filepath = Cloudini::tests::DATA_PATH + "lidar.pcd";
  if (pcl::io::loadPCDFile<pcl::PointXYZI>(filepath, cloud) == -1) {
    throw std::runtime_error(std::string("Failed to load PCD file:") + filepath);
  }

  const float resolution = 0.001f;

  std::vector<uint8_t> serialized_data;
  PointcloudEncode(cloud, serialized_data, 0.001);

  const auto tolerance = resolution * 1.01F;

  {
    pcl::PointCloud<pcl::PointXYZI> cloud_out;
    PointcloudDecode(serialized_data, cloud_out);

    for (size_t i = 0; i < cloud.points.size(); ++i) {
      ASSERT_NEAR(cloud.points[i].x, cloud_out.points[i].x, tolerance) << "i:" << i;
      ASSERT_NEAR(cloud.points[i].y, cloud_out.points[i].y, tolerance) << "i:" << i;
      ASSERT_NEAR(cloud.points[i].z, cloud_out.points[i].z, tolerance) << "i:" << i;
      ASSERT_NEAR(cloud.points[i].intensity, cloud_out.points[i].intensity, tolerance) << "i:" << i;
    }
  }

  {
    pcl::PointCloud<pcl::PointXYZI> cloud_out;
    PointcloudDecode(serialized_data, cloud_out);

    for (size_t i = 0; i < cloud.points.size(); ++i) {
      ASSERT_NEAR(cloud.points[i].x, cloud_out.points[i].x, tolerance) << "i:" << i;
      ASSERT_NEAR(cloud.points[i].y, cloud_out.points[i].y, tolerance) << "i:" << i;
      ASSERT_NEAR(cloud.points[i].z, cloud_out.points[i].z, tolerance) << "i:" << i;
    }
  }
}

// The files written by PCL start with a comment line.
TEST(Cloudini, PCD_HeaderFieldTypes) {
  std::istringstream pcd(
      "# .PCD v0.7 - Point Cloud Data file format\n"
      "VERSION 0.7\n"
      "FIELDS x d i8 i64 u64\n"
      "SIZE 4 8 1 8 8\n"
      "TYPE F F I I U\n"
      "COUNT 1 1 1 1 1\n"
      "WIDTH 1\n"
      "HEIGHT 1\n"
      "DATA ascii\n"
      "0 0 0 0 0\n");
  const auto types = ReadEncodingInfoFromPCD(pcd);
  ASSERT_EQ(types.size(), 5u);
  EXPECT_EQ(types.at("x"), FieldType::FLOAT32);
  EXPECT_EQ(types.at("d"), FieldType::FLOAT64);
  EXPECT_EQ(types.at("i8"), FieldType::INT8);
  EXPECT_EQ(types.at("i64"), FieldType::INT64);
  EXPECT_EQ(types.at("u64"), FieldType::UINT64);
}

// 64-bit integers, e.g. a timestamp in nanoseconds
// pcl::PointCloud<PointT>, also decoded to a point type that is not the one of the encoded cloud
TEST(Cloudini, PCL_PointTypesRoundTrip) {
  pcl::PointCloud<pcl::PointXYZI> cloud;
  for (int i = 0; i < 1000; ++i) {
    pcl::PointXYZI point;
    point.x = static_cast<float>(i);  // integers: exact also with a resolution
    point.y = static_cast<float>(2 * i);
    point.z = static_cast<float>(-i - 1);
    point.intensity = static_cast<float>(i % 200);
    cloud.push_back(point);
  }
  std::vector<uint8_t> serialized;
  PCLPointCloudEncode(cloud, serialized, 1.0);

  pcl::PointCloud<pcl::PointXYZI> same_type;
  PCLPointCloudDecode(serialized, same_type);
  pcl::PointCloud<pcl::PointXYZ> other_type;
  PCLPointCloudDecode(serialized, other_type);

  ASSERT_EQ(same_type.size(), cloud.size());
  ASSERT_EQ(other_type.size(), cloud.size());
  for (size_t i = 0; i < cloud.size(); ++i) {
    ASSERT_EQ(same_type[i].getVector3fMap(), cloud[i].getVector3fMap()) << "point " << i;
    ASSERT_EQ(same_type[i].intensity, cloud[i].intensity) << "point " << i;
    ASSERT_EQ(other_type[i].getVector3fMap(), cloud[i].getVector3fMap()) << "point " << i;
  }
}

TEST(Cloudini, PCL_Int64FieldsRoundTrip) {
  constexpr size_t kNumPoints = 100;
  pcl::PCLPointCloud2 cloud;
  cloud.width = kNumPoints;
  cloud.height = 1;
  cloud.point_step = 28;
  cloud.row_step = cloud.width * cloud.point_step;
  auto add_field = [&cloud](const char* name, uint32_t offset, FieldType type) {
    pcl::PCLPointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = static_cast<uint8_t>(type);
    field.count = 1;
    cloud.fields.push_back(field);
  };
  add_field("x", 0, FieldType::FLOAT32);
  add_field("y", 4, FieldType::FLOAT32);
  add_field("z", 8, FieldType::FLOAT32);
  add_field("stamp", 12, FieldType::UINT64);
  add_field("delta", 20, FieldType::INT64);
  cloud.data.resize(cloud.row_step);
  for (size_t i = 0; i < kNumPoints; ++i) {
    uint8_t* point = cloud.data.data() + i * cloud.point_step;
    const float xyz[3] = {static_cast<float>(i), 1.0f, 2.0f};
    const uint64_t stamp = 1700000000000000001ULL + i * 1000;
    const int64_t delta = -5000000000LL * static_cast<int64_t>(i);
    memcpy(point, xyz, sizeof(xyz));
    memcpy(point + 12, &stamp, sizeof(stamp));
    memcpy(point + 20, &delta, sizeof(delta));
  }

  std::vector<uint8_t> serialized;
  PCLPointCloudEncode(cloud, serialized, 0.001);
  pcl::PCLPointCloud2 decoded;
  PCLPointCloudDecode(serialized, decoded);

  ASSERT_EQ(decoded.fields.size(), cloud.fields.size());
  for (size_t i = 0; i < cloud.fields.size(); ++i) {
    EXPECT_EQ(decoded.fields[i].datatype, cloud.fields[i].datatype);
  }
  // x, y, z are integers, so they are exact too
  EXPECT_EQ(decoded.data, cloud.data);
}

TEST(Cloudini, PCL_ArrayFieldsRoundTrip) {
  pcl::PCLPointCloud2 cloud;
  cloud.width = 100;
  cloud.height = 1;
  cloud.point_step = 33 * sizeof(float);
  cloud.row_step = cloud.width * cloud.point_step;
  pcl::PCLPointField field;
  field.name = "fpfh";
  field.offset = 0;
  field.datatype = pcl::PCLPointField::FLOAT32;
  field.count = 33;
  cloud.fields.push_back(field);
  std::vector<float> values(cloud.width * field.count);
  for (size_t i = 0; i < values.size(); ++i) {
    values[i] = static_cast<float>(i % 101);  // integers: exact also with a resolution
  }
  cloud.data.resize(cloud.row_step);
  memcpy(cloud.data.data(), values.data(), cloud.data.size());

  std::vector<uint8_t> serialized;
  PCLPointCloudEncode(cloud, serialized, 0.001);
  pcl::PCLPointCloud2 decoded;
  PCLPointCloudDecode(serialized, decoded);

  ASSERT_EQ(decoded.fields.size(), 1u);
  EXPECT_EQ(decoded.fields[0].name, "fpfh");
  EXPECT_EQ(decoded.fields[0].count, 33u);
  EXPECT_EQ(decoded.data, cloud.data);
}
