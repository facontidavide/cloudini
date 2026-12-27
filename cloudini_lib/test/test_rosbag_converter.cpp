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

// Runs the tool cloudini_rosbag_converter on small bags

#define MCAP_IMPLEMENTATION
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <mcap/reader.hpp>
#include <mcap/writer.hpp>
#include <random>
#include <string>
#include <vector>

#include "data_path.hpp"

namespace fs = std::filesystem;

namespace {

const std::string kCloud = "sensor_msgs/msg/PointCloud2";
const std::string kCompressed = "point_cloud_interfaces/msg/CompressedPointCloud2";

std::string readFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

void writeFile(const fs::path& path, const std::string& content) {
  std::ofstream(path, std::ios::binary) << content;
}

struct Message {
  std::string topic;
  std::string type;
  uint64_t time;
  std::string data;
};

std::vector<Message> readMcap(const fs::path& path) {
  std::vector<Message> messages;
  mcap::McapReader reader;
  EXPECT_TRUE(reader.open(path.string()).ok()) << path;
  for (const auto& msg : reader.readMessages()) {
    messages.push_back(
        {msg.channel->topic, msg.schema->name, msg.message.logTime,
         std::string(reinterpret_cast<const char*>(msg.message.data), msg.message.dataSize)});
  }
  return messages;
}

void writeMcap(const fs::path& path, const std::vector<Message>& messages) {
  mcap::McapWriter writer;
  ASSERT_TRUE(writer.open(path.string(), mcap::McapWriterOptions("ros2")).ok());
  std::map<std::string, mcap::ChannelId> channels;
  for (const auto& message : messages) {
    if (!channels.contains(message.topic)) {
      mcap::Schema schema(message.type, "ros2msg", "");
      writer.addSchema(schema);
      mcap::Channel channel(message.topic, "cdr", schema.id);
      writer.addChannel(channel);
      channels[message.topic] = channel.id;
    }
    mcap::Message msg;
    msg.channelId = channels[message.topic];
    msg.logTime = message.time;
    msg.publishTime = message.time;
    msg.data = reinterpret_cast<const std::byte*>(message.data.data());
    msg.dataSize = message.data.size();
    ASSERT_TRUE(writer.write(msg).ok());
  }
  writer.close();
}

std::string metadata(const std::vector<std::string>& files, const std::string& cloud_type) {
  std::string text = "rosbag2_bagfile_information:\n  version: 9\n  storage_identifier: mcap\n";
  text += "  topics_with_message_count:\n";
  text += "    - topic_metadata:\n        name: /points\n        type: " + cloud_type + "\n";
  text += "    - topic_metadata:\n        name: /chatter\n        type: std_msgs/msg/String\n";
  text += "  relative_file_paths:\n";
  for (const auto& file : files) {
    text += "    - " + file + "\n";
  }
  text += "  files:\n";
  for (const auto& file : files) {
    text += "    - path: " + file + "\n      message_count: 2\n";
  }
  return text;
}

class RosbagConverter : public ::testing::Test {
 protected:
  void SetUp() override {
    const std::string name = ::testing::UnitTest::GetInstance()->current_test_info()->name();
    dir_ = fs::temp_directory_path() / ("cloudini_" + name + "_" + std::to_string(std::random_device{}()));
    fs::create_directories(dir_ / "bag");
    cloud_ = readFile(Cloudini::tests::DATA_PATH + "dds_message.bin");
    ASSERT_FALSE(cloud_.empty());
  }

  void TearDown() override {
    fs::remove_all(dir_);
  }

  // A cloud and another message in each file
  void writeBag(const std::vector<std::string>& files) {
    uint64_t time = 1000;
    for (const auto& file : files) {
      writeMcap(
          dir_ / "bag" / file,
          {{"/points", kCloud, time, cloud_}, {"/chatter", "std_msgs/msg/String", time + 1, file}});
      time += 10;
    }
    writeFile(dir_ / "bag/metadata.yaml", metadata(files, kCloud));
  }

  // The names of a split bag: "10_" sorts before "2_"
  static std::vector<std::string> splitNames(int count) {
    std::vector<std::string> names;
    for (int i = 0; i < count; i++) {
      names.push_back(std::to_string(i) + "_split.mcap");
    }
    return names;
  }

  // The answer is for the question about overwriting
  bool convert(const std::string& options, const std::string& answer = "") {
    const auto input = dir_ / "answer.txt";
    writeFile(input, answer);
    const std::string command = std::string("\"") + CONVERTER_PATH + "\" " + options + " < \"" + input.string() +
                                "\" > \"" + (dir_ / "log.txt").string() + "\" 2>&1";
    return std::system(command.c_str()) == 0;
  }

  std::string path(const std::string& name) const {
    return "\"" + (dir_ / name).string() + "\"";
  }

  std::vector<std::string> list(const std::string& name) const {
    std::vector<std::string> names;
    for (const auto& entry : fs::directory_iterator(dir_ / name)) {
      names.push_back(entry.path().filename().string());
    }
    std::sort(names.begin(), names.end());
    return names;
  }

  fs::path dir_;
  std::string cloud_;
};

}  // namespace

TEST_F(RosbagConverter, SplitBagBothWays) {
  const auto files = splitNames(12);
  writeBag(files);
  ASSERT_TRUE(convert("-c -f " + path("bag"))) << readFile(dir_ / "log.txt");
  ASSERT_TRUE(convert("-d -f " + path("bag_encoded") + " -o " + path("back"))) << readFile(dir_ / "log.txt");

  EXPECT_EQ(readFile(dir_ / "bag_encoded/metadata.yaml"), metadata(files, kCompressed));
  EXPECT_EQ(readFile(dir_ / "back/metadata.yaml"), metadata(files, kCloud));
  EXPECT_EQ(list("bag_encoded"), list("bag"));
  EXPECT_EQ(list("back"), list("bag"));

  for (const auto& file : files) {
    const auto original = readMcap(dir_ / "bag" / file);
    const auto encoded = readMcap(dir_ / "bag_encoded" / file);
    const auto decoded = readMcap(dir_ / "back" / file);
    ASSERT_EQ(encoded.size(), 2);
    ASSERT_EQ(decoded.size(), 2);
    EXPECT_EQ(encoded[0].type, kCompressed);
    EXPECT_LT(encoded[0].data.size(), original[0].data.size());
    EXPECT_EQ(decoded[0].type, kCloud);
    EXPECT_NEAR(decoded[0].data.size(), original[0].data.size(), 3);  // the original has padding at the end
    for (size_t i = 0; i < 2; i++) {
      EXPECT_EQ(decoded[i].topic, original[i].topic);
      EXPECT_EQ(decoded[i].time, original[i].time);
    }
    EXPECT_EQ(encoded[1].data, file);
    EXPECT_EQ(decoded[1].data, file);
  }
}

// The option reaches the encoder, and the clouds decode to the same points. It has no meaning for older versions.
TEST_F(RosbagConverter, LidarModel) {
  writeBag({"bag_0.mcap"});
  ASSERT_TRUE(convert("-c -f " + path("bag/bag_0.mcap") + " -o " + path("plain/a.mcap"))) << readFile(dir_ / "log.txt");
  ASSERT_TRUE(convert("-c --lidar-model -f " + path("bag/bag_0.mcap") + " -o " + path("model/a.mcap")))
      << readFile(dir_ / "log.txt");
  EXPECT_NE(readMcap(dir_ / "plain/a.mcap")[0].data.find("CLOUDINI_V06"), std::string::npos);
  EXPECT_NE(readMcap(dir_ / "model/a.mcap")[0].data.find("CLOUDINI_V07"), std::string::npos);
  for (const std::string name : {"plain", "model"}) {
    ASSERT_TRUE(convert("-d -f " + path(name + "/a.mcap") + " -o " + path(name + "_back/a.mcap")))
        << readFile(dir_ / "log.txt");
  }
  EXPECT_EQ(readMcap(dir_ / "model_back/a.mcap")[0].data, readMcap(dir_ / "plain_back/a.mcap")[0].data);

  EXPECT_FALSE(convert("-c -y --lidar-model --encoding-version 5 -f " + path("bag")));
  EXPECT_FALSE(convert("-d -y --lidar-model -f " + path("model/a.mcap")));
}

// Every combination of the options that change what is encoded converts, and decodes back
TEST_F(RosbagConverter, CombinedOptions) {
  writeBag({"bag_0.mcap"});
  int n = 0;
  for (const std::string viz : {"", "--viz "}) {
    for (const std::string model : {"", "--lidar-model "}) {
      for (const std::string refine : {"", "--no-refine "}) {
        const std::string encoded = path("combined/" + std::to_string(n++) + ".mcap");
        const std::string options = viz + model + refine;
        ASSERT_TRUE(convert("-c -y " + options + "-f " + path("bag/bag_0.mcap") + " -o " + encoded)) << options;
        EXPECT_TRUE(convert("-d -y -f " + encoded + " -o " + path("combined_back/a.mcap")))
            << options << readFile(dir_ / "log.txt");
      }
    }
  }
}

TEST_F(RosbagConverter, BagWithOneFile) {
  writeBag({"bag_0.mcap"});
  ASSERT_TRUE(convert("-c -f " + path("bag")));
  EXPECT_EQ(list("bag_encoded"), (std::vector<std::string>{"bag_0_encoded.mcap", "metadata.yaml"}));
  EXPECT_EQ(readFile(dir_ / "bag_encoded/metadata.yaml"), metadata({"bag_0_encoded.mcap"}, kCompressed));

  ASSERT_TRUE(convert("-c -f " + path("bag/bag_0.mcap") + " -o " + path("out/name")));
  EXPECT_EQ(readFile(dir_ / "out/metadata.yaml"), metadata({"name.mcap"}, kCompressed));

  // a wrong option does not change the output of an earlier run
  EXPECT_FALSE(convert("-c -y --encoding-version 99 -f " + path("bag")));
  EXPECT_EQ(list("bag_encoded").size(), 2);

  fs::create_symlink("bag_0.mcap", dir_ / "bag/link.mcap");
  ASSERT_TRUE(convert("-c -f " + path("bag/link.mcap") + " -o " + path("linked/name.mcap")));
  EXPECT_EQ(readFile(dir_ / "linked/metadata.yaml"), metadata({"name.mcap"}, kCompressed));
  fs::remove(dir_ / "bag/link.mcap");

  // renamed after the recording: metadata.yaml has the old name
  fs::rename(dir_ / "bag/bag_0.mcap", dir_ / "bag/new.mcap");
  ASSERT_TRUE(convert("-c -f " + path("bag") + " -o " + path("renamed/name.mcap")));
  EXPECT_EQ(readFile(dir_ / "renamed/metadata.yaml"), metadata({"name.mcap"}, kCompressed));
}

// metadata.yaml tells the files of the bag, also when the directory has other ones
TEST_F(RosbagConverter, OtherFilesInTheDirectory) {
  writeBag({"bag_0.mcap"});
  writeMcap(dir_ / "bag/a_copy.mcap", {{"/points", kCloud, 5, cloud_}});
  ASSERT_TRUE(convert("-c -f " + path("bag")));
  EXPECT_EQ(list("bag_encoded"), (std::vector<std::string>{"bag_0_encoded.mcap", "metadata.yaml"}));

  ASSERT_TRUE(convert("-c -f " + path("bag/a_copy.mcap") + " -o " + path("copy/a.mcap")));
  EXPECT_EQ(list("copy"), std::vector<std::string>{"a.mcap"});
}

TEST_F(RosbagConverter, IncompleteSplitBag) {
  writeBag(splitNames(3));
  fs::rename(dir_ / "bag/1_split.mcap", dir_ / "1_split.mcap");
  EXPECT_FALSE(convert("-c -f " + path("bag")));
  EXPECT_NE(readFile(dir_ / "log.txt").find("1_split.mcap"), std::string::npos);
  EXPECT_FALSE(fs::exists(dir_ / "bag_encoded"));
}

TEST_F(RosbagConverter, OneFileOfASplitBag) {
  writeBag(splitNames(3));
  ASSERT_TRUE(convert("-c -f " + path("bag/1_split.mcap")));
  EXPECT_EQ(list("bag_encoded"), std::vector<std::string>{"1_split_encoded.mcap"});
}

// Names in quotes and comments are valid YAML; a list in another style is an error, not an incomplete bag
TEST_F(RosbagConverter, StylesOfTheList) {
  writeBag({"0.mcap", "1.mcap"});
  const std::string header = "x:\n  relative_file_paths:";
  writeFile(dir_ / "bag/metadata.yaml", header + "\n  - \"0.mcap\"\r\n  # comment\n\n  - '1.mcap'\n  files: []\n");
  EXPECT_TRUE(convert("-c -f " + path("bag")));
  EXPECT_EQ(list("bag_encoded").size(), 3);

  for (const std::string other_style : {" [0.mcap, 1.mcap]\n", "\n  - 0.mcap\n  -\n    1.mcap\n"}) {
    writeFile(dir_ / "bag/metadata.yaml", header + other_style);
    EXPECT_FALSE(convert("-c -f " + path("bag") + " -o " + path("out")));
    EXPECT_FALSE(fs::exists(dir_ / "out"));
  }
}

// A bag with metadata.yaml is complete
TEST_F(RosbagConverter, FailureInTheMiddle) {
  writeBag(splitNames(3));
  ASSERT_TRUE(convert("-c -f " + path("bag")));
  auto messages = readMcap(dir_ / "bag/1_split.mcap");
  messages[0].data.resize(100);
  writeMcap(dir_ / "bag/1_split.mcap", messages);
  EXPECT_FALSE(convert("-c -y -f " + path("bag")));
  EXPECT_FALSE(fs::exists(dir_ / "bag_encoded/metadata.yaml"));
}

TEST_F(RosbagConverter, OutputIsALinkToTheInput) {
  writeBag(splitNames(2));
  fs::create_directories(dir_ / "out");
  fs::create_symlink(dir_ / "bag/1_split.mcap", dir_ / "out/0_split.mcap");
  EXPECT_FALSE(convert("-c -y -f " + path("bag") + " -o " + path("out")));
  EXPECT_EQ(readMcap(dir_ / "bag/1_split.mcap").size(), 2);
}

TEST_F(RosbagConverter, AsksBeforeOverwriting) {
  writeBag(splitNames(3));
  fs::create_directories(dir_ / "other");
  writeFile(dir_ / "other/metadata.yaml", "the only file");
  const std::string command = "-c -f " + path("bag") + " -o " + path("other");
  ASSERT_TRUE(convert(command, "n"));
  EXPECT_EQ(list("other"), std::vector<std::string>{"metadata.yaml"});
  EXPECT_EQ(readFile(dir_ / "other/metadata.yaml"), "the only file");

  ASSERT_TRUE(convert(command, "y"));
  EXPECT_EQ(list("other").size(), 4);
  ASSERT_TRUE(convert(command, "y"));  // one question for all the files
  EXPECT_EQ(readFile(dir_ / "other/metadata.yaml"), metadata(splitNames(3), kCompressed));
}

// CompressedPointCloud2 is also the type of the other point_cloud_transport plugins
TEST_F(RosbagConverter, TopicWithTwoFormats) {
  writeBag(splitNames(2));
  ASSERT_TRUE(convert("-c -f " + path("bag")));
  auto useOtherFormat = [this](const std::string& file) {
    auto messages = readMcap(dir_ / "bag_encoded" / file);
    ASSERT_FALSE(messages.empty());
    const auto pos = messages[0].data.find("CLOUDINI_V");
    ASSERT_NE(pos, std::string::npos);
    messages[0].data.replace(pos, 10, "OTHERCODEC");
    writeMcap(dir_ / "bag_encoded" / file, messages);
  };
  // metadata.yaml has one type for each topic
  useOtherFormat("1_split.mcap");
  EXPECT_FALSE(convert("-d -f " + path("bag_encoded") + " -o " + path("back")));
  EXPECT_FALSE(fs::exists(dir_ / "back/metadata.yaml"));

  useOtherFormat("0_split.mcap");
  EXPECT_TRUE(convert("-d -y -f " + path("bag_encoded") + " -o " + path("back")));
  EXPECT_EQ(readFile(dir_ / "back/metadata.yaml"), metadata(splitNames(2), kCompressed));
}
