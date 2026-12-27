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

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "cxxopts.hpp"
#include "mcap_converter.hpp"

namespace {

void replaceAll(std::string& str, const std::string& from, const std::string& to) {
  size_t pos = 0;
  while ((pos = str.find(from, pos)) != std::string::npos) {
    str.replace(pos, from.size(), to);
    pos += to.size();
  }
}

// Replaces the type of the topics of metadata.yaml, except the topics in `unchanged_topics`. The name of a
// topic comes before its type.
void replaceTopicTypes(
    std::string& content, const std::string& old_type, const std::string& new_type,
    const std::set<std::string>& unchanged_topics) {
  const std::string from = "type: " + old_type;
  const std::string to = "type: " + new_type;
  const std::string name_key = "name: ";
  size_t pos = 0;
  while ((pos = content.find(from, pos)) != std::string::npos) {
    const size_t name_pos = content.rfind(name_key, pos);
    if (name_pos != std::string::npos) {
      const size_t name_start = name_pos + name_key.size();
      const std::string name = content.substr(name_start, content.find_first_of(" \r\n", name_start) - name_start);
      if (unchanged_topics.contains(name)) {
        pos += from.size();
        continue;
      }
    }
    content.replace(pos, from.size(), to);
    pos += to.size();
  }
}

std::string readTextFile(const std::filesystem::path& path) {
  std::ifstream in(path);
  return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

// The files of the bag: the section "relative_file_paths:" of metadata.yaml, as rosbag2 writes it (one per line)
std::vector<std::string> listedFiles(const std::string& content) {
  std::vector<std::string> files;
  std::istringstream lines(content);
  std::string line;
  bool in_section = false;
  while (std::getline(lines, line)) {
    const size_t start = line.find_first_not_of(' ');
    const size_t end = line.find_last_not_of(" \r");
    if (end == std::string::npos || line[start] == '#') {
      continue;
    }
    std::string text = line.substr(start, end - start + 1);
    if (!in_section) {
      in_section = (text == "relative_file_paths:");
      continue;
    }
    if (!text.starts_with("- ")) {
      if (text[0] == '-') {
        return {};  // an entry in another style
      }
      break;
    }
    text.erase(0, 2);
    if (text.size() > 2 && (text.front() == '"' || text.front() == '\'') && text.back() == text.front()) {
      text = text.substr(1, text.size() - 2);
    }
    files.push_back(text);
  }
  return files;
}

struct BagFiles {
  std::vector<std::filesystem::path> paths;
  std::string listed_name;  // the first name in metadata.yaml: the only file of a bag can have another one
};

// The files that metadata.yaml lists, not the ones in the directory: those can be more (e.g. a filtered copy) or
// less. Throws if they are not all there: the output would be a bag that does not play.
BagFiles findBagFiles(const std::filesystem::path& metadata) {
  const auto listed_files = listedFiles(readTextFile(metadata));
  if (listed_files.empty()) {
    throw std::runtime_error("Cannot read the list of files (relative_file_paths) of " + metadata.string());
  }
  const auto bag_dir = metadata.parent_path();
  BagFiles files{{}, listed_files[0]};
  std::string missing;
  for (const auto& listed_file : listed_files) {
    const std::filesystem::path name = listed_file;
    if (name.has_parent_path() || name.extension() != ".mcap" || !std::filesystem::is_regular_file(bag_dir / name)) {
      missing += " " + name.string();
    } else {
      files.paths.push_back(bag_dir / name);
    }
  }
  if (missing.empty()) {
    return files;
  }
  if (listed_files.size() == 1) {
    std::vector<std::filesystem::path> mcap_files;
    for (const auto& entry : std::filesystem::directory_iterator(bag_dir)) {
      if (entry.path().extension() == ".mcap") {
        mcap_files.push_back(entry.path());
      }
    }
    if (mcap_files.size() == 1) {
      return {mcap_files, listed_files[0]};
    }
  }
  throw std::runtime_error("The directory does not have these .mcap files, listed in metadata.yaml:" + missing);
}

// `new_name` replaces `old_name`, the file of a bag with one file. The files of a split bag keep their names.
void generateMetadataYaml(
    const std::filesystem::path& input_metadata, const std::filesystem::path& output_metadata,
    const std::string& old_name, const std::string& new_name, bool encoding,
    const std::set<std::string>& unchanged_topics) {
  std::string content = readTextFile(input_metadata);

  // Replace topic types
  const std::string old_type =
      encoding ? "sensor_msgs/msg/PointCloud2" : "point_cloud_interfaces/msg/CompressedPointCloud2";
  const std::string new_type =
      encoding ? "point_cloud_interfaces/msg/CompressedPointCloud2" : "sensor_msgs/msg/PointCloud2";

  replaceTopicTypes(content, old_type, new_type, unchanged_topics);

  // In relative_file_paths and files sections
  if (old_name != new_name) {
    replaceAll(content, old_name, new_name);
  }

  // Renamed when complete: a bag with metadata.yaml is a complete bag
  auto temporary = output_metadata;
  temporary += ".tmp";
  std::filesystem::remove(temporary);  // it could be a link
  std::ofstream out(temporary);
  out << content;
  out.close();
  if (!out) {
    throw std::runtime_error("Error writing " + temporary.string());
  }
  std::filesystem::rename(temporary, output_metadata);
  std::cout << "Metadata file saved as: " << output_metadata << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
  cxxopts::Options options("cloudini_rosbag_converter", "Encode/Decode PointCloud2 messages in MCAP files");

  options.add_options()                                                                        //
      ("h,help", "Print usage")                                                                //
      ("y,yes", "Auto-confirm overwrite of files")                                             //
      ("f,filename", "Input .mcap file or ROS2 bag directory", cxxopts::value<std::string>())  //
      ("o,output", "Output file name, or directory if the bag has several files (default: auto-generated)",
       cxxopts::value<std::string>())                                  //
      ("r,resolution", "Resolution applied to floating point fields",  //
       cxxopts::value<double>()->default_value("0.001"))               //
      ("profile", "Apply a profile to encoding. See '--help' for details. It can be a path to a file or a string",
       cxxopts::value<std::string>())                                 //
      ("c,compress", "Convert PointCloud2 to CompressedPointCloud2")  //
      ("d,decode", "Convert CompressedPointCloud2 to PointCloud2")    //
      ("s,stats", "Print compression statistics")                     //
      ("viz",
       "Visualization-oriented lossy preprocessing (compression only). Bundles three "
       "operations applied per message before encoding: drop NaN points, voxel-dedupe "
       "at the xyz resolution (first occurrence wins; order preserved), and quantize "
       "FLOAT64 fields without a resolution to 1us (typically per-point timestamps). "
       "The first two are skipped when a sample shows that they would make the output "
       "larger, as in many clouds stored as a complete grid. Lossy on NaN "
       "positions, mm-coincident duplicates, and sub-microsecond FLOAT64 precision.")  //
      ("m,method", "Compression method to use when writing data back to mcap ('zstd', 'none')",
       cxxopts::value<std::string>()->default_value("zstd"))  //
      ("encoding-version",
       "Wire version of the encoded clouds (compression only): 4, 5 or 6 (default). Use 5 for readers on "
       "cloudini 1.3.1 or earlier, which cannot decode version 6.",
       cxxopts::value<int>()->default_value(std::to_string(Cloudini::kEncodingVersion)))  //
      ("no-refine",
       "Do not refine the resolutions to the data of each cloud (compression only). By default a float field "
       "whose values lie on a coarser grid, e.g. an integer-valued intensity, is stored at that coarser "
       "resolution: smaller and faster, with the same error bound.")  //
      ("lidar-model",
       "Code the clouds of spinning lidars, organized or with a field 'ring', with a model of the lidar, "
       "fitted to the clouds (compression only): smaller, with the same decoded clouds, for readers newer than "
       "cloudini 1.5.1. Off by default.");

  cxxopts::ParseResult parse_result;
  try {
    parse_result = options.parse(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "Argument error: " << e.what() << std::endl;
    return 1;
  }

  if (parse_result.count("help")) {
    std::cout << options.help() << std::endl;

    std::cout
        << "Input (-f) can be a .mcap file or a ROS2 bag directory.\n"
        << "When a bag directory is given (or a .mcap with a sibling metadata.yaml),\n"
        << "a transformed metadata.yaml is generated alongside the output .mcap.\n"
        << "Default output is placed in a new sibling directory to avoid overwriting\n"
        << "the original bag (e.g. my_bag/ -> my_bag_encoded/).\n"
        << "The directory of a split bag converts all its files, which keep their names; -o is then a directory.\n"
        << "\nDuring encoding, you can specify a custom profile, where you specify the resolution of each fields "
           "or even remove entire fields. Example:\n\n"
        << "  --profile \"xyz:0.001; intensity:0.1; timestamp:remove\"\n"
        << "\nThis means:\n"
        << " - x,y,z fields will be encoded with a resolution of 0.001 meters (1 mm)\n"
        << " - intensity field will be encoded with a resolution of 0.1\n"
        << " - timestamp field will be removed\n"
        << std::endl;

    return 0;
  }

  if (!parse_result.count("filename")) {
    std::cerr << "Error: Input file name is required." << std::endl;
    std::cout << options.help() << std::endl;
    return 1;
  }

  auto filename_str = parse_result["filename"].as<std::string>();
  if (filename_str.empty()) {
    std::cerr << "Input file name is required." << std::endl;
    return 1;
  }

  const std::filesystem::path input_file = filename_str;

  const double resolution = parse_result["resolution"].as<double>();
  // the codec stores it as a float
  if (!std::isfinite(static_cast<float>(resolution)) || static_cast<float>(resolution) <= 0.0F) {
    std::cerr << "Error: --resolution must be a positive number." << std::endl;
    return 1;
  }
  const bool encode = parse_result.count("compress");
  const bool decode = parse_result.count("decode");
  const bool viz_lossy = parse_result.count("viz") > 0;

  if (encode && decode) {
    std::cerr << "Error: Cannot specify both --compress and --decode options." << std::endl;
    return 1;
  }
  if (!encode && !decode) {
    std::cerr << "Error: Must specify either --compress or --decode option." << std::endl;
    return 1;
  }
  if (viz_lossy && !encode) {
    std::cerr << "Error: --viz can only be used with --compress." << std::endl;
    return 1;
  }

  // Resolve input: accept a bag directory or a bare .mcap file
  std::vector<std::filesystem::path> mcap_files;  // more than one: a split bag
  std::filesystem::path input_metadata;           // empty if no metadata.yaml found
  std::string listed_name;                        // the name in metadata.yaml of the file of a bag with one file
  bool write_metadata = false;                    // the input is an entire bag

  if (std::filesystem::is_directory(input_file)) {
    input_metadata = input_file / "metadata.yaml";
    if (!std::filesystem::exists(input_metadata)) {
      std::cerr << "Error: Directory does not contain metadata.yaml: " << input_file << std::endl;
      return 1;
    }
    try {
      const auto bag = findBagFiles(input_metadata);
      mcap_files = bag.paths;
      listed_name = bag.listed_name;
    } catch (const std::exception& e) {
      std::cerr << "Error: " << e.what() << std::endl;
      return 1;
    }
    write_metadata = true;
  } else if (input_file.extension() == ".mcap") {
    mcap_files.push_back(input_file);
    // Check for sibling metadata.yaml. Absolute: the parent of a filename without directory is empty
    auto meta = std::filesystem::absolute(input_file).parent_path() / "metadata.yaml";
    if (std::filesystem::exists(meta)) {
      input_metadata = meta;
      try {
        const auto bag = findBagFiles(meta);
        listed_name = bag.listed_name;
        write_metadata = bag.paths.size() == 1 && std::filesystem::equivalent(bag.paths[0], input_file);
      } catch (const std::exception&) {
        // not an entire bag
      }
      if (!write_metadata) {
        std::cout << "The file is not the entire bag that the metadata.yaml next to it describes: no metadata.yaml is "
                     "written. To convert the entire bag, use its directory as input."
                  << std::endl;
      }
    }
  } else {
    std::cerr << "Error: Input must be a .mcap file or a bag directory: " << input_file << std::endl;
    return 1;
  }

  // Determine the output filenames
  const std::string suffix = encode ? "_encoded" : "_decoded";
  const bool has_output_option = parse_result.count("output") > 0;
  // When input has metadata.yaml, default output goes to a new sibling directory
  std::filesystem::path output_dir;
  if (!input_metadata.empty()) {
    const auto input_dir = std::filesystem::canonical(input_metadata.parent_path());
    output_dir = input_dir.parent_path() / (input_dir.filename().string() + suffix);
  }
  std::vector<std::pair<std::filesystem::path, std::filesystem::path>> files;  // input and output
  if (mcap_files.size() > 1) {
    if (has_output_option) {
      output_dir = parse_result["output"].as<std::string>();
      if (output_dir.extension() == ".mcap" ||
          (std::filesystem::exists(output_dir) && !std::filesystem::is_directory(output_dir))) {
        std::cerr << "Error: The bag has several .mcap files: the output (-o) must be a directory." << std::endl;
        return 1;
      }
    }
    for (const auto& mcap_file : mcap_files) {
      files.emplace_back(mcap_file, output_dir / mcap_file.filename());
    }
  } else if (has_output_option) {
    std::string output_filename = parse_result["output"].as<std::string>();
    // if filename doesn't have .mcap extension, add it
    if (std::filesystem::path(output_filename).extension() != ".mcap") {
      output_filename += ".mcap";
    }
    files.emplace_back(mcap_files[0], output_filename);
  } else {
    files.emplace_back(mcap_files[0], output_dir / (mcap_files[0].stem().string() + suffix + ".mcap"));
  }
  const auto output_parent = files[0].second.parent_path();
  const auto output_metadata = output_parent / "metadata.yaml";

  // Safety check: prevent overwriting original metadata.yaml
  if (!input_metadata.empty()) {
    auto output_dir = output_parent.empty() ? std::filesystem::current_path() : output_parent;
    auto input_dir = std::filesystem::canonical(input_metadata.parent_path());
    // Canonicalize output_dir only if it already exists
    if (std::filesystem::exists(output_dir)) {
      output_dir = std::filesystem::canonical(output_dir);
    }
    if (output_dir == input_dir) {
      std::cerr << "Error: Output would be in the same directory as the input bag.\n"
                << "This would overwrite the original metadata.yaml.\n"
                << "Please specify an output in a different directory with -o.\n";
      return 1;
    }
  }

  // The input is read while the output is written: with the same file, the clouds would be lost
  for (const auto& mcap_file : mcap_files) {
    for (const auto& [_, output_filename] : files) {
      std::error_code same_file_error;  // set when a file does not exist
      if (std::filesystem::equivalent(mcap_file, output_filename, same_file_error)) {
        std::cerr << "Error: the output is the same file as the input: " << output_filename << std::endl;
        return 1;
      }
    }
  }

  if (decode && parse_result.count("profile")) {
    std::cerr << "The option --profile is used only for compression" << std::endl;
    return 1;
  }
  if (decode && parse_result.count("no-refine")) {
    std::cerr << "The option --no-refine is used only for compression" << std::endl;
    return 1;
  }

  if (parse_result.count("lidar-model") && (decode || parse_result["encoding-version"].as<int>() < 6)) {
    std::cerr << "The option --lidar-model is used only for compression, with encoding version 6" << std::endl;
    return 1;
  }

  // if a file exists already, ask the user to confirm overwriting
  bool overwrite = false;
  for (const auto& [mcap_file, output_filename] : files) {
    if (std::filesystem::exists(output_filename)) {
      std::cout << "Output file already exists: " << output_filename.string() << std::endl;
      overwrite = true;
    }
  }
  if (write_metadata && std::filesystem::exists(output_metadata)) {
    std::cout << "Output file already exists: " << output_metadata.string() << std::endl;
    overwrite = true;
  }
  if (overwrite && !parse_result.count("yes")) {
    std::cout << "Do you want to overwrite it? (y/n): ";
    char response = 'n';
    std::cin >> response;
    if (response != 'y' && response != 'Y') {
      std::cout << "Operation cancelled." << std::endl;
      return 0;
    }
  }
  std::cout << "----------------------" << std::endl;
  for (const auto& [mcap_file, output_filename] : files) {
    std::cout << "Input file: " << mcap_file << std::endl;
  }

  // Parse the mcap writer compression method
  Cloudini::CompressionOption mcap_writer_compression;

  // clang-format off
  const auto compression_options_map = std::unordered_map<std::string, Cloudini::CompressionOption>{
      {"none", Cloudini::CompressionOption::NONE},
      {"zstd", Cloudini::CompressionOption::ZSTD}};
  // clang-format on

  std::string compression_method = parse_result["method"].as<std::string>();
  if (!compression_options_map.contains(compression_method)) {
    std::cerr << "Error: Invalid compression method: " << compression_method << std::endl;
    std::cerr << "The application only supports 'zstd' and 'none'" << std::endl;
    return 1;
  }
  mcap_writer_compression = compression_options_map.at(compression_method);
  std::cout << "Using compression method: " << compression_method << std::endl;

  int compressed_pointclouds_count = 0;
  int regular_pointclouds_count = 0;

  try {
    // A file of a split bag may not have all the topics
    McapConverter::TopicsMap topics;
    for (const auto& [mcap_file, output_filename] : files) {
      McapConverter converter;
      topics.merge(converter.open(mcap_file));
    }
    std::cout << "\nTopics containing Point Clouds found in the MCAP file:" << std::endl;
    for (const auto& [topic, schema] : topics) {
      std::cout << "Topic: " << topic << ", Schema: " << schema << std::endl;
      if (schema == "sensor_msgs/msg/PointCloud2") {
        regular_pointclouds_count++;
      } else if (schema == "point_cloud_interfaces/msg/CompressedPointCloud2") {
        compressed_pointclouds_count++;
      }
    }
    if (regular_pointclouds_count == 0 && compressed_pointclouds_count == 0) {
      std::cerr << "No PointCloud2 or CompressedPointCloud2 topics found in the MCAP file. Nothing to do" << std::endl;
      return 0;
    }

    if (regular_pointclouds_count == 0 && encode) {
      std::cerr << "No regular pointclouds to encode. Did you intend to use option \"-d\"?" << std::endl;
      return 1;
    }
    if (compressed_pointclouds_count == 0 && decode) {
      std::cerr << "No compressed pointclouds to encode. Did you intend to use option \"-c\"?" << std::endl;
      return 1;
    }

    std::set<std::string> other_format_topics;
    std::set<std::string> decoded_topics;
    for (const auto& [mcap_file, output_filename] : files) {
      McapConverter converter;
      converter.open(mcap_file);
      std::cout << "\n started processing MCAP file: " << mcap_file << std::endl;

      if (encode) {
        if (parse_result.count("profile")) {
          converter.addProfile(parse_result["profile"].as<std::string>());  // a string or a file
          auto profile_resolutions = converter.getProfile();
          std::cout << "\nApplied profile resolutions: \n";
          for (const auto& [field, resolution] : profile_resolutions) {
            std::cout << "  " << field << ": " << resolution << std::endl;
          }
        }
        if (viz_lossy) {
          std::cout << "\nViz-lossy preprocessing: drop NaN, voxel-dedupe at " << resolution
                    << " m, quantize FLOAT64 to 1us\n";
        }
        converter.setEncodingVersion(parse_result["encoding-version"].as<int>());
        converter.setRefineResolutions(parse_result.count("no-refine") == 0);
        converter.setLidarModel(parse_result.count("lidar-model") > 0);
      }

      // The options are valid: the output can change
      if (!output_parent.empty()) {
        std::filesystem::create_directories(output_parent);
      }
      if (write_metadata) {
        std::filesystem::remove(output_metadata);  // of an earlier run: written again when all the files are done
      }
      if (encode) {
        converter.encodePointClouds(output_filename, resolution, mcap_writer_compression, viz_lossy);
      }
      if (decode) {
        converter.decodePointClouds(output_filename, mcap_writer_compression);
        decoded_topics.insert(converter.decodedTopics().begin(), converter.decodedTopics().end());
        for (const auto& topic : converter.otherFormatTopics()) {
          other_format_topics.insert(topic);
          std::cout << "Topic " << topic << " is not compressed with Cloudini: copied without changes" << std::endl;
        }
      }
      std::cout << "\nFile saved as: " << output_filename.string() << std::endl;

      if (parse_result.count("stats")) {
        std::cout << "\n";
        converter.printStatistics();
      }
    }

    // Generate transformed metadata.yaml if input had one
    if (write_metadata) {
      for (const auto& topic : other_format_topics) {
        if (decoded_topics.contains(topic)) {  // metadata.yaml has one type for each topic
          throw std::runtime_error(
              "Topic " + topic + " is only partly compressed with Cloudini: metadata.yaml is not written");
        }
      }
      generateMetadataYaml(
          input_metadata, output_metadata, listed_name, files[0].second.filename().string(), encode,
          other_format_topics);
    }

  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << std::endl;
    return 1;
  }

  return 0;
}
