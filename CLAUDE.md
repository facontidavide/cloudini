# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Cloudini is a high-performance pointcloud compression library with bindings for ROS, PCL, and WebAssembly. It implements a two-stage compression approach: custom encoding for pointcloud fields followed by general-purpose compression (LZ4/ZSTD).

## Architecture

The project consists of these components:

- **cloudini_lib/**: Core compression library (C++20) with field encoders/decoders, the tools, and the WebAssembly bindings (`src/wasm_functions.cpp`)
- **cloudini_ros/**: ROS2 integration with point_cloud_transport plugins and conversion utilities
- **cloudini_foxglove/**: Foxglove extension (`.foxe`) that decodes CompressedPointCloud2 through the WASM module; published in the Foxglove extension registry
- **cloudini_py/**: Python decoder and encoder that load the WASM module through wasmtime
- **cloudini_web/**: browser demo, unmaintained since 2025-07 and no longer hosted; not mentioned in the README

### Core Library (cloudini_lib)

Key components:
- **PointcloudEncoder**: Multi-threaded encoder with double-buffering pattern for LZ4/ZSTD compression
- **PointcloudDecoder**: Decoder supporting chunked decompression
- **Field Encoders/Decoders**: Type-specific encoders for efficient field compression
  - `FieldEncoderFloatN_Lossy`: SIMD-optimized encoder for 3-4 consecutive FLOAT32 fields (typically XYZ/XYZRGB)
  - `FieldEncoderInt`: Delta + varint encoding for integer types
  - `FieldEncoderFloat_XOR`: XOR-based lossless float compression
  - `FieldEncoderCopy`: Pass-through for unsupported types

**Threading Model**:
- Encoder uses a worker thread (`compressionWorker()`) for LZ4/ZSTD compression
- Double-buffering pattern: main thread encodes fields while worker compresses previous chunk
- Condition variables `cv_ready_to_compress_` and `cv_done_compressing_` coordinate work
- **CRITICAL**: All shared state modifications (`compression_done_`, `compressed_size_`) MUST be protected by `mutex_`

### ROS2 Integration (cloudini_ros)

**Key Classes**:

1. **CloudiniSubscriberPCL** (`cloudini_ros/include/cloudini_ros/cloudini_subscriber_pcl.hpp`)
   - High-performance subscriber that converts CompressedPointCloud2 directly to `pcl::PCLPointCloud2`
   - Uses `rclcpp::GenericSubscription` for zero-copy raw DDS message access
   - Implements object pool pattern (max 4 objects) to avoid repeated allocations
   - Thread-safe with mutex-protected pool
   - Bypasses intermediate `sensor_msgs::PointCloud2` conversion

2. **Topic Converter Node** (`cloudini_ros/src/topic_converter.cpp`)
   - Converts between `sensor_msgs/PointCloud2` and `point_cloud_interfaces/CompressedPointCloud2`
   - Supports both compression and decompression modes
   - Optimizations:
     - Skips processing when `get_subscription_count() == 0`
     - Auto-detects publisher QoS settings via `adapt_request_to_offers()`
     - Zero-copy via raw DDS message manipulation

3. **Point Cloud Transport Plugin** (`cloudini_ros/src/cloudini_publisher_plugin.cpp`)
   - Integrates with ROS2 `point_cloud_transport` framework (similar to `image_transport`)
   - Automatically creates compressed topic variants (e.g., `/points/cloudini`)
   - Configurable via transport hints: `TransportHints("cloudini")`

**Message Parsing Utilities** (`cloudini_lib/include/cloudini_lib/ros_msg_utils.hpp`):
- `getDeserializedPointCloudMessage()`: Parse raw DDS messages without full deserialization
- `convertPointCloud2ToCompressedCloud()`: Convert + compress in single pass
- `convertCompressedCloudToPointCloud2()`: Decompress + convert
- `toEncodingInfo()`: Extract encoding metadata from point cloud

**PCL Integration** (`cloudini_lib/include/cloudini_lib/pcl_conversion.hpp`, header-only, so
`cloudini_lib` does not depend on PCL; code including it must find and link PCL `common` and `io`):
- `PCLPointCloudEncode()`: Encode `pcl::PCLPointCloud2` to Cloudini format
- `PCLPointCloudDecode()`: Decode Cloudini format to `pcl::PCLPointCloud2`
- Direct conversion without intermediate ROS message types

## Build Commands

### Core Library (Standalone)
```bash
cmake -B build_release -S cloudini_lib -DCMAKE_BUILD_TYPE=Release
cmake --build build_release --parallel
```

### Debug Build with Sanitizers
```bash
cmake -B build_debug -S cloudini_lib -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS='-fsanitize=address,undefined'
cmake --build build_debug --parallel
```

### ROS Build
```bash
colcon build --packages-select cloudini_lib cloudini_ros
```

### WebAssembly Build
```bash
# Requires Emscripten
cmake -B build_wasm -S cloudini_lib -DCMAKE_TOOLCHAIN_FILE=$EMSDK/upstream/emscripten/cmake/Modules/Platform/Emscripten.cmake
cmake --build build_wasm
```
The WASM build uses WASM SIMD (`-msimd128 -msse4.1` on every target, `CLOUDINI_WASM_SIMD=ON`): Emscripten translates
the SSE4.1 block codecs, about 2.2x faster decode without stage 2 and 1.9x with ZSTD (Node 22, 13 datasets).
Engines without WASM SIMD (Safari before 16.4) cannot load that module; build with `-DCLOUDINI_WASM_SIMD=OFF` for them.


## Testing

### Core Library Tests
```bash
# Core library tests
cd build_debug && ctest

# Run specific benchmark
./build_release/benchmarks/pcd_benchmark
```

### ROS2 Test Nodes

**Test Publisher** (`cloudini_ros/test/test_plugin_publisher.cpp`):
```bash
ros2 run cloudini_ros test_plugin_publisher --ros-args -p input_topic:=/points -p output_topic:=/points_pct
```
- Subscribes to standard PointCloud2 topic
- Publishes via `point_cloud_transport`, automatically creating compressed variants
- Creates topics: `/points_pct` (raw) and `/points_pct/cloudini` (compressed)

**Test Subscriber** (`cloudini_ros/test/test_plugin_subscriber.cpp`):
```bash
ros2 run cloudini_ros test_plugin_subscriber --ros-args -p topic:=/points_pct
```
- Uses `point_cloud_transport` to subscribe with transport hint "cloudini"
- Manually converts to PCL format in callback

**Direct PCL Subscriber** (`cloudini_ros/test/test_cloudini_subscriber.cpp`):
```bash
ros2 run cloudini_ros test_cloudini_subscriber --ros-args -p topic:=/points/cloudini
```
- Uses `CloudiniSubscriberPCL` for most efficient direct PCL conversion
- Bypasses `point_cloud_transport` framework for minimal overhead

**Topic Converter**:
```bash
# Compress: sensor_msgs/PointCloud2 -> CompressedPointCloud2
ros2 run cloudini_ros cloudini_topic_converter --ros-args \
  -p compressing:=true \
  -p topic_input:=/points \
  -p topic_output:=/points/compressed \
  -p resolution:=0.001

# Writes V6 by default; add -p encoding_version:=5 for readers on 1.3.1 or earlier

# Decompress: CompressedPointCloud2 -> sensor_msgs/PointCloud2
ros2 run cloudini_ros cloudini_topic_converter --ros-args \
  -p compressing:=false \
  -p topic_input:=/points/compressed \
  -p topic_output:=/points/decompressed
```

**Direct Compression Publisher** (`cloudini_ros/test/test_direct_publisher.cpp`):
```bash
ros2 run cloudini_ros test_direct_publisher --ros-args \
  -p input_topic:=/points \
  -p output_topic:=/points/compressed \
  -p resolution:=0.001
```
- Compresses PointCloud2 directly using `SerializeCompressedPointCloud2`
- Publishes as serialized `CompressedPointCloud2` via generic publisher
- No topic_converter node needed

### Benchmarking

**MCAP Rosbag Conversion**:
```bash
# Convert a ROS2 bag directory (creates <bag_dir>_encoded/ with .mcap + metadata.yaml).
# A split bag: all the files listed in metadata.yaml, with the same names; -o is then a directory
./build_release/tools/cloudini_rosbag_converter -c -y -f DATA/my_bag/

# Convert a bare .mcap file (if sibling metadata.yaml exists, it is also transformed, unless it lists other files)
./build_release/tools/cloudini_rosbag_converter -c -y -f DATA/my_bag/my_bag_0.mcap

# Convert with --viz: visualization-oriented lossy preprocessing
# (drop NaN points and voxel-dedupe at xyz resolution, when that makes the output smaller;
# quantize FLOAT64 to 1us).
./build_release/tools/cloudini_rosbag_converter -c -y --viz -f DATA/my_bag/

# Default: V6, resolutions refined to the data of each cloud (integer-valued
# floats such as intensity at resolution 1). For readers on 1.3.1 or earlier:
./build_release/tools/cloudini_rosbag_converter -c -y --encoding-version 5 -f DATA/my_bag/

# Lidar model for spinning lidars: smaller, wire version 7 (readers newer than 1.5.1)
./build_release/tools/cloudini_rosbag_converter -c -y --lidar-model -f DATA/my_bag/

# Keep the given resolutions (no refinement)
./build_release/tools/cloudini_rosbag_converter -c -y --no-refine -f DATA/my_bag/

# Per-field resolutions: a string or a file that contains it
./build_release/tools/cloudini_rosbag_converter -c -y --profile "xyz:0.001; intensity:0.1; ring:remove" -f DATA/my_bag/

# Decode back to PointCloud2
./build_release/tools/cloudini_rosbag_converter -d -y -f DATA/my_bag_encoded/
```

**Visualization workflow (`--viz`)**:

The `--viz` flag bundles three lossy preprocessing operations applied per
message before encoding:
1. Drop points whose geometry triple (xyz) contains NaN/inf.
2. Voxel-dedupe at the xyz resolution (default 1mm). Hash-based,
   order-preserving — first occurrence of each voxel wins.
3. Quantize FLOAT64 fields without an explicit resolution to 1µs (typically
   per-point timestamps stored as seconds-since-epoch).

1 and 2 are applied together, and only when they make the output smaller: removing points from a complete grid
(rows of an organized cloud, firings of a fixed number of lasers) breaks the period that V6 predicts from, which
can cost more than the points (nuScenes: +27%). The decision encodes a sample of the cloud with and without the
points; the tools take it every 16 clouds per topic (`VizPreprocessingState`). Otherwise the cloud keeps all its
points (NaN and duplicates included), its width and its height.

The wire format is the selected version (V6 by default), so any Cloudini decoder
of that version reads it without changes. The flag is for compression workflows where the
original NaN/duplicate/sub-µs-precision data isn't needed by downstream
visualizers. Empirical results on real LIDAR bags (measured with V4): ratio drops from ~30-40%
(V4 lossless) to ~13-30% codec-only, ~15-17% after stage-2 ZSTD.

Implementation: `cloudini_ros::applyVizLossyPreprocessing` in
`cloudini_lib/src/ros_msg_utils.cpp`. Public API in `ros_msg_utils.hpp`.

**Codec benchmark**:
```bash
# Per-topic ratio + encode/decode speed for V4/V5/V6 and their viz variants
./build_release/tools/mcap_codec_benchmark DATA/my_bag.mcap --max-messages 100

# Add --zstd for after-ZSTD-3 sizes (production-equivalent)
./build_release/tools/mcap_codec_benchmark DATA/my_bag.mcap --max-messages 100 --zstd

# --explain prints field schema + viz-preprocessing effect for the first
# message of each topic (NaN count, dedup count, FLOAT64 fields quantized)
./build_release/tools/mcap_codec_benchmark DATA/my_bag.mcap --explain

# One variant only: --mode V4 | V5 | V6 | V4-viz | V5-viz | V6-viz | V6-lm (lidar model)
./build_release/tools/mcap_codec_benchmark DATA/my_bag.mcap --mode V6 --zstd

# Same per-field profile syntax as the converter (string or file)
./build_release/tools/mcap_codec_benchmark DATA/my_bag.mcap --profile "xyz:0.001; intensity:1"
```
V4, V5 and their viz variants run as in 1.2.1, without the optimizations added
since: a new encoder per message and the given resolutions. The V6 variants use
them: one encoder per topic across messages (`PointcloudEncoderCache`), and
resolutions refined to each message's data first (`RefineResolutionsToData`:
integer-valued floats such as intensity at resolution 1), counted in the encode
time; `--no-refine` turns the refinement off.

**Comparing released versions on an MCAP** (e.g. "benchmark 1.2.1, 1.3.1 and
V6"): every version since 1.2.1 ships `mcap_codec_benchmark` with the same
options, so measure each version with its own tool, built from a worktree of
the tag. Don't write a separate harness.
```bash
git worktree add --detach .worktrees/tag-1.3.1 1.3.1
cmake -B .worktrees/tag-1.3.1/build_release -S .worktrees/tag-1.3.1/cloudini_lib -DCMAKE_BUILD_TYPE=Release
cmake --build .worktrees/tag-1.3.1/build_release --target mcap_codec_benchmark
.worktrees/tag-1.3.1/build_release/tools/mcap_codec_benchmark my.mcap --mode V5 --zstd
./build_release/tools/mcap_codec_benchmark my.mcap --mode V6 --zstd
```
- 1.2.1 and 1.3.1 know only the V4/V5 modes; V5 is their default and already
  the adaptive-integer V5 of today (not the archived bit-packed "V5", see the
  naming note below). The current branch writes the same V5 format, with
  encoder choices tuned for stage 2 and a faster decoder.
- The tags neither refine nor reuse encoders (a new encoder per message), like
  the V4/V5 modes of the current tool. For a like-for-like comparison of the
  codecs, also run V6 with `--no-refine`.
- Pin timing runs to fixed cores (`taskset -c ...`) and check the machine is
  idle: other jobs make the numbers vary by 10-30%.

**V5 naming note**: A previous research branch
(`feat/lossy-v2-bitpacked-default`, git tag `v5-reference-2026-05`) used "V5"
for a GPU-decodable bit-packed format. That format is archived and should not
be confused with the current V5 wire version on this branch. Current V5 keeps
the V4 float paths and adds adaptive integer sections per chunk: integer fields
can choose V4 delta-varint, palette indexes, raw-value RLE, or Delta-RLE
for repeated increments. Use
`mcap_codec_benchmark` to compare V4/V5 and V4-viz/V5-viz.

**V6 (the default)**: encoders write V6 (`kEncodingVersion = 6`); decoders
from 1.3.1 and earlier cannot read it, so select version 5 to write for them.
Every encode path that derives the resolutions from the cloud (the ROS
conversion helpers, the rosbag and topic converters, the point_cloud_transport
plugin, the PCL conversion and the WebAssembly bindings) also refines them to
the data first (`RefineResolutionsToData`); the rosbag converter's
`--no-refine` turns it off. V6 keeps the V5 integer
sections and codes x, y, z per chunk as three residual streams against a
predictor chosen per chunk (previous point, point K back, LOCO-I median of
the two, or second order; K = row width for organized clouds, detected
otherwise), with an optional validity mask for NaN or all-zero points. Other
FLOAT32 fields with a resolution get their own residual stream. The layout
is used only when x, y, z are the first three FLOAT32 fields with a
resolution in (0, 1e18); other version-6 clouds use the V5 layout. The
encoder caches lag, predictor and mask kind per cloud size, and the coding modes
of the integer fields (re-probed every 16 clouds, also across clouds of different
size) and quantizes and codes with SSE4.1, 4 values per step; the first encode
probes a prefix of each chunk, then codes it the same way. With SSE4.1 the decoder works in blocks too
(`cloudini_lib/src/varint_block.hpp`): it unpacks up to 4 varints per byte shuffle (3 streams or 4 chains of
one stream in the same loop), predicts x, y, z as the lanes of one register and stores the floats in the same
pass, 64 points at a time; float columns and 16/32-bit delta-varint integer sections likewise. Chunks it does
not take (NaN markers, varints over 4 bytes, values of 2^29 steps or more) go to the per-point decoder, with
the same output. Keep one encoder per stream to benefit: `Cloudini::PointcloudEncoderCache`
(used by the rosbag converter, `mcap_codec_benchmark`, the topic converter and
the point_cloud_transport plugin). Selecting V5 instead: `--encoding-version 5`
(rosbag converter), `encoding_version:=5` (topic converter),
`cloudini_encoding_version: 5` (plugin), or the `encoding_version` argument of
`SerializeCompressedPointCloud2`. Code: `cloudini_lib/src/v6_codec.cpp` (uses the
V5 integer sections through `AdaptiveIntSectionsEncoder` in `v5_codec.hpp`);
tests in `cloudini_lib/test/test_v6.cpp` (including a mutation test of corrupted
V4/V5/V6 payloads; set `CLOUDINI_FUZZ_ITERATIONS` for longer runs under
ASan/UBSan). Format reference with measurements: `docs/v6_format.html`.

**Lidar model (wire version 7, opt-in)**: for spinning lidars, organized or with a field `ring`. The encoder fits
a model of the sensor to the clouds of a stream (a line per row or ring, an azimuth per column, optionally a frame
other than the sensor's and a motion during the sweep), stores its parameters in the first chunk of every message
that uses it, and codes one distance per point plus a correction byte per point (escapes as varints) where V6 codes
x, y, z. Level 2 also takes the distances from an integer field `range`, which then has no section of its own.
Chunks where the standard V6 predictors are smaller (compared after stage 2) keep them, so a version-7 message can
hold no model at all. Other fields can be stored as column sections, optionally as byte planes
(`byte_planes.hpp`). Clouds with rings keep their point order: the column of each point follows from the order of
the rings. The decoded cloud equals the V6 one. Decoders up to 1.5.1 reject version 7, so it is never the default:
`PointcloudEncoder::setLidarModel(level)`, `PointcloudEncoderCache::get(info, level)`, `--lidar-model` (rosbag
converter, level 2), `--mode V6-lm` (`mcap_codec_benchmark`), `cldn_SetLidarModel` (WASM, one setting per module
instance), `encode(..., lidar_model=...)` (Python). The WASM and Python calls build a new encoder each time, so
there the model is fitted for every cloud (7 to 45 ms natively on the tested sensors): for offline conversion.
The point_cloud_transport plugin has the parameter `cloudini_lidar_model` (0, 1, 2 per topic; ignored with
`cloudini_encoding_version` 5). The topic converter, the PCL conversion and `SerializeCompressedPointCloud2`
have no switch for it yet. When the caller compresses the output itself (`compression_opt == NONE`, e.g. MCAP
chunks), set `EncodingInfo::later_compression` so that the model
compares sizes after that compression; the rosbag converter does. With `--viz`, the decision to drop points is taken
with the model on the whole cloud (`VizPreprocessingState::lidar_model`), and the converter starts a new encoder
for a topic when that decision changes. Inside the code the model is called "spin model". Code:
`cloudini_lib/src/v6_spin_model.cpp/.hpp` (fit, fixed-point prediction, limits), the spin sections in
`v6_codec.cpp` (format comment at the top of that file), `byte_planes.cpp`. Tests: `test_v6.cpp`, with 11 frozen
messages in `cloudini_lib/test/data/v7_*.bin` that pin the format (never regenerate them: a change that breaks one
needs a new wire version). The encoder gives the same bytes on x86, ARM and WASM: the library is built with
`-ffp-contract=off`.

### Debugging with ROS2 CLI

```bash
# List available topics
ros2 topic list

# Check topic type
ros2 topic info /points/cloudini

# Monitor message rate
ros2 topic hz /points/cloudini

# Echo messages (won't work for compressed - binary data)
ros2 topic echo /points
```

## Key Dependencies

- **Required**: CMake 3.16+, C++20 compiler
- **Auto-downloaded via CPM**: LZ4, ZSTD, cxxopts, benchmark, googletest
- **Optional**: PCL (for pointcloud utilities), ROS 2 (for integration)
- **Web**: Node.js 18+, Vite
- **ROS2 Packages**:
  - `rclcpp` - Core ROS2 C++ API
  - `sensor_msgs` - Standard PointCloud2 messages
  - `point_cloud_interfaces` - CompressedPointCloud2 message definition
  - `point_cloud_transport` - Transport framework for point cloud plugins
  - `pcl_conversions` - PCL/ROS message conversion utilities (apt: `ros-${ROS_DISTRO}-pcl-conversions`)
  - `pluginlib` - Plugin loading framework

## API Usage Patterns

### Using CloudiniSubscriberPCL (Most Efficient)

```cpp
#include <cloudini_ros/cloudini_subscriber_pcl.hpp>

auto node = std::make_shared<rclcpp::Node>("my_node");

// Create subscriber with callback
auto subscriber = std::make_shared<cloudini_ros::CloudiniSubscriberPCL>(
    node,  // Can also use node->shared_from_this() if inside node class
    "/points/cloudini",  // Topic name
    [](const pcl::PCLPointCloud2::Ptr& cloud) {
        // Process PCL cloud - object is from pool, will be returned when lambda exits
        std::cout << "Received cloud with " << cloud->width * cloud->height << " points\n";
    },
    rclcpp::QoS(10)  // Optional QoS settings
);

rclcpp::spin(node);
```

**IMPORTANT**: Do NOT call `shared_from_this()` in node constructors - use raw `this` pointer instead, or call from `init()` method after node construction.

### Using Point Cloud Transport

```cpp
#include <point_cloud_transport/point_cloud_transport.hpp>

// Publisher side
auto pct = std::make_shared<point_cloud_transport::PointCloudTransport>(node);
auto pub = pct->advertise("/points", 10);
// Automatically creates /points/cloudini compressed topic

pub.publish(cloud_msg);

// Subscriber side with transport hint
auto transport_hint = std::make_shared<point_cloud_transport::TransportHints>("cloudini");
auto sub = pct->subscribe("/points", 10, callback, {}, transport_hint.get());
```

### Raw DDS Message Access Pattern

```cpp
#include <rclcpp/generic_subscription.hpp>
#include <cloudini_lib/ros_msg_utils.hpp>

// Generic subscription for zero-copy access
auto callback = [](std::shared_ptr<rclcpp::SerializedMessage> msg) {
    const auto& input_msg = msg->get_rcl_serialized_message();
    const Cloudini::ConstBufferView raw_dds_msg(input_msg.buffer, input_msg.buffer_length);

    // Parse without full deserialization
    auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(raw_dds_msg);

    // Process compressed data directly
    // pc_info.data contains the cloudini-compressed payload
};

auto subscription = node->create_generic_subscription(
    topic, "point_cloud_interfaces/msg/CompressedPointCloud2",
    rclcpp::QoS(10), callback
);
```

### Resolution Configuration

```cpp
#include <cloudini_lib/ros_msg_utils.hpp>

// Create encoding info from PointCloud2
auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(raw_msg);
auto encoding_info = cloudini_ros::toEncodingInfo(pc_info);

// Apply resolution profile (quantization for lossy compression)
cloudini_ros::applyResolutionProfile(
    cloudini_ros::ResolutionProfile{},  // Default profile
    encoding_info.fields,
    0.001  // 1mm resolution
);

// Convert with custom encoding
std::vector<uint8_t> output;
cloudini_ros::convertPointCloud2ToCompressedCloud(pc_info, encoding_info, output);
```

### Direct Compression (Without Topic Converter)

```cpp
#include <cloudini_ros/conversion_utils.hpp>
#include <rclcpp/rclcpp.hpp>

// Setup: create a generic publisher for CompressedPointCloud2
auto publisher = node->create_generic_publisher(
    "/points/compressed",
    "point_cloud_interfaces/msg/CompressedPointCloud2",
    rclcpp::QoS(10));

// Compress a PointCloud2 message
std::vector<uint8_t> buffer;
Cloudini::SerializeCompressedPointCloud2(pcd_msg, 0.001, buffer);

// Publish using zero-copy pointer swap
rclcpp::SerializedMessage ser_msg;
ser_msg.get_rcl_serialized_message().buffer = buffer.data();
ser_msg.get_rcl_serialized_message().buffer_length = buffer.size();
publisher->publish(ser_msg);
// NOTE: null out ser_msg buffer before destruction to prevent double-free
ser_msg.get_rcl_serialized_message().buffer = nullptr;
ser_msg.get_rcl_serialized_message().buffer_length = 0;
```

## Performance Optimization Patterns

### Object Pool Pattern (CloudiniSubscriberPCL)

CloudiniSubscriberPCL implements an object pool to avoid repeated PCL cloud allocations:

```cpp
pcl::PCLPointCloud2::Ptr CloudiniSubscriberPCL::acquireCloudFromPool() {
    std::unique_ptr<pcl::PCLPointCloud2> cloud;
    {
        std::lock_guard<std::mutex> lock(cloud_pool_->mutex);
        if (!cloud_pool_->clouds.empty()) {
            cloud = std::move(cloud_pool_->clouds.back());
            cloud_pool_->clouds.pop_back();
        }
    }
    if (!cloud) {
        cloud = std::make_unique<pcl::PCLPointCloud2>();
    }

    // Custom deleter returns to pool. It shares the ownership of the pool (not `this`): the user can keep
    // a cloud longer than the subscriber.
    return pcl::PCLPointCloud2::Ptr(cloud.release(), [pool = cloud_pool_](pcl::PCLPointCloud2* ptr) {
        std::unique_ptr<pcl::PCLPointCloud2> returned(ptr);
        std::lock_guard<std::mutex> lock(pool->mutex);
        if (pool->clouds.size() < MAX_POOL_SIZE) {
            returned->data.clear();  // Clear but keep capacity
            returned->fields.clear();
            pool->clouds.push_back(std::move(returned));
        }
    });
}
```

**Benefits**: ~75% reduction in allocations during steady-state operation.

### Skip Processing When No Subscribers

```cpp
void callback(std::shared_ptr<rclcpp::SerializedMessage> msg) {
    // Skip expensive processing if no one is listening
    if (publisher_->get_subscription_count() == 0) {
        return;
    }

    // Proceed with compression/decompression
    // ...
}
```

### Zero-Copy via Raw DDS Access

Instead of deserializing to `sensor_msgs::PointCloud2`, parse the raw DDS buffer:

```cpp
// AVOID THIS (requires full deserialization + copy):
void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    auto pcl_cloud = std::make_shared<pcl::PCLPointCloud2>();
    pcl_conversions::toPCL(*msg, *pcl_cloud);
    // ...
}

// PREFER THIS (zero-copy):
void callback(std::shared_ptr<rclcpp::SerializedMessage> msg) {
    const auto& raw = msg->get_rcl_serialized_message();
    const Cloudini::ConstBufferView view(raw.buffer, raw.buffer_length);
    auto pc_info = cloudini_ros::getDeserializedPointCloudMessage(view);
    // Access fields directly from buffer without intermediate copies
}
```

## Development Notes

- Uses CPM for dependency management - set `CPM_SOURCE_CACHE` environment variable to avoid re-downloading
- Supports SSE4.1 optimizations on x86_64; 64-bit ARM runs the code under `CLOUDINI_SSE41` (the V6 codec, the
  integer sections, the resolution refinement) through the sse2neon translation header
  (`CLOUDINI_ARM_SIMD=ON`, downloaded at configure time; without network pass `-DSSE2NEON_INCLUDE_DIR=<folder>`).
  The V4/V5 xyz encoder (`FieldEncoderFloatN_Lossy`) is still scalar there.
  Write SIMD code under `CLOUDINI_SSE41` from the internal `src/simd.hpp`; the encoded bytes must stay the same on
  both (`scripts/bench_arm.sh` prints speed and hashes)
- No build type enables the sanitizers (the block in `cloudini_lib/CMakeLists.txt` is commented out): pass
  `-DCMAKE_CXX_FLAGS='-fsanitize=address,undefined'`
- Custom intrinsics for SIMD operations in `include/cloudini_lib/intrinsics.hpp`
- Field encoders support both lossy (quantized floats) and lossless compression modes

### Threading Safety Guidelines

**CRITICAL**: When modifying shared state accessed by multiple threads:
1. Always acquire mutex before modifying condition variable predicates
2. Release mutex before calling `notify_one()` or `notify_all()`
3. Use `std::lock_guard` for automatic RAII-style locking

Example from `PointcloudEncoder::compressionWorker()`:
```cpp
// CORRECT:
{
    std::lock_guard<std::mutex> lock(mutex_);
    compressed_size_ += chunk_size + sizeof(uint32_t);
    compression_done_ = true;
}
cv_done_compressing_.notify_one();  // Notify after releasing lock

// WRONG - DATA RACE:
compressed_size_ += chunk_size;  // No mutex!
compression_done_ = true;         // Race condition!
cv_done_compressing_.notify_one();
```

### ROS2 Node Lifecycle Safety

**IMPORTANT**: Do NOT call `shared_from_this()` in constructors:

```cpp
// WRONG - crashes with bad_weak_ptr:
MyNode::MyNode() : Node("my_node") {
    subscriber_ = std::make_shared<CloudiniSubscriberPCL>(
        this->shared_from_this(),  // BAD - shared_ptr not yet constructed
        "/topic", callback
    );
}

// CORRECT Option 1 - Use raw pointer:
MyNode::MyNode() : Node("my_node") {
    subscriber_ = std::make_shared<CloudiniSubscriberPCL>(
        this,  // GOOD - raw pointer
        "/topic", callback
    );
}

// CORRECT Option 2 - Separate init():
MyNode::MyNode() : Node("my_node") {}

void MyNode::init() {
    subscriber_ = std::make_shared<CloudiniSubscriberPCL>(
        this->shared_from_this(),  // GOOD - called after construction
        "/topic", callback
    );
}
```

## Common Issues and Fixes

### Issue: Timeout waiting for compression to complete

**Symptom**: Exception "Timeout waiting for compression to complete" during encoding.

**Cause**: Data race or lost notification in multi-threaded compression worker.

**Fix**: Ensure all modifications to `compression_done_` and `compressed_size_` are protected by mutex (see Threading Safety Guidelines).

### Issue: Point cloud transport subscriber not receiving messages

**Symptom**: Subscriber callback never fires despite topic being published.

**Cause**: Topic naming mismatch. Point cloud transport expects base topic name (e.g., `/points`), not the compressed variant (e.g., `/points/cloudini`).

**Solution**:
- Publisher: Use base topic name with `advertise("/points", 10)`
- Subscriber: Use base topic + transport hint `subscribe("/points", 10, callback, {}, TransportHints("cloudini"))`

### Issue: PCL conversions header not found

**Symptom**: Compilation error `pcl_conversions/pcl_conversions.h: No such file or directory`

**Solution**:
1. Install package: `sudo apt install ros-${ROS_DISTRO}-pcl-conversions`
2. Add to CMakeLists.txt:
   ```cmake
   find_package(pcl_conversions REQUIRED)
   target_link_libraries(target ${pcl_conversions_TARGETS})
   ```
3. Export in package.xml: `<depend>pcl_conversions</depend>`

### Issue: Generic subscription crashes with deserialization error

**Symptom**: Runtime crash when accessing serialized message buffer.

**Cause**: Incorrect topic type string or attempting to deserialize incompatible message.

**Solution**: Verify topic type matches exactly:
```bash
ros2 topic info /topic_name  # Check actual type
```

Use correct type string:
- `"sensor_msgs/msg/PointCloud2"` (not `sensor_msgs::msg::PointCloud2`)
- `"point_cloud_interfaces/msg/CompressedPointCloud2"`

## Tools

- **cloudini_rosbag_converter**: Convert MCAP rosbags between compressed/uncompressed pointclouds. Accepts bag directories or bare `.mcap` files; generates a transformed `metadata.yaml` when one is present. Released as a Linux AppImage
- **mcap_codec_benchmark**: Per-topic ratio and speed of V4/V5/V6 on an MCAP (see Benchmarking)
- **mcap_cutter**: Extract portions of MCAP files
- **mcap_header_inspector**: Print the Cloudini headers of the clouds in an MCAP
- **pcd_to_cloudini_converter**: Encode a PCD file
- **pcd_benchmark** (`cloudini_lib/benchmarks`): Benchmark compression on PCD files
- **scripts/regenerate_readme_plots.py**: Regenerate the README charts (see below)

### README charts

`compression_ratio.svg` and `compression_speed.svg` compare Cloudini with the defaults (V6, 1 mm,
refined, ZSTD) against ZSTD level 1 on the raw cloud, per sensor. Regenerate them with
`python3 scripts/regenerate_readme_plots.py --cpu 8` after building `build_release`: it builds
`scripts/readme_bench.cpp`, runs it twice pinned to one core, and writes both SVGs (light/dark via
`prefers-color-scheme`). The clouds are raw frames in `DATA/v6_bench/<id>/` (`frame_*.bin` + `meta.json`;
local only, not in git) plus the Hesai sample in `cloudini_lib/samples`. Sensor labels are in the
script's `ROWS`. If the numbers change, update the ranges quoted in the README text as well.

## File Structure Reference

### cloudini_lib/
```
include/cloudini_lib/
├── cloudini.hpp              # Core encoder/decoder classes
├── encoding_utils.hpp        # Buffer views, encode/decode helpers
├── field_encoder.hpp         # Field-specific encoder implementations
├── field_decoder.hpp         # Field-specific decoder implementations
├── intrinsics.hpp            # SIMD intrinsics wrappers (Vector4f, Vector4i)
├── pcl_conversion.hpp        # PCL ↔ Cloudini conversion (header-only)
├── pcl_conversion_impl.hpp   # Its implementation
└── ros_msg_utils.hpp         # ROS2 message parsing/conversion utilities

src/
├── cloudini.cpp              # PointcloudEncoder/Decoder implementation, header
├── codec_common.cpp          # LZ4/ZSTD stage, shared helpers
├── chunk_writer.cpp          # Chunked output
├── v4_codec.cpp              # V4 point-by-point codec
├── v5_codec.cpp              # V5 adaptive integer sections
├── v6_codec.cpp              # V6 residual streams, and the version-7 sections (see docs/v6_format.html)
├── v6_spin_model.cpp/.hpp    # Lidar model of version 7: fit and fixed-point prediction
├── byte_planes.cpp/.hpp      # Varint streams stored as byte planes (version 7)
├── varint_block.hpp          # SSE4.1 kernels: 4 varints per step, packed (V5/V6 encoders) and unpacked (decoders)
├── varint_block.cpp          # Reader of a whole varint stream, built on them
├── simd.hpp                  # CLOUDINI_SSE41 and the intrinsics: SSE4.1, or sse2neon on 64-bit ARM
├── field_encoder.cpp         # Encoder implementations (FloatN, Int, XOR)
├── field_decoder.cpp         # Decoder implementations
├── ros_msg_utils.cpp         # ROS message utilities
└── wasm_functions.cpp        # WebAssembly exports (cldn_*)

tools/src/
├── cloudini_rosbag_converter.cpp  # MCAP conversion tool (AppImage)
├── mcap_codec_benchmark.cpp       # V4/V5/V6 benchmark on MCAP
├── mcap_cutter.cpp                # MCAP slicing utility
├── mcap_header_inspector.cpp      # Cloudini headers in an MCAP
└── pcd_to_cloudini_converter.cpp  # PCD encoder
```

### cloudini_ros/
```
include/cloudini_ros/
└── cloudini_subscriber_pcl.hpp  # High-performance PCL subscriber with object pool

src/
├── topic_converter.cpp          # Standalone compression/decompression node
├── cloudini_subscriber_pcl.cpp  # PCL subscriber implementation
├── cloudini_publisher_plugin.cpp # point_cloud_transport publisher plugin
└── cloudini_subscriber_plugin.cpp # point_cloud_transport subscriber plugin

test/
├── test_cloudini_subscriber.cpp # Direct CloudiniSubscriberPCL usage example
├── test_direct_publisher.cpp    # Direct compression publisher example
├── test_plugin_publisher.cpp    # point_cloud_transport publisher example
└── test_plugin_subscriber.cpp   # point_cloud_transport subscriber example
```

## Quick Reference

### Compression Modes

1. **None** (`EncodingOptions::NONE` + `CompressionOption::NONE`)
   - No encoding, no compression (for debugging)

2. **Lossless** (`EncodingOptions::LOSSLESS` + `CompressionOption::LZ4/ZSTD`)
   - Delta encoding for integers
   - XOR encoding for floats
   - LZ4 or ZSTD compression

3. **Lossy** (`EncodingOptions::LOSSY` + `CompressionOption::LZ4/ZSTD`)
   - Quantized floats based on resolution parameter
   - SIMD-optimized for XYZ/XYZRGB fields
   - Highest compression ratio
   - Typical resolution: 0.001 (1mm) for geometry

### QoS Profile Auto-Detection

`topic_converter.cpp` uses `adapt_request_to_offers()` to auto-detect publisher QoS. It subscribes only once
the input topic has a publisher, checks the publishers every 0.5 s and subscribes again when the QoS they offer
changes (#158); the output publisher keeps the QoS of the first subscription:
- **Reliability**: Uses RELIABLE if all publishers are RELIABLE, else BEST_EFFORT
- **Durability**: Uses TRANSIENT_LOCAL if all publishers are TRANSIENT_LOCAL (for latched topics), else VOLATILE

### Typical Compression Ratios

With the defaults (V6, 1 mm, refined, ZSTD) on 13 sensors, the output is 2.8-34% of the raw cloud
(Ouster 5-15%, Velodyne HDL 19%), 1.7-5.2x smaller than ZSTD alone. Numbers per sensor: the README charts.
Depends on point cloud structure, field types and data entropy.

### Message Flow Diagram

```
Standard ROS2 Workflow:
┌─────────────────┐
│ Sensor/Driver   │
│ PointCloud2     │
└────────┬────────┘
         │
         ▼
┌─────────────────┐      ┌──────────────────┐
│ point_cloud_    │─────▶│ cloudini plugin  │
│ transport       │      │ (compress)       │
└─────────────────┘      └────────┬─────────┘
                                  │
                                  ▼
                         ┌─────────────────┐
                         │ Compressed      │
                         │ PointCloud2     │
                         └────────┬────────┘
                                  │
                                  ▼
┌─────────────────┐      ┌──────────────────┐
│ CloudiniSub     │◀─────│ Generic Sub      │
│ PCL (fastest)   │      │ (zero-copy DDS)  │
└─────────────────┘      └──────────────────┘

Alternative (Manual Conversion):
┌─────────────────┐
│ Sensor          │
│ PointCloud2     │
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│ topic_converter │ (standalone node)
│ compressing=true│
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│ Compressed      │
│ PointCloud2     │
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│ CloudiniSub     │
│ PCL             │
└─────────────────┘
```

## Performance Tips

1. **Use CloudiniSubscriberPCL for PCL workflows** - bypasses intermediate ROS conversions
2. **Enable intra-process comms** when publisher/subscriber in same process:
   ```cpp
   rclcpp::NodeOptions options;
   options.use_intra_process_comms(true);
   auto node = std::make_shared<MyNode>(options);
   ```
3. **Set resolution based on needs**:
   - Indoor robotics: 0.001 (1mm)
   - Outdoor/autonomous driving: 0.01 (1cm)
   - Architecture/mapping: 0.0001 (0.1mm)
4. **Use ZSTD for maximum compression** (slower), **LZ4 for real-time** (faster)
5. **Monitor with** `ros2 topic hz` and `ros2 topic bw` to verify compression gains

## Releasing

A release touches several channels; do them in this order.
1. Bump the version in `cloudini_lib/package.xml`, `cloudini_ros/package.xml`, `cloudini_lib/CMakeLists.txt`
   (`project(... VERSION)`), `conda/recipe.yaml` and `cloudini_foxglove/package.json` (+ lock), and add the
   entries to `cloudini_lib/CHANGELOG.rst`, `cloudini_ros/CHANGELOG.rst` and `cloudini_foxglove/CHANGELOG.md`.
2. Tag on main (lightweight tag, e.g. `1.4.0`). The tag runs `.github/workflows/release-appimage.yaml`: the
   GitHub release gets the AppImage, the WASM zip and the `.foxe`.
3. After the tag: put the sha256 of the GitHub tarball in `conda/recipe.yaml` (follow-up PR).
4. Foxglove extension registry (`foxglove/extension-registry`, entry `facontidavide.cloudini-converter`):
   version, `.foxe` URL from the release and its sha256.
5. Conan Center Index (`recipes/cloudini`): add the version to `config.yml` and `all/conandata.yml`.
6. conda-forge: recipe from `conda/` (staged-recipes until the feedstock exists).
7. ROS: `bloom-release --rosdistro <distro> --track <distro> cloudini` for humble, jazzy, lyrical and rolling
   (kilted is end-of-life since 2026-12). Humble, jazzy and lyrical use the release repo
   `facontidavide/cloudini-release` and run with `--non-interactive --no-web`. Rolling uses
   `ros2-gbp/cloudini-release`, which had no `rolling` track at 1.6.0: bloom then asks questions that need a TTY
   (`--new-track`), so the maintainer runs it.
