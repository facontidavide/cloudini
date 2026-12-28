| | |
|---|---|
| **Packages** | [![Release](https://img.shields.io/github/v/release/facontidavide/cloudini)](https://github.com/facontidavide/cloudini/releases/latest) [![Conan Center](https://img.shields.io/conan/v/cloudini)](https://conan.io/center/recipes/cloudini) [![License](https://img.shields.io/github/license/facontidavide/cloudini)](LICENSE) |
| **Build** | [![Ubuntu](https://github.com/facontidavide/cloudini/actions/workflows/ubuntu-build.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/ubuntu-build.yaml) [![Windows](https://github.com/facontidavide/cloudini/actions/workflows/windows-build.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/windows-build.yaml) [![macOS](https://github.com/facontidavide/cloudini/actions/workflows/macos-build.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/macos-build.yaml) [![Pixi Package](https://github.com/facontidavide/cloudini/actions/workflows/pixi.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/pixi.yaml) |
| **ROS 2** | [![Humble](https://github.com/facontidavide/cloudini/actions/workflows/ros-humble.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/ros-humble.yaml) [![Jazzy](https://github.com/facontidavide/cloudini/actions/workflows/ros-jazzy.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/ros-jazzy.yaml) [![Lyrical](https://github.com/facontidavide/cloudini/actions/workflows/ros-lyrical.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/ros-lyrical.yaml) [![Rolling](https://github.com/facontidavide/cloudini/actions/workflows/ros-rolling.yaml/badge.svg)](https://github.com/facontidavide/cloudini/actions/workflows/ros-rolling.yaml) |

![Cloudini](logo.png)

**Cloudini** (pronounced with Italian accent) is a pointcloud compression
library.

Its main focus is speed, but it still achieves very good compression ratios.

Its main use cases are:

- To improve the storage of datasets containing pointcloud data (being a notable example **rosbags**).

- Decrease the bandwidth used when streaming pointclouds over a network.

It works seamlessly with [PCL](https://pointclouds.org/) and
[ROS](https://www.ros.org/), but the main library can be compiled and used independently, if needed.

# What to expect

The compression ratio is hard to predict because it depends on the way the original data is encoded.

For example, ROS pointcloud messages are extremely inefficient, because
they include some "padding" in the message that, in extreme cases, may reach up to 50%.

(Yes, you heard correctly, almost 50% of that 10 Gb rosbag is useless padding).

But, in general, you may expect considerably **better compression**, at a similar or higher speed, than ZSTD or LZ4 alone.

These are measurements on real-world clouds from 13 sensors (public datasets and the samples in this repository), with the 1.4.0 defaults:
V6 at 1 mm resolution, refined to the data, followed by ZSTD. "ZSTD alone" is ZSTD level 1, the level Cloudini uses, on the same raw cloud.

![Compressed size per sensor](compression_ratio.svg)

Cloudini is faster than ZSTD alone, because ZSTD has much less data left to compress and decompress:
encoding is 2.1–2.6× faster than ZSTD alone on the Ouster, Velodyne, PCD and stereo clouds, and 1.3× on Hesai;
decoding is 1.3–2× faster on the same clouds, and as fast as ZSTD alone on Hesai.

![Encode and decode throughput per sensor](compression_speed.svg)

Measured on one pinned core of an i7-13700H laptop, best of 5 runs.

You can measure the compression ratio and speed on your own data with `mcap_codec_benchmark`, built with `cloudini_lib`
(no ROS needed), on any MCAP file containing `sensor_msgs/msg/PointCloud2` topics:

```
./build/release/tools/mcap_codec_benchmark my_bag.mcap --mode V6 --zstd
```

## Spinning lidars: the lidar model (opt-in)

A spinning lidar fires along fixed directions: every point lies on the line of its beam, turned by the azimuth of its
column. With the lidar model the encoder fits those lines and azimuths to the clouds of a stream, stores them once per
message, and then codes one distance per point plus a small correction, where V6 codes x, y and z.
The decoded cloud is the same as with V6, with the same error bound and the same order of the points.

It is used for clouds that are organized (`height > 1`) or have a field called `ring`, and only on the chunks where it
comes out clearly smaller. The other chunks and clouds use the predictors of V6. With the option on, every message is
written as version 7, also those without the model: they too need a reader newer than 1.5.1.
Size after ZSTD at 1 mm, against the V6 default:

| Sensor | Size against V6 |
|---|---|
| Ouster OS0/OS1/OS2, 128 rows (with a `range` field) | 46-60% smaller |
| Ouster, 32 and 64 rows | 29-47% smaller |
| nuScenes (Velodyne HDL-32E, `ring` field) | 49% smaller |
| Hesai with a `ring` field | 47% smaller |
| Argoverse 2 (two Velodyne VLP-32C in one cloud) | 29% smaller |
| KITTI, stereo camera (no rows, no `ring`) | the same, within about 2% |

The price is time, mostly on the first cloud of a stream, where the model is fitted: 7 to 45 ms on these sensors,
once. After that, encoding and decoding an Ouster cloud take up to 15% less time than V6, because there is less left
for ZSTD; nuScenes takes 1.3 times as long to encode and 1.15 times to decode, and Argoverse 2 2.3 and 1.4 times
(one pinned core of an i7-13700H).
Keep one encoder per stream (`Cloudini::PointcloudEncoderCache`), or the model is fitted again for every cloud.

It is off by default, because it writes **wire version 7**, which Cloudini 1.5.1 and earlier cannot read:

```
./build/release/tools/cloudini_rosbag_converter -c -y --lidar-model -f my_bag.mcap
./build/release/tools/mcap_codec_benchmark my_bag.mcap --mode V6-lm --zstd
```

In C++ it is `PointcloudEncoder::setLidarModel(level)` (1: the model; 2: also takes the distances from an integer field
called `range`, which then costs nothing), in Python `encode(..., lidar_model=2)`, in WebAssembly `cldn_SetLidarModel`.
In ROS, the point_cloud_transport plugin has the parameter `cloudini_lidar_model` (0, 1 or 2; off by default) for each
topic; the topic converter does not have the option yet.

The idea of predicting the points of a lidar from a model of its beams comes from
[Spindle](https://github.com/nightrome/spindle-lidar), which we thank for it. Cloudini fits the model to the clouds
themselves and keeps the order of the points.

# How it works

The algorithm contains two steps:

1. Encoding the pointcloud, channel by channel.
2. Compression using either [LZ4](https://github.com/lz4/lz4) or [ZSTD](https://github.com/facebook/zstd).

The encoding is lossy for floating point channels (typically the X, Y, Z channels)
and lossless for RGBA and integer channels (packed colors stored in a FLOAT32 field
named `rgb`/`rgba` are detected by name and never quantized).

Now, I know that when you read the word "lossy" you may think about grainy JPEGS images. **Don't**.

The encoder applies a quantization using a resolution provided by the user.

Typical LiDARs have an accuracy/noise in the order of +/- 1 cm.
Therefore, using a resolution of **1 mm** (+/- 0.5 mm max quantization error) is usually a very conservative option.

# Compile instructions

Some dependencies are downloaded automatically using [CPM](https://github.com/cpm-cmake/CPM.cmake).
To avoid downloading them again when you rebuild your project, I suggest setting **CPM_SOURCE_CACHE** as described [here](https://github.com/cpm-cmake/CPM.cmake).

To build the main library (`cloudini_lib`)

```
cmake -B build/release -S cloudini_lib -DCMAKE_BUILD_TYPE=Release
cmake --build build/release --parallel
```

## ROS compilation

To compile it with ROS, just pull this repo into your **ws/src** folder and execute `colcon build` as usual.

# ROS specific utilities

For more information, see the [cloudini_ros/README.md](cloudini_ros/README.md)

- **point_cloud_transport plugins**: see [point_cloud_transport plugins](https://github.com/ros-perception/point_cloud_transport_plugins) for reference about how they are used.

- **cloudini_topic_converter**: a node that converts a `sensor_msgs/PointCloud2` topic into a compressed `point_cloud_interfaces/CompressedPointCloud2` (`compressing:=true`), or vice-versa (`compressing:=false`).

- **cloudini_rosbag_converter**: a command line tool that, given a rosbag (limited to MCAP format), converts all `sensor_msgs/PointCloud2` topics into compressed `point_cloud_interfaces/CompressedPointCloud2` or vice-versa.
  It does not need a ROS installation: a pre-compiled Linux [AppImage](https://appimage.org/) can be downloaded from the
  [release page](https://github.com/facontidavide/cloudini/releases/latest).

## Compiling the WASM module

The WebAssembly module is used by the [Foxglove extension](cloudini_foxglove/README.md) and the
[Python decoder](cloudini_py/README.md). The following instructions assume that you have
[Emscripten installed](https://emscripten.org/docs/getting_started/downloads.html).

```
emcmake cmake -B build/wasm -S ./cloudini_lib -DCLOUDINI_BUILD_TOOLS=OFF
cd build/wasm
emmake make
```

# Frequently Asked Questions

### I want to record "raw data". Since Cloudini is "lossy", I think I should not use it...

I disagree: you are working with noisy data in the first place.

Furthermore, I am pretty sure that your pointcloud processing algorithm is applying some sort of Voxel-based downsampling larger
than the quantization applied by this library.

If you keep the quantization error low enough, it will not affect your results in any meaningful way.

### So, which resolution do you recommend?

Look at the specifications of your sensor and use that value as a reference.

Considering that LiDARs accuracy is usually in the order of **+/- 1 cm** and that the resolution used in Cloudini is in meters:

- If the goal of the recorded pointcloud is to do visualization, use a resolution of **0.01 (1 cm)**.
- If you want to record "raw data", a resolution of **0.001 (1 mm)** is the perfect default value.
- If you are stubborn and you don't believe a single word I said, you can go as low as **0.0001 (100 microns)** and still
  see significant compression. But you are being paranoid...

### How does it perform, compared to Draco?

[Google Draco](https://github.com/google/draco) has two main encoding methods: SEQUENTIAL and KD_TREE.

The latter could achieve excellent compression ratios, but it is very sloooow and it doesn't preserve the original order
of the points in the point cloud.

Compared with the Draco sequential mode, Cloudini achieves approximately the same compression, but is considerably faster
(about 3-4 times faster encoding).

### Does the decoder need to know the parameters used while encoding?

No, that information is stored in the header of the compressed data, and the decoder will automatically select the right
decompression algorithm.

### Can older versions of Cloudini read the data I compress now?

Since 1.4.0, the encoders write the V6 format by default, and decoders from 1.3.1 and earlier cannot read it
(they report an unsupported encoding version). If some of your readers are still on those versions, write V5 instead:
`--encoding-version 5` (rosbag converter), `encoding_version:=5` (topic converter), `cloudini_encoding_version: 5`
(point_cloud_transport plugin), or `EncodingInfo::version = 5` in C++. Newer decoders read every version.

The lidar model (`--lidar-model`, off by default) writes version 7, which needs a decoder newer than 1.5.1.
