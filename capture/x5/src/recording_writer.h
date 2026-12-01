// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 Zhang Junjie and MILD contributors.
#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>

namespace mild {
namespace fs = std::filesystem;

struct RecordingCounts {
  uint64_t video_packets = 0;
  uint64_t video_bytes = 0;
  uint64_t imu_samples = 0;
  uint64_t exposure_samples = 0;
};

// Preserves the original UMID SDK callback file schema. No clock conversion,
// resampling, image decoding, or camera/IMU calibration is applied here.
class RecordingWriter {
public:
  RecordingWriter(const fs::path &directory, const std::string &codec)
      : directory_(directory), codec_(codec) {
    if (codec != "h264" && codec != "h265")
      throw std::invalid_argument("Expected h264 or h265 codec");
    if (!directory.parent_path().empty())
      fs::create_directories(directory.parent_path());
    if (!fs::create_directory(directory))
      throw std::runtime_error("Refusing to overwrite existing recording: " + directory.string());
    open(imu_, directory / "imu.csv");
    open(exposure_, directory / "exposure.csv");
    open(packets_, directory / "video_packets.csv");
    imu_ << "timestamp,ax,ay,az,gx,gy,gz,host_time_ns\n";
    exposure_ << "timestamp,exposure_time,host_time_ns\n";
    packets_ << "sdk_timestamp,stream_type,stream_index,size,host_time_ns\n";
  }

  ~RecordingWriter() {
    try { close(); } catch (...) {}
  }
  RecordingWriter(const RecordingWriter &) = delete;
  RecordingWriter &operator=(const RecordingWriter &) = delete;

  void video(const uint8_t *data, size_t size, int64_t timestamp,
             uint8_t type, int index, int64_t host_ns) {
    if (!size) return;
    if (!data || index < 0)
      throw std::invalid_argument("Invalid video callback");
    std::lock_guard<std::mutex> lock(mutex_);
    requireOpen();
    auto &stream = streams_[index];
    if (!stream.is_open())
      open(stream, directory_ / ("stream_" + std::to_string(index) + "." + codec_), true);
    stream.write(reinterpret_cast<const char *>(data), static_cast<std::streamsize>(size));
    packets_ << timestamp << ',' << static_cast<unsigned>(type) << ','
             << index << ',' << size << ',' << host_ns << '\n';
    ++counts_.video_packets;
    counts_.video_bytes += size;
  }

  void imu(int64_t timestamp, double ax, double ay, double az,
           double gx, double gy, double gz, int64_t host_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    requireOpen();
    imu_ << timestamp << ',' << ax << ',' << ay << ',' << az << ','
         << gx << ',' << gy << ',' << gz << ',' << host_ns << '\n';
    ++counts_.imu_samples;
  }

  void exposure(double timestamp, double duration, int64_t host_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    requireOpen();
    exposure_ << timestamp << ',' << duration << ',' << host_ns << '\n';
    ++counts_.exposure_samples;
  }

  RecordingCounts counts() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return counts_;
  }

  void close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) return;
    closed_ = true;
    for (auto &entry : streams_) entry.second.close();
    imu_.close();
    exposure_.close();
    packets_.close();
  }

  static void open(std::ofstream &stream, const fs::path &path, bool binary = false) {
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream.imbue(std::locale::classic());
    stream.open(path, std::ios::out | std::ios::trunc |
                          (binary ? std::ios::binary : std::ios::openmode(0)));
    // Double-valued SDK exposure timestamps must survive a text round trip.
    stream << std::setprecision(std::numeric_limits<double>::max_digits10);
  }

private:
  void requireOpen() const {
    if (closed_) throw std::logic_error("Recording is already closed");
  }
  fs::path directory_;
  std::string codec_;
  mutable std::mutex mutex_;
  std::ofstream imu_, exposure_, packets_;
  std::map<int, std::ofstream> streams_;
  RecordingCounts counts_;
  bool closed_ = false;
};
} // namespace mild
