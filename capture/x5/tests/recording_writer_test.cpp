// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Zhang Junjie and MILD contributors.
#include "../src/recording_writer.h"
#include <chrono>
#include <iostream>
#include <iterator>
#include <sstream>
#include <thread>

void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}
std::string read(const std::filesystem::path &path) {
  std::ifstream stream(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}

int main(int argc, char **argv) {
  if (argc != 2) return 2;
  const auto root = std::filesystem::path(argv[1]) /
      ("case_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  try {
    mild::RecordingWriter writer(root, "h264");
    const uint8_t first[] = {0, 0, 0, 1, 0x67};
    const uint8_t second[] = {0, 0, 1, 0x65, 0xff};
    writer.video(first, sizeof(first), 190801382, 32, 0, 1783516575000000001LL);
    writer.video(second, sizeof(second), 190801415, 32, 0, 1783516575033333334LL);
    const double timestamp = 190801393.12345678;
    writer.exposure(timestamp, 0.0199978123456789, 1783516575000000001LL);
    std::thread imu([&] {
      for (int i = 0; i < 100; ++i)
        writer.imu(190801393 + 2 * i, 0.12345678901234567, 0, 1, 0, 0, 0, 1783516575000000001LL + i);
    });
    imu.join();
    writer.close();
    writer.close();
    require(writer.counts().video_bytes == 10 && writer.counts().imu_samples == 100, "counts differ");
    const auto bytes = read(root / "stream_0.h264");
    require(bytes == std::string(reinterpret_cast<const char *>(first), 5) +
                         std::string(reinterpret_cast<const char *>(second), 5), "bitstream was changed");
    const auto exposure = read(root / "exposure.csv");
    require(std::stod(exposure.substr(exposure.find('\n') + 1)) == timestamp, "exposure timestamp lost precision");
    require(exposure.find("1783516575000000001") != std::string::npos, "host nanoseconds lost precision");
    bool rejected = false;
    try { mild::RecordingWriter again(root, "h264"); } catch (const std::exception &) { rejected = true; }
    require(rejected && read(root / "stream_0.h264") == bytes, "existing recording was overwritten");
    rejected = false;
    try { writer.exposure(1, 1, 1); } catch (const std::exception &) { rejected = true; }
    require(rejected, "write after close was accepted");
    std::filesystem::remove_all(root);
    std::cout << "Writer checks passed (synthetic callback values; no camera used).\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << " (test data: " << root << ")\n";
    return 1;
  }
}
