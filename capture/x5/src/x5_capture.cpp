// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 Zhang Junjie and MILD contributors.
// Acquisition route adapted from the team's UMID X5 capture tool.
// Insta360 CameraSDK is an external dependency; no vendor code is bundled.
#include "recording_writer.h"
#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>
#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <camera/photography_settings.h>

namespace {
namespace fs = std::filesystem;
volatile std::sig_atomic_t stop_requested = 0;
void stop(int) { stop_requested = 1; }
int64_t hostNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}

struct Options {
  std::string command, serial;
  fs::path output;
  int duration = 60;
  int bitrate = 12000000;
};

void usage() {
  std::cout << "Usage:\n"
            << "  x5_capture discover\n"
            << "  x5_capture record --out NEW_DIRECTORY [--duration 60] [--serial SERIAL]\n"
            << "                    [--bitrate 12000000]\n\n"
            << "Records both fisheye views without in-camera stitching, requested at\n"
            << "3840x1920/30 fps, plus raw SDK IMU, exposure and packet timestamps.\n"
            << "Duration 0 records until Ctrl-C. Existing directories are never overwritten.\n";
}

int integer(const std::string &value, const std::string &name, int minimum, int maximum) {
  size_t used = 0;
  long long n;
  try { n = std::stoll(value, &used); }
  catch (...) { throw std::invalid_argument("Invalid value for " + name); }
  if (used != value.size() || n < minimum || n > maximum)
    throw std::invalid_argument(name + " must be between " + std::to_string(minimum) +
                                " and " + std::to_string(maximum));
  return static_cast<int>(n);
}

Options parse(int argc, char **argv) {
  Options options;
  options.command = argv[1];
  if (options.command != "discover" && options.command != "record")
    throw std::invalid_argument("Unknown command: " + options.command);
  for (int i = 2; i < argc; ++i) {
    const std::string flag = argv[i];
    if (options.command == "discover")
      throw std::invalid_argument("discover accepts no options");
    if (i + 1 == argc) throw std::invalid_argument("Missing value for " + flag);
    const std::string value = argv[++i];
    if (flag == "--out") options.output = value;
    else if (flag == "--serial") options.serial = value;
    else if (flag == "--duration") options.duration = integer(value, flag, 0, 86400);
    else if (flag == "--bitrate") options.bitrate = integer(value, flag, 1000000, 100000000);
    else throw std::invalid_argument("Unknown option: " + flag);
  }
  if (options.command == "record" && options.output.empty())
    throw std::invalid_argument("record requires --out NEW_DIRECTORY");
  return options;
}

class Delegate final : public ins_camera::StreamDelegate {
public:
  explicit Delegate(std::shared_ptr<mild::RecordingWriter> writer) : writer_(std::move(writer)) {}
  void OnAudioData(const uint8_t *, size_t, int64_t) override {}
  void OnVideoData(const uint8_t *data, size_t size, int64_t timestamp,
                   uint8_t type, int index) override {
    protect([&] { writer_->video(data, size, timestamp, type, index, hostNs()); });
  }
  void OnGyroData(const std::vector<ins_camera::GyroData> &samples) override {
    protect([&] {
      for (const auto &g : samples)
        writer_->imu(g.timestamp, g.ax, g.ay, g.az, g.gx, g.gy, g.gz, hostNs());
    });
  }
  void OnExposureData(const ins_camera::ExposureData &sample) override {
    protect([&] { writer_->exposure(sample.timestamp, sample.exposure_time, hostNs()); });
  }
  bool failed() const { return failed_.load(); }
  std::string error() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return error_;
  }
private:
  template <typename F> void protect(F action) noexcept {
    if (failed()) return;
    try { action(); }
    catch (const std::exception &e) { fail(e.what()); }
    catch (...) { fail("Unknown callback failure"); }
  }
  void fail(const std::string &message) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    if (!failed_.load()) error_ = message;
    failed_.store(true);
  }
  std::shared_ptr<mild::RecordingWriter> writer_;
  std::atomic<bool> failed_{false};
  mutable std::mutex error_mutex_;
  std::string error_;
};

struct CameraGuard {
  std::shared_ptr<ins_camera::Camera> camera;
  bool streaming = false;
  ~CameraGuard() {
    if (!camera) return;
    try { if (streaming) camera->StopLiveStreaming(); } catch (...) {}
    try { camera->Close(); } catch (...) {}
  }
};

struct DeviceList {
  ins_camera::DeviceDiscovery discovery;
  std::vector<ins_camera::DeviceDescriptor> devices = discovery.GetAvailableDevices();
  ~DeviceList() {
    try { discovery.FreeDeviceDescriptors(devices); } catch (...) {}
  }
};

void previewMetadata(const fs::path &path, const ins_camera::PreviewParam &p) {
  std::ofstream os;
  mild::RecordingWriter::open(os, path);
  os << "camera_name: " << p.camera_name << '\n'
     << "crop_src_width: " << p.crop_info.src_width << '\n'
     << "crop_src_height: " << p.crop_info.src_height << '\n'
     << "crop_dst_width: " << p.crop_info.dst_width << '\n'
     << "crop_dst_height: " << p.crop_info.dst_height << '\n'
     << "crop_offset_x: " << p.crop_info.crop_offset_x << '\n'
     << "crop_offset_y: " << p.crop_info.crop_offset_y << '\n'
     << "encode_type: " << (p.encode_type == ins_camera::VideoEncodeType::H265 ? "h265" : "h264") << '\n'
     << "delay_timestamp: " << p.delay_timestamp << '\n'
     << "sweep_time: " << p.sweep_time << '\n'
     << "acceleration_range: " << p.acceleration_range << '\n'
     << "gyro_range: " << p.gyro_range << '\n';
  for (size_t i = 0; i < p.offset.size(); ++i) os << "offset_" << i << ": " << p.offset[i] << '\n';
  os.close();
}

int execute(const Options &options) {
  if (options.command == "record" && fs::exists(options.output))
    throw std::invalid_argument("Refusing to overwrite existing recording: " + options.output.string());

  DeviceList discovered;
  const auto &devices = discovered.devices;
  if (options.command == "discover") {
    size_t found = 0;
    for (const auto &d : devices) {
      if (d.camera_type != ins_camera::CameraType::Insta360X5) continue;
      ++found;
      std::cout << "Insta360 X5 serial=" << d.serial_number << " firmware=" << d.fw_version << '\n';
    }
    if (!found) std::cerr << "No X5 found. Check USB Android-control mode and USB access permissions.\n";
    return found ? 0 : 1;
  }

  ins_camera::DeviceDescriptor selected{};
  size_t matches = 0;
  for (const auto &d : devices) {
    if (d.camera_type == ins_camera::CameraType::Insta360X5 &&
        (options.serial.empty() || d.serial_number == options.serial)) {
      selected = d;
      ++matches;
    }
  }
  if (matches != 1) {
    throw std::runtime_error(matches ? "Multiple X5 cameras found; select one with --serial" :
        "No matching X5 found. Run discover and check Android-control mode and USB permissions.");
  }
  CameraGuard guard{std::make_shared<ins_camera::Camera>(selected.info)};
  guard.camera->SetTimeout(30000);
  const bool opened = guard.camera->Open();
  if (!opened) throw std::runtime_error("Could not open X5");

  auto &camera = guard.camera;
  if (!camera->SetActiveSensor(ins_camera::SENSOR_DEVICE_ALL))
    throw std::runtime_error("Could not enable both X5 sensors");
  if (!camera->EnableInCameraStitching(false))
    throw std::runtime_error("Could not disable in-camera stitching");
  if (!camera->SetVideoSubMode(ins_camera::SubVideoMode::VIDEO_LIVEVIEW))
    throw std::runtime_error("Could not enable live-view acquisition");
  ins_camera::RecordParams record_params{};
  record_params.resolution = ins_camera::VideoResolution::RES_3840_1920P30;
  record_params.bitrate = options.bitrate;
  if (!camera->SetVideoCaptureParams(record_params, ins_camera::CameraFunctionMode::FUNCTION_MODE_LIVE_STREAM))
    throw std::runtime_error("Could not apply capture resolution/bitrate");

  const auto codec = camera->GetVideoEncodeType();
  const std::string extension = codec == ins_camera::VideoEncodeType::H265 ? "h265" : "h264";
  auto writer = std::make_shared<mild::RecordingWriter>(options.output, extension);
  auto delegate = std::make_shared<Delegate>(writer);
  std::shared_ptr<ins_camera::StreamDelegate> base_delegate = delegate;
  camera->SetStreamDelegate(base_delegate);
  const auto started = hostNs();
  {
    std::ofstream os;
    mild::RecordingWriter::open(os, options.output / "session.txt");
    os << "format_version: 2\nstarted_host_time_ns: " << started << '\n'
       << "camera_serial: " << selected.serial_number << '\n'
       << "camera_name: " << selected.camera_name << '\n'
       << "fw_version: " << selected.fw_version << '\n'
       << "resolution: 3840x1920p30\nsensor: all\nstitch: 0\n"
       << "bitrate: " << options.bitrate << '\n'
       << "requested_duration_s: " << options.duration << '\n'
       << "timestamp_policy: raw_sdk_and_host_unix_ns\n";
    os.close();
  }
  ins_camera::LiveStreamParam parameters{};
  parameters.video_resolution = ins_camera::VideoResolution::RES_3840_1920P30;
  parameters.lrv_video_resulution = ins_camera::VideoResolution::RES_1440_720P30;
  parameters.video_bitrate = options.bitrate;
  parameters.enable_audio = false;
  parameters.enable_gyro = true;
  parameters.using_lrv = false;
  if (!camera->StartLiveStreaming(parameters)) throw std::runtime_error("Could not start SDK streaming");
  guard.streaming = true;
  previewMetadata(options.output / "preview_param.txt", camera->GetPreviewParam());
  std::cout << "Recording to " << options.output << ". Ctrl-C stops cleanly.\n";
  const auto start_clock = std::chrono::steady_clock::now();
  while (!stop_requested && !delegate->failed()) {
    if (options.duration && std::chrono::steady_clock::now() - start_clock >=
                                std::chrono::seconds(options.duration)) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  const bool stopped = camera->StopLiveStreaming();
  guard.streaming = false;
  camera->Close();
  guard.camera.reset();
  writer->close();
  const auto counts = writer->counts();
  const bool complete = stopped && !delegate->failed() && counts.video_bytes &&
                        counts.imu_samples && counts.exposure_samples;
  {
    std::ofstream os(options.output / "session.txt", std::ios::app);
    os.exceptions(std::ios::badbit | std::ios::failbit);
    os.imbue(std::locale::classic());
    os << std::setprecision(17)
       << "ended_host_time_ns: " << hostNs() << '\n'
       << "video_packets: " << counts.video_packets << '\n'
       << "video_bytes: " << counts.video_bytes << '\n'
       << "imu_samples: " << counts.imu_samples << '\n'
       << "exposure_samples: " << counts.exposure_samples << '\n'
       << "capture_complete: " << (complete ? 1 : 0) << '\n';
    os.close();
  }
  if (!complete) throw std::runtime_error(delegate->failed() ? delegate->error() :
      "Recording incomplete: stream stop failed or video/IMU/exposure samples are missing");
  std::cout << "Saved " << counts.video_packets << " video packets, " << counts.imu_samples
            << " IMU samples, " << counts.exposure_samples << " exposure samples.\n"
            << "Run check_recording.py before using this recording.\n";
  return 0;
}
} // namespace

int main(int argc, char **argv) {
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--help" || std::string(argv[i]) == "-h") { usage(); return 0; }
  }
  if (argc < 2) { usage(); return 2; }
  try {
    const auto options = parse(argc, argv);
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    ins_camera::SetLogLevel(ins_camera::LogLevel::ERR);
    return execute(options);
  } catch (const std::invalid_argument &e) {
    std::cerr << "Invalid arguments: " << e.what() << '\n';
    return 2;
  } catch (const std::exception &e) {
    std::cerr << "Capture failed: " << e.what() << '\n';
    return 1;
  }
}
