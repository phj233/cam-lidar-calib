// livox_capture: accumulate Livox LiDAR point cloud data for a fixed duration
// (or frame count) and write it to a binary PCD file.
#include "capture.hpp"
#include "cli.hpp"
#include "pcd_writer.hpp"

#include "livox_lidar_def.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace {

// Exit codes, documented in PrintUsage().
constexpr int kExitOk = 0;
constexpr int kExitUsage = 1;
constexpr int kExitSdkInit = 2;
constexpr int kExitNoLidar = 3;
constexpr int kExitNoData = 4;
constexpr int kExitWrite = 5;

std::atomic<bool> g_interrupted{false};

void OnInterrupt(int /*signal*/) {
  // Only a flag is touched here; the capture loop finishes the current iteration
  // and still writes everything collected so far.
  g_interrupted.store(true);
}

double SecondsSince(std::chrono::steady_clock::time_point start) {
  const auto delta = std::chrono::steady_clock::now() - start;
  return std::chrono::duration_cast<std::chrono::duration<double>>(delta).count();
}

const char* DeviceTypeName(uint8_t dev_type) {
  switch (dev_type) {
    case kLivoxLidarTypeHAP:
      return "HAP (TX)";
    case kLivoxLidarTypeIndustrialHAP:
      return "Industrial HAP";
    case kLivoxLidarTypeMid360:
      return "Mid-360";
    case kLivoxLidarTypeMid360s:
      return "Mid-360s";
    case kLivoxLidarTypeMid360l:
      return "Mid-360l";
    case kLivoxLidarTypeAvia2:
      return "Avia2";
    case kLivoxLidarTypeAvia:
      return "Avia";
    case kLivoxLidarTypePA:
      return "PA";
    default:
      return "unknown";
  }
}

void PrintSummary(const CaptureOptions& options, const CaptureStats& stats) {
  double min_frame = 0.0;
  double max_frame = 0.0;
  double avg_frame = 0.0;
  if (!stats.points_per_frame.empty()) {
    min_frame = static_cast<double>(stats.points_per_frame.front());
    max_frame = min_frame;
    uint64_t sum = 0;
    for (uint64_t count : stats.points_per_frame) {
      min_frame = (static_cast<double>(count) < min_frame) ? static_cast<double>(count) : min_frame;
      max_frame = (static_cast<double>(count) > max_frame) ? static_cast<double>(count) : max_frame;
      sum += count;
    }
    avg_frame = static_cast<double>(sum) / static_cast<double>(stats.points_per_frame.size());
  }

  std::printf("\n==== livox_capture summary ====\n");
  std::printf("lidar sn         : %s\n", stats.sn.empty() ? "(unknown)" : stats.sn.c_str());
  std::printf("lidar ip         : %s\n", stats.lidar_ip.empty() ? "(unknown)" : stats.lidar_ip.c_str());
  std::printf("device type      : %u (%s)\n", static_cast<unsigned>(stats.dev_type),
              DeviceTypeName(stats.dev_type));
  std::printf("lidar time type  : %d%s\n", stats.time_type,
              stats.time_type == 0 ? " (no time sync, t is relative only)" : "");
  std::printf("sdk packets      : %llu\n", static_cast<unsigned long long>(stats.packets));
  std::printf("frames           : %llu\n", static_cast<unsigned long long>(stats.frames));
  std::printf("points kept      : %llu\n", static_cast<unsigned long long>(stats.kept_points));
  std::printf("points dropped   : %llu (range) %llu (invalid) %llu (other lidar) %llu (unsupported)\n",
              static_cast<unsigned long long>(stats.filtered_points),
              static_cast<unsigned long long>(stats.invalid_points),
              static_cast<unsigned long long>(stats.dropped_other_lidar),
              static_cast<unsigned long long>(stats.unsupported_packets));
  std::printf("points per frame : ");
  if (stats.points_per_frame.empty()) {
    std::printf("n/a\n");
  } else {
    std::printf("min %.0f / avg %.1f / max %.0f\n", min_frame, avg_frame, max_frame);
  }
  if (stats.has_distance) {
    std::printf("range            : [%.3f, %.3f] m (min-range %.3f m)\n", stats.min_distance_m,
                stats.max_distance_m, options.min_range_m);
    std::printf("relative time t  : [%.6f, %.6f] s\n", stats.t_min_s, stats.t_max_s);
  } else {
    std::printf("range            : n/a\n");
  }

  if (stats.kept_points == 0) {
    // Keep stdout ordered before the diagnostics that main() writes to stderr.
    std::fflush(stdout);
    return;
  }

  std::error_code ec;
  const auto bytes = std::filesystem::file_size(options.out_path, ec);
  if (ec) {
    std::printf("output           : %s\n", options.out_path.c_str());
  } else {
    std::printf("output           : %s (%llu bytes, %llu points)\n", options.out_path.c_str(),
                static_cast<unsigned long long>(bytes),
                static_cast<unsigned long long>(stats.kept_points));
  }
  // Keep stdout ordered before the diagnostics that main() writes to stderr.
  std::fflush(stdout);
}

void PrintNoLidarHelp(const CaptureOptions& options) {
  std::fprintf(stderr,
               "\nNo LiDAR was discovered within %.1f s.\n"
               "Checklist:\n"
               "  1. ping the LiDAR:            ping %s\n"
               "  2. host NIC address/mask:     ipconfig  (expect %s with 255.255.255.0)\n"
               "  3. verify with LivoxViewer2   (same host IP and network cable)\n",
               options.connect_timeout_s, options.lidar_ip.empty() ? "<lidar-ip>" : options.lidar_ip.c_str(),
               options.host_ip.c_str());
}

}  // namespace

int main(int argc, char** argv) {
  const char* exe_name = (argc > 0 && argv[0] != nullptr) ? argv[0] : "livox_capture";

  CaptureOptions options;
  std::string error;
  const CliResult cli_result = ParseCommandLine(argc, argv, &options, &error);
  if (cli_result == CliResult::kHelp) {
    PrintUsage(exe_name);
    return kExitOk;
  }
  if (cli_result == CliResult::kError) {
    std::fprintf(stderr, "error: %s\n\n", error.c_str());
    PrintUsage(exe_name);
    return kExitUsage;
  }

  std::printf("livox_capture: host-ip=%s lidar-ip=%s out=%s\n", options.host_ip.c_str(),
              options.lidar_ip.empty() ? "(any)" : options.lidar_ip.c_str(), options.out_path.c_str());
  if (options.duration_s > 0.0) {
    std::printf("  duration=%.3f s", options.duration_s);
  }
  if (options.frame_limit > 0) {
    std::printf("  frames=%llu", static_cast<unsigned long long>(options.frame_limit));
  }
  if (options.max_range_m > 0.0) {
    std::printf("  min-range=%.3f m max-range=%.3f m\n", options.min_range_m, options.max_range_m);
  } else {
    std::printf("  min-range=%.3f m max-range=off\n", options.min_range_m);
  }
  std::fflush(stdout);

  std::signal(SIGINT, OnInterrupt);
  std::signal(SIGTERM, OnInterrupt);

  CaptureSession session(options);
  if (!session.Init(&error)) {
    std::fprintf(stderr, "error: %s\n", error.c_str());
    return kExitSdkInit;
  }

  const auto wait_start = std::chrono::steady_clock::now();
  bool lidar_seen_at_valid = false;
  std::chrono::steady_clock::time_point lidar_seen_at{};
  bool interrupted = false;
  bool no_lidar_timeout = false;
  bool no_data_timeout = false;

  for (;;) {
    if (g_interrupted.load()) {
      interrupted = true;
      break;
    }
    if (options.frame_limit > 0 && session.Frames() >= options.frame_limit) {
      break;
    }
    if (session.CaptureStarted()) {
      // --duration counts from the first point, not from program start.
      if (options.duration_s > 0.0 && SecondsSince(session.CaptureStart()) >= options.duration_s) {
        break;
      }
      if (SecondsSince(session.LastPacketTime()) >= options.idle_timeout_s) {
        no_data_timeout = true;
        break;
      }
    } else if (session.LidarSeen()) {
      if (!lidar_seen_at_valid) {
        lidar_seen_at_valid = true;
        lidar_seen_at = std::chrono::steady_clock::now();
      }
      if (SecondsSince(lidar_seen_at) >= options.idle_timeout_s) {
        no_data_timeout = true;
        break;
      }
    } else if (SecondsSince(wait_start) >= options.connect_timeout_s) {
      no_lidar_timeout = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  // Stop the SDK threads first: after this no callback can touch the buffer.
  session.Shutdown();
  session.FinalizeFrames();

  std::vector<PcdPoint> points;
  CaptureStats stats;
  session.Snapshot(&points, &stats);

  if (interrupted) {
    std::printf("\nCtrl+C received, stopping capture.\n");
  }

  if (stats.kept_points == 0) {
    PrintSummary(options, stats);
    if (no_lidar_timeout) {
      PrintNoLidarHelp(options);
      return kExitNoLidar;
    }
    if (no_data_timeout) {
      std::fprintf(stderr,
                   "\nerror: no point cloud data received for %.1f s.\n"
                   "The LiDAR was discovered but no points arrived. Check that the LiDAR "
                   "is in normal work mode, that --lidar-ip matches the device, and that the "
                   "point data port (57000/udp) is not blocked by a firewall.\n",
                   options.idle_timeout_s);
      return kExitNoData;
    }
    std::fprintf(stderr, "\nerror: nothing was captured, no PCD file was written.\n");
    return kExitNoData;
  }

  if (no_data_timeout) {
    std::fprintf(stderr,
                 "warning: the point cloud stream stalled for %.1f s, writing the %llu points "
                 "captured so far.\n",
                 options.idle_timeout_s, static_cast<unsigned long long>(stats.kept_points));
  }

  if (!WritePcdBinary(options.out_path, points, &error)) {
    std::fprintf(stderr, "error: %s\n", error.c_str());
    return kExitWrite;
  }

  PrintSummary(options, stats);
  if (interrupted) {
    std::printf("capture interrupted by user, partial point cloud written.\n");
  }
  std::fflush(stdout);
  return kExitOk;
}
