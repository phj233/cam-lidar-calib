// Livox SDK2 capture session: owns the point buffer and the SDK callbacks.
#ifndef LIVOX_CAPTURE_CAPTURE_HPP_
#define LIVOX_CAPTURE_CAPTURE_HPP_

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "cli.hpp"
#include "pcd_writer.hpp"

// Book-keeping produced while capturing, filled under the session mutex.
struct CaptureStats {
  bool lidar_seen = false;
  std::string sn;
  std::string lidar_ip;
  uint8_t dev_type = 0;
  int time_type = -1;  // last reported LiDAR time type, -1 = unknown

  uint64_t packets = 0;
  uint64_t frames = 0;
  uint64_t kept_points = 0;
  uint64_t filtered_points = 0;         // dropped by min/max range
  uint64_t invalid_points = 0;          // 0,0,0 / non-finite
  uint64_t dropped_other_lidar = 0;     // packets rejected by --lidar-ip
  uint64_t unsupported_packets = 0;     // unknown payload type

  bool has_distance = false;
  double min_distance_m = 0.0;
  double max_distance_m = 0.0;

  double t_min_s = 0.0;
  double t_max_s = 0.0;

  std::vector<uint64_t> points_per_frame;
};

class CaptureSession {
 public:
  explicit CaptureSession(const CaptureOptions& options);
  ~CaptureSession();

  CaptureSession(const CaptureSession&) = delete;
  CaptureSession& operator=(const CaptureSession&) = delete;

  // Generates (or reuses) the SDK config, calls LivoxLidarSdkInit() and installs
  // the point cloud / info-change callbacks.
  bool Init(std::string* error);

  // Calls LivoxLidarSdkUninit() once. Safe to call multiple times.
  void Shutdown();

  uint64_t KeptPoints() const;
  uint64_t Frames() const;
  bool LidarSeen() const;
  bool CaptureStarted() const;
  std::chrono::steady_clock::time_point CaptureStart() const;
  std::chrono::steady_clock::time_point LastPacketTime() const;

  // Copies the captured points plus a consistent snapshot of the statistics.
  // Must only be called once the SDK is shut down; the point buffer is moved out.
  void Snapshot(std::vector<PcdPoint>* points, CaptureStats* stats);

  // Records the still-open last frame so stats.frames == points_per_frame.size().
  void FinalizeFrames();

  // Called from the SDK callback thread.
  void OnPointCloudPacket(uint32_t handle,
                          uint8_t dev_type,
                          uint8_t data_type,
                          const uint8_t* payload,
                          uint32_t dot_num,
                          uint64_t stamp_ns,
                          uint64_t point_interval_ns,
                          uint8_t time_type,
                          uint8_t frame_count);
  void OnLidarInfoChange(uint32_t handle, const char* sn, const char* lidar_ip, uint8_t dev_type);

 private:
  bool AddPointLocked(float x, float y, float z, float intensity, uint16_t tag, uint64_t point_ts_ns);
  bool GenerateConfig(std::string* path, std::string* error) const;

  const CaptureOptions options_;
  const uint32_t lidar_ip_filter_;  // network byte order, 0 = no filter

  mutable std::mutex mutex_;
  std::vector<PcdPoint> points_;
  CaptureStats stats_;

  bool has_origin_ = false;
  uint64_t origin_stamp_ns_ = 0;
  bool has_frame_ = false;
  uint8_t last_frame_count_ = 0;
  uint64_t frame_points_ = 0;

  bool capture_started_ = false;
  std::chrono::steady_clock::time_point capture_start_{};
  std::chrono::steady_clock::time_point last_packet_{};

  bool sdk_initialized_ = false;
};

#endif  // LIVOX_CAPTURE_CAPTURE_HPP_
