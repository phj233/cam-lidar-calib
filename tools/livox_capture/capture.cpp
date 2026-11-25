#include "capture.hpp"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#endif

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <utility>

namespace {

constexpr double kPi = 3.14159265358979323846;

// Livox timestamp units: 0.1 us ticks -> nanoseconds.
constexpr uint64_t kTickToNs = 100ull;

// Raw LiDAR coordinates are millimetres (HAP/360) or centimetres (low rate
// mode); the PCD stores metres. Going through double keeps round values exact,
// e.g. 1500 mm -> exactly 1.5f.
constexpr double kMillimetreToMetre = 1.0e-3;
constexpr double kCentimetreToMetre = 1.0e-2;

float MillimetresToMetres(int32_t value) {
  return static_cast<float>(static_cast<double>(value) * kMillimetreToMetre);
}

float CentimetresToMetres(int16_t value) {
  return static_cast<float>(static_cast<double>(value) * kCentimetreToMetre);
}

// Dotted quad -> network byte order. 0 means "not usable" (no filter / invalid).
uint32_t IpToNetworkOrder(const std::string& text) {
  struct in_addr addr;
  std::memset(&addr, 0, sizeof(addr));
  if (inet_pton(AF_INET, text.c_str(), &addr) != 1) {
    return 0;
  }
  return static_cast<uint32_t>(addr.s_addr);
}

std::string NetworkOrderToIp(uint32_t network_order) {
  struct in_addr addr;
  addr.s_addr = network_order;
  char buffer[64] = {0};
  if (inet_ntop(AF_INET, &addr, buffer, sizeof(buffer)) == nullptr) {
    return std::string();
  }
  return std::string(buffer);
}


void PointCloudCallback(const uint32_t handle, const uint8_t dev_type, LivoxLidarEthernetPacket* data,
                        void* client_data) {
  if (data == nullptr || client_data == nullptr) {
    return;
  }
  // The packet carries the timestamp of its first point (ns, little endian) and
  // the spacing between points inside the packet. This is the LiDAR clock, it is
  // never mixed with the local wall clock.
  uint64_t stamp_ns = 0;
  std::memcpy(&stamp_ns, data->timestamp, sizeof(stamp_ns));
  const uint64_t point_interval_ns = static_cast<uint64_t>(data->time_interval) * kTickToNs;

  auto* session = static_cast<CaptureSession*>(client_data);
  session->OnPointCloudPacket(handle, dev_type, data->data_type, data->data, data->dot_num, stamp_ns,
                              point_interval_ns, data->time_type, data->frame_cnt);
}

// No-op acknowledgement handler: the SDK keeps control commands in a timeout
// table and may invoke the stored callback later, a real (empty) function is
// safer than a nullptr there.
void IgnoreControlResponse(livox_status /*status*/, uint32_t /*handle*/,
                           LivoxLidarAsyncControlResponse* /*response*/, void* /*client_data*/) {}

void LidarInfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info, void* client_data) {
  if (info == nullptr || client_data == nullptr) {
    return;
  }
  auto* session = static_cast<CaptureSession*>(client_data);
  session->OnLidarInfoChange(handle, info->sn, info->lidar_ip, info->dev_type);

  // Same sequence as the official quick start sample: the LiDAR only streams
  // point data once it is in normal work mode.
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, IgnoreControlResponse, nullptr);
}

// The SDK needs a JSON config; the CLI only takes an IP, so build one that
// matches samples/livox_lidar_quick_start/hap_config.json but with unicast
// point data (empty multicast_ip => the SDK tells the LiDAR to send to host_ip).
std::string BuildConfigJson(const std::string& host_ip) {
  std::ostringstream os;
  os << "{\n"
     << "  \"HAP\": {\n"
     << "    \"lidar_net_info\": {\n"
     << "      \"cmd_data_port\": 56000,\n"
     << "      \"push_msg_port\": 0,\n"
     << "      \"point_data_port\": 57000,\n"
     << "      \"imu_data_port\": 58000,\n"
     << "      \"log_data_port\": 59000\n"
     << "    },\n"
     << "    \"host_net_info\": [\n"
     << "      {\n"
     << "        \"host_ip\": \"" << host_ip << "\",\n"
     << "        \"cmd_data_port\": 56000,\n"
     << "        \"push_msg_port\": 0,\n"
     << "        \"point_data_port\": 57000,\n"
     << "        \"imu_data_port\": 58000,\n"
     << "        \"log_data_port\": 59000\n"
     << "      }\n"
     << "    ]\n"
     << "  }\n"
     << "}\n";
  return os.str();
}

}  // namespace

CaptureSession::CaptureSession(const CaptureOptions& options)
    : options_(options), lidar_ip_filter_(IpToNetworkOrder(options.lidar_ip)) {
  points_.reserve(1u << 20);  // ~27 MB, avoids most reallocations for short captures
}

CaptureSession::~CaptureSession() { Shutdown(); }

bool CaptureSession::GenerateConfig(std::string* path, std::string* error) const {
  std::error_code ec;
  const std::filesystem::path dir = std::filesystem::temp_directory_path(ec);
  if (ec) {
    *error = "cannot resolve the temporary directory: " + ec.message();
    return false;
  }
  const std::string unique =
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  const std::filesystem::path file = dir / ("livox_capture_" + unique + ".json");

  std::ofstream out(file, std::ios::binary | std::ios::trunc);
  if (!out) {
    *error = "cannot write the generated SDK config " + file.string();
    return false;
  }
  const std::string json = BuildConfigJson(options_.host_ip);
  out.write(json.data(), static_cast<std::streamsize>(json.size()));
  out.close();
  if (!out) {
    *error = "cannot write the generated SDK config " + file.string();
    return false;
  }

  if (options_.verbose) {
    std::printf("[config] generated SDK config %s\n%s", file.string().c_str(), json.c_str());
    std::fflush(stdout);
  }
  *path = file.string();
  return true;
}

bool CaptureSession::Init(std::string* error) {
  std::string config_path = options_.config_path;
  bool generated = false;
  if (config_path.empty()) {
    if (!GenerateConfig(&config_path, error)) {
      return false;
    }
    generated = true;
  }

  const bool ok = LivoxLidarSdkInit(config_path.c_str());
  if (generated) {
    // The SDK has fully parsed the file at this point.
    std::error_code ec;
    std::filesystem::remove(config_path, ec);
  }

  if (!ok) {
    *error = "LivoxLidarSdkInit() failed for config '" + config_path +
             "'. The Livox SDK binds its UDP sockets to --host-ip, so that address "
             "must be assigned to a local NIC (check 'ipconfig'), and no other "
             "process may already own the Livox UDP ports (56000/57000/58000/59000).";
    return false;
  }

  // Callbacks must be installed after LivoxLidarSdkInit(): DataHandler::Init()
  // resets them during SDK startup.
  SetLivoxLidarPointCloudCallBack(&PointCloudCallback, this);
  SetLivoxLidarInfoChangeCallback(&LidarInfoChangeCallback, this);
  sdk_initialized_ = true;
  return true;
}

void CaptureSession::Shutdown() {
  if (!sdk_initialized_) {
    return;
  }
  sdk_initialized_ = false;
  LivoxLidarSdkUninit();
}

uint64_t CaptureSession::KeptPoints() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_.kept_points;
}

uint64_t CaptureSession::Frames() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_.frames;
}

bool CaptureSession::LidarSeen() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_.lidar_seen;
}

bool CaptureSession::CaptureStarted() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return capture_started_;
}

std::chrono::steady_clock::time_point CaptureSession::CaptureStart() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return capture_start_;
}

std::chrono::steady_clock::time_point CaptureSession::LastPacketTime() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_packet_;
}

void CaptureSession::Snapshot(std::vector<PcdPoint>* points, CaptureStats* stats) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (points != nullptr) {
    *points = std::move(points_);
    points_.clear();
  }
  if (stats != nullptr) {
    *stats = stats_;
  }
}

void CaptureSession::FinalizeFrames() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (has_frame_) {
    stats_.points_per_frame.push_back(frame_points_);
    has_frame_ = false;
    frame_points_ = 0;
  }
}

void CaptureSession::OnLidarInfoChange(uint32_t handle, const char* sn, const char* lidar_ip,
                                       uint8_t dev_type) {
  std::string ip_text = (lidar_ip != nullptr) ? lidar_ip : "";
  if (ip_text.empty()) {
    ip_text = NetworkOrderToIp(handle);
  }

  bool first_seen = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stats_.lidar_seen) {
      first_seen = true;
      stats_.lidar_seen = true;
    }
    stats_.sn = (sn != nullptr) ? sn : "";
    stats_.lidar_ip = ip_text;
    stats_.dev_type = dev_type;
  }

  if (first_seen) {
    const bool accepted = (lidar_ip_filter_ == 0 || handle == lidar_ip_filter_);
    std::printf("[lidar] online: sn=%s ip=%s dev_type=%u handle=0x%08X%s\n",
                (sn != nullptr) ? sn : "?", ip_text.c_str(), static_cast<unsigned>(dev_type),
                handle, accepted ? "" : " (data ignored: --lidar-ip filter)");
    std::fflush(stdout);
  }
}

bool CaptureSession::AddPointLocked(float x, float y, float z, float intensity, uint16_t tag,
                                    uint64_t point_ts_ns) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    ++stats_.invalid_points;
    return false;
  }
  // LiDAR reports "no return" as the origin.
  if (x == 0.0f && y == 0.0f && z == 0.0f) {
    ++stats_.invalid_points;
    return false;
  }

  const double distance = std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y +
                                    static_cast<double>(z) * z);
  if (distance < options_.min_range_m ||
      (options_.max_range_m > 0.0 && distance > options_.max_range_m)) {
    ++stats_.filtered_points;
    return false;
  }

  if (!has_origin_) {
    has_origin_ = true;
    origin_stamp_ns_ = point_ts_ns;
  }
  // point_ts_ns is LiDAR time; the local clock only drives the capture duration.
  const double t =
      static_cast<double>(static_cast<int64_t>(point_ts_ns - origin_stamp_ns_)) / 1.0e9;

  PcdPoint point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = intensity;
  point.tag = tag;
  point.t = t;
  points_.push_back(point);

  if (!stats_.has_distance) {
    stats_.has_distance = true;
    stats_.min_distance_m = distance;
    stats_.max_distance_m = distance;
    stats_.t_min_s = t;
    stats_.t_max_s = t;
  } else {
    if (distance < stats_.min_distance_m) {
      stats_.min_distance_m = distance;
    }
    if (distance > stats_.max_distance_m) {
      stats_.max_distance_m = distance;
    }
    if (t < stats_.t_min_s) {
      stats_.t_min_s = t;
    }
    if (t > stats_.t_max_s) {
      stats_.t_max_s = t;
    }
  }

  ++stats_.kept_points;
  ++frame_points_;
  return true;
}

void CaptureSession::OnPointCloudPacket(uint32_t handle, uint8_t dev_type, uint8_t data_type,
                                        const uint8_t* payload, uint32_t dot_num, uint64_t stamp_ns,
                                        uint64_t point_interval_ns, uint8_t time_type,
                                        uint8_t frame_count) {
  if (payload == nullptr || dot_num == 0) {
    return;
  }
  if (lidar_ip_filter_ != 0 && handle != lidar_ip_filter_) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.dropped_other_lidar;
    return;
  }

  // The SDK delivers point cloud packets on its own worker thread.
  std::lock_guard<std::mutex> lock(mutex_);

  last_packet_ = std::chrono::steady_clock::now();
  if (!capture_started_) {
    capture_started_ = true;
    capture_start_ = last_packet_;
  }
  ++stats_.packets;
  stats_.time_type = static_cast<int>(time_type);
  if (stats_.dev_type == 0) {
    stats_.dev_type = dev_type;
  }

  // frame_cnt changes when the LiDAR moves on to the next frame.
  if (!has_frame_) {
    has_frame_ = true;
    last_frame_count_ = frame_count;
    frame_points_ = 0;
    ++stats_.frames;
  } else if (frame_count != last_frame_count_) {
    stats_.points_per_frame.push_back(frame_points_);
    if (options_.verbose) {
      std::printf("[frame] #%llu: %llu points (kept)\n",
                  static_cast<unsigned long long>(stats_.frames),
                  static_cast<unsigned long long>(frame_points_));
      std::fflush(stdout);
    }
    frame_points_ = 0;
    last_frame_count_ = frame_count;
    ++stats_.frames;
  }

  switch (data_type) {
    case kLivoxLidarCartesianCoordinateHighData: {
      // int32 millimetres + uint8 reflectivity/tag (HAP default output).
      const auto* p = reinterpret_cast<const LivoxLidarCartesianHighRawPoint*>(payload);
      for (uint32_t i = 0; i < dot_num; ++i) {
        AddPointLocked(MillimetresToMetres(p[i].x), MillimetresToMetres(p[i].y),
                       MillimetresToMetres(p[i].z), static_cast<float>(p[i].reflectivity),
                       static_cast<uint16_t>(p[i].tag),
                       stamp_ns + static_cast<uint64_t>(i) * point_interval_ns);
      }
      break;
    }
    case kLivoxLidarCartesianCoordinateLowData: {
      // int16 centimetres.
      const auto* p = reinterpret_cast<const LivoxLidarCartesianLowRawPoint*>(payload);
      for (uint32_t i = 0; i < dot_num; ++i) {
        AddPointLocked(CentimetresToMetres(p[i].x), CentimetresToMetres(p[i].y),
                       CentimetresToMetres(p[i].z), static_cast<float>(p[i].reflectivity),
                       static_cast<uint16_t>(p[i].tag),
                       stamp_ns + static_cast<uint64_t>(i) * point_interval_ns);
      }
      break;
    }
    case kLivoxLidarDoubleEchoData: {
      // Each entry holds a first and a second echo; both are emitted as points.
      const auto* p = reinterpret_cast<const LivoxLidarDoubleEchoRawPoint*>(payload);
      for (uint32_t i = 0; i < dot_num; ++i) {
        const uint64_t point_ts = stamp_ns + static_cast<uint64_t>(i) * point_interval_ns;
        AddPointLocked(MillimetresToMetres(p[i].x1), MillimetresToMetres(p[i].y1),
                       MillimetresToMetres(p[i].z1), static_cast<float>(p[i].reflectivity1),
                       static_cast<uint16_t>(p[i].tag1), point_ts);
        AddPointLocked(MillimetresToMetres(p[i].x2), MillimetresToMetres(p[i].y2),
                       MillimetresToMetres(p[i].z2), static_cast<float>(p[i].reflectivity2),
                       static_cast<uint16_t>(p[i].tag2), point_ts);
      }
      break;
    }
    case kLivoxLidarSphericalCoordinateData: {
      // depth in mm, theta/phi in 0.01 degree (standard Livox spherical layout).
      const auto* p = reinterpret_cast<const LivoxLidarSpherPoint*>(payload);
      for (uint32_t i = 0; i < dot_num; ++i) {
        const double theta = static_cast<double>(p[i].theta) * 0.01 * kPi / 180.0;
        const double phi = static_cast<double>(p[i].phi) * 0.01 * kPi / 180.0;
        const double depth_m = static_cast<double>(p[i].depth) * kMillimetreToMetre;
        const double x = depth_m * std::sin(theta) * std::cos(phi);
        const double y = depth_m * std::sin(theta) * std::sin(phi);
        const double z = depth_m * std::cos(theta);
        AddPointLocked(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z),
                       static_cast<float>(p[i].reflectivity), static_cast<uint16_t>(p[i].tag),
                       stamp_ns + static_cast<uint64_t>(i) * point_interval_ns);
      }
      break;
    }
    default:
      ++stats_.unsupported_packets;
      break;
  }
}
