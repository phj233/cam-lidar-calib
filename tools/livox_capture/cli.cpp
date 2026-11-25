#include "cli.hpp"

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

// Returns the value that follows an option, either from "--opt=value" (already
// split by the caller) or from the next argv entry.
bool TakeValue(int argc, char** argv, int* index, std::string* value,
               const std::string& name, std::string* error) {
  if (!value->empty()) {
    return true;
  }
  if (*index + 1 >= argc) {
    *error = "option " + name + " requires a value";
    return false;
  }
  ++(*index);
  *value = argv[*index];
  return true;
}

bool ParseDouble(const std::string& text, const std::string& name, double* out, std::string* error) {
  if (text.empty()) {
    *error = "option " + name + " requires a number";
    return false;
  }
  char* end = nullptr;
  errno = 0;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || errno == ERANGE || !std::isfinite(value)) {
    *error = "option " + name + " expects a number, got '" + text + "'";
    return false;
  }
  *out = value;
  return true;
}

bool ParseUnsigned(const std::string& text, const std::string& name, uint64_t* out, std::string* error) {
  if (text.empty()) {
    *error = "option " + name + " requires a number";
    return false;
  }
  char* end = nullptr;
  errno = 0;
  const unsigned long long value = std::strtoull(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0' || errno == ERANGE) {
    *error = "option " + name + " expects a non-negative integer, got '" + text + "'";
    return false;
  }
  *out = static_cast<uint64_t>(value);
  return true;
}

}  // namespace

bool IsValidIpv4(const std::string& text) {
  int part = 0;
  int digits = 0;
  int value = 0;
  for (size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (c == '.') {
      if (digits == 0 || part == 3) {
        return false;
      }
      ++part;
      digits = 0;
      value = 0;
      continue;
    }
    if (!std::isdigit(static_cast<unsigned char>(c))) {
      return false;
    }
    if (digits >= 3) {
      return false;
    }
    value = value * 10 + (c - '0');
    ++digits;
    if (value > 255) {
      return false;
    }
  }
  return part == 3 && digits > 0;
}

void PrintUsage(const char* exe_name) {
  const char* name = (exe_name != nullptr && exe_name[0] != '\0') ? exe_name : "livox_capture";
  std::printf(
      "livox_capture - accumulate Livox LiDAR point cloud data into a binary PCD file\n"
      "\n"
      "Usage:\n"
      "  %s --host-ip <ip> (--duration <sec> | --frames <n>) --out <file.pcd> [options]\n"
      "\n"
      "Required:\n"
      "  --host-ip <ip>         Local NIC address the LiDAR sends data to, e.g. 192.168.1.50\n"
      "  --duration <sec>       Capture this many seconds (clock starts at the first point)\n"
      "  --frames <n>           Stop after n point cloud frames (instead of --duration)\n"
      "  --out <file.pcd>       Output file, PCD v0.7 binary\n"
      "\n"
      "Options:\n"
      "  --lidar-ip <ip>        Keep only data from this LiDAR, e.g. 192.168.1.99\n"
      "  --min-range <m>        Drop points closer than this range in meters (default 0.5)\n"
      "  --max-range <m>        Drop points farther than this range in meters (default 0 = off)\n"
      "  --config <file.json>   Use an existing Livox SDK2 config instead of a generated one\n"
      "  --connect-timeout <s>  Give up when no LiDAR is discovered within s seconds (default 10)\n"
      "  --idle-timeout <s>     Give up when no point cloud packet arrives for s seconds (default 5)\n"
      "  --verbose              Print per-frame detail while capturing\n"
      "  -h, --help             Show this help and exit\n"
      "\n"
      "Exit codes:\n"
      "  0  captured and wrote the PCD file (also when stopped early with Ctrl+C)\n"
      "  1  invalid command line\n"
      "  2  Livox SDK initialization failed\n"
      "  3  no LiDAR discovered before the connect timeout\n"
      "  4  no point cloud data received\n"
      "  5  failed to write the PCD file\n"
      "\n"
      "PCD fields (binary, 26 bytes per point):\n"
      "  x, y, z    float32  meters, LiDAR frame (SDK RAW data is mm and is scaled here)\n"
      "  intensity  float32  0..255 reflectivity\n"
      "  tag        uint16   raw LiDAR tag, passed through unchanged\n"
      "  t          float64  seconds since the first captured point, from LiDAR timestamps\n"
      "\n"
      "Examples:\n"
      "  %s --host-ip 192.168.1.50 --duration 2.0 --out cloud.pcd\n"
      "  %s --host-ip 192.168.1.50 --frames 20 --out cloud.pcd --lidar-ip 192.168.1.99 --verbose\n",
      name, name, name);
}

CliResult ParseCommandLine(int argc, char** argv, CaptureOptions* options, std::string* error) {
  if (options == nullptr || error == nullptr) {
    return CliResult::kError;
  }
  error->clear();

  bool has_duration = false;
  bool has_frames = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help" || arg == "-?" || arg == "/?") {
      return CliResult::kHelp;
    }
    if (arg.rfind("--", 0) != 0) {
      *error = "unexpected argument '" + arg + "' (options start with --)";
      return CliResult::kError;
    }

    std::string name = arg;
    std::string value;
    const size_t eq = arg.find('=');
    const bool inline_value = (eq != std::string::npos);
    if (inline_value) {
      name = arg.substr(0, eq);
      value = arg.substr(eq + 1);
    }

    if (name == "--verbose") {
      options->verbose = true;
      continue;
    }

    if (name != "--host-ip" && name != "--lidar-ip" && name != "--out" && name != "--config" &&
        name != "--duration" && name != "--frames" && name != "--min-range" &&
        name != "--max-range" && name != "--connect-timeout" && name != "--idle-timeout") {
      *error = "unknown option '" + name + "'";
      return CliResult::kError;
    }

    // With "--opt=value" the value is already split off (and may legitimately be
    // empty, e.g. "--host-ip=", which validation rejects further down). Only a
    // bare "--opt" consumes the next argument.
    if (!inline_value && !TakeValue(argc, argv, &i, &value, name, error)) {
      return CliResult::kError;
    }

    if (name == "--host-ip") {
      options->host_ip = value;
    } else if (name == "--lidar-ip") {
      options->lidar_ip = value;
    } else if (name == "--out") {
      options->out_path = value;
    } else if (name == "--config") {
      options->config_path = value;
    } else if (name == "--duration") {
      if (!ParseDouble(value, name, &options->duration_s, error)) {
        return CliResult::kError;
      }
      has_duration = true;
    } else if (name == "--frames") {
      if (!ParseUnsigned(value, name, &options->frame_limit, error)) {
        return CliResult::kError;
      }
      has_frames = true;
    } else if (name == "--min-range") {
      if (!ParseDouble(value, name, &options->min_range_m, error)) {
        return CliResult::kError;
      }
    } else if (name == "--max-range") {
      if (!ParseDouble(value, name, &options->max_range_m, error)) {
        return CliResult::kError;
      }
    } else if (name == "--connect-timeout") {
      if (!ParseDouble(value, name, &options->connect_timeout_s, error)) {
        return CliResult::kError;
      }
    } else if (name == "--idle-timeout") {
      if (!ParseDouble(value, name, &options->idle_timeout_s, error)) {
        return CliResult::kError;
      }
    }
  }

  if (options->host_ip.empty()) {
    *error = "--host-ip is required";
    return CliResult::kError;
  }
  if (!IsValidIpv4(options->host_ip)) {
    *error = "--host-ip '" + options->host_ip + "' is not a valid IPv4 address";
    return CliResult::kError;
  }
  if (!options->lidar_ip.empty() && !IsValidIpv4(options->lidar_ip)) {
    *error = "--lidar-ip '" + options->lidar_ip + "' is not a valid IPv4 address";
    return CliResult::kError;
  }
  if (options->out_path.empty()) {
    *error = "--out is required";
    return CliResult::kError;
  }
  if (!has_duration && !has_frames) {
    *error = "one of --duration or --frames is required";
    return CliResult::kError;
  }
  if (has_duration && options->duration_s <= 0.0) {
    *error = "--duration must be greater than 0";
    return CliResult::kError;
  }
  if (has_frames && options->frame_limit == 0) {
    *error = "--frames must be at least 1";
    return CliResult::kError;
  }
  if (options->min_range_m < 0.0) {
    *error = "--min-range must not be negative";
    return CliResult::kError;
  }
  if (options->max_range_m < 0.0) {
    *error = "--max-range must not be negative";
    return CliResult::kError;
  }
  if (options->max_range_m > 0.0 && options->max_range_m < options->min_range_m) {
    *error = "--max-range must be greater than or equal to --min-range";
    return CliResult::kError;
  }
  if (options->connect_timeout_s <= 0.0) {
    *error = "--connect-timeout must be greater than 0";
    return CliResult::kError;
  }
  if (options->idle_timeout_s <= 0.0) {
    *error = "--idle-timeout must be greater than 0";
    return CliResult::kError;
  }
  if (!options->config_path.empty()) {
    std::FILE* probe = std::fopen(options->config_path.c_str(), "rb");
    if (probe == nullptr) {
      *error = "--config '" + options->config_path + "' cannot be opened";
      return CliResult::kError;
    }
    std::fclose(probe);
  }

  return CliResult::kRun;
}
