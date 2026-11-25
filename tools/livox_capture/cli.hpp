// Command line interface for livox_capture.
#ifndef LIVOX_CAPTURE_CLI_HPP_
#define LIVOX_CAPTURE_CLI_HPP_

#include <cstdint>
#include <string>

// Everything the capture session needs, filled by ParseCommandLine().
struct CaptureOptions {
  // Local NIC address that the LiDAR sends point cloud data to.
  std::string host_ip;
  // Optional LiDAR address filter, empty means "accept any LiDAR".
  std::string lidar_ip;
  // Output PCD path.
  std::string out_path;
  // Optional user supplied Livox SDK2 JSON config, empty means "generate one".
  std::string config_path;

  double duration_s = 0.0;    // 0 = not used
  uint64_t frame_limit = 0;   // 0 = not used
  double min_range_m = 0.5;
  double max_range_m = 0.0;   // 0 = no upper limit
  double connect_timeout_s = 10.0;
  double idle_timeout_s = 5.0;
  bool verbose = false;
};

enum class CliResult {
  kRun,    // arguments are valid, run the capture
  kHelp,   // --help/-h was requested
  kError,  // arguments are invalid, see the returned error text
};

CliResult ParseCommandLine(int argc, char** argv, CaptureOptions* options, std::string* error);

void PrintUsage(const char* exe_name);

// Strict dotted-quad check (no host names, no CIDR suffixes).
bool IsValidIpv4(const std::string& text);

#endif  // LIVOX_CAPTURE_CLI_HPP_
