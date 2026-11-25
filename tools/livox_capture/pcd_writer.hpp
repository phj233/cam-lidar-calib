// Minimal binary PCD writer (no PCL dependency).
#ifndef LIVOX_CAPTURE_PCD_WRITER_HPP_
#define LIVOX_CAPTURE_PCD_WRITER_HPP_

#include <cstdint>
#include <string>
#include <vector>

// One on-disk PCD record, layout must stay in sync with PcdFieldHeader().
//
//   FIELDS x y z intensity tag t
//   SIZE   4 4 4 4         2   8
//   TYPE   F F F F         U   F
//   COUNT  1 1 1 1         1   1
#pragma pack(push, 1)
struct PcdPoint {
  float x = 0.0f;          // meters
  float y = 0.0f;          // meters
  float z = 0.0f;          // meters
  float intensity = 0.0f;  // 0..255
  uint16_t tag = 0;        // raw LiDAR tag, passed through
  double t = 0.0;          // seconds since the first captured point
};
#pragma pack(pop)

static_assert(sizeof(PcdPoint) == 26, "PcdPoint must match the PCD SIZE/TYPE/COUNT lines");

// Writes an ASCII header followed by the raw little-endian point records.
bool WritePcdBinary(const std::string& path,
                    const std::vector<PcdPoint>& points,
                    std::string* error);

#endif  // LIVOX_CAPTURE_PCD_WRITER_HPP_
