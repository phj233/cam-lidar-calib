#include "pcd_writer.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>

namespace {
constexpr size_t kWriteChunkPoints = 16384;
}  // namespace

bool WritePcdBinary(const std::string& path,
                    const std::vector<PcdPoint>& points,
                    std::string* error) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out) {
    if (error != nullptr) {
      *error = "cannot open '" + path + "' for writing";
    }
    return false;
  }

  const size_t count = points.size();
  std::ostringstream header;
  header << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\n"
         << "FIELDS x y z intensity tag t\n"
         << "SIZE 4 4 4 4 2 8\n"
         << "TYPE F F F F U F\n"
         << "COUNT 1 1 1 1 1 1\n"
         << "WIDTH " << count << "\n"
         << "HEIGHT 1\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << count << "\n"
         << "DATA binary\n";
  const std::string header_text = header.str();
  out.write(header_text.data(), static_cast<std::streamsize>(header_text.size()));

  for (size_t offset = 0; offset < count; offset += kWriteChunkPoints) {
    const size_t n = std::min(kWriteChunkPoints, count - offset);
    out.write(reinterpret_cast<const char*>(points.data() + offset),
              static_cast<std::streamsize>(n * sizeof(PcdPoint)));
    if (!out) {
      break;
    }
  }

  out.flush();
  const bool ok = static_cast<bool>(out);
  out.close();
  if (!ok) {
    if (error != nullptr) {
      *error = "failed while writing '" + path + "'";
    }
    return false;
  }
  return true;
}
