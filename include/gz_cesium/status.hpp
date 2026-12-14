// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <filesystem>
#include <fstream>
#include <string_view>

namespace gz_cesium {
// Readers may be polling the previous snapshot. Publish only after flush
// and close succeed, including when the configured name has no directory.
inline void writeStatus(const std::filesystem::path& target, std::string_view json) {
  if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path());
  auto temporary = target;
  temporary += ".tmp";
  std::ofstream output;
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output.open(temporary);
  output << json;
  if (json.empty() || json.back() != '\n') output << '\n';
  output.close();
  std::filesystem::rename(temporary, target);
}
}  // namespace gz_cesium
