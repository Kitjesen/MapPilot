#pragma once

#include <cstddef>
#include <filesystem>
#include <string>

namespace lingtu::localization::map_optimization {

struct Map {
  std::filesystem::path map_dir;
  std::filesystem::path map_pcd;
  std::filesystem::path poses_txt;
  std::filesystem::path patches_dir;
  std::filesystem::path patch_bundle_manifest;
  std::filesystem::path output_dir;
};

struct Result {
  bool ok = false;
  std::string code;
  std::string message;
  std::size_t patch_count = 0;
  std::size_t pose_count = 0;
  std::size_t factor_count = 0;
  std::size_t iterations = 0;
  bool changed = false;
  std::filesystem::path report_path;
};

Map files(
    const std::filesystem::path& map_dir,
    const std::filesystem::path& output_dir = {});

Result check(const Map& map);

namespace detail {

std::string json_escape(const std::string& value);

bool path_is_within(const std::filesystem::path& candidate,
                    const std::filesystem::path& directory);

}  // namespace detail

}  // namespace lingtu::localization::map_optimization
