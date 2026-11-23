#include "localization/map_optimization/map.hpp"

#include <stdexcept>
#include <system_error>

namespace lingtu::localization::map_optimization {
namespace {

bool path_is_regular_file(const std::filesystem::path& path) {
  std::error_code ec;
  return std::filesystem::is_regular_file(path, ec);
}

bool path_is_directory(const std::filesystem::path& path) {
  std::error_code ec;
  return std::filesystem::is_directory(path, ec);
}

std::size_t count_pcd_patches(const std::filesystem::path& patches_dir) {
  std::error_code ec;
  std::size_t count = 0;
  for (const auto& entry : std::filesystem::directory_iterator(patches_dir, ec)) {
    if (ec) {
      return 0;
    }
    if (entry.is_regular_file(ec) && entry.path().extension() == ".pcd") {
      ++count;
    }
  }
  return count;
}

}  // namespace

Map files(
    const std::filesystem::path& map_dir,
    const std::filesystem::path& output_dir) {
  Map artifacts;
  artifacts.map_dir = map_dir;
  artifacts.map_pcd = map_dir / "map.pcd";
  artifacts.poses_txt = map_dir / "poses.txt";
  artifacts.patches_dir = map_dir / "patches";
  artifacts.patch_bundle_manifest = map_dir / "patch_bundle.manifest";
  artifacts.output_dir = output_dir.empty() ? map_dir : output_dir;
  return artifacts;
}

Result check(const Map& map) {
  Result result;

  if (!path_is_directory(map.map_dir)) {
    result.code = "map_dir_missing";
    result.message = "map directory does not exist";
    return result;
  }
  if (!path_is_regular_file(map.map_pcd)) {
    result.code = "map_pcd_missing";
    result.message = "map.pcd does not exist";
    return result;
  }
  if (!path_is_regular_file(map.poses_txt)) {
    result.code = "poses_txt_missing";
    result.message = "poses.txt does not exist";
    return result;
  }
  if (!path_is_directory(map.patches_dir)) {
    result.code = "patches_dir_missing";
    result.message = "patches directory does not exist";
    return result;
  }

  result.patch_count = count_pcd_patches(map.patches_dir);
  if (result.patch_count == 0) {
    result.code = "patches_empty";
    result.message = "patches directory has no .pcd patches";
    return result;
  }

  result.ok = true;
  result.code = "ready";
  result.message = "native map artifacts are ready";
  return result;
}

namespace detail {

std::string json_escape(const std::string& value) {
  std::string out;
  out.reserve(value.size());
  for (char c : value) {
    switch (c) {
      case '\\':
        out += "\\\\";
        break;
      case '"':
        out += "\\\"";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        out.push_back(c);
        break;
    }
  }
  return out;
}

bool path_is_within(const std::filesystem::path& candidate,
                    const std::filesystem::path& directory) {
  std::error_code ec;
  const auto child = std::filesystem::weakly_canonical(candidate, ec).lexically_normal();
  if (ec) {
    throw std::runtime_error("failed to normalize path " + candidate.string() + ": " +
                             ec.message());
  }
  const auto parent = std::filesystem::weakly_canonical(directory, ec).lexically_normal();
  if (ec) {
    throw std::runtime_error("failed to normalize path " + directory.string() + ": " +
                             ec.message());
  }
  auto child_it = child.begin();
  for (auto parent_it = parent.begin(); parent_it != parent.end(); ++parent_it, ++child_it) {
    if (child_it == child.end() || *child_it != *parent_it) {
      return false;
    }
  }
  return true;
}

}  // namespace detail

}  // namespace lingtu::localization::map_optimization
