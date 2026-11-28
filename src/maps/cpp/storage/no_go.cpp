#include "lingtu/maps/no_go.hpp"

#include "../internal/map_core_ffi.hpp"
#include "lingtu_map_core.h"

#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace lingtu::maps {
namespace {

LtMapNoGoRegionInput ToRsInput(const NoGoRegion& region) noexcept {
  LtMapNoGoRegionInput input{};
  input.id = region.id.data();
  input.id_len = region.id.size();
  input.label = region.label.data();
  input.label_len = region.label.size();
  input.kind = region.kind.data();
  input.kind_len = region.kind.size();
  for (int axis = 0; axis < 3; ++axis) {
    input.min[axis] = region.min[axis];
    input.max[axis] = region.max[axis];
  }
  return input;
}

}  // namespace

void ValidateNoGoRegion(const NoGoRegion& region) {
  const LtMapNoGoRegionInput input = ToRsInput(region);
  if (lt_map_no_go_validate(&input) != LT_MAP_OK) {
    throw std::invalid_argument(lt_map_last_error());
  }
}

std::vector<NoGoRegion> ReadNoGoRegions(const std::filesystem::path& map_dir) {
  const auto path = map_dir / kNoGoFilename;
  if (!std::filesystem::exists(path)) return {};
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot read no_go.json");
  const std::string text{std::istreambuf_iterator<char>(file), {}};
  std::unique_ptr<LtMapNoGoListHandle, decltype(&lt_map_no_go_list_destroy)> list(
      lt_map_no_go_parse_json(text.data(), text.size()),
      &lt_map_no_go_list_destroy);
  if (!list) {
    const int32_t code = lt_map_last_error_code();
    const char* msg = lt_map_last_error();
    if (code == LT_MAP_ERR_INVALID_ARG || code == LT_MAP_ERR_FORMAT) {
      throw std::invalid_argument(msg);
    }
    throw std::runtime_error(msg);
  }
  const std::size_t count = lt_map_no_go_list_count(list.get());
  std::vector<NoGoRegion> regions;
  regions.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    LtMapNoGoRegionInput entry{};
    if (lt_map_no_go_list_get(list.get(), i, &entry) != LT_MAP_OK) {
      throw std::runtime_error(lt_map_last_error());
    }
    NoGoRegion region;
    if (entry.id != nullptr) region.id.assign(entry.id, entry.id_len);
    if (entry.label != nullptr) region.label.assign(entry.label, entry.label_len);
    if (entry.kind != nullptr) region.kind.assign(entry.kind, entry.kind_len);
    for (int axis = 0; axis < 3; ++axis) {
      region.min[axis] = entry.min[axis];
      region.max[axis] = entry.max[axis];
    }
    regions.push_back(std::move(region));
  }
  return regions;
}

std::string NoGoRegionsJson(const std::vector<NoGoRegion>& regions) {
  std::vector<LtMapNoGoRegionInput> inputs;
  inputs.reserve(regions.size());
  for (const auto& region : regions) {
    inputs.push_back(ToRsInput(region));
  }
  return internal::TakeRustBytesString(
      lt_map_no_go_to_json(inputs.empty() ? nullptr : inputs.data(), inputs.size()));
}

}  // namespace lingtu::maps
