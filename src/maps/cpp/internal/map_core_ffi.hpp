#pragma once

#include "lingtu/maps/cloud.hpp"
#include "lingtu_map_core.h"

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace lingtu::maps::internal {

[[noreturn]] inline void ThrowMapCoreError(std::int32_t code = lt_map_last_error_code()) {
  const char* msg = lt_map_last_error();
  switch (code) {
    case LT_MAP_ERR_INVALID_ARG:
    case LT_MAP_ERR_NULL_PTR:
      throw std::invalid_argument(msg);
    case LT_MAP_ERR_OUT_OF_RANGE:
      throw std::out_of_range(msg);
    case LT_MAP_ERR_OVERFLOW:
      throw std::overflow_error(msg);
    case LT_MAP_ERR_CAPACITY:
      throw std::length_error(msg);
    default:
      throw std::runtime_error(msg);
  }
}

inline LtMapCloudView ToMapCoreCloudView(
    const PointCloudView& cloud,
    const DoubleArrayView* precise_xyz = nullptr) noexcept {
  LtMapCloudView view{};
  view.point_count = cloud.point_count;
  switch (cloud.layout) {
    case CloudLayout::kXyzF32Interleaved:
      view.layout = LT_MAP_CLOUD_XYZ_F32_INTERLEAVED;
      break;
    case CloudLayout::kXyziF32Interleaved:
      view.layout = LT_MAP_CLOUD_XYZI_F32_INTERLEAVED;
      break;
    case CloudLayout::kXyzF32SoA:
      view.layout = LT_MAP_CLOUD_XYZ_F32_SOA;
      break;
    case CloudLayout::kXyziF32SoA:
      view.layout = LT_MAP_CLOUD_XYZI_F32_SOA;
      break;
  }
  view.interleaved = cloud.interleaved.data;
  view.interleaved_len = cloud.interleaved.size;
  view.x = cloud.x.data;
  view.x_len = cloud.x.size;
  view.y = cloud.y.data;
  view.y_len = cloud.y.size;
  view.z = cloud.z.data;
  view.z_len = cloud.z.size;
  if (precise_xyz != nullptr) {
    view.precise_xyz = precise_xyz->data;
    view.precise_xyz_len = precise_xyz->size;
  }
  return view;
}

inline std::string TakeRustBytesString(LtMapBytesHandle* raw) {
  std::unique_ptr<LtMapBytesHandle, decltype(&lt_map_bytes_destroy)> guard(
      raw, &lt_map_bytes_destroy);
  if (!guard) {
    ThrowMapCoreError();
  }
  const auto* ptr = reinterpret_cast<const char*>(lt_map_bytes_data(guard.get()));
  const std::size_t len = lt_map_bytes_len(guard.get());
  return (ptr == nullptr || len == 0U) ? std::string{} : std::string(ptr, len);
}

}  // namespace lingtu::maps::internal
