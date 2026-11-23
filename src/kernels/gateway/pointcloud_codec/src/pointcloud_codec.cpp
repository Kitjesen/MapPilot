#define LINGTU_POINTCLOUD_CODEC_BUILD

#include "lingtu/pointcloud_codec.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <new>

namespace {

constexpr std::uint8_t kVersion = 1;
constexpr std::uint8_t kVersionV2 = 2;
constexpr std::uint8_t kFlagHasColor = 0x01;
constexpr std::uint8_t kMaxStreamCode = 3;
constexpr std::size_t kHeaderSize = 28;
constexpr std::size_t kV2HeaderBaseSize = 48;

void write_u16(std::uint8_t* dst, std::uint16_t value) {
  dst[0] = static_cast<std::uint8_t>(value & 0xff);
  dst[1] = static_cast<std::uint8_t>((value >> 8) & 0xff);
}

void write_u32(std::uint8_t* dst, std::uint32_t value) {
  dst[0] = static_cast<std::uint8_t>(value & 0xff);
  dst[1] = static_cast<std::uint8_t>((value >> 8) & 0xff);
  dst[2] = static_cast<std::uint8_t>((value >> 16) & 0xff);
  dst[3] = static_cast<std::uint8_t>((value >> 24) & 0xff);
}

void write_u64(std::uint8_t* dst, std::uint64_t value) {
  for (int i = 0; i < 8; ++i) {
    dst[i] = static_cast<std::uint8_t>((value >> (i * 8)) & 0xffU);
  }
}

void write_f32(std::uint8_t* dst, float value) {
  static_assert(sizeof(float) == 4);
  std::uint32_t raw = 0;
  std::memcpy(&raw, &value, sizeof(float));
  write_u32(dst, raw);
}

void write_f64(std::uint8_t* dst, double value) {
  static_assert(sizeof(double) == 8);
  std::uint64_t raw = 0;
  std::memcpy(&raw, &value, sizeof(double));
  write_u64(dst, raw);
}

std::int16_t quantize(float value) {
  const float rounded = std::nearbyint(value);
  const float clipped = std::clamp(
      rounded,
      static_cast<float>(std::numeric_limits<std::int16_t>::min()),
      static_cast<float>(std::numeric_limits<std::int16_t>::max()));
  return static_cast<std::int16_t>(clipped);
}

void write_i16(std::uint8_t* dst, std::int16_t value) {
  const auto raw = static_cast<std::uint16_t>(value);
  write_u16(dst, raw);
}

void write_header(
    std::uint8_t* dst,
    std::uint8_t flags,
    std::uint32_t count,
    float scale,
    float ox,
    float oy,
    float oz) {
  dst[0] = 'P';
  dst[1] = 'C';
  dst[2] = 'L';
  dst[3] = 'D';
  dst[4] = kVersion;
  dst[5] = flags;
  write_u16(dst + 6, 0);
  write_u32(dst + 8, count);
  write_f32(dst + 12, scale);
  write_f32(dst + 16, ox);
  write_f32(dst + 20, oy);
  write_f32(dst + 24, oz);
}

void write_v2_header(
    std::uint8_t* dst,
    std::uint8_t flags,
    std::uint16_t header_size,
    std::uint32_t count,
    float scale,
    float ox,
    float oy,
    float oz,
    std::uint32_t epoch,
    std::uint32_t sequence,
    double stamp_s,
    std::uint8_t stream_code,
    const char* frame_id,
    std::uint8_t frame_id_len) {
  dst[0] = 'P';
  dst[1] = 'C';
  dst[2] = 'L';
  dst[3] = 'D';
  dst[4] = kVersionV2;
  dst[5] = flags;
  write_u16(dst + 6, header_size);
  write_u32(dst + 8, count);
  write_f32(dst + 12, scale);
  write_f32(dst + 16, ox);
  write_f32(dst + 20, oy);
  write_f32(dst + 24, oz);
  write_u32(dst + 28, epoch);
  write_u32(dst + 32, sequence);
  write_f64(dst + 36, stamp_s);
  dst[44] = stream_code;
  dst[45] = frame_id_len;
  write_u16(dst + 46, 0);
  if (frame_id_len > 0) {
    std::memcpy(dst + kV2HeaderBaseSize, frame_id, frame_id_len);
  }
  if ((frame_id_len & 1U) != 0U) {
    dst[kV2HeaderBaseSize + frame_id_len] = 0;
  }
}

}  // namespace

extern "C" int lingtu_encode_pointcloud_v1(
    const float* xyz,
    std::uint32_t count,
    float scale,
    const std::uint8_t* colors,
    std::uint8_t has_colors,
    std::uint8_t** out,
    std::size_t* out_len) {
  if (out == nullptr || out_len == nullptr) {
    return -1;
  }
  *out = nullptr;
  *out_len = 0;

  if (count > 0 && xyz == nullptr) {
    return -2;
  }
  if (!(scale > 0.0f) || !std::isfinite(scale)) {
    return -3;
  }

  const bool with_colors = count > 0 && has_colors != 0 && colors != nullptr;
  const std::size_t bytes_per_pt =
      3U * (sizeof(std::int16_t) + (with_colors ? sizeof(std::uint8_t) : 0U));
  if (static_cast<std::size_t>(count) >
      (std::numeric_limits<std::size_t>::max() - kHeaderSize) / bytes_per_pt) {
    return -4;
  }
  const std::size_t total_len = kHeaderSize + static_cast<std::size_t>(count) * bytes_per_pt;

  auto* result = new (std::nothrow) std::uint8_t[total_len];
  if (result == nullptr) {
    return -4;
  }

  if (count == 0) {
    write_header(result, 0, 0, 1.0f, 0.0f, 0.0f, 0.0f);
  } else {
    float ox = xyz[0];
    float oy = xyz[1];
    float oz = xyz[2];
    for (std::uint32_t i = 1; i < count; ++i) {
      const std::size_t base = static_cast<std::size_t>(i) * 3U;
      ox = std::min(ox, xyz[base]);
      oy = std::min(oy, xyz[base + 1U]);
      oz = std::min(oz, xyz[base + 2U]);
    }

    const std::uint8_t flags = with_colors ? kFlagHasColor : 0;
    write_header(result, flags, count, scale, ox, oy, oz);

    std::uint8_t* pos = result + kHeaderSize;
    for (std::uint32_t i = 0; i < count; ++i) {
      const std::size_t base = static_cast<std::size_t>(i) * 3U;
      const float x = (xyz[base] - ox) / scale;
      const float y = (xyz[base + 1U] - oy) / scale;
      const float z = (xyz[base + 2U] - oz) / scale;
      write_i16(pos + (base + 0U) * sizeof(std::int16_t), quantize(x));
      write_i16(pos + (base + 1U) * sizeof(std::int16_t), quantize(y));
      write_i16(pos + (base + 2U) * sizeof(std::int16_t), quantize(z));
    }

    if (with_colors) {
      const std::size_t color_offset =
          kHeaderSize + static_cast<std::size_t>(count) * 3U * sizeof(std::int16_t);
      std::memcpy(result + color_offset, colors, static_cast<std::size_t>(count) * 3U);
    }
  }

  *out = result;
  *out_len = total_len;
  return 0;
}

extern "C" int lingtu_encode_pointcloud_v2(
    const float* xyz,
    std::uint32_t count,
    double scale,
    const std::uint8_t* colors,
    std::uint8_t has_colors,
    const char* frame_id,
    std::uint8_t frame_id_len,
    std::uint32_t epoch,
    std::uint32_t sequence,
    double stamp_s,
    std::uint8_t stream_code,
    std::uint8_t** out,
    std::size_t* out_len) {
  if (out == nullptr || out_len == nullptr) {
    return -1;
  }
  *out = nullptr;
  *out_len = 0;

  if ((count > 0 && xyz == nullptr) || (frame_id_len > 0 && frame_id == nullptr)) {
    return -2;
  }
  if (!(scale > 0.0) || !std::isfinite(scale) || !std::isfinite(stamp_s) ||
      stream_code > kMaxStreamCode) {
    return -3;
  }

  const std::size_t pad = static_cast<std::size_t>(frame_id_len & 1U);
  const std::size_t header_size = kV2HeaderBaseSize + static_cast<std::size_t>(frame_id_len) + pad;
  const bool with_colors = count > 0 && has_colors != 0 && colors != nullptr;
  const std::size_t bytes_per_pt =
      3U * (sizeof(std::int16_t) + (with_colors ? sizeof(std::uint8_t) : 0U));
  if (static_cast<std::size_t>(count) >
      (std::numeric_limits<std::size_t>::max() - header_size) / bytes_per_pt) {
    return -4;
  }
  const std::size_t total_len = header_size + static_cast<std::size_t>(count) * bytes_per_pt;

  if (count == 0) {
    auto* result = new (std::nothrow) std::uint8_t[total_len];
    if (result == nullptr) {
      return -4;
    }
    write_v2_header(
        result,
        0,
        static_cast<std::uint16_t>(header_size),
        0,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        epoch,
        sequence,
        stamp_s,
        stream_code,
        frame_id,
        frame_id_len);
    *out = result;
    *out_len = total_len;
    return 0;
  }

  float min_x = xyz[0];
  float max_x = xyz[0];
  float min_y = xyz[1];
  float max_y = xyz[1];
  float min_z = xyz[2];
  float max_z = xyz[2];
  if (!std::isfinite(min_x) || !std::isfinite(min_y) || !std::isfinite(min_z)) {
    return -5;
  }
  for (std::uint32_t i = 1; i < count; ++i) {
    const std::size_t base = static_cast<std::size_t>(i) * 3U;
    const float x = xyz[base];
    const float y = xyz[base + 1U];
    const float z = xyz[base + 2U];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      return -5;
    }
    if (x < min_x) min_x = x;
    if (x > max_x) max_x = x;
    if (y < min_y) min_y = y;
    if (y > max_y) max_y = y;
    if (z < min_z) min_z = z;
    if (z > max_z) max_z = z;
  }

  // Mirror Python float64 center-origin and adaptive-scale math for byte-identical wire output.
  const double bmin_x = static_cast<double>(min_x);
  const double bmin_y = static_cast<double>(min_y);
  const double bmin_z = static_cast<double>(min_z);
  const double hx = (static_cast<double>(max_x) - bmin_x) * 0.5;
  const double hy = (static_cast<double>(max_y) - bmin_y) * 0.5;
  const double hz = (static_cast<double>(max_z) - bmin_z) * 0.5;
  const double ox = bmin_x + hx;
  const double oy = bmin_y + hy;
  const double oz = bmin_z + hz;
  const double half_extent = std::max(hx, std::max(hy, hz));
  const double effective_scale = std::max(scale, half_extent / 32766.0);

  auto* result = new (std::nothrow) std::uint8_t[total_len];
  if (result == nullptr) {
    return -4;
  }

  const std::uint8_t flags = with_colors ? kFlagHasColor : 0;
  write_v2_header(
      result,
      flags,
      static_cast<std::uint16_t>(header_size),
      count,
      static_cast<float>(effective_scale),
      static_cast<float>(ox),
      static_cast<float>(oy),
      static_cast<float>(oz),
      epoch,
      sequence,
      stamp_s,
      stream_code,
      frame_id,
      frame_id_len);

  std::uint8_t* pos = result + header_size;
  for (std::uint32_t i = 0; i < count; ++i) {
    const std::size_t base = static_cast<std::size_t>(i) * 3U;
    const double qx = std::rint((static_cast<double>(xyz[base]) - ox) / effective_scale);
    const double qy = std::rint((static_cast<double>(xyz[base + 1U]) - oy) / effective_scale);
    const double qz = std::rint((static_cast<double>(xyz[base + 2U]) - oz) / effective_scale);
    if (!(qx >= -32768.0 && qx <= 32767.0 && qy >= -32768.0 && qy <= 32767.0 &&
          qz >= -32768.0 && qz <= 32767.0)) {
      delete[] result;
      return -6;
    }
    write_i16(pos + (base + 0U) * sizeof(std::int16_t), static_cast<std::int16_t>(qx));
    write_i16(pos + (base + 1U) * sizeof(std::int16_t), static_cast<std::int16_t>(qy));
    write_i16(pos + (base + 2U) * sizeof(std::int16_t), static_cast<std::int16_t>(qz));
  }

  if (with_colors) {
    const std::size_t color_offset =
        header_size + static_cast<std::size_t>(count) * 3U * sizeof(std::int16_t);
    std::memcpy(result + color_offset, colors, static_cast<std::size_t>(count) * 3U);
  }

  *out = result;
  *out_len = total_len;
  return 0;
}

extern "C" void lingtu_free_buffer(std::uint8_t* ptr) {
  delete[] ptr;
}
