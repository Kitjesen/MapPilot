#pragma once

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "camera_record.hpp"

namespace lingtu::drivers::camera::transform {

inline int normalizeRotation(int degrees) {
  const int normalized = ((degrees % 360) + 360) % 360;
  if (normalized != 0 && normalized != 90 && normalized != 180 && normalized != 270) {
    throw std::invalid_argument("Unsupported camera rotation degrees: " + std::to_string(degrees));
  }
  return normalized;
}

inline std::uint8_t clampU8(int value) noexcept {
  return static_cast<std::uint8_t>(std::clamp(value, 0, 255));
}

inline void rotateIntrinsics(record::RecordHeader& header, int rotate_deg) {
  const int rot = normalizeRotation(rotate_deg);
  if (rot == 0) {
    return;
  }
  const std::uint32_t w = header.width;
  const std::uint32_t h = header.height;
  const double fx = header.fx;
  const double fy = header.fy;
  const double cx = header.cx;
  const double cy = header.cy;
  const double p1 = header.dist_p1;
  const double p2 = header.dist_p2;

  if (rot == 180) {
    header.cx = w > 0 ? static_cast<double>(w - 1u) - cx : cx;
    header.cy = h > 0 ? static_cast<double>(h - 1u) - cy : cy;
    header.dist_p1 = -p1;
    header.dist_p2 = -p2;
    return;
  }
  header.width = h;
  header.height = w;
  header.fx = fy;
  header.fy = fx;
  if (rot == 90) {
    header.cx = h > 0 ? static_cast<double>(h - 1u) - cy : cy;
    header.cy = cx;
    header.dist_p1 = -p2;
    header.dist_p2 = p1;
    return;
  }
  // rot == 270
  header.cx = cy;
  header.cy = w > 0 ? static_cast<double>(w - 1u) - cx : cx;
  header.dist_p1 = p2;
  header.dist_p2 = -p1;
}

inline void mapSrcCoords(
    std::uint32_t dst_x,
    std::uint32_t dst_y,
    std::uint32_t src_w,
    std::uint32_t src_h,
    int rot,
    std::uint32_t& src_x,
    std::uint32_t& src_y) noexcept {
  switch (rot) {
    case 90:
      src_x = dst_y;
      src_y = src_h - 1u - dst_x;
      break;
    case 180:
      src_x = src_w - 1u - dst_x;
      src_y = src_h - 1u - dst_y;
      break;
    case 270:
      src_x = src_w - 1u - dst_y;
      src_y = dst_x;
      break;
    default:
      src_x = dst_x;
      src_y = dst_y;
      break;
  }
}

inline void rotateRgbOrBgr(
    const std::uint8_t* src,
    std::uint32_t width,
    std::uint32_t height,
    int rotate_deg,
    std::vector<std::uint8_t>& out,
    std::uint32_t& out_width,
    std::uint32_t& out_height) {
  const int rot = normalizeRotation(rotate_deg);
  const std::size_t bytes = static_cast<std::size_t>(width) * height * 3u;
  if (rot == 0) {
    out_width = width;
    out_height = height;
    out.assign(src, src + bytes);
    return;
  }
  out_width = (rot == 90 || rot == 270) ? height : width;
  out_height = (rot == 90 || rot == 270) ? width : height;
  out.resize(bytes);
  for (std::uint32_t y = 0; y < out_height; ++y) {
    for (std::uint32_t x = 0; x < out_width; ++x) {
      std::uint32_t sx = 0, sy = 0;
      mapSrcCoords(x, y, width, height, rot, sx, sy);
      const std::size_t si = (static_cast<std::size_t>(sy) * width + sx) * 3u;
      const std::size_t di = (static_cast<std::size_t>(y) * out_width + x) * 3u;
      out[di] = src[si];
      out[di + 1] = src[si + 1];
      out[di + 2] = src[si + 2];
    }
  }
}

inline void rotateDepthU16(
    const std::uint8_t* src_bytes,
    std::uint32_t width,
    std::uint32_t height,
    int rotate_deg,
    std::vector<std::uint8_t>& out,
    std::uint32_t& out_width,
    std::uint32_t& out_height) {
  const int rot = normalizeRotation(rotate_deg);
  const std::size_t bytes = static_cast<std::size_t>(width) * height * sizeof(std::uint16_t);
  if (rot == 0) {
    out_width = width;
    out_height = height;
    out.assign(src_bytes, src_bytes + bytes);
    return;
  }
  out_width = (rot == 90 || rot == 270) ? height : width;
  out_height = (rot == 90 || rot == 270) ? width : height;
  out.resize(bytes);
  const auto* src = reinterpret_cast<const std::uint16_t*>(src_bytes);
  auto* dst = reinterpret_cast<std::uint16_t*>(out.data());
  if (rot == 180) {
    const std::size_t count = static_cast<std::size_t>(width) * height;
    for (std::size_t i = 0; i < count; ++i) {
      dst[i] = src[count - 1u - i];
    }
    return;
  }
  for (std::uint32_t y = 0; y < out_height; ++y) {
    for (std::uint32_t x = 0; x < out_width; ++x) {
      std::uint32_t sx = 0, sy = 0;
      mapSrcCoords(x, y, width, height, rot, sx, sy);
      dst[static_cast<std::size_t>(y) * out_width + x] =
          src[static_cast<std::size_t>(sy) * width + sx];
    }
  }
}

// Convert packed RGB8/BGR8 directly into rotated upright NV12 (BT.601 studio range)
// in one pass without creating an intermediate rotated RGB buffer.
inline void packedColorToNv12(
    const std::uint8_t* src,
    std::uint32_t width,
    std::uint32_t height,
    bool is_bgr,
    int rotate_deg,
    std::vector<std::uint8_t>& out_nv12,
    std::uint32_t& out_width,
    std::uint32_t& out_height) {
  const int rot = normalizeRotation(rotate_deg);
  if ((width & 1u) != 0 || (height & 1u) != 0) {
    throw std::invalid_argument("NV12 requires even frame dimensions");
  }
  out_width = (rot == 90 || rot == 270) ? height : width;
  out_height = (rot == 90 || rot == 270) ? width : height;
  const std::size_t y_bytes = static_cast<std::size_t>(out_width) * out_height;
  out_nv12.resize(y_bytes + y_bytes / 2u);
  auto* dst_y = out_nv12.data();
  auto* dst_uv = dst_y + y_bytes;

  const int r_off = is_bgr ? 2 : 0;
  const int b_off = is_bgr ? 0 : 2;

  for (std::uint32_t dy = 0; dy < out_height; dy += 2u) {
    for (std::uint32_t dx = 0; dx < out_width; dx += 2u) {
      int sum_r = 0;
      int sum_g = 0;
      int sum_b = 0;
      for (std::uint32_t oy = 0; oy < 2u; ++oy) {
        for (std::uint32_t ox = 0; ox < 2u; ++ox) {
          std::uint32_t sx = 0, sy = 0;
          mapSrcCoords(dx + ox, dy + oy, width, height, rot, sx, sy);
          const auto* px = src + (static_cast<std::size_t>(sy) * width + sx) * 3u;
          const int r = px[r_off];
          const int g = px[1];
          const int b = px[b_off];
          const int y_val = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
          dst_y[static_cast<std::size_t>(dy + oy) * out_width + (dx + ox)] = clampU8(y_val);
          sum_r += r;
          sum_g += g;
          sum_b += b;
        }
      }
      const int ar = (sum_r + 2) >> 2;
      const int ag = (sum_g + 2) >> 2;
      const int ab = (sum_b + 2) >> 2;
      const int u_val = ((-38 * ar - 74 * ag + 112 * ab + 128) >> 8) + 128;
      const int v_val = ((112 * ar - 94 * ag - 18 * ab + 128) >> 8) + 128;
      const std::size_t uv_idx = (static_cast<std::size_t>(dy / 2u) * out_width) + dx;
      dst_uv[uv_idx] = clampU8(u_val);
      dst_uv[uv_idx + 1] = clampU8(v_val);
    }
  }
}

// Rotate packed NV12 while preserving [U, V] byte pairs as one chroma sample.
inline void rotateNv12(
    const std::uint8_t* src,
    std::uint32_t width,
    std::uint32_t height,
    int rotate_deg,
    std::vector<std::uint8_t>& out_nv12,
    std::uint32_t& out_width,
    std::uint32_t& out_height) {
  const int rot = normalizeRotation(rotate_deg);
  if ((width & 1u) != 0 || (height & 1u) != 0) {
    throw std::invalid_argument("NV12 requires even frame dimensions");
  }
  const std::size_t y_bytes = static_cast<std::size_t>(width) * height;
  if (rot == 0) {
    out_width = width;
    out_height = height;
    out_nv12.assign(src, src + y_bytes + y_bytes / 2u);
    return;
  }
  out_width = (rot == 90 || rot == 270) ? height : width;
  out_height = (rot == 90 || rot == 270) ? width : height;
  out_nv12.resize(y_bytes + y_bytes / 2u);

  auto* dst_y = out_nv12.data();
  const auto* src_uv = reinterpret_cast<const std::uint16_t*>(src + y_bytes);
  auto* dst_uv = reinterpret_cast<std::uint16_t*>(dst_y + y_bytes);

  if (rot == 180) {
    for (std::size_t i = 0; i < y_bytes; ++i) {
      dst_y[i] = src[y_bytes - 1u - i];
    }
    const std::size_t uv_pairs = y_bytes / 4u;
    for (std::size_t i = 0; i < uv_pairs; ++i) {
      dst_uv[i] = src_uv[uv_pairs - 1u - i];
    }
    return;
  }

  for (std::uint32_t dy = 0; dy < out_height; ++dy) {
    for (std::uint32_t dx = 0; dx < out_width; ++dx) {
      std::uint32_t sx = 0, sy = 0;
      mapSrcCoords(dx, dy, width, height, rot, sx, sy);
      dst_y[static_cast<std::size_t>(dy) * out_width + dx] =
          src[static_cast<std::size_t>(sy) * width + sx];
    }
  }
  const std::uint32_t src_uv_w = width / 2u;
  const std::uint32_t src_uv_h = height / 2u;
  const std::uint32_t dst_uv_w = out_width / 2u;
  const std::uint32_t dst_uv_h = out_height / 2u;
  for (std::uint32_t dy = 0; dy < dst_uv_h; ++dy) {
    for (std::uint32_t dx = 0; dx < dst_uv_w; ++dx) {
      std::uint32_t sx = 0, sy = 0;
      mapSrcCoords(dx, dy, src_uv_w, src_uv_h, rot, sx, sy);
      dst_uv[static_cast<std::size_t>(dy) * dst_uv_w + dx] =
          src_uv[static_cast<std::size_t>(sy) * src_uv_w + sx];
    }
  }
}

}  // namespace lingtu::drivers::camera::transform
