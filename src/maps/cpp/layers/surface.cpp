// Copyright 2025 Dimensional Inc.
// Adapted in 2026 for LingTu; Apache-2.0. See src/maps/SURFACE_NOTICE.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <utility>

#include <octomap/OcTree.h>

#include "lingtu/maps/legacy/ground_surface.hpp"
#include "lingtu/maps/layers/surface.hpp"
#include "lingtu/maps/io/binary.hpp"

namespace lingtu::maps::layers {
namespace {
int block(int cell) { return cell >= 0 ? cell / 8 : (cell + 1) / 8 - 1; }

struct EdtScratch {
  std::vector<std::int64_t> row_sq;
  std::vector<std::int64_t> dist_sq;
  std::vector<int> features;
  std::vector<int> v;
  std::vector<double> z;
};

// Exact 2D separable squared Euclidean distance transform from `rim` over the
// local bounding box [ox, ox+rw) x [oy, oy+rh). Populates dist_sq for all
// interior hole coordinates ry in [1, rh-2], rx in [1, rw-2].
void ComputeExactRimDistSq(
    const std::vector<std::array<int, 2>>& rim,
    int ox,
    int oy,
    int rw,
    int rh,
    EdtScratch& scratch) {
  const std::size_t area = static_cast<std::size_t>(rw) * static_cast<std::size_t>(rh);
  const std::int64_t inf =
      static_cast<std::int64_t>(rw) * rw + static_cast<std::int64_t>(rh) * rh + 1LL;
  scratch.row_sq.assign(area, inf);
  scratch.dist_sq.assign(area, inf);
  for (const auto& q : rim) {
    const std::size_t rx = static_cast<std::size_t>(q[0] - ox);
    const std::size_t ry = static_cast<std::size_t>(q[1] - oy);
    scratch.row_sq[ry * static_cast<std::size_t>(rw) + rx] = 0LL;
  }
  for (int ry = 0; ry < rh; ++ry) {
    auto* row = scratch.row_sq.data() + static_cast<std::size_t>(ry) * static_cast<std::size_t>(rw);
    int last = -1;
    for (int rx = 0; rx < rw; ++rx) {
      if (row[rx] == 0LL) {
        last = rx;
      } else if (last >= 0) {
        const std::int64_t dx = static_cast<std::int64_t>(rx - last);
        row[rx] = dx * dx;
      }
    }
    last = -1;
    for (int rx = rw - 1; rx >= 0; --rx) {
      if (row[rx] == 0LL) {
        last = rx;
      } else if (last >= 0) {
        const std::int64_t dx = static_cast<std::int64_t>(last - rx);
        const std::int64_t d2 = dx * dx;
        if (d2 < row[rx]) row[rx] = d2;
      }
    }
  }
  if (scratch.v.size() < static_cast<std::size_t>(rh)) {
    scratch.v.resize(static_cast<std::size_t>(rh));
  }
  if (scratch.z.size() < static_cast<std::size_t>(rh) + 1U) {
    scratch.z.resize(static_cast<std::size_t>(rh) + 1U);
  }
  constexpr double kPosInf = std::numeric_limits<double>::infinity();
  for (int rx = 1; rx < rw - 1; ++rx) {
    scratch.features.clear();
    for (int ry = 0; ry < rh; ++ry) {
      if (scratch.row_sq[static_cast<std::size_t>(ry) * static_cast<std::size_t>(rw) +
                         static_cast<std::size_t>(rx)] < inf) {
        scratch.features.push_back(ry);
      }
    }
    if (scratch.features.empty()) continue;
    int* v = scratch.v.data();
    double* z = scratch.z.data();
    int k = 0;
    v[0] = scratch.features[0];
    z[0] = -kPosInf;
    z[1] = kPosInf;
    for (std::size_t qi = 1U; qi < scratch.features.size(); ++qi) {
      const int q = scratch.features[qi];
      const std::int64_t fq =
          scratch.row_sq[static_cast<std::size_t>(q) * static_cast<std::size_t>(rw) +
                         static_cast<std::size_t>(rx)];
      double s = 0.0;
      for (;;) {
        const int vk = v[k];
        const std::int64_t fvk =
            scratch.row_sq[static_cast<std::size_t>(vk) * static_cast<std::size_t>(rw) +
                           static_cast<std::size_t>(rx)];
        s = static_cast<double>(fq - fvk) / (2.0 * static_cast<double>(q - vk)) +
            0.5 * static_cast<double>(q + vk);
        if (s <= z[k] && k > 0) {
          --k;
        } else {
          break;
        }
      }
      ++k;
      v[k] = q;
      z[k] = s;
      z[k + 1] = kPosInf;
    }
    k = 0;
    for (int ry = 1; ry < rh - 1; ++ry) {
      const double dry = static_cast<double>(ry);
      while (z[k + 1] < dry) ++k;
      const int vk = v[k];
      const std::int64_t dy = static_cast<std::int64_t>(ry - vk);
      scratch.dist_sq[static_cast<std::size_t>(ry) * static_cast<std::size_t>(rw) +
                      static_cast<std::size_t>(rx)] =
          dy * dy +
          scratch.row_sq[static_cast<std::size_t>(vk) * static_cast<std::size_t>(rw) +
                         static_cast<std::size_t>(rx)];
    }
  }
}

std::int64_t DirectMinRimDistSq(
    const std::array<int, 2>& p,
    const std::vector<std::array<int, 2>>& rim) {
  std::int64_t best = std::numeric_limits<std::int64_t>::max();
  for (const auto& q : rim) {
    const std::int64_t dx = static_cast<std::int64_t>(p[0] - q[0]);
    const std::int64_t dy = static_cast<std::int64_t>(p[1] - q[1]);
    const std::int64_t d2 = dx * dx + dy * dy;
    if (d2 < best) best = d2;
  }
  return best;
}
}  // namespace

void SurfaceIndex::write(BinaryWriter& out) const {
  out.value(resolution_);
  out.value<std::uint64_t>(observed_surfaces_);out.value<std::uint64_t>(inferred_surfaces_);
  out.value<std::uint64_t>(stats_.bounded_holes);out.value<std::uint64_t>(stats_.filled_holes);
  out.value<std::uint64_t>(stats_.free_rejected);
  for(const auto* columns : {&occupied_,&inferred_}) {
    out.value<std::uint64_t>(columns->size());
    for(const auto& [key,levels]:*columns) {
      out.value<std::int32_t>(key.x);out.value<std::int32_t>(key.y);out.vector(levels);
    }
  }
  out.value<std::uint64_t>(blocks_.size());
  for(const auto& [key,levels]:blocks_) {
    out.value<std::int32_t>(key.x);out.value<std::int32_t>(key.y);
    out.value<std::uint64_t>(levels.size());
    for(const auto& level:levels){out.value<std::int32_t>(level.z);out.value(level.xy);}
  }
}

std::shared_ptr<SurfaceIndex> SurfaceIndex::read(BinaryReader& in) {
  static_assert(sizeof(int)==sizeof(std::int32_t));
  auto result=std::shared_ptr<SurfaceIndex>(new SurfaceIndex);
  result->resolution_=in.value<double>();
  if(!std::isfinite(result->resolution_) || result->resolution_<=0)
    throw std::runtime_error("invalid prepared surface resolution");
  result->observed_surfaces_=in.value<std::uint64_t>();result->inferred_surfaces_=in.value<std::uint64_t>();
  result->stats_.bounded_holes=in.value<std::uint64_t>();result->stats_.filled_holes=in.value<std::uint64_t>();
  result->stats_.free_rejected=in.value<std::uint64_t>();
  for(auto* columns : {&result->occupied_,&result->inferred_}) {
    const auto count=in.count(16);columns->reserve(count);
    for(std::size_t i=0;i<count;++i) {
      const auto x=in.value<std::int32_t>(),y=in.value<std::int32_t>();
      auto levels=in.vector<int>();
      if(!std::is_sorted(levels.begin(),levels.end()) ||
          !columns->emplace(SurfaceCell{x,y,0},std::move(levels)).second)
        throw std::runtime_error("invalid prepared surface columns");
    }
  }
  const auto blocks=in.count(16);result->blocks_.reserve(blocks);
  for(std::size_t i=0;i<blocks;++i) {
    const auto x=in.value<std::int32_t>(),y=in.value<std::int32_t>();
    const auto count=in.count(12);
    std::vector<OccupiedLevel> levels;levels.reserve(count);
    for(std::size_t j=0;j<count;++j) {
      const auto z=in.value<std::int32_t>();const auto xy=in.value<std::uint64_t>();
      if(!levels.empty() && z<=levels.back().z)throw std::runtime_error("invalid prepared occupancy levels");
      levels.push_back({z,xy});
    }
    if(!result->blocks_.emplace(SurfaceCell{x,y,0},std::move(levels)).second)
      throw std::runtime_error("duplicate prepared occupancy block");
  }
  return result;
}

bool SurfaceIndex::regionOccupied(int min_x, int min_y, int max_x, int max_y, int min_z, int max_z) const {
  for (int x=block(min_x); x<=block(max_x); ++x) for (int y=block(min_y); y<=block(max_y); ++y) {
    const auto column=blocks_.find({x,y,0});
    if (column==blocks_.end()) continue;
    const auto &levels=column->second;
    auto it=std::lower_bound(levels.begin(),levels.end(),min_z,
        [](const OccupiedLevel &level,int z){return level.z<z;});
    if (it==levels.end() || it->z>max_z) continue;
    const int x0=std::max(min_x-x*8,0),x1=std::min(max_x-x*8,7);
    const int y0=std::max(min_y-y*8,0),y1=std::min(max_y-y*8,7);
    const auto row=((std::uint64_t{1}<<(x1-x0+1))-1)<<x0;
    std::uint64_t mask=0;
    for(int row_y=y0;row_y<=y1;++row_y)mask|=row<<(8*row_y);
    for(;it!=levels.end() && it->z<=max_z;++it)
      if(it->xy&mask)return true;
  }
  return false;
}

std::optional<int> SurfaceIndex::below(int x, int y, int z) const {
  const auto column = occupied_.find({x,y,0});
  if (column == occupied_.end()) return {};
  const auto &levels = column->second;
  auto it = std::lower_bound(levels.begin(), levels.end(), z);
  return it == levels.begin() ? std::optional<int>{} : *--it;
}

bool SurfaceIndex::occupied(int x, int y, int minimum_z, int maximum_z) const {
  const auto column = occupied_.find({x,y,0});
  if (column == occupied_.end()) return false;
  const auto &levels = column->second;
  const auto it = std::lower_bound(levels.begin(), levels.end(), minimum_z);
  return it != levels.end() && *it <= maximum_z;
}

bool SurfaceIndex::inferred(int x, int y, int minimum_z, int maximum_z) const {
  const auto column = inferred_.find({x,y,0});
  if (column == inferred_.end()) return false;
  const auto &levels = column->second;
  const auto it = std::lower_bound(levels.begin(), levels.end(), minimum_z);
  return it != levels.end() && *it <= maximum_z;
}

bool SurfaceIndex::headroomFree(int x, int y, int z, int height) const {
  return !occupied(x,y,z+1,z+height);
}

std::vector<SurfaceCell> SurfaceIndex::surfaces(double headroom) const {
  const int clearance=static_cast<int>(std::ceil(headroom/resolution_));
  std::vector<SurfaceCell> points;
  for (const auto &[xy,levels] : occupied_)
    for (std::size_t i=0; i<levels.size(); ++i)
      if (i+1==levels.size() || levels[i+1]-levels[i]>clearance)
        points.push_back({xy.x,xy.y,levels[i]});
  for (const auto &[xy,levels] : inferred_)
    for (int z : levels) points.push_back({xy.x,xy.y,z});
  std::sort(points.begin(),points.end(),[](const auto &a,const auto &b) {
    return std::array<int,3>{a.x,a.y,a.z}<std::array<int,3>{b.x,b.y,b.z};
  });
  points.erase(std::unique(points.begin(),points.end()),points.end());
  return points;
}

std::optional<double> SurfaceIndex::height(const std::array<double, 3>& expected, double tolerance) const {
  const int x=static_cast<int>(std::floor(expected[0]/resolution_));
  const int y=static_cast<int>(std::floor(expected[1]/resolution_));
  const int low=static_cast<int>(std::floor((expected[2]-tolerance)/resolution_))-1;
  const int high=static_cast<int>(std::floor((expected[2]+tolerance)/resolution_));
  std::optional<double> result;
  for (const auto* columns : {&occupied_, &inferred_}) {
    const auto column=columns->find({x,y,0});
    if (column==columns->end()) continue;
    const auto& levels=column->second;
    for (auto it=std::lower_bound(levels.begin(),levels.end(),low); it!=levels.end() && *it<=high; ++it) {
      // Ground is an exposed surface; body clearance remains a separate collision query.
      const auto next=std::next(it);
      if (columns==&occupied_ && next!=levels.end() && *next==*it+1) continue;
      const double z=std::clamp(expected[2],*it*resolution_,(*it+1)*resolution_);
      if (std::abs(z-expected[2])>tolerance+1e-7) continue;
      if (z==expected[2]) return z;
      if (!result || std::abs(z-expected[2])<std::abs(*result-expected[2])) result=z;
    }
  }
  return result;
}

std::vector<SurfaceCell> SurfaceIndex::inferredPoints() const {
  std::vector<SurfaceCell> points;
  points.reserve(inferred_surfaces_);
  for (const auto& [xy, levels] : inferred_)
    for (int z : levels) points.push_back({xy.x, xy.y, z});
  std::sort(points.begin(), points.end(), [](const auto& a, const auto& b) {
    return std::array<int,3>{a.x,a.y,a.z} < std::array<int,3>{b.x,b.y,b.z};
  });
  return points;
}

SurfaceIndex::SurfaceIndex(const octomap::OcTree& tree, double headroom, double radius,
                           double max_hole_area_m2, double max_slope) {
  const double resolution = tree.getResolution();
  resolution_ = resolution;
  for (auto it = tree.begin_leafs(); it != tree.end_leafs(); ++it) {
    if (!tree.isNodeOccupied(*it)) continue;
    const int span = static_cast<int>(std::lround(it.getSize() / resolution));
    const int x0 = static_cast<int>(std::lround((it.getX() - .5 * it.getSize()) / resolution));
    const int y0 = static_cast<int>(std::lround((it.getY() - .5 * it.getSize()) / resolution));
    const int z0 = static_cast<int>(std::lround((it.getZ() - .5 * it.getSize()) / resolution));
    if (span == 1) {
      occupied_[{x0, y0, 0}].push_back(z0);
    } else {
      for (int x = x0; x < x0 + span; ++x)
        for (int y = y0; y < y0 + span; ++y) {
          auto& column = occupied_[{x, y, 0}];
          for (int z = z0; z < z0 + span; ++z) column.push_back(z);
        }
    }
  }
  const int clearance = static_cast<int>(std::ceil(headroom / resolution));
  std::map<int, std::vector<SurfaceCell>> observed;
  for (auto& [key, column] : occupied_) {
    std::sort(column.begin(), column.end());
    column.erase(std::unique(column.begin(), column.end()), column.end());
    const int bx = block(key.x), by = block(key.y);
    const auto xy = std::uint64_t{1} << ((key.y - by * 8) * 8 + key.x - bx * 8);
    auto& levels = blocks_[{bx, by, 0}];
    for (std::size_t i = 0; i < column.size(); ++i) {
      levels.push_back({column[i], xy});
      if (i + 1 == column.size() || column[i + 1] - column[i] > clearance) {
        observed[column[i]].push_back({key.x, key.y, column[i]});
        ++observed_surfaces_;
      }
    }
  }
  for (auto& [key, levels] : blocks_) {
    std::sort(levels.begin(), levels.end(), [](const auto& a, const auto& b) { return a.z < b.z; });
    std::size_t size = 0;
    for (const auto level : levels) {
      if (size && levels[size - 1].z == level.z) levels[size - 1].xy |= level.xy;
      else levels[size++] = level;
    }
    levels.resize(size);
  }
  if (radius <= 0 || max_hole_area_m2 <= 0 || observed.empty()) return;

  struct ObservedBand {
    int z{0};
    int min_x{0};
    int max_x{0};
    int min_y{0};
    int max_y{0};
    std::vector<SurfaceCell> cells;
  };
  std::vector<ObservedBand> bands;
  bands.reserve(observed.size());
  for (auto& [bz, cells] : observed) {
    if (cells.empty()) continue;
    int min_x = cells.front().x, max_x = min_x;
    int min_y = cells.front().y, max_y = min_y;
    for (const auto& p : cells) {
      min_x = std::min(min_x, p.x);
      max_x = std::max(max_x, p.x);
      min_y = std::min(min_y, p.y);
      max_y = std::max(max_y, p.y);
    }
    bands.push_back({bz, min_x, max_x, min_y, max_y, std::move(cells)});
  }
  if (bands.empty()) return;

  const int band = static_cast<int>(std::ceil(radius * max_slope / resolution)) + 1;
  const std::size_t max_cells = static_cast<std::size_t>(
      std::floor(max_hole_area_m2 / (resolution * resolution) + 1e-7));
  const std::array<std::array<int, 2>, 4> directions{{{{-1, 0}}, {{1, 0}}, {{0, -1}}, {{0, 1}}}};

  // Merge active [z - band, z + band] intervals clamped to observed range so
  // empty vertical gaps between floors are never scanned.
  const std::int64_t z_first = bands.front().z;
  const std::int64_t z_last = bands.back().z;
  std::vector<std::pair<int, int>> active_intervals;
  active_intervals.reserve(bands.size());
  for (const auto& b : bands) {
    const int lo_z = static_cast<int>(std::max(z_first, static_cast<std::int64_t>(b.z) - band));
    const int hi_z = static_cast<int>(std::min(z_last, static_cast<std::int64_t>(b.z) + band));
    if (!active_intervals.empty() && lo_z <= active_intervals.back().second + 1) {
      active_intervals.back().second = std::max(active_intervals.back().second, hi_z);
    } else {
      active_intervals.emplace_back(lo_z, hi_z);
    }
  }

  std::vector<int> grid_val;
  std::vector<std::uint32_t> grid_gen;
  std::vector<std::uint32_t> visited_gen;
  std::vector<std::uint32_t> rim_gen;
  std::uint32_t slice_gen = 0U;
  std::uint32_t hole_gen = 0U;
  std::vector<std::array<int, 2>> hole;
  std::vector<std::array<int, 2>> rim;
  std::vector<ground_detail::Point> boundary;
  EdtScratch edt_scratch;

  // Each expected Z selects its nearest observed sheet, preserving stacked surfaces.
  std::size_t lo = 0U, hi = 0U;
  for (const auto& [interval_start, interval_end] : active_intervals) {
    for (int z = interval_start; z <= interval_end; ++z) {
      while (lo < bands.size() && bands[lo].z < z - band) ++lo;
      if (hi < lo) hi = lo;
      while (hi < bands.size() && bands[hi].z <= z + band) ++hi;
      if (lo >= hi) continue;

      const int min_sz = bands[lo].z;
      const int max_sz = bands[hi - 1U].z;
      // Every closed hole cell lies between two rim cells with |q.z - plane.At| <= 0.6*res,
      // so fitted levels can only fall in [min_sz - 1, max_sz + 1], and equal-Z samples
      // yield a constant plane at min_sz.
      if (min_sz == max_sz && z != min_sz) continue;
      if (z < min_sz - 1 || z > max_sz + 1) continue;

      int min_x = bands[lo].min_x, max_x = bands[lo].max_x;
      int min_y = bands[lo].min_y, max_y = bands[lo].max_y;
      for (std::size_t bi = lo + 1U; bi < hi; ++bi) {
        min_x = std::min(min_x, bands[bi].min_x);
        max_x = std::max(max_x, bands[bi].max_x);
        min_y = std::min(min_y, bands[bi].min_y);
        max_y = std::max(max_y, bands[bi].max_y);
      }
      --min_x;
      --min_y;
      ++max_x;
      ++max_y;
      const int cols = max_x - min_x + 1, rows = max_y - min_y + 1;
      const std::size_t grid_size = static_cast<std::size_t>(cols) * static_cast<std::size_t>(rows);
      const auto index = [&](int x, int y) {
        return static_cast<std::size_t>(y) * static_cast<std::size_t>(cols) +
               static_cast<std::size_t>(x);
      };

      if (grid_val.size() < grid_size) {
        grid_val.resize(grid_size, 0);
        grid_gen.resize(grid_size, 0U);
        visited_gen.resize(grid_size, 0U);
        rim_gen.resize(grid_size, 0U);
      }
      if (++slice_gen == 0U) {
        std::fill(grid_gen.begin(), grid_gen.end(), 0U);
        std::fill(visited_gen.begin(), visited_gen.end(), 0U);
        slice_gen = 1U;
      }

      for (std::size_t bi = lo; bi < hi; ++bi) {
        const int pz = bands[bi].z;
        const int abs_dz = std::abs(pz - z);
        for (const auto& p : bands[bi].cells) {
          const std::size_t idx = index(p.x - min_x, p.y - min_y);
          if (grid_gen[idx] != slice_gen) {
            grid_gen[idx] = slice_gen;
            grid_val[idx] = pz;
          } else if (abs_dz < std::abs(grid_val[idx] - z)) {
            grid_val[idx] = pz;
          }
        }
      }

      for (int sy = 0; sy < rows; ++sy)
        for (int sx = 0; sx < cols; ++sx) {
          const std::size_t start_idx = index(sx, sy);
          if (grid_gen[start_idx] == slice_gen || visited_gen[start_idx] == slice_gen) continue;
          hole.clear();
          rim.clear();
          hole.push_back({sx, sy});
          visited_gen[start_idx] = slice_gen;
          if (++hole_gen == 0U) {
            std::fill(rim_gen.begin(), rim_gen.end(), 0U);
            hole_gen = 1U;
          }
          bool outside = (sx == 0 || sy == 0 || sx + 1 == cols || sy + 1 == rows);
          bool reject = outside || hole.size() > max_cells;
          int low_x = sx, high_x = sx, low_y = sy, high_y = sy;
          for (std::size_t next = 0; next < hole.size(); ++next) {
            const auto cell = hole[next];
            low_x = std::min(low_x, cell[0]);
            high_x = std::max(high_x, cell[0]);
            low_y = std::min(low_y, cell[1]);
            high_y = std::max(high_y, cell[1]);
            if (cell[0] == 0 || cell[1] == 0 || cell[0] + 1 == cols || cell[1] + 1 == rows) {
              outside = true;
            }
            if (!reject &&
                (outside || hole.size() > max_cells ||
                 (high_x - low_x + 1) * resolution > 2 * radius + 1e-7 ||
                 (high_y - low_y + 1) * resolution > 2 * radius + 1e-7)) {
              reject = true;
            }
            for (const auto& direction : directions) {
              const int x = cell[0] + direction[0], y = cell[1] + direction[1];
              if (x < 0 || y < 0 || x >= cols || y >= rows) continue;
              const auto i = index(x, y);
              if (grid_gen[i] == slice_gen) {
                if (!reject && rim_gen[i] != hole_gen) {
                  rim_gen[i] = hole_gen;
                  rim.push_back({x, y});
                }
                continue;
              }
              if (visited_gen[i] != slice_gen) {
                visited_gen[i] = slice_gen;
                hole.push_back({x, y});
              }
            }
          }
          if (reject || outside || hole.size() > max_cells ||
              (high_x - low_x + 1) * resolution > 2 * radius + 1e-7 ||
              (high_y - low_y + 1) * resolution > 2 * radius + 1e-7) {
            continue;
          }
          std::sort(rim.begin(), rim.end());
          const double center_x = .5 * (low_x + high_x), center_y = .5 * (low_y + high_y);
          boundary.clear();
          boundary.reserve(rim.size());
          for (const auto& p : rim) {
            boundary.push_back({
                (p[0] - center_x) * resolution, (p[1] - center_y) * resolution,
                (grid_val[index(p[0], p[1])] + .5) * resolution, p[0], p[1], {}});
          }
          const auto plane = ground_detail::Fit(boundary);
          if (!plane.valid || std::hypot(plane.x, plane.y) > max_slope + 1e-7 ||
              plane.rms > .35 * resolution) {
            continue;
          }
          if (std::any_of(boundary.begin(), boundary.end(), [&](const auto& p) {
                return std::abs(p.z - plane.At(p.x, p.y)) > .6 * resolution;
              })) {
            continue;
          }
          const int ox = low_x - 1, oy = low_y - 1;
          const int rw = high_x - low_x + 3, rh = high_y - low_y + 3;
          const bool use_edt =
              hole.size() * rim.size() >
              static_cast<std::size_t>(rw) * static_cast<std::size_t>(rh) * 2U;
          bool edt_ready = false;
          bool matched = false, filled = false;
          for (const auto& p : hole) {
            const double fitted =
                plane.At((p[0] - center_x) * resolution, (p[1] - center_y) * resolution);
            const int level = static_cast<int>(std::floor(fitted / resolution + 1e-7));
            if (level != z) continue;
            matched = true;
            if (use_edt && !edt_ready) {
              ComputeExactRimDistSq(rim, ox, oy, rw, rh, edt_scratch);
              edt_ready = true;
            }
            const std::int64_t min_d2 = use_edt
                ? edt_scratch.dist_sq[static_cast<std::size_t>(p[1] - oy) *
                                          static_cast<std::size_t>(rw) +
                                      static_cast<std::size_t>(p[0] - ox)]
                : DirectMinRimDistSq(p, rim);
            const bool nearby = std::sqrt(static_cast<double>(min_d2)) * resolution <= radius + 1e-7;
            if (!nearby) continue;
            const int x = p[0] + min_x, y = p[1] + min_y;
            const auto* evidence =
                tree.search((x + .5) * resolution, (y + .5) * resolution, (level + .5) * resolution);
            if (evidence && !tree.isNodeOccupied(evidence)) {
              ++stats_.free_rejected;
              continue;
            }
            if (occupied(x, y, level, level) || !headroomFree(x, y, level, clearance)) continue;
            inferred_[{x, y, 0}].push_back(level);
            filled = true;
          }
          if (matched) ++stats_.bounded_holes;
          if (filled) ++stats_.filled_holes;
        }
    }
  }
  for (auto& [xy, levels] : inferred_) {
    std::sort(levels.begin(), levels.end());
    levels.erase(std::unique(levels.begin(), levels.end()), levels.end());
    inferred_surfaces_ += levels.size();
  }
}

}  // namespace lingtu::maps::layers
