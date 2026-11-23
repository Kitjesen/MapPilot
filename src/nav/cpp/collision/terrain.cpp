#include "collision/terrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace lingtu::nav::collision {
namespace {

double dot(const Vec3 &a, const Vec3 &b) {
  return a.x*b.x + a.y*b.y + a.z*b.z;
}

bool finite(const Vec3 &point) {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

template <class Callback>
void corners(const Aabb &box, Callback &&callback) {
  const double low[3] = {box.center.x-box.half_size.x, box.center.y-box.half_size.y,
                         box.center.z-box.half_size.z};
  const double high[3] = {box.center.x+box.half_size.x, box.center.y+box.half_size.y,
                          box.center.z+box.half_size.z};
  for (int x=0;x<(low[0]==high[0]?1:2);++x)
    for (int y=0;y<(low[1]==high[1]?1:2);++y)
      for (int z=0;z<(low[2]==high[2]?1:2);++z)
        callback(Vec3{x?high[0]:low[0],y?high[1]:low[1],z?high[2]:low[2]});
}

struct SamplePoint {
  int cx;
  int cy;
  int cz;
  std::uint32_t seq;
  Vec3 point;
};

struct FitColumn {
  std::uint32_t begin;
  std::uint32_t end;
  double nearest_z;
  Vec3 mean;
};

// Local coordinates and equal column weight follow ground_detail::Fit; keeping
// each column's original hits also retains the residual hidden by its mean.
std::optional<TerrainSurface> fit(const std::vector<SamplePoint> &samples,
                                  const std::vector<std::pair<std::uint32_t, std::uint32_t>> &runs,
                                  const Vec3 &origin, double seed_z, double resolution,
                                  double tolerance) {
  if (runs.size() < 3U) return {};
  std::vector<FitColumn> columns;
  columns.reserve(runs.size());
  const double half_res = resolution * 0.5;
  Vec3 mean{};
  for (const auto [begin, end] : runs) {
    double nearest_z = samples[begin].point.z;
    double best_dz = std::abs(nearest_z - seed_z);
    for (std::uint32_t i = begin + 1U; i < end; ++i) {
      const double dz = std::abs(samples[i].point.z - seed_z);
      if (dz < best_dz) {
        best_dz = dz;
        nearest_z = samples[i].point.z;
      }
    }
    Vec3 col_mean{};
    std::uint32_t layer_count = 0U;
    for (std::uint32_t i = begin; i < end; ++i) {
      const Vec3 &point = samples[i].point;
      if (std::abs(point.z - nearest_z) > half_res) continue;
      col_mean.x += point.x - origin.x;
      col_mean.y += point.y - origin.y;
      col_mean.z += point.z - origin.z;
      ++layer_count;
    }
    const double inv_n = 1.0 / static_cast<double>(layer_count);
    col_mean.x *= inv_n;
    col_mean.y *= inv_n;
    col_mean.z *= inv_n;
    mean.x += col_mean.x;
    mean.y += col_mean.y;
    mean.z += col_mean.z;
    columns.push_back({begin, end, nearest_z, col_mean});
  }
  const double count = static_cast<double>(columns.size());
  mean.x /= count; mean.y /= count; mean.z /= count;
  double xx=0, yy=0, xy=0, xz=0, yz=0;
  for (const auto &col : columns) {
    const double x=col.mean.x-mean.x, y=col.mean.y-mean.y, z=col.mean.z-mean.z;
    xx += x*x; yy += y*y; xy += x*y; xz += x*z; yz += y*z;
  }
  const double determinant=xx*yy-xy*xy;
  if (xx+yy <= 0 || determinant <= 1e-10*(xx+yy)*(xx+yy)) return {};
  const double a=(xz*yy-yz*xy)/determinant;
  const double b=(yz*xx-xz*xy)/determinant;
  const double intercept=mean.z-a*mean.x-b*mean.y;
  const double norm=std::hypot(std::hypot(a,b),1.0);
  const double inv_norm=1.0/norm;
  const double max_residual=2*tolerance;
  double squared_residual=0;
  double max_positive_residual=0;
  Vec3 low{std::numeric_limits<double>::infinity(),
           std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()};
  Vec3 high{-low.x,-low.y,-low.z};
  for (const auto &col : columns) {
    double column_residual=0;
    std::uint32_t layer_count=0U;
    for (std::uint32_t i=col.begin;i<col.end;++i) {
      const Vec3 &world=samples[i].point;
      if (std::abs(world.z-col.nearest_z)>half_res) continue;
      const double px=world.x-origin.x, py=world.y-origin.y, pz=world.z-origin.z;
      const double residual=(pz-a*px-b*py-intercept)*inv_norm;
      if (std::abs(residual)>max_residual) return {};
      max_positive_residual=std::max(max_positive_residual,residual);
      column_residual += residual*residual;
      ++layer_count;
      low.x=std::min(low.x,world.x); high.x=std::max(high.x,world.x);
      low.y=std::min(low.y,world.y); high.y=std::max(high.y,world.y);
      low.z=std::min(low.z,world.z); high.z=std::max(high.z,world.z);
    }
    squared_residual += column_residual/static_cast<double>(layer_count);
  }
  const double rms=std::sqrt(squared_residual/count);
  if (rms>tolerance) return {};
  return TerrainSurface{{-a*inv_norm,-b*inv_norm,inv_norm},
      (a*origin.x+b*origin.y-origin.z-intercept)*inv_norm,
      {{(low.x+high.x)*.5,(low.y+high.y)*.5,(low.z+high.z)*.5},
       {(high.x-low.x+resolution)*.5,(high.y-low.y+resolution)*.5,
        (high.z-low.z)*.5}},rms,max_positive_residual};
}

}  // namespace

double TerrainSurface::heightAt(double x, double y) const {
  return -(normal.x*x+normal.y*y+offset_m)/normal.z;
}

Terrain::Cell Terrain::cell(const Vec3 &point) const noexcept {
  // Retrieval buckets are coarser than evidence columns; raw coordinates and
  // the support/fit resolution remain unchanged.
  const double bucket_resolution=5*resolution_m_;
  return {static_cast<int>(std::floor(point.x/bucket_resolution)),
          static_cast<int>(std::floor(point.y/bucket_resolution)),
          static_cast<int>(std::floor(point.z/bucket_resolution))};
}

Terrain::Cell Terrain::hitCell(const Vec3 &point) const noexcept {
  return {static_cast<int>(std::floor(point.x/resolution_m_)),
          static_cast<int>(std::floor(point.y/resolution_m_)),
          static_cast<int>(std::floor(point.z/resolution_m_))};
}

void Terrain::buildIndices() {
  if (samples_.empty()) return;
  auto build = [&](auto key_fn, std::vector<Bucket> &buckets,
                   std::vector<std::uint32_t> &indices) {
    struct Entry {
      Cell key;
      std::uint32_t index;
    };
    std::vector<Entry> entries(samples_.size());
    for (std::size_t i = 0; i < samples_.size(); ++i) {
      entries[i] = {key_fn(samples_[i].center), static_cast<std::uint32_t>(i)};
    }
    std::sort(entries.begin(), entries.end(), [](const Entry &a, const Entry &b) {
      if (!(a.key == b.key)) return a.key < b.key;
      return a.index < b.index;
    });
    indices.resize(entries.size());
    buckets.reserve(entries.size() / 4U + 1U);
    std::size_t begin = 0;
    while (begin < entries.size()) {
      const Cell key = entries[begin].key;
      std::size_t end = begin;
      while (end < entries.size() && entries[end].key == key) {
        indices[end] = entries[end].index;
        ++end;
      }
      buckets.push_back({key, static_cast<std::uint32_t>(begin), static_cast<std::uint32_t>(end)});
      begin = end;
    }
  };
  build([this](const Vec3 &p) { return cell(p); }, cell_buckets_, cell_indices_);
  if (bounded_hits_) {
    build([this](const Vec3 &p) { return hitCell(p); }, hit_buckets_, hit_indices_);
  }
}

Terrain::Terrain(std::vector<Vec3> points, double sample_resolution_m)
    : resolution_m_(sample_resolution_m) {
  if (!std::isfinite(resolution_m_) || resolution_m_<=0)
    throw std::invalid_argument("terrain sample resolution must be positive");
  samples_.reserve(points.size());
  for (const auto &point : points) {
    if (!finite(point)) continue;
    samples_.push_back({point,{}});
  }
  buildIndices();
}

Terrain::Terrain(std::vector<Aabb> hit_bounds, double sample_resolution_m)
    : resolution_m_(sample_resolution_m), bounded_hits_(true) {
  if (!std::isfinite(resolution_m_) || resolution_m_<=0)
    throw std::invalid_argument("terrain sample resolution must be positive");
  samples_.reserve(hit_bounds.size());
  for (const auto &box : hit_bounds) {
    if (!finite(box.center) || !finite(box.half_size) || box.half_size.x<0 ||
        box.half_size.y<0 || box.half_size.z<0) continue;
    samples_.push_back(box);
  }
  buildIndices();
}

bool Terrain::hitBoundsClear(const PreparedPart &part, const Aabb &occupied) const {
  if (!bounded_hits_ || hit_buckets_.empty()) return false;
  const Cell key = hitCell(occupied.center);
  const auto found = std::lower_bound(
      hit_buckets_.begin(), hit_buckets_.end(), key,
      [](const Bucket &bucket, const Cell &target) { return bucket.key < target; });
  if (found == hit_buckets_.end() || !(found->key == key)) return false;
  const Vec3 minimum{occupied.center.x-occupied.half_size.x,
                     occupied.center.y-occupied.half_size.y,
                     occupied.center.z-occupied.half_size.z};
  const Vec3 maximum{occupied.center.x+occupied.half_size.x,
                     occupied.center.y+occupied.half_size.y,
                     occupied.center.z+occupied.half_size.z};
  const double contact_bottom=part.primitive_bounds.center.z-part.primitive_bounds.half_size.z;
  bool observed=false;
  for (std::uint32_t i=found->begin;i<found->end;++i) {
    const auto &sample=samples_[hit_indices_[i]];
    if (sample.center.x<minimum.x || sample.center.x>=maximum.x ||
        sample.center.y<minimum.y || sample.center.y>=maximum.y ||
        sample.center.z<minimum.z || sample.center.z>=maximum.z) continue;
    observed=true;
    if (part.support_contact &&
        sample.center.z+sample.half_size.z+resolution_m_*1e-9 < contact_bottom) continue;
    if (intersects(part, sample)) return false;
  }
  return observed;
}

std::optional<TerrainSurface> Terrain::surface(
    const Vec3 &expected, double height_tolerance_m, double radius_m) const {
  return fitSurface(expected, height_tolerance_m, radius_m, std::max(.001,resolution_m_*.1));
}

std::optional<TerrainSurface> Terrain::classificationSurface(
    const Vec3 &expected, double height_tolerance_m, double radius_m) const {
  // The measured height noise is distinct from the strict collision-fit residual.
  return fitSurface(expected, height_tolerance_m, radius_m, .05, true);
}

std::optional<TerrainSurface> Terrain::fitSurface(
    const Vec3 &expected, double height_tolerance_m, double radius_m,
    double residual_tolerance_m, bool classification) const {
  if (!finite(expected) || !std::isfinite(height_tolerance_m) || height_tolerance_m<0 ||
      !std::isfinite(radius_m) || radius_m<=0 || cell_buckets_.empty()) return {};
  const auto fine_cell=[&](double value) {
    return static_cast<int>(std::floor(value/resolution_m_));
  };
  const int center_x=fine_cell(expected.x);
  const int center_y=fine_cell(expected.y);
  const auto low=cell({expected.x-radius_m-resolution_m_,expected.y-radius_m-resolution_m_,
                       expected.z-height_tolerance_m-resolution_m_});
  const auto high=cell({expected.x+radius_m+resolution_m_,expected.y+radius_m+resolution_m_,
                        expected.z+height_tolerance_m+resolution_m_});
  const double radius_sq=radius_m*radius_m;
  const double min_x=expected.x-radius_m, max_x=expected.x+radius_m;
  const double min_y=expected.y-radius_m, max_y=expected.y+radius_m;
  const double min_z=expected.z-height_tolerance_m, max_z=expected.z+height_tolerance_m;
  std::vector<SamplePoint> collected;
  collected.reserve(64U);
  std::uint32_t seq=0U;
  auto search_begin=cell_buckets_.begin();
  for (int x=low.x;x<=high.x && search_begin!=cell_buckets_.end();++x) {
    for (int y=low.y;y<=high.y && search_begin!=cell_buckets_.end();++y) {
      const Cell target{x,y,low.z};
      auto it=std::lower_bound(search_begin,cell_buckets_.end(),target,
          [](const Bucket &bucket,const Cell &cell_key) { return bucket.key < cell_key; });
      for (;it!=cell_buckets_.end() && it->key.x==x && it->key.y==y && it->key.z<=high.z;++it) {
        for (std::uint32_t idx=it->begin;idx<it->end;++idx) {
          const auto &sample=samples_[cell_indices_[idx]];
          const auto collect=[&](const Vec3 &point) {
            const double dx=point.x-expected.x;
            const double dy=point.y-expected.y;
            if (dx*dx+dy*dy>radius_sq || std::abs(point.z-expected.z)>height_tolerance_m) return;
            collected.push_back({fine_cell(point.x),fine_cell(point.y),fine_cell(point.z),
                                 seq++,point});
          };
          if (classification) {
            collect(sample.center);
          } else {
            if (sample.center.x+sample.half_size.x<min_x ||
                sample.center.x-sample.half_size.x>max_x ||
                sample.center.y+sample.half_size.y<min_y ||
                sample.center.y-sample.half_size.y>max_y ||
                sample.center.z+sample.half_size.z<min_z ||
                sample.center.z-sample.half_size.z>max_z) continue;
            corners(sample,collect);
          }
        }
      }
      search_begin=it;
    }
  }
  if (collected.empty()) return {};
  // Group by fine (x, y) column and preserve fine-Z tie order via seq.
  std::sort(collected.begin(),collected.end(),[](const SamplePoint &a,const SamplePoint &b) {
    if (a.cx!=b.cx) return a.cx<b.cx;
    if (a.cy!=b.cy) return a.cy<b.cy;
    if (a.cz!=b.cz) return a.cz<b.cz;
    return a.seq<b.seq;
  });
  std::vector<std::pair<std::uint32_t,std::uint32_t>> runs;
  runs.reserve(32U);
  double seed=0.0;
  std::int64_t seed_dist_sq=std::numeric_limits<std::int64_t>::max();
  double seed_height_error=std::numeric_limits<double>::infinity();
  std::size_t run_begin=0U;
  while (run_begin<collected.size()) {
    const int cx=collected[run_begin].cx;
    const int cy=collected[run_begin].cy;
    std::size_t run_end=run_begin+1U;
    while (run_end<collected.size() &&
           collected[run_end].cx==cx && collected[run_end].cy==cy) {
      ++run_end;
    }
    const std::int64_t dx=static_cast<std::int64_t>(cx)-center_x;
    const std::int64_t dy=static_cast<std::int64_t>(cy)-center_y;
    const std::int64_t dist_sq=dx*dx+dy*dy;
    if (dist_sq<=seed_dist_sq) {
      for (std::size_t i=run_begin;i<run_end;++i) {
        const double height_error=std::abs(collected[i].point.z-expected.z);
        if (dist_sq<seed_dist_sq ||
            (dist_sq==seed_dist_sq && height_error<seed_height_error)) {
          seed=collected[i].point.z;
          seed_dist_sq=dist_sq;
          seed_height_error=height_error;
        }
      }
    }
    runs.emplace_back(static_cast<std::uint32_t>(run_begin),
                      static_cast<std::uint32_t>(run_end));
    run_begin=run_end;
  }
  auto result=fit(collected,runs,expected,seed,resolution_m_,residual_tolerance_m);
  if (!result || std::abs(result->heightAt(expected.x,expected.y)-expected.z)>
                     height_tolerance_m) return {};
  return result;
}

bool Terrain::explains(const Aabb &occupied, const TerrainSurface &surface,
                        double *max_positive_residual_m) const {
  if (max_positive_residual_m) *max_positive_residual_m=0;
  const auto &patch=surface.observed_bounds;
  constexpr double tolerance=1e-10;
  if (std::abs(occupied.center.x-patch.center.x)+occupied.half_size.x>
          patch.half_size.x+tolerance ||
      std::abs(occupied.center.y-patch.center.y)+occupied.half_size.y>
          patch.half_size.y+tolerance) return false;
  if (cell_buckets_.empty()) return false;
  const Vec3 minimum{occupied.center.x-occupied.half_size.x,
                     occupied.center.y-occupied.half_size.y,
                     occupied.center.z-occupied.half_size.z};
  const Vec3 maximum{occupied.center.x+occupied.half_size.x,
                     occupied.center.y+occupied.half_size.y,
                     occupied.center.z+occupied.half_size.z};
  const auto low=cell({minimum.x-resolution_m_,minimum.y-resolution_m_,minimum.z-resolution_m_});
  const auto high=cell({maximum.x+resolution_m_,maximum.y+resolution_m_,maximum.z+resolution_m_});
  const double residual_tolerance=std::max(.001,resolution_m_*.1);
  bool observed=false;
  double maximum_positive_residual=0;
  auto search_begin=cell_buckets_.begin();
  for (int x=low.x;x<=high.x && search_begin!=cell_buckets_.end();++x) {
    for (int y=low.y;y<=high.y && search_begin!=cell_buckets_.end();++y) {
      const Cell target{x,y,low.z};
      auto it=std::lower_bound(search_begin,cell_buckets_.end(),target,
          [](const Bucket &bucket,const Cell &cell_key) { return bucket.key < cell_key; });
      for (;it!=cell_buckets_.end() && it->key.x==x && it->key.y==y && it->key.z<=high.z;++it) {
        for (std::uint32_t idx=it->begin;idx<it->end;++idx) {
          const auto &sample=samples_[cell_indices_[idx]];
          if (sample.center.x+sample.half_size.x<minimum.x ||
              sample.center.x-sample.half_size.x>=maximum.x ||
              sample.center.y+sample.half_size.y<minimum.y ||
              sample.center.y-sample.half_size.y>=maximum.y ||
              sample.center.z+sample.half_size.z<minimum.z ||
              sample.center.z-sample.half_size.z>=maximum.z) continue;
          bool rejected=false;
          corners(sample,[&](const Vec3 &point) {
            if (point.x<minimum.x || point.x>=maximum.x ||
                point.y<minimum.y || point.y>=maximum.y ||
                point.z<minimum.z || point.z>=maximum.z) return;
            observed=true;
            const double residual=dot(surface.normal,point)+surface.offset_m;
            if (std::abs(residual)>residual_tolerance) rejected=true;
            maximum_positive_residual=std::max(maximum_positive_residual,residual);
          });
          if (rejected) return false;
        }
      }
      search_begin=it;
    }
  }
  if (observed && max_positive_residual_m)
    *max_positive_residual_m=maximum_positive_residual;
  return observed;
}

double primitivePlaneClearance(const Part &part, const Pose &pose,
                               const TerrainSurface &surface, double margin) {
  const double cosine=std::cos(pose.yaw), sine=std::sin(pose.yaw);
  const Vec3 center{pose.position.x+cosine*part.center.x-sine*part.center.y,
                    pose.position.y+sine*part.center.x+cosine*part.center.y,
                    pose.position.z+part.center.z};
  const Vec3 local_normal{cosine*surface.normal.x+sine*surface.normal.y,
                         -sine*surface.normal.x+cosine*surface.normal.y,surface.normal.z};
  Vec3 q{};
  q.x=part.rotation[0]*local_normal.x+part.rotation[3]*local_normal.y+
      part.rotation[6]*local_normal.z;
  q.y=part.rotation[1]*local_normal.x+part.rotation[4]*local_normal.y+
      part.rotation[7]*local_normal.z;
  q.z=part.rotation[2]*local_normal.x+part.rotation[5]*local_normal.y+
      part.rotation[8]*local_normal.z;
  double radius=0;
  if (part.shape==Shape::Box)
    radius=std::abs(q.x)*(part.half_size.x+margin)+
           std::abs(q.y)*(part.half_size.y+margin)+
           std::abs(q.z)*(part.half_size.z+margin);
  else if (part.shape==Shape::Sphere) radius=part.radius_m+margin;
  else if (part.shape==Shape::Cylinder)
    radius=(part.half_length_m+margin)*std::abs(q.z)+
           (part.radius_m+margin)*std::hypot(q.x,q.y);
  else radius=part.half_length_m*std::abs(q.z)+part.radius_m+margin;
  return dot(surface.normal,center)+surface.offset_m-radius;
}

}  // namespace lingtu::nav::collision
