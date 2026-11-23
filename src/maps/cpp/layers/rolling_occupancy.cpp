#include "lingtu/maps/layers/rolling_occupancy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace lingtu::maps::layers {
namespace {

constexpr double kLogOddsScale = 256.0;
constexpr double kUnknownLogOddsOffset = 0.01;
constexpr double kMapBoundaryEpsilon = 1.0e-4;
constexpr std::size_t kBitsPerWord = 64U;

bool IsFinite(double value) {
  return std::isfinite(value);
}

std::int32_t PositiveMod(std::int32_t value, std::int32_t modulus) {
  const std::int32_t result = value % modulus;
  return result < 0 ? result + modulus : result;
}

std::int16_t QuantizeLogOdds(double value) {
  const double scaled = std::round(value * kLogOddsScale);
  return static_cast<std::int16_t>(std::clamp(
      scaled,
      static_cast<double>(std::numeric_limits<std::int16_t>::min()),
      static_cast<double>(std::numeric_limits<std::int16_t>::max())));
}

float ReadCoordinate(const PointCloudView& cloud, std::size_t point, std::size_t axis) {
  switch (cloud.layout) {
    case CloudLayout::kXyzF32Interleaved: {
      const std::size_t index = point * 3U + axis;
      if (cloud.interleaved.data == nullptr || index >= cloud.interleaved.size) {
        throw std::invalid_argument("rolling occupancy XYZ cloud buffer is truncated");
      }
      return cloud.interleaved.data[index];
    }
    case CloudLayout::kXyziF32Interleaved: {
      const std::size_t index = point * 4U + axis;
      if (cloud.interleaved.data == nullptr || index >= cloud.interleaved.size) {
        throw std::invalid_argument("rolling occupancy XYZI cloud buffer is truncated");
      }
      return cloud.interleaved.data[index];
    }
    case CloudLayout::kXyzF32SoA:
    case CloudLayout::kXyziF32SoA: {
      const FloatArrayView* arrays[3] = {&cloud.x, &cloud.y, &cloud.z};
      const FloatArrayView& array = *arrays[axis];
      if (array.data == nullptr || point >= array.size) {
        throw std::invalid_argument("rolling occupancy SoA cloud buffer is truncated");
      }
      return array.data[point];
    }
  }
  throw std::invalid_argument("rolling occupancy cloud layout is unsupported");
}

double ReadMapCoordinate(const MapCloudFrame& frame, std::size_t point,
                         std::size_t axis) {
  const std::size_t index = point * 3U + axis;
  if (frame.precise_xyz.data != nullptr) {
    if (index >= frame.precise_xyz.size) {
      throw std::invalid_argument(
          "rolling occupancy precise XYZ buffer is truncated");
    }
    return frame.precise_xyz.data[index];
  }
  return static_cast<double>(ReadCoordinate(frame.cloud, point, axis));
}

std::size_t CheckedCellCount(const RollingOccupancyConfig& config) {
  const auto sx = static_cast<std::uint64_t>(config.size_x);
  const auto sy = static_cast<std::uint64_t>(config.size_y);
  const auto sz = static_cast<std::uint64_t>(config.size_z);
  if (sx > std::numeric_limits<std::uint64_t>::max() / sy ||
      sx * sy > std::numeric_limits<std::uint64_t>::max() / sz) {
    throw std::overflow_error("rolling occupancy grid cell count overflow");
  }
  const std::uint64_t count = sx * sy * sz;
  constexpr std::uint64_t kMaxCells = 64ULL * 1024ULL * 1024ULL;
  if (count > kMaxCells || count > std::numeric_limits<std::size_t>::max()) {
    throw std::length_error("rolling occupancy grid exceeds the 64M cell product limit");
  }
  return static_cast<std::size_t>(count);
}

std::size_t BitWordCount(std::size_t cell_count) {
  return (cell_count + kBitsPerWord - 1U) / kBitsPerWord;
}

void SetBit(std::vector<std::uint64_t>& bits, std::size_t index, bool value) {
  const std::size_t word = index / kBitsPerWord;
  const std::uint64_t mask = std::uint64_t{1} << (index % kBitsPerWord);
  if (value) {
    bits[word] |= mask;
  } else {
    bits[word] &= ~mask;
  }
}

bool BitSet(const std::vector<std::uint64_t>& bits, std::size_t index) {
  return (bits[index / kBitsPerWord] &
          (std::uint64_t{1} << (index % kBitsPerWord))) != 0U;
}

std::size_t PackedByteCount(std::size_t cell_count) {
  return (cell_count + 7U) / 8U;
}

void CopyBitSpan(const std::vector<std::uint64_t>& src,
                 std::size_t src_bit,
                 std::vector<std::uint8_t>& dst,
                 std::size_t dst_bit,
                 std::size_t count) {
  while (count > 0U) {
    const std::size_t src_word = src_bit / kBitsPerWord;
    const std::size_t src_off = src_bit % kBitsPerWord;
    const std::uint64_t word = src[src_word];
    if (word == 0U) {
      const std::size_t skip = std::min(count, kBitsPerWord - src_off);
      src_bit += skip;
      dst_bit += skip;
      count -= skip;
      continue;
    }
    const std::size_t dst_byte = dst_bit / 8U;
    const std::size_t dst_off = dst_bit % 8U;
    const std::size_t chunk = std::min({count, kBitsPerWord - src_off, 8U - dst_off});
    const std::uint64_t mask = (std::uint64_t{1} << chunk) - 1U;
    const std::uint8_t bits = static_cast<std::uint8_t>((word >> src_off) & mask);
    if (bits != 0U) {
      dst[dst_byte] |= static_cast<std::uint8_t>(bits << dst_off);
    }
    src_bit += chunk;
    dst_bit += chunk;
    count -= chunk;
  }
}

unsigned CountTrailingZeros64(std::uint64_t word) noexcept {
#if defined(__GNUC__) || defined(__clang__)
  return static_cast<unsigned>(__builtin_ctzll(word));
#else
  unsigned count = 0U;
  while ((word & 1U) == 0U) {
    word >>= 1U;
    ++count;
  }
  return count;
#endif
}

std::size_t PopCount64(std::uint64_t word) noexcept {
#if defined(__GNUC__) || defined(__clang__)
  return static_cast<std::size_t>(__builtin_popcountll(word));
#else
  std::size_t count = 0U;
  while (word != 0U) {
    word &= word - 1U;
    ++count;
  }
  return count;
#endif
}

template <typename Callback>
void ForEachSetBit(
    const std::vector<std::uint64_t>& bits,
    std::size_t cell_count,
    Callback&& callback) {
  for (std::size_t word_index = 0U; word_index < bits.size(); ++word_index) {
    std::uint64_t word = bits[word_index];
    if (word == 0U) {
      continue;
    }
    const std::size_t base = word_index * kBitsPerWord;
    while (word != 0U) {
      const unsigned bit = CountTrailingZeros64(word);
      const std::size_t index = base + static_cast<std::size_t>(bit);
      if (index < cell_count) {
        callback(index);
      }
      word &= word - 1U;
    }
  }
}

std::size_t CountSetBits(const std::vector<std::uint64_t>& bits) {
  std::size_t count = 0U;
  for (std::uint64_t word : bits) {
    count += PopCount64(word);
  }
  return count;
}

}  // namespace

void RollingOccupancyCellChunk::Validate() const {
  if (!(resolution_m > 0.0F) || !IsFinite(resolution_m)) {
    throw std::invalid_argument("rolling occupancy chunk resolution must be finite and positive");
  }
  if (frame_id.empty()) {
    throw std::invalid_argument("rolling occupancy chunk frame_id is required");
  }
  const std::size_t count = Size();
  if (center_x_m.size() != count || center_y_m.size() != count ||
      center_z_m.size() != count || log_odds_q8.size() != count ||
      hit_count.size() != count || miss_count.size() != count) {
    throw std::invalid_argument("rolling occupancy chunk SoA fields have inconsistent lengths");
  }
  for (const auto value : state) {
    if (value > static_cast<std::uint8_t>(OccupancyState::kOccupied)) {
      throw std::invalid_argument("rolling occupancy chunk contains an invalid state");
    }
  }
}

std::size_t RollingOccupancySnapshot::Index(
    std::int32_t x,
    std::int32_t y,
    std::int32_t z) const {
  if (x < 0 || x >= size_x || y < 0 || y >= size_y || z < 0 || z >= size_z) {
    throw std::out_of_range("rolling occupancy snapshot coordinate is outside the grid");
  }
  return (static_cast<std::size_t>(z) * static_cast<std::size_t>(size_y) +
          static_cast<std::size_t>(y)) *
      static_cast<std::size_t>(size_x) + static_cast<std::size_t>(x);
}

void RollingOccupancySnapshot::Validate() const {
  if (frame_id.empty() || !(resolution_m > 0.0F) || !IsFinite(resolution_m) ||
      size_x <= 0 || size_y <= 0 || size_z <= 0) {
    throw std::invalid_argument("rolling occupancy snapshot metadata is invalid");
  }
  const std::uint64_t expected = static_cast<std::uint64_t>(size_x) *
      static_cast<std::uint64_t>(size_y) * static_cast<std::uint64_t>(size_z);
  if (expected != state.size() || log_odds_q8.size() != state.size()) {
    throw std::invalid_argument("rolling occupancy snapshot payload size is invalid");
  }
}

std::size_t RollingInflatedSnapshot::CellCount() const noexcept {
  if (size_x <= 0 || size_y <= 0 || size_z <= 0) {
    return 0U;
  }
  return static_cast<std::size_t>(size_x) * static_cast<std::size_t>(size_y) *
      static_cast<std::size_t>(size_z);
}

bool RollingInflatedSnapshot::Occupied(
    std::int32_t x,
    std::int32_t y,
    std::int32_t z) const {
  if (x < 0 || x >= size_x || y < 0 || y >= size_y || z < 0 || z >= size_z) {
    return true;
  }
  const std::size_t linear =
      (static_cast<std::size_t>(z) * static_cast<std::size_t>(size_y) +
       static_cast<std::size_t>(y)) *
          static_cast<std::size_t>(size_x) +
      static_cast<std::size_t>(x);
  return (occupied_bits[linear / 8U] &
          static_cast<std::uint8_t>(1U << (linear % 8U))) != 0U;
}

void RollingInflatedSnapshot::Validate() const {
  if (frame_id.empty() || !(resolution_m > 0.0F) || !IsFinite(resolution_m) ||
      size_x <= 0 || size_y <= 0 || size_z <= 0 ||
      occupied_bits.size() != PackedByteCount(CellCount()) ||
      measured_occupied_bits.size() != occupied_bits.size() ||
      known_free_bits.size() != occupied_bits.size() ||
      occupied_cells > CellCount()) {
    throw std::invalid_argument("rolling inflated snapshot is invalid");
  }
}

void RollingOccupancyGrid::ValidateConfig(const RollingOccupancyConfig& config) {
  if (config.size_x <= 0 || config.size_y <= 0 || config.size_z <= 0) {
    throw std::invalid_argument("rolling occupancy dimensions must be positive");
  }
  static_cast<void>(CheckedCellCount(config));
  if (!(config.resolution_m > 0.0F) || !IsFinite(config.resolution_m)) {
    throw std::invalid_argument("rolling occupancy resolution must be finite and positive");
  }
  if (config.max_ray_range_m < 0.0F || !IsFinite(config.max_ray_range_m)) {
    throw std::invalid_argument("rolling occupancy max ray range must be finite and non-negative");
  }
  if (!(config.hit_log_odds > 0.0F) || !(config.miss_log_odds > 0.0F) ||
      !IsFinite(config.hit_log_odds) || !IsFinite(config.miss_log_odds) ||
      !IsFinite(config.min_log_odds) || !IsFinite(config.max_log_odds) ||
      !(config.min_log_odds < 0.0F) || !(config.max_log_odds > 0.0F)) {
    throw std::invalid_argument("rolling occupancy log-odds configuration is invalid");
  }
  if (!(config.occupied_probability > 0.5F) ||
      !(config.occupied_probability < 1.0F)) {
    throw std::invalid_argument("rolling occupancy probability thresholds are invalid");
  }
  if (!IsFinite(config.inflation_radius_m) || config.inflation_radius_m < 0.0F ||
      !IsFinite(config.inflation_z_up_m) || config.inflation_z_up_m < 0.0F ||
      !IsFinite(config.inflation_z_down_m) || config.inflation_z_down_m < 0.0F ||
      !IsFinite(config.ground_height_m)) {
    throw std::invalid_argument("rolling occupancy inflation configuration is invalid");
  }
  if (!IsFinite(config.local_update_range_x_m) ||
      !IsFinite(config.local_update_range_y_m) ||
      !IsFinite(config.local_update_range_z_m) ||
      config.local_update_range_x_m < 0.0 ||
      config.local_update_range_y_m < 0.0 ||
      config.local_update_range_z_m < 0.0) {
    throw std::invalid_argument(
        "rolling occupancy local update ranges must be finite and non-negative");
  }
  const auto valid_margin = [](std::int32_t margin, std::int32_t size) {
    return margin >= 0 && margin * 2 < size;
  };
  if (!valid_margin(config.roll_margin_x, config.size_x) ||
      !valid_margin(config.roll_margin_y, config.size_y) ||
      !valid_margin(config.roll_margin_z, config.size_z)) {
    throw std::invalid_argument("rolling occupancy margins must leave a non-empty inner window");
  }
  if (config.decay_after_ns < 0 || !IsFinite(config.decay_factor) ||
      config.decay_factor < 0.0F || config.decay_factor > 1.0F) {
    throw std::invalid_argument("rolling occupancy decay configuration is invalid");
  }
}

RollingOccupancyGrid::RollingOccupancyGrid(RollingOccupancyConfig config)
    : config_(config),
      occupied_log_odds_threshold_(
          std::log(config.occupied_probability / (1.0 - config.occupied_probability))) {
  ValidateConfig(config_);
  const std::size_t count = CheckedCellCount(config_);
  cells_.assign(count, Cell{config_.min_log_odds - kUnknownLogOddsOffset});
  if (config_.decay_after_ns > 0) {
    last_observed_ns_.assign(count, 0);
  }
  ray_total_counts_.assign(count, 0U);
  ray_hit_counts_.assign(count, 0U);
  ray_endpoint_bits_.assign(BitWordCount(count), 0U);
  observed_bits_.assign(BitWordCount(count), 0U);
  measured_occupied_bits_.assign(BitWordCount(count), 0U);
  known_free_bits_.assign(BitWordCount(count), 0U);
  occupied_bits_.assign(BitWordCount(count), 0U);
  inflation_counts_.assign(count, 0U);
  inflated_bits_.assign(BitWordCount(count), 0U);
  const int xy_cells = static_cast<int>(
      std::max(0.0, std::ceil(config_.inflation_radius_m / config_.resolution_m - 1e-9)));
  inflation_z_up_ = static_cast<std::int32_t>(
      std::max(0.0, std::ceil(config_.inflation_z_up_m / config_.resolution_m - 1e-9)));
  inflation_z_down_ = static_cast<std::int32_t>(
      std::max(0.0, std::ceil(config_.inflation_z_down_m / config_.resolution_m - 1e-9)));
  const double radius_squared =
      config_.inflation_radius_m * config_.inflation_radius_m;
  std::size_t footprint_cells = 0U;
  const std::size_t z_span =
      static_cast<std::size_t>(inflation_z_down_) + static_cast<std::size_t>(inflation_z_up_) + 1U;
  for (int y = -xy_cells; y <= xy_cells; ++y) {
    bool found = false;
    int x_min = 0;
    int x_max = -1;
    const double dy = static_cast<double>(y) * config_.resolution_m;
    const double dy_sq = dy * dy;
    for (int x = -xy_cells; x <= xy_cells; ++x) {
      const double dx = static_cast<double>(x) * config_.resolution_m;
      if (dx * dx + dy_sq < radius_squared) {
        if (!found) {
          x_min = x;
          found = true;
        }
        x_max = x;
      }
    }
    if (found) {
      inflation_spans_.push_back({y, x_min, x_max});
      footprint_cells += static_cast<std::size_t>(x_max - x_min + 1) * z_span;
    }
  }
  if (footprint_cells > std::numeric_limits<std::uint16_t>::max()) {
    throw std::length_error("rolling occupancy inflation footprint is too large");
  }
  InitializeOrigin(0.0F, 0.0F, 0.0F);
  generation_ = 1U;
}

double RollingOccupancyGrid::Probability(double log_odds) {
  if (log_odds >= 0.0) {
    const double exp_neg = std::exp(-log_odds);
    return 1.0 / (1.0 + exp_neg);
  }
  const double exp_pos = std::exp(log_odds);
  return exp_pos / (1.0 + exp_pos);
}

std::uint16_t RollingOccupancyGrid::SaturatingIncrement(std::uint16_t value) {
  return value == std::numeric_limits<std::uint16_t>::max()
      ? value
      : static_cast<std::uint16_t>(value + 1U);
}

void RollingOccupancyGrid::InitializeOrigin(
    double center_x_m,
    double center_y_m,
    double center_z_m) {
  const double resolution = config_.resolution_m;
  const auto minimum = [resolution](double center, std::int32_t size) {
    return std::floor((center - 0.5 * static_cast<double>(size) * resolution) /
                      resolution) *
           resolution;
  };
  origin_x_m_ = minimum(center_x_m, config_.size_x);
  origin_y_m_ = minimum(center_y_m, config_.size_y);
  origin_z_m_ = minimum(center_z_m, config_.size_z);
}

void RollingOccupancyGrid::Reset(
    std::string frame_id,
    double center_x_m,
    double center_y_m,
    double center_z_m,
    std::int64_t stamp_ns) {
  if (frame_id.empty() || !IsFinite(center_x_m) || !IsFinite(center_y_m) ||
      !IsFinite(center_z_m) || stamp_ns < 0) {
    throw std::invalid_argument("rolling occupancy reset arguments are invalid");
  }
  std::unique_lock<std::shared_mutex> lock(mutex_);
  std::fill(cells_.begin(), cells_.end(),
            Cell{config_.min_log_odds - kUnknownLogOddsOffset});
  if (!last_observed_ns_.empty()) {
    std::fill(last_observed_ns_.begin(), last_observed_ns_.end(), 0);
  }
  hit_bounds_.clear();
  std::fill(ray_total_counts_.begin(), ray_total_counts_.end(), 0U);
  std::fill(ray_hit_counts_.begin(), ray_hit_counts_.end(), 0U);
  touched_indices_.clear();
  std::fill(ray_endpoint_bits_.begin(), ray_endpoint_bits_.end(), 0U);
  std::fill(observed_bits_.begin(), observed_bits_.end(), 0U);
  std::fill(measured_occupied_bits_.begin(), measured_occupied_bits_.end(), 0U);
  std::fill(known_free_bits_.begin(), known_free_bits_.end(), 0U);
  std::fill(occupied_bits_.begin(), occupied_bits_.end(), 0U);
  std::fill(inflation_counts_.begin(), inflation_counts_.end(), 0U);
  std::fill(inflated_bits_.begin(), inflated_bits_.end(), 0U);
  collision_dirty_ = false;
  ring_x_ = 0;
  ring_y_ = 0;
  ring_z_ = 0;
  InitializeOrigin(center_x_m, center_y_m, center_z_m);
  frame_id_ = std::move(frame_id);
  stamp_ns_ = stamp_ns;
  ++generation_;
  last_rolled_out_ = {};
  last_rolled_out_.frame_id = frame_id_;
  last_rolled_out_.resolution_m = static_cast<float>(config_.resolution_m);
  last_rolled_out_.generation = generation_;
  last_stats_ = {};
  last_stats_.generation = generation_;
}

bool RollingOccupancyGrid::InBounds(const CellCoord& coord) const noexcept {
  return coord.x >= 0 && coord.x < config_.size_x && coord.y >= 0 &&
      coord.y < config_.size_y && coord.z >= 0 && coord.z < config_.size_z;
}

bool RollingOccupancyGrid::WorldToCell(
    double x_m,
    double y_m,
    double z_m,
    CellCoord* out) const {
  if (out == nullptr || !IsFinite(x_m) || !IsFinite(y_m) || !IsFinite(z_m)) {
    return false;
  }
  const double max_x_m = origin_x_m_ + static_cast<double>(config_.size_x) * config_.resolution_m;
  const double max_y_m = origin_y_m_ + static_cast<double>(config_.size_y) * config_.resolution_m;
  const double max_z_m = origin_z_m_ + static_cast<double>(config_.size_z) * config_.resolution_m;
  if (x_m < origin_x_m_ + kMapBoundaryEpsilon ||
      y_m < origin_y_m_ + kMapBoundaryEpsilon ||
      z_m < origin_z_m_ + kMapBoundaryEpsilon ||
      x_m > max_x_m - kMapBoundaryEpsilon ||
      y_m > max_y_m - kMapBoundaryEpsilon ||
      z_m > max_z_m - kMapBoundaryEpsilon) {
    return false;
  }
  CellCoord coord;
  const auto logical_index = [this](double value, double origin) {
    const auto global = static_cast<std::int64_t>(std::floor(value / config_.resolution_m));
    const auto minimum = static_cast<std::int64_t>(
        std::llround(origin / config_.resolution_m));
    return global - minimum;
  };
  const std::int64_t x = logical_index(x_m, origin_x_m_);
  const std::int64_t y = logical_index(y_m, origin_y_m_);
  const std::int64_t z = logical_index(z_m, origin_z_m_);
  if (x < std::numeric_limits<std::int32_t>::min() ||
      x > std::numeric_limits<std::int32_t>::max() ||
      y < std::numeric_limits<std::int32_t>::min() ||
      y > std::numeric_limits<std::int32_t>::max() ||
      z < std::numeric_limits<std::int32_t>::min() ||
      z > std::numeric_limits<std::int32_t>::max()) {
    return false;
  }
  coord.x = static_cast<std::int32_t>(x);
  coord.y = static_cast<std::int32_t>(y);
  coord.z = static_cast<std::int32_t>(z);
  if (!InBounds(coord)) {
    return false;
  }
  *out = coord;
  return true;
}

std::size_t RollingOccupancyGrid::PhysicalIndex(const CellCoord& logical) const {
  std::int32_t px = logical.x + ring_x_;
  if (px >= config_.size_x) {
    px -= config_.size_x;
  }
  std::int32_t py = logical.y + ring_y_;
  if (py >= config_.size_y) {
    py -= config_.size_y;
  }
  std::int32_t pz = logical.z + ring_z_;
  if (pz >= config_.size_z) {
    pz -= config_.size_z;
  }
  return (static_cast<std::size_t>(pz) * static_cast<std::size_t>(config_.size_y) +
          static_cast<std::size_t>(py)) *
      static_cast<std::size_t>(config_.size_x) + static_cast<std::size_t>(px);
}

RollingOccupancyGrid::CellCoord RollingOccupancyGrid::PhysicalToLogical(
    std::size_t physical_index) const {
  const std::size_t plane = static_cast<std::size_t>(config_.size_x) *
      static_cast<std::size_t>(config_.size_y);
  const auto pz = static_cast<std::int32_t>(physical_index / plane);
  const std::size_t remainder = physical_index % plane;
  const auto py = static_cast<std::int32_t>(remainder / static_cast<std::size_t>(config_.size_x));
  const auto px = static_cast<std::int32_t>(remainder % static_cast<std::size_t>(config_.size_x));
  return {
      PositiveMod(px - ring_x_, config_.size_x),
      PositiveMod(py - ring_y_, config_.size_y),
      PositiveMod(pz - ring_z_, config_.size_z),
  };
}

OccupancyState RollingOccupancyGrid::StateFor(const Cell& cell) const {
  if (!cell.observed) {
    return OccupancyState::kUnknown;
  }
  if (cell.unresolved_hit || cell.log_odds > occupied_log_odds_threshold_) {
    return OccupancyState::kOccupied;
  }
  // Low occupancy confidence alone is not an observation of free space.
  return cell.ray_free ? OccupancyState::kFree : OccupancyState::kUnknown;
}

void RollingOccupancyGrid::RefreshMembership(std::size_t physical_index) {
  Cell& cell = cells_[physical_index];
  const bool was_occupied = BitSet(occupied_bits_, physical_index);
  const auto state = StateFor(cell);
  const bool is_occupied = state == OccupancyState::kOccupied;
  SetBit(observed_bits_, physical_index, cell.observed);
  const bool measured_occupied = is_occupied;
  const bool known_free = state == OccupancyState::kFree;
  collision_dirty_ = collision_dirty_ ||
      BitSet(measured_occupied_bits_, physical_index) != measured_occupied ||
      BitSet(known_free_bits_, physical_index) != known_free;
  SetBit(measured_occupied_bits_, physical_index, measured_occupied);
  SetBit(known_free_bits_, physical_index, known_free);
  if (!is_occupied && cell.has_hit_bounds) {
    hit_bounds_.erase(physical_index);
    cell.has_hit_bounds = false;
  }
  if (was_occupied != is_occupied) {
    UpdateInflation(PhysicalToLogical(physical_index), is_occupied ? 1 : -1);
    SetBit(occupied_bits_, physical_index, is_occupied);
  }
}

void RollingOccupancyGrid::UpdateInflation(
    const CellCoord& occupied,
    int delta) {
  if (inflation_spans_.empty()) {
    return;
  }
  const std::int32_t z_lo = std::max<std::int32_t>(0, occupied.z - inflation_z_down_);
  const std::int32_t z_hi = std::min<std::int32_t>(config_.size_z - 1, occupied.z + inflation_z_up_);
  if (z_lo > z_hi) {
    return;
  }
  const std::size_t size_x = static_cast<std::size_t>(config_.size_x);
  const std::size_t size_y = static_cast<std::size_t>(config_.size_y);
  const std::size_t plane = size_x * size_y;
  const std::int32_t wrap_x = config_.size_x - ring_x_;
  const auto apply_span = [&](std::size_t row_base, std::int32_t px_begin, std::int32_t px_end) {
    std::uint16_t* counts = inflation_counts_.data() + row_base;
    if (delta > 0) {
      for (std::int32_t px = px_begin; px <= px_end; ++px) {
        std::uint16_t& count = counts[px];
        if (count == std::numeric_limits<std::uint16_t>::max()) {
          throw std::overflow_error("rolling occupancy inflation count overflow");
        }
        if (count++ == 0U) {
          SetBit(inflated_bits_, row_base + static_cast<std::size_t>(px), true);
          collision_dirty_ = true;
        }
      }
    } else {
      for (std::int32_t px = px_begin; px <= px_end; ++px) {
        std::uint16_t& count = counts[px];
        if (count > 0U && --count == 0U) {
          SetBit(inflated_bits_, row_base + static_cast<std::size_t>(px), false);
          collision_dirty_ = true;
        }
      }
    }
  };
  for (const InflationSpan& span : inflation_spans_) {
    const std::int32_t ty = occupied.y + span.dy;
    if (ty < 0 || ty >= config_.size_y) {
      continue;
    }
    const std::int32_t tx_lo = std::max<std::int32_t>(0, occupied.x + span.x_min);
    const std::int32_t tx_hi = std::min<std::int32_t>(config_.size_x - 1, occupied.x + span.x_max);
    if (tx_lo > tx_hi) {
      continue;
    }
    std::int32_t py = ty + ring_y_;
    if (py >= config_.size_y) {
      py -= config_.size_y;
    }
    const std::size_t py_offset = static_cast<std::size_t>(py) * size_x;
    for (std::int32_t tz = z_lo; tz <= z_hi; ++tz) {
      std::int32_t pz = tz + ring_z_;
      if (pz >= config_.size_z) {
        pz -= config_.size_z;
      }
      const std::size_t row_base = static_cast<std::size_t>(pz) * plane + py_offset;
      if (tx_hi < wrap_x) {
        apply_span(row_base, tx_lo + ring_x_, tx_hi + ring_x_);
      } else if (tx_lo >= wrap_x) {
        apply_span(row_base, tx_lo - wrap_x, tx_hi - wrap_x);
      } else {
        apply_span(row_base, tx_lo + ring_x_, config_.size_x - 1);
        apply_span(row_base, 0, tx_hi - wrap_x);
      }
    }
  }
}

RollingOccupancyCellChunk RollingOccupancyGrid::ChunkFromPhysicalIndices(
    const std::vector<std::size_t>& indices,
    std::int64_t stamp_ns,
    std::uint64_t generation) const {
  RollingOccupancyCellChunk chunk;
  chunk.frame_id = frame_id_;
  chunk.stamp_ns = stamp_ns;
  chunk.generation = generation;
  chunk.resolution_m = static_cast<float>(config_.resolution_m);
  chunk.center_x_m.reserve(indices.size());
  chunk.center_y_m.reserve(indices.size());
  chunk.center_z_m.reserve(indices.size());
  chunk.log_odds_q8.reserve(indices.size());
  chunk.hit_count.reserve(indices.size());
  chunk.miss_count.reserve(indices.size());
  chunk.state.reserve(indices.size());
  for (const std::size_t physical : indices) {
    if (physical >= cells_.size()) {
      throw std::out_of_range("rolling occupancy physical index is invalid");
    }
    const Cell& cell = cells_[physical];
    if (!cell.observed) {
      continue;
    }
    const CellCoord logical = PhysicalToLogical(physical);
    chunk.center_x_m.push_back(static_cast<float>(
        origin_x_m_ + (static_cast<double>(logical.x) + 0.5) * config_.resolution_m));
    chunk.center_y_m.push_back(static_cast<float>(
        origin_y_m_ + (static_cast<double>(logical.y) + 0.5) * config_.resolution_m));
    chunk.center_z_m.push_back(static_cast<float>(
        origin_z_m_ + (static_cast<double>(logical.z) + 0.5) * config_.resolution_m));
    chunk.log_odds_q8.push_back(QuantizeLogOdds(cell.log_odds));
    chunk.hit_count.push_back(cell.hits);
    chunk.miss_count.push_back(cell.misses);
    chunk.state.push_back(static_cast<std::uint8_t>(StateFor(cell)));
  }
  chunk.Validate();
  return chunk;
}

RollingOccupancyCellChunk RollingOccupancyGrid::RollByLocked(
    std::int32_t shift_x,
    std::int32_t shift_y,
    std::int32_t shift_z,
    std::int64_t stamp_ns,
    bool commit_revision) {
  if (shift_x == 0 && shift_y == 0 && shift_z == 0) {
    RollingOccupancyCellChunk empty;
    empty.frame_id = frame_id_;
    empty.stamp_ns = stamp_ns;
    empty.generation = generation_;
    empty.resolution_m = static_cast<float>(config_.resolution_m);
    return empty;
  }

  const bool full_reset = std::abs(shift_x) >= config_.size_x ||
      std::abs(shift_y) >= config_.size_y || std::abs(shift_z) >= config_.size_z;
  std::vector<std::size_t> outgoing;
  if (full_reset) {
    outgoing.reserve(CountSetBits(observed_bits_));
    ForEachSetBit(observed_bits_, cells_.size(), [&](std::size_t physical) {
      outgoing.push_back(physical);
    });
  } else {
    const std::int32_t sizes[3] = {config_.size_x, config_.size_y, config_.size_z};
    const std::int32_t shifts[3] = {shift_x, shift_y, shift_z};
    std::vector<std::uint64_t> clear_bits(BitWordCount(cells_.size()), 0U);
    const auto add_clear = [&](const CellCoord& logical) {
      const std::size_t physical = PhysicalIndex(logical);
      if (!BitSet(clear_bits, physical)) {
        SetBit(clear_bits, physical, true);
        outgoing.push_back(physical);
      }
    };
    for (int dim = 0; dim < 3; ++dim) {
      const std::int32_t shift = shifts[dim];
      for (std::int32_t k = 0; k < std::abs(shift); ++k) {
        const std::int32_t cleared = shift > 0 ? k : sizes[dim] - 1 - k;
        const int dim_a = (dim + 1) % 3;
        const int dim_b = (dim + 2) % 3;
        for (std::int32_t a = 0; a < sizes[dim_a]; ++a) {
          for (std::int32_t b = 0; b < sizes[dim_b]; ++b) {
            std::int32_t coordinate[3] = {0, 0, 0};
            coordinate[dim] = cleared;
            coordinate[dim_a] = a;
            coordinate[dim_b] = b;
            add_clear({coordinate[0], coordinate[1], coordinate[2]});
          }
        }
      }
    }
  }

  RollingOccupancyCellChunk chunk =
      ChunkFromPhysicalIndices(outgoing, stamp_ns, generation_ + 1U);
  if (full_reset) {
    std::fill(cells_.begin(), cells_.end(),
              Cell{config_.min_log_odds - kUnknownLogOddsOffset});
    if (!last_observed_ns_.empty()) {
      std::fill(last_observed_ns_.begin(), last_observed_ns_.end(), 0);
    }
    hit_bounds_.clear();
    std::fill(ray_total_counts_.begin(), ray_total_counts_.end(), 0U);
    std::fill(ray_hit_counts_.begin(), ray_hit_counts_.end(), 0U);
    std::fill(observed_bits_.begin(), observed_bits_.end(), 0U);
    std::fill(measured_occupied_bits_.begin(), measured_occupied_bits_.end(), 0U);
    std::fill(known_free_bits_.begin(), known_free_bits_.end(), 0U);
    std::fill(occupied_bits_.begin(), occupied_bits_.end(), 0U);
    std::fill(inflation_counts_.begin(), inflation_counts_.end(), 0U);
    std::fill(inflated_bits_.begin(), inflated_bits_.end(), 0U);
  } else {
    const std::int32_t keep_x_lo = std::max<std::int32_t>(0, shift_x);
    const std::int32_t keep_x_hi = std::min<std::int32_t>(config_.size_x - 1, config_.size_x + shift_x - 1);
    const std::int32_t keep_y_lo = std::max<std::int32_t>(0, shift_y);
    const std::int32_t keep_y_hi = std::min<std::int32_t>(config_.size_y - 1, config_.size_y + shift_y - 1);
    const std::int32_t keep_z_lo = std::max<std::int32_t>(0, shift_z);
    const std::int32_t keep_z_hi = std::min<std::int32_t>(config_.size_z - 1, config_.size_z + shift_z - 1);
    const std::size_t size_x = static_cast<std::size_t>(config_.size_x);
    const std::size_t size_y = static_cast<std::size_t>(config_.size_y);
    const std::size_t plane = size_x * size_y;
    const std::int32_t wrap_x = config_.size_x - ring_x_;
    const auto decrement_span = [&](std::size_t row_base, std::int32_t px_begin, std::int32_t px_end) {
      std::uint16_t* counts = inflation_counts_.data() + row_base;
      for (std::int32_t px = px_begin; px <= px_end; ++px) {
        std::uint16_t& count = counts[px];
        if (count > 0U && --count == 0U) {
          SetBit(inflated_bits_, row_base + static_cast<std::size_t>(px), false);
        }
      }
    };
    const bool track_decay = !last_observed_ns_.empty();
    for (const std::size_t index : outgoing) {
      if (cells_[index].has_hit_bounds) {
        hit_bounds_.erase(index);
      }
      if (BitSet(occupied_bits_, index) && !inflation_spans_.empty()) {
        const CellCoord occupied = PhysicalToLogical(index);
        const std::int32_t z_lo = std::max(keep_z_lo, occupied.z - inflation_z_down_);
        const std::int32_t z_hi = std::min(keep_z_hi, occupied.z + inflation_z_up_);
        if (z_lo <= z_hi) {
          for (const InflationSpan& span : inflation_spans_) {
            const std::int32_t ty = occupied.y + span.dy;
            if (ty < keep_y_lo || ty > keep_y_hi) {
              continue;
            }
            const std::int32_t tx_lo = std::max(keep_x_lo, occupied.x + span.x_min);
            const std::int32_t tx_hi = std::min(keep_x_hi, occupied.x + span.x_max);
            if (tx_lo > tx_hi) {
              continue;
            }
            std::int32_t py = ty + ring_y_;
            if (py >= config_.size_y) {
              py -= config_.size_y;
            }
            const std::size_t py_offset = static_cast<std::size_t>(py) * size_x;
            for (std::int32_t tz = z_lo; tz <= z_hi; ++tz) {
              std::int32_t pz = tz + ring_z_;
              if (pz >= config_.size_z) {
                pz -= config_.size_z;
              }
              const std::size_t row_base = static_cast<std::size_t>(pz) * plane + py_offset;
              if (tx_hi < wrap_x) {
                decrement_span(row_base, tx_lo + ring_x_, tx_hi + ring_x_);
              } else if (tx_lo >= wrap_x) {
                decrement_span(row_base, tx_lo - wrap_x, tx_hi - wrap_x);
              } else {
                decrement_span(row_base, tx_lo + ring_x_, config_.size_x - 1);
                decrement_span(row_base, 0, tx_hi - wrap_x);
              }
            }
          }
        }
      }
      cells_[index] = Cell{config_.min_log_odds - kUnknownLogOddsOffset};
      if (track_decay) {
        last_observed_ns_[index] = 0;
      }
      SetBit(observed_bits_, index, false);
      SetBit(measured_occupied_bits_, index, false);
      SetBit(known_free_bits_, index, false);
      SetBit(occupied_bits_, index, false);
      inflation_counts_[index] = 0U;
      SetBit(inflated_bits_, index, false);
      ray_total_counts_[index] = 0U;
      ray_hit_counts_[index] = 0U;
    }
  }

  origin_x_m_ += static_cast<double>(shift_x) * config_.resolution_m;
  origin_y_m_ += static_cast<double>(shift_y) * config_.resolution_m;
  origin_z_m_ += static_cast<double>(shift_z) * config_.resolution_m;
  ring_x_ = PositiveMod(ring_x_ + shift_x, config_.size_x);
  ring_y_ = PositiveMod(ring_y_ + shift_y, config_.size_y);
  ring_z_ = PositiveMod(ring_z_ + shift_z, config_.size_z);
  stamp_ns_ = std::max(stamp_ns_, stamp_ns);
  if (commit_revision) {
    ++generation_;
    collision_dirty_ = false;
  }
  last_rolled_out_ = chunk;
  return chunk;
}

RollingOccupancyGrid::RollResult RollingOccupancyGrid::RollToCenterLocked(
    double center_x_m,
    double center_y_m,
    double center_z_m,
    std::int64_t stamp_ns,
    bool commit_revision) {
  if (!IsFinite(center_x_m) || !IsFinite(center_y_m) || !IsFinite(center_z_m) ||
      stamp_ns < 0) {
    throw std::invalid_argument("rolling occupancy center is invalid");
  }
  const auto current_cell = [this](double value, double origin) {
    const auto global = static_cast<std::int64_t>(std::floor(value / config_.resolution_m));
    const auto minimum = static_cast<std::int64_t>(
        std::llround(origin / config_.resolution_m));
    return global - minimum;
  };
  const std::int64_t shift_x = current_cell(center_x_m, origin_x_m_) - config_.size_x / 2;
  const std::int64_t shift_y = current_cell(center_y_m, origin_y_m_) - config_.size_y / 2;
  const std::int64_t shift_z = current_cell(center_z_m, origin_z_m_) - config_.size_z / 2;
  const std::int32_t threshold_x = config_.size_x / 2 - config_.roll_margin_x;
  const std::int32_t threshold_y = config_.size_y / 2 - config_.roll_margin_y;
  const std::int32_t threshold_z = config_.size_z / 2 - config_.roll_margin_z;
  if (std::abs(shift_x) < threshold_x &&
      std::abs(shift_y) < threshold_y &&
      std::abs(shift_z) < threshold_z) {
    RollResult result;
    result.chunk.frame_id = frame_id_;
    result.chunk.stamp_ns = stamp_ns;
    result.chunk.generation = generation_;
    result.chunk.resolution_m = static_cast<float>(config_.resolution_m);
    return result;
  }

  const auto world_cell = [this](double value) {
    return static_cast<std::int64_t>(std::floor(value / config_.resolution_m));
  };
  const auto origin_cell = [this](double value) {
    return static_cast<std::int64_t>(std::llround(value / config_.resolution_m));
  };
  const std::int64_t desired_x = world_cell(center_x_m) - config_.size_x / 2;
  const std::int64_t desired_y = world_cell(center_y_m) - config_.size_y / 2;
  const std::int64_t desired_z = world_cell(center_z_m) - config_.size_z / 2;
  const std::int64_t shift_x_64 = desired_x - origin_cell(origin_x_m_);
  const std::int64_t shift_y_64 = desired_y - origin_cell(origin_y_m_);
  const std::int64_t shift_z_64 = desired_z - origin_cell(origin_z_m_);
  const auto checked_shift = [](std::int64_t value) {
    if (value < std::numeric_limits<std::int32_t>::min() ||
        value > std::numeric_limits<std::int32_t>::max()) {
      throw std::overflow_error("rolling occupancy window shift exceeds int32 range");
    }
    return static_cast<std::int32_t>(value);
  };
  RollResult result;
  result.chunk = RollByLocked(
      checked_shift(shift_x_64),
      checked_shift(shift_y_64),
      checked_shift(shift_z_64),
      stamp_ns,
      commit_revision);
  result.rolled = true;
  return result;
}

RollingOccupancyCellChunk RollingOccupancyGrid::RollToCenter(
    double center_x_m,
    double center_y_m,
    double center_z_m,
    std::int64_t stamp_ns) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  return RollToCenterLocked(center_x_m, center_y_m, center_z_m, stamp_ns, true).chunk;
}

template <typename Callback>
void RollingOccupancyGrid::TraceRayFree(
    double origin_x_m,
    double origin_y_m,
    double origin_z_m,
    const CellCoord& sensor,
    double end_x_m,
    double end_y_m,
    double end_z_m,
    const CellCoord& endpoint,
    Callback&& callback) const {
  if (endpoint == sensor) {
    return;
  }

  CellCoord current = endpoint;
  const std::int32_t size_x = config_.size_x;
  const std::int32_t size_y = config_.size_y;
  const std::int32_t size_z = config_.size_z;
  const std::size_t size_x_u = static_cast<std::size_t>(size_x);
  const std::size_t size_y_u = static_cast<std::size_t>(size_y);

  std::int32_t px = current.x + ring_x_;
  if (px >= size_x) px -= size_x;
  std::int32_t py = current.y + ring_y_;
  if (py >= size_y) py -= size_y;
  std::int32_t pz = current.z + ring_z_;
  if (pz >= size_z) pz -= size_z;

  const double start_x = end_x_m / config_.resolution_m;
  const double start_y = end_y_m / config_.resolution_m;
  const double start_z = end_z_m / config_.resolution_m;
  // Trace the measured segment. Cell-index deltas change its direction and can
  // clear a neighboring obstacle while missing voxels the LiDAR ray crossed.
  const double dx = (origin_x_m - end_x_m) / config_.resolution_m;
  const double dy = (origin_y_m - end_y_m) / config_.resolution_m;
  const double dz = (origin_z_m - end_z_m) / config_.resolution_m;
  const auto sign = [](double value) { return value == 0.0 ? 0 : value < 0.0 ? -1 : 1; };
  const auto integer_boundary = [](double value, double delta) {
    if (delta > 0.0) return (std::floor(value) + 1.0 - value) / delta;
    if (delta < 0.0) return (value - std::floor(value)) / -delta;
    return std::numeric_limits<double>::infinity();
  };
  const int step_x = sign(dx);
  const int step_y = sign(dy);
  const int step_z = sign(dz);
  double t_max_x = integer_boundary(start_x, dx);
  double t_max_y = integer_boundary(start_y, dy);
  double t_max_z = integer_boundary(start_z, dz);
  const double t_delta_x = dx == 0.0 ? std::numeric_limits<double>::infinity() : std::abs(1.0 / dx);
  const double t_delta_y = dy == 0.0 ? std::numeric_limits<double>::infinity() : std::abs(1.0 / dy);
  const double t_delta_z = dz == 0.0 ? std::numeric_limits<double>::infinity() : std::abs(1.0 / dz);
  const std::size_t max_steps = cells_.size();
  // Step 0 is the endpoint itself (recorded separately as hit or clipped miss);
  // subsequent steps invoke callback(physical) for each traversed free cell.
  for (std::size_t visited = 0U; !(current == sensor) && visited <= max_steps; ++visited) {
    if (visited > 0U) {
      const std::size_t physical =
          (static_cast<std::size_t>(pz) * size_y_u + static_cast<std::size_t>(py)) * size_x_u +
          static_cast<std::size_t>(px);
      callback(physical);
    }
    // An axis at the sensor cell must not step past a boundary endpoint.
    if (current.x == sensor.x) t_max_x = std::numeric_limits<double>::infinity();
    if (current.y == sensor.y) t_max_y = std::numeric_limits<double>::infinity();
    if (current.z == sensor.z) t_max_z = std::numeric_limits<double>::infinity();
    const double crossing = std::min({t_max_x, t_max_y, t_max_z});
    const double tolerance = 4.0 * std::numeric_limits<double>::epsilon() *
                             std::max(1.0, std::abs(crossing));
    // Edge/corner contact alone is not evidence that a neighboring cell is free.
    if (t_max_x - crossing <= tolerance) {
      current.x += step_x;
      t_max_x += t_delta_x;
      px += step_x;
      if (px == size_x) {
        px = 0;
      } else if (px < 0) {
        px = size_x - 1;
      }
    }
    if (t_max_y - crossing <= tolerance) {
      current.y += step_y;
      t_max_y += t_delta_y;
      py += step_y;
      if (py == size_y) {
        py = 0;
      } else if (py < 0) {
        py = size_y - 1;
      }
    }
    if (t_max_z - crossing <= tolerance) {
      current.z += step_z;
      t_max_z += t_delta_z;
      pz += step_z;
      if (pz == size_z) {
        pz = 0;
      } else if (pz < 0) {
        pz = size_z - 1;
      }
    }
    if (!InBounds(current)) {
      break;
    }
  }
}

std::size_t RollingOccupancyGrid::DecayLocked(std::int64_t now_ns) {
  if (config_.decay_after_ns == 0 || now_ns <= 0 || last_observed_ns_.empty()) {
    return 0U;
  }
  std::size_t changed = 0U;
  ForEachSetBit(observed_bits_, cells_.size(), [&](std::size_t physical) {
    Cell& cell = cells_[physical];
    const std::int64_t last_ns = last_observed_ns_[physical];
    if (!cell.observed || last_ns <= 0 ||
        now_ns - last_ns < config_.decay_after_ns) {
      return;
    }
    const double previous = cell.log_odds;
    cell.log_odds *= config_.decay_factor;
    if (std::fabs(cell.log_odds) < 1.0 / kLogOddsScale) {
      const bool had_hit_bounds = cell.has_hit_bounds;
      cell = Cell{config_.min_log_odds - kUnknownLogOddsOffset};
      cell.has_hit_bounds = had_hit_bounds;
      last_observed_ns_[physical] = 0;
    } else {
      last_observed_ns_[physical] = now_ns;
    }
    RefreshMembership(physical);
    if (cell.log_odds != previous) {
      ++changed;
    }
  });
  return changed;
}

RollingOccupancyUpdateStats RollingOccupancyGrid::Update(const MapCloudFrame& frame) {
  const PointCloudView& cloud = frame.cloud;
  const std::string incoming_frame = cloud.frame_id.empty() ? "map" : cloud.frame_id;
  if (cloud.stamp_ns < 0 || frame.decay_stamp_ns < 0 ||
      !IsFinite(frame.sensor_origin_x_m) ||
      !IsFinite(frame.sensor_origin_y_m) || !IsFinite(frame.sensor_origin_z_m)) {
    throw std::invalid_argument("rolling occupancy observation metadata is invalid");
  }
  const std::int64_t decay_stamp_ns =
      frame.decay_stamp_ns > 0 ? frame.decay_stamp_ns : cloud.stamp_ns;
  std::unique_lock<std::shared_mutex> lock(mutex_);
  if (incoming_frame != frame_id_) {
    throw std::invalid_argument(
        "rolling occupancy frame mismatch: expected '" + frame_id_ + "', received '" +
        incoming_frame + "'");
  }
  if (config_.reject_out_of_order && cloud.stamp_ns > 0 && stamp_ns_ > 0 &&
      cloud.stamp_ns < stamp_ns_) {
    throw std::invalid_argument("rolling occupancy rejected an out-of-order observation");
  }

  RollingOccupancyUpdateStats stats;
  stats.input_points = cloud.point_count;
  collision_dirty_ = false;
  if (config_.auto_roll) {
    RollResult roll = RollToCenterLocked(
        frame.sensor_origin_x_m,
        frame.sensor_origin_y_m,
        frame.sensor_origin_z_m,
        cloud.stamp_ns,
        false);
    stats.rolled = roll.rolled;
    stats.rolled_out_cells = roll.chunk.Size();
  }
  stats.decayed_cells = DecayLocked(decay_stamp_ns);

  touched_indices_.clear();
  if (touched_indices_.capacity() < cloud.point_count * 8U) {
    touched_indices_.reserve(cloud.point_count * 8U);
  }
  struct TouchGuard {
    RollingOccupancyGrid* self;
    bool active{true};
    ~TouchGuard() {
      if (!active) {
        return;
      }
      for (const std::size_t physical : self->touched_indices_) {
        self->ray_total_counts_[physical] = 0U;
        self->ray_hit_counts_[physical] = 0U;
        self->ray_endpoint_bits_[physical / kBitsPerWord] = 0U;
      }
      self->touched_indices_.clear();
    }
  } touch_guard{this};

  const std::int32_t size_x = config_.size_x;
  const std::int32_t size_y = config_.size_y;
  const std::int32_t size_z = config_.size_z;
  const double res = config_.resolution_m;
  const double max_x_m = origin_x_m_ + static_cast<double>(size_x) * res;
  const double max_y_m = origin_y_m_ + static_cast<double>(size_y) * res;
  const double max_z_m = origin_z_m_ + static_cast<double>(size_z) * res;
  const double min_bound_x = origin_x_m_ + kMapBoundaryEpsilon;
  const double min_bound_y = origin_y_m_ + kMapBoundaryEpsilon;
  const double min_bound_z = origin_z_m_ + kMapBoundaryEpsilon;
  const double max_bound_x = max_x_m - kMapBoundaryEpsilon;
  const double max_bound_y = max_y_m - kMapBoundaryEpsilon;
  const double max_bound_z = max_z_m - kMapBoundaryEpsilon;
  const std::int64_t map_min_x = static_cast<std::int64_t>(std::llround(origin_x_m_ / res));
  const std::int64_t map_min_y = static_cast<std::int64_t>(std::llround(origin_y_m_ / res));
  const std::int64_t map_min_z = static_cast<std::int64_t>(std::llround(origin_z_m_ / res));
  const double sensor_x = static_cast<double>(frame.sensor_origin_x_m);
  const double sensor_y = static_cast<double>(frame.sensor_origin_y_m);
  const double sensor_z = static_cast<double>(frame.sensor_origin_z_m);

  const auto world_to_cell_fast = [&](double x_m, double y_m, double z_m,
                                      CellCoord* out) noexcept -> bool {
    if (!(x_m >= min_bound_x && x_m <= max_bound_x &&
          y_m >= min_bound_y && y_m <= max_bound_y &&
          z_m >= min_bound_z && z_m <= max_bound_z)) {
      return false;
    }
    const std::int64_t cx = static_cast<std::int64_t>(std::floor(x_m / res)) - map_min_x;
    const std::int64_t cy = static_cast<std::int64_t>(std::floor(y_m / res)) - map_min_y;
    const std::int64_t cz = static_cast<std::int64_t>(std::floor(z_m / res)) - map_min_z;
    if (cx < 0 || cx >= size_x || cy < 0 || cy >= size_y || cz < 0 || cz >= size_z) {
      return false;
    }
    out->x = static_cast<std::int32_t>(cx);
    out->y = static_cast<std::int32_t>(cy);
    out->z = static_cast<std::int32_t>(cz);
    return true;
  };

  CellCoord sensor_coord;
  const bool sensor_in_bounds = world_to_cell_fast(sensor_x, sensor_y, sensor_z, &sensor_coord);

  const double local_range_x = config_.local_update_range_x_m > 0.0
                                   ? config_.local_update_range_x_m
                                   : 0.5 * static_cast<double>(size_x) * res;
  const double local_range_y = config_.local_update_range_y_m > 0.0
                                   ? config_.local_update_range_y_m
                                   : 0.5 * static_cast<double>(size_y) * res;
  const double local_range_z = config_.local_update_range_z_m > 0.0
                                   ? config_.local_update_range_z_m
                                   : 0.5 * static_cast<double>(size_z) * res;
  const auto record_ray_evidence = [&](std::size_t physical, bool hit) {
    if (ray_total_counts_[physical] == 0U) {
      touched_indices_.push_back(physical);
    }
    ++ray_total_counts_[physical];
    if (hit) {
      ++ray_hit_counts_[physical];
    }
  };
  const auto record_free = [&](std::size_t physical) {
    if (ray_total_counts_[physical] == 0U) {
      touched_indices_.push_back(physical);
    }
    ++ray_total_counts_[physical];
  };

  const double origins[3] = {sensor_x, sensor_y, sensor_z};
  const double minimum[3] = {origin_x_m_, origin_y_m_, origin_z_m_};
  const double maximum[3] = {max_x_m, max_y_m, max_z_m};

  for (std::size_t point = 0U; point < cloud.point_count; ++point) {
    double hit_x = ReadMapCoordinate(frame, point, 0U);
    double hit_y = ReadMapCoordinate(frame, point, 1U);
    double hit_z = ReadMapCoordinate(frame, point, 2U);
    if (!IsFinite(hit_x) || !IsFinite(hit_y) || !IsFinite(hit_z)) {
      ++stats.rejected_points;
      continue;
    }
    const double dx = hit_x - sensor_x;
    const double dy = hit_y - sensor_y;
    const double dz = hit_z - sensor_z;
    double length = std::sqrt(dx * dx + dy * dy + dz * dz);
    const bool in_local_range =
        std::abs(dx) <= local_range_x && std::abs(dy) <= local_range_y &&
        std::abs(dz) <= local_range_z;
    if (!in_local_range && length <= config_.max_ray_range_m) {
      ++stats.rejected_points;
      continue;
    }

    CellCoord hit_coord;
    CellCoord endpoint_coord;
    bool has_hit = world_to_cell_fast(hit_x, hit_y, hit_z, &hit_coord);
    if (!has_hit) {
      if (!sensor_in_bounds) {
        ++stats.rejected_points;
        continue;
      }
      const double direction[3] = {dx, dy, dz};
      double exit_t = std::numeric_limits<double>::max();
      for (std::size_t axis = 0U; axis < 3U; ++axis) {
        if (std::abs(direction[axis]) > 0.0) {
          const double max_t = (maximum[axis] - origins[axis]) / direction[axis];
          const double min_t = (minimum[axis] - origins[axis]) / direction[axis];
          if (max_t > 0.0) {
            exit_t = std::min(exit_t, max_t);
          }
          if (min_t > 0.0) {
            exit_t = std::min(exit_t, min_t);
          }
        }
      }
      if (!std::isfinite(exit_t) || exit_t == std::numeric_limits<double>::max()) {
        ++stats.rejected_points;
        continue;
      }
      const double clipped_t = exit_t - 1.0e-3;
      hit_x = sensor_x + dx * clipped_t;
      hit_y = sensor_y + dy * clipped_t;
      hit_z = sensor_z + dz * clipped_t;
      if (!world_to_cell_fast(hit_x, hit_y, hit_z, &endpoint_coord)) {
        ++stats.rejected_points;
        continue;
      }
      const double clipped_dx = hit_x - sensor_x;
      const double clipped_dy = hit_y - sensor_y;
      const double clipped_dz = hit_z - sensor_z;
      length = std::sqrt(
          clipped_dx * clipped_dx + clipped_dy * clipped_dy + clipped_dz * clipped_dz);
      if (length > config_.max_ray_range_m) {
        const double scale = config_.max_ray_range_m / length;
        hit_x = sensor_x + clipped_dx * scale;
        hit_y = sensor_y + clipped_dy * scale;
        hit_z = sensor_z + clipped_dz * scale;
        if (!world_to_cell_fast(hit_x, hit_y, hit_z, &endpoint_coord)) {
          ++stats.rejected_points;
          continue;
        }
      }
      has_hit = false;
    } else if (length > config_.max_ray_range_m) {
      const double scale = config_.max_ray_range_m / length;
      hit_x = sensor_x + dx * scale;
      hit_y = sensor_y + dy * scale;
      hit_z = sensor_z + dz * scale;
      has_hit = false;
      if (!world_to_cell_fast(hit_x, hit_y, hit_z, &endpoint_coord)) {
        ++stats.rejected_points;
        continue;
      }
    } else {
      endpoint_coord = hit_coord;
    }

    ++stats.accepted_points;
    const bool reached_hit = has_hit && endpoint_coord == hit_coord;
    const std::size_t endpoint = PhysicalIndex(endpoint_coord);
    if (reached_hit) {
      const CollisionHitBounds first{0U, hit_x, hit_y, hit_z, hit_x, hit_y, hit_z};
      auto [it, inserted] = hit_bounds_.try_emplace(endpoint, first);
      if (inserted) {
        cells_[endpoint].has_hit_bounds = true;
      }
      auto &bounds = it->second;
      if (inserted || hit_x < bounds.min_x || hit_y < bounds.min_y || hit_z < bounds.min_z ||
          hit_x > bounds.max_x || hit_y > bounds.max_y || hit_z > bounds.max_z) {
        bounds.min_x = std::min(bounds.min_x, hit_x);
        bounds.min_y = std::min(bounds.min_y, hit_y);
        bounds.min_z = std::min(bounds.min_z, hit_z);
        bounds.max_x = std::max(bounds.max_x, hit_x);
        bounds.max_y = std::max(bounds.max_y, hit_y);
        bounds.max_z = std::max(bounds.max_z, hit_z);
        collision_dirty_ = true;
      }
    }
    record_ray_evidence(endpoint, reached_hit);
    if (!BitSet(ray_endpoint_bits_, endpoint)) {
      SetBit(ray_endpoint_bits_, endpoint, true);
      ++stats.unique_rays;
    }
    // Shared voxels do not imply identical measured segments. Accumulate all
    // traversal votes; the touched-cell pass still updates probability once
    // per scan and preserves every real endpoint as live collision geometry.
    if (sensor_in_bounds) {
      TraceRayFree(
          sensor_x,
          sensor_y,
          sensor_z,
          sensor_coord,
          hit_x,
          hit_y,
          hit_z,
          endpoint_coord,
          record_free);
    }
  }

  const auto global_cell = [res](double value) {
    return static_cast<std::int64_t>(std::floor(value / res));
  };
  const std::int64_t local_min_x = std::max(map_min_x, global_cell(sensor_x - local_range_x));
  const std::int64_t local_min_y = std::max(map_min_y, global_cell(sensor_y - local_range_y));
  const std::int64_t local_min_z = std::max(map_min_z, global_cell(sensor_z - local_range_z));
  const std::int64_t local_max_x = std::min(
      map_min_x + size_x - std::int64_t{1}, global_cell(sensor_x + local_range_x));
  const std::int64_t local_max_y = std::min(
      map_min_y + size_y - std::int64_t{1}, global_cell(sensor_y + local_range_y));
  const std::int64_t local_max_z = std::min(
      map_min_z + size_z - std::int64_t{1}, global_cell(sensor_z + local_range_z));
  const bool full_window_local =
      local_min_x == map_min_x && local_max_x == map_min_x + size_x - std::int64_t{1} &&
      local_min_y == map_min_y && local_max_y == map_min_y + size_y - std::int64_t{1} &&
      local_min_z == map_min_z && local_max_z == map_min_z + size_z - std::int64_t{1};
  const bool track_decay = !last_observed_ns_.empty();

  for (const std::size_t physical : touched_indices_) {
    const std::uint32_t hits = ray_hit_counts_[physical];
    const std::uint32_t total = ray_total_counts_[physical];
    const bool hit = hits >= total - hits;
    Cell& cell = cells_[physical];
    // A new endpoint blocks immediately. Only a measured ray through this cell
    // can resolve it; a scan looking elsewhere supplies no clearing evidence.
    cell.unresolved_hit = hits > 0U;
    cell.ray_free = hits == 0U;
    cell.observed = true;
    const double update = hit ? config_.hit_log_odds : -config_.miss_log_odds;
    if (update >= 0.0 && cell.log_odds >= config_.max_log_odds) {
      if (track_decay) {
        last_observed_ns_[physical] = decay_stamp_ns;
      }
      RefreshMembership(physical);
      ray_total_counts_[physical] = 0U;
      ray_hit_counts_[physical] = 0U;
      ray_endpoint_bits_[physical / kBitsPerWord] = 0U;
      continue;
    }
    if (update <= 0.0 && cell.log_odds <= config_.min_log_odds) {
      cell.log_odds = config_.min_log_odds;
      if (track_decay) {
        last_observed_ns_[physical] = decay_stamp_ns;
      }
      RefreshMembership(physical);
      ray_total_counts_[physical] = 0U;
      ray_hit_counts_[physical] = 0U;
      ray_endpoint_bits_[physical / kBitsPerWord] = 0U;
      ++stats.free_updates;
      continue;
    }

    if (!full_window_local) {
      const CellCoord logical = PhysicalToLogical(physical);
      const std::int64_t global_x = map_min_x + logical.x;
      const std::int64_t global_y = map_min_y + logical.y;
      const std::int64_t global_z = map_min_z + logical.z;
      const bool in_local =
          global_x >= local_min_x && global_x <= local_max_x &&
          global_y >= local_min_y && global_y <= local_max_y &&
          global_z >= local_min_z && global_z <= local_max_z;
      if (!in_local) {
        cell.log_odds = config_.min_log_odds;
        RefreshMembership(physical);
      }
    }
    cell.log_odds = std::clamp(
        cell.log_odds + update, config_.min_log_odds, config_.max_log_odds);
    if (hit) {
      cell.hits = SaturatingIncrement(cell.hits);
      ++stats.hit_updates;
    } else {
      cell.misses = SaturatingIncrement(cell.misses);
      ++stats.free_updates;
    }
    if (track_decay) {
      last_observed_ns_[physical] = decay_stamp_ns;
    }
    RefreshMembership(physical);
    ray_total_counts_[physical] = 0U;
    ray_hit_counts_[physical] = 0U;
    ray_endpoint_bits_[physical / kBitsPerWord] = 0U;
  }
  touched_indices_.clear();
  touch_guard.active = false;
  if (stats.rolled || collision_dirty_) {
    ++generation_;
  }
  collision_dirty_ = false;
  stamp_ns_ = std::max(stamp_ns_, cloud.stamp_ns);
  stats.generation = generation_;
  last_stats_ = stats;
  return stats;
}

std::size_t RollingOccupancyGrid::Decay(std::int64_t now_ns) {
  if (now_ns < 0) {
    throw std::invalid_argument("rolling occupancy decay timestamp is invalid");
  }
  std::unique_lock<std::shared_mutex> lock(mutex_);
  collision_dirty_ = false;
  const std::size_t changed = DecayLocked(now_ns);
  if (collision_dirty_) {
    ++generation_;
  }
  collision_dirty_ = false;
  last_stats_ = {};
  last_stats_.decayed_cells = changed;
  last_stats_.generation = generation_;
  return changed;
}

OccupancyState RollingOccupancyGrid::StateAt(double x_m, double y_m, double z_m) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  CellCoord coord;
  if (!WorldToCell(x_m, y_m, z_m, &coord)) {
    return OccupancyState::kUnknown;
  }
  return StateFor(cells_[PhysicalIndex(coord)]);
}

RollingOccupancyGrid::ObservedFreeQuery::ObservedFreeQuery(
    const RollingOccupancyGrid& grid, float voxel_size_m)
    : lock_(grid.mutex_), grid_(&grid) {
  if (!IsFinite(voxel_size_m) || voxel_size_m <= 0.0F) {
    throw std::invalid_argument("surface voxel size must be finite and positive");
  }
  const double res = grid_->config_.resolution_m;
  half_m_ = static_cast<double>(voxel_size_m) * 0.49999;
  const double max_x_m = grid_->origin_x_m_ + static_cast<double>(grid_->config_.size_x) * res;
  const double max_y_m = grid_->origin_y_m_ + static_cast<double>(grid_->config_.size_y) * res;
  const double max_z_m = grid_->origin_z_m_ + static_cast<double>(grid_->config_.size_z) * res;
  min_bound_x_ = grid_->origin_x_m_ + kMapBoundaryEpsilon;
  min_bound_y_ = grid_->origin_y_m_ + kMapBoundaryEpsilon;
  min_bound_z_ = grid_->origin_z_m_ + kMapBoundaryEpsilon;
  max_bound_x_ = max_x_m - kMapBoundaryEpsilon;
  max_bound_y_ = max_y_m - kMapBoundaryEpsilon;
  max_bound_z_ = max_z_m - kMapBoundaryEpsilon;
  map_min_x_ = static_cast<std::int64_t>(std::llround(grid_->origin_x_m_ / res));
  map_min_y_ = static_cast<std::int64_t>(std::llround(grid_->origin_y_m_ / res));
  map_min_z_ = static_cast<std::int64_t>(std::llround(grid_->origin_z_m_ / res));

  const auto key_range = [](double origin_m, double max_m, double half_m, double voxel_m,
                            std::int32_t* min_key, std::int32_t* max_key) {
    const double lo_m = origin_m + half_m;
    const double hi_m = max_m - half_m;
    if (lo_m > hi_m) {
      *min_key = 1;
      *max_key = 0;
      return;
    }
    const double lo_k = std::floor(lo_m / voxel_m) - 2.0;
    const double hi_k = std::ceil(hi_m / voxel_m) + 2.0;
    constexpr double kMinI32 = static_cast<double>(std::numeric_limits<std::int32_t>::min());
    constexpr double kMaxI32 = static_cast<double>(std::numeric_limits<std::int32_t>::max());
    *min_key = static_cast<std::int32_t>(std::clamp(lo_k, kMinI32, kMaxI32));
    *max_key = static_cast<std::int32_t>(std::clamp(hi_k, kMinI32, kMaxI32));
  };
  const double voxel_m = static_cast<double>(voxel_size_m);
  key_range(grid_->origin_x_m_, max_x_m, half_m_, voxel_m, &min_key_x_, &max_key_x_);
  key_range(grid_->origin_y_m_, max_y_m, half_m_, voxel_m, &min_key_y_, &max_key_y_);
  key_range(grid_->origin_z_m_, max_z_m, half_m_, voxel_m, &min_key_z_, &max_key_z_);
}

bool RollingOccupancyGrid::ObservedFreeQuery::IsCenterFree(
    double x_m, double y_m, double z_m) const noexcept {
  const double x_lo = x_m - half_m_;
  const double y_lo = y_m - half_m_;
  const double z_lo = z_m - half_m_;
  const double x_hi = x_m + half_m_;
  const double y_hi = y_m + half_m_;
  const double z_hi = z_m + half_m_;
  if (!(x_lo >= min_bound_x_ && x_hi <= max_bound_x_ &&
        y_lo >= min_bound_y_ && y_hi <= max_bound_y_ &&
        z_lo >= min_bound_z_ && z_hi <= max_bound_z_)) {
    return false;
  }
  const double res = grid_->config_.resolution_m;
  const std::int64_t lx0 = static_cast<std::int64_t>(std::floor(x_lo / res)) - map_min_x_;
  const std::int64_t ly0 = static_cast<std::int64_t>(std::floor(y_lo / res)) - map_min_y_;
  const std::int64_t lz0 = static_cast<std::int64_t>(std::floor(z_lo / res)) - map_min_z_;
  const std::int64_t lx1 = static_cast<std::int64_t>(std::floor(x_hi / res)) - map_min_x_;
  const std::int64_t ly1 = static_cast<std::int64_t>(std::floor(y_hi / res)) - map_min_y_;
  const std::int64_t lz1 = static_cast<std::int64_t>(std::floor(z_hi / res)) - map_min_z_;
  const std::int32_t size_x = grid_->config_.size_x;
  const std::int32_t size_y = grid_->config_.size_y;
  const std::int32_t size_z = grid_->config_.size_z;
  if (lx0 < 0 || lx1 >= size_x || ly0 < 0 || ly1 >= size_y || lz0 < 0 || lz1 >= size_z) {
    return false;
  }
  const std::size_t size_x_u = static_cast<std::size_t>(size_x);
  const std::size_t plane = size_x_u * static_cast<std::size_t>(size_y);
  const std::int32_t rx = grid_->ring_x_;
  const std::int32_t ry = grid_->ring_y_;
  const std::int32_t rz = grid_->ring_z_;
  const auto& known_free = grid_->known_free_bits_;
  for (auto iz = static_cast<std::int32_t>(lz0); iz <= static_cast<std::int32_t>(lz1); ++iz) {
    std::int32_t pz = iz + rz;
    if (pz >= size_z) pz -= size_z;
    const std::size_t z_off = static_cast<std::size_t>(pz) * plane;
    for (auto iy = static_cast<std::int32_t>(ly0); iy <= static_cast<std::int32_t>(ly1); ++iy) {
      std::int32_t py = iy + ry;
      if (py >= size_y) py -= size_y;
      const std::size_t row_off = z_off + static_cast<std::size_t>(py) * size_x_u;
      for (auto ix = static_cast<std::int32_t>(lx0); ix <= static_cast<std::int32_t>(lx1); ++ix) {
        std::int32_t px = ix + rx;
        if (px >= size_x) px -= size_x;
        if (!BitSet(known_free, row_off + static_cast<std::size_t>(px))) {
          return false;
        }
      }
    }
  }
  return true;
}

RollingOccupancyGrid::ObservedFreeQuery RollingOccupancyGrid::QueryObservedFree(
    float voxel_size_m) const {
  return ObservedFreeQuery(*this, voxel_size_m);
}

std::vector<std::uint8_t> RollingOccupancyGrid::ObservedFreeVoxels(
    const PointCloudView& centers, float voxel_size_m) const {
  const auto query = QueryObservedFree(voxel_size_m);
  std::vector<std::uint8_t> result(centers.point_count, 0U);
  for (std::size_t i = 0; i < centers.point_count; ++i) {
    const double x = ReadCoordinate(centers, i, 0U);
    const double y = ReadCoordinate(centers, i, 1U);
    const double z = ReadCoordinate(centers, i, 2U);
    result[i] = query.IsCenterFree(x, y, z) ? 1U : 0U;
  }
  return result;
}

double RollingOccupancyGrid::OccupancyProbability(double x_m, double y_m, double z_m) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  CellCoord coord;
  if (!WorldToCell(x_m, y_m, z_m, &coord)) {
    return 0.5F;
  }
  const Cell& cell = cells_[PhysicalIndex(coord)];
  return cell.observed ? Probability(cell.log_odds) : 0.5F;
}

bool RollingOccupancyGrid::Contains(double x_m, double y_m, double z_m) const {
  return StateAt(x_m, y_m, z_m) == OccupancyState::kOccupied;
}

bool RollingOccupancyGrid::InflatedContains(double x_m, double y_m, double z_m) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  CellCoord coord;
  if (!WorldToCell(x_m, y_m, z_m, &coord)) {
    return true;
  }
  return BitSet(inflated_bits_, PhysicalIndex(coord));
}

RollingOccupancySnapshot RollingOccupancyGrid::Snapshot() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  RollingOccupancySnapshot snapshot;
  snapshot.frame_id = frame_id_;
  snapshot.stamp_ns = stamp_ns_;
  snapshot.generation = generation_;
  snapshot.resolution_m = config_.resolution_m;
  snapshot.size_x = config_.size_x;
  snapshot.size_y = config_.size_y;
  snapshot.size_z = config_.size_z;
  snapshot.origin_x_m = origin_x_m_;
  snapshot.origin_y_m = origin_y_m_;
  snapshot.origin_z_m = origin_z_m_;
  snapshot.state.assign(cells_.size(), static_cast<std::uint8_t>(OccupancyState::kUnknown));
  snapshot.log_odds_q8.assign(cells_.size(), 0);
  ForEachSetBit(observed_bits_, cells_.size(), [&](std::size_t physical) {
    const CellCoord logical_coord = PhysicalToLogical(physical);
    const std::size_t logical =
        (static_cast<std::size_t>(logical_coord.z) * static_cast<std::size_t>(config_.size_y) +
         static_cast<std::size_t>(logical_coord.y)) *
            static_cast<std::size_t>(config_.size_x) +
        static_cast<std::size_t>(logical_coord.x);
    const Cell& cell = cells_[physical];
    snapshot.state[logical] = static_cast<std::uint8_t>(StateFor(cell));
    snapshot.log_odds_q8[logical] = QuantizeLogOdds(cell.log_odds);
  });
  snapshot.Validate();
  return snapshot;
}

Grid2D RollingOccupancyGrid::Project2D(double min_z_m, double max_z_m) const {
  if (!IsFinite(min_z_m) || !IsFinite(max_z_m)) {
    throw std::invalid_argument("rolling occupancy projection z bounds must be finite");
  }
  std::shared_lock<std::shared_mutex> lock(mutex_);
  Grid2D grid = makeGrid2D(
      config_.size_y,
      config_.size_x,
      config_.resolution_m,
      origin_x_m_,
      origin_y_m_,
      -1.0F);
  const double inverse_resolution = 1.0 / config_.resolution_m;
  const double max_z_d = static_cast<double>(config_.size_z);
  const std::int32_t min_layer = static_cast<std::int32_t>(std::clamp(
      std::ceil((min_z_m - origin_z_m_) * inverse_resolution - 0.5),
      0.0,
      max_z_d));
  const std::int32_t max_layer_exclusive = static_cast<std::int32_t>(std::clamp(
      std::floor((max_z_m - origin_z_m_) * inverse_resolution - 0.5) + 1.0,
      0.0,
      max_z_d));
  if (min_layer >= max_layer_exclusive) {
    return grid;
  }

  const std::size_t size_x = static_cast<std::size_t>(config_.size_x);
  const std::size_t size_y = static_cast<std::size_t>(config_.size_y);
  const std::size_t plane = size_x * size_y;
  const std::size_t ring_x = static_cast<std::size_t>(ring_x_);
  const std::size_t first_len = size_x - ring_x;

  const auto project_span = [&](std::size_t phys_bit,
                                std::size_t logical_x,
                                std::size_t count,
                                float* dst_row) {
    while (count > 0U) {
      const std::size_t word_idx = phys_bit / kBitsPerWord;
      const std::size_t bit_off = phys_bit % kBitsPerWord;
      const std::size_t chunk = std::min(count, kBitsPerWord - bit_off);
      const std::uint64_t mask =
          chunk == kBitsPerWord ? ~std::uint64_t{0} : ((std::uint64_t{1} << chunk) - 1U);
      std::uint64_t occ = (measured_occupied_bits_[word_idx] >> bit_off) & mask;
      std::uint64_t free = (known_free_bits_[word_idx] >> bit_off) & mask;
      if ((occ | free) != 0U) {
        while (occ != 0U) {
          const unsigned bit = CountTrailingZeros64(occ);
          dst_row[logical_x + static_cast<std::size_t>(bit)] = 100.0F;
          occ &= occ - 1U;
        }
        while (free != 0U) {
          const unsigned bit = CountTrailingZeros64(free);
          float& cell_val = dst_row[logical_x + static_cast<std::size_t>(bit)];
          if (cell_val < 0.0F) {
            cell_val = 0.0F;
          }
          free &= free - 1U;
        }
      }
      phys_bit += chunk;
      logical_x += chunk;
      count -= chunk;
    }
  };

  for (std::int32_t lz = min_layer; lz < max_layer_exclusive; ++lz) {
    std::int32_t pz = lz + ring_z_;
    if (pz >= config_.size_z) {
      pz -= config_.size_z;
    }
    const std::size_t phys_plane = static_cast<std::size_t>(pz) * plane;
    for (std::int32_t ly = 0; ly < config_.size_y; ++ly) {
      std::int32_t py = ly + ring_y_;
      if (py >= config_.size_y) {
        py -= config_.size_y;
      }
      const std::size_t phys_row = phys_plane + static_cast<std::size_t>(py) * size_x;
      float* dst_row = grid.data.data() + static_cast<std::size_t>(ly) * size_x;
      project_span(phys_row + ring_x, 0U, first_len, dst_row);
      if (ring_x > 0U) {
        project_span(phys_row, first_len, ring_x, dst_row);
      }
    }
  }
  return grid;
}

RollingInflatedSnapshot RollingOccupancyGrid::InflatedSnapshot() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  RollingInflatedSnapshot snapshot;
  snapshot.frame_id = frame_id_;
  snapshot.stamp_ns = stamp_ns_;
  snapshot.generation = generation_;
  snapshot.resolution_m = config_.resolution_m;
  snapshot.size_x = config_.size_x;
  snapshot.size_y = config_.size_y;
  snapshot.size_z = config_.size_z;
  snapshot.origin_x_m = origin_x_m_;
  snapshot.origin_y_m = origin_y_m_;
  snapshot.origin_z_m = origin_z_m_;
  snapshot.occupied_cells = CountSetBits(inflated_bits_);
  snapshot.occupied_bits.assign(PackedByteCount(cells_.size()), 0U);
  snapshot.measured_occupied_bits.assign(snapshot.occupied_bits.size(), 0U);
  snapshot.known_free_bits.assign(snapshot.occupied_bits.size(), 0U);
  const auto pack = [&](const std::vector<std::uint64_t>& physical_bits,
                        std::vector<std::uint8_t>& logical_bits) {
    if (ring_x_ == 0 && ring_y_ == 0 && ring_z_ == 0) {
      std::size_t byte = 0U;
      for (const std::uint64_t word : physical_bits) {
        for (unsigned shift = 0U; shift < 64U && byte < logical_bits.size(); shift += 8U) {
          logical_bits[byte++] = static_cast<std::uint8_t>(word >> shift);
        }
      }
      return;
    }
    const std::size_t size_x = static_cast<std::size_t>(config_.size_x);
    const std::size_t size_y = static_cast<std::size_t>(config_.size_y);
    const std::size_t plane = size_x * size_y;
    const std::size_t ring_x = static_cast<std::size_t>(ring_x_);
    const std::size_t first_len = size_x - ring_x;
    for (std::int32_t lz = 0; lz < config_.size_z; ++lz) {
      std::int32_t pz = lz + ring_z_;
      if (pz >= config_.size_z) {
        pz -= config_.size_z;
      }
      const std::size_t phys_plane = static_cast<std::size_t>(pz) * plane;
      const std::size_t log_plane = static_cast<std::size_t>(lz) * plane;
      for (std::int32_t ly = 0; ly < config_.size_y; ++ly) {
        std::int32_t py = ly + ring_y_;
        if (py >= config_.size_y) {
          py -= config_.size_y;
        }
        const std::size_t phys_row = phys_plane + static_cast<std::size_t>(py) * size_x;
        const std::size_t log_row = log_plane + static_cast<std::size_t>(ly) * size_x;
        CopyBitSpan(physical_bits, phys_row + ring_x, logical_bits, log_row, first_len);
        if (ring_x > 0U) {
          CopyBitSpan(physical_bits, phys_row, logical_bits, log_row + first_len, ring_x);
        }
      }
    }
  };
  pack(inflated_bits_, snapshot.occupied_bits);
  pack(measured_occupied_bits_, snapshot.measured_occupied_bits);
  pack(known_free_bits_, snapshot.known_free_bits);
  snapshot.hit_bounds.reserve(hit_bounds_.size());
  for (const auto &[physical, stored] : hit_bounds_) {
    if (!BitSet(measured_occupied_bits_, physical)) continue;
    const CellCoord logical = PhysicalToLogical(physical);
    auto bounds = stored;
    bounds.cell_index = static_cast<std::uint32_t>(
        (static_cast<std::size_t>(logical.z) * config_.size_y + logical.y) *
            config_.size_x + logical.x);
    snapshot.hit_bounds.push_back(bounds);
  }
  snapshot.Validate();
  return snapshot;
}

RollingOccupancyCellChunk RollingOccupancyGrid::ObservedCellsLocked() const {
  std::vector<std::size_t> indices;
  indices.reserve(CountSetBits(observed_bits_));
  ForEachSetBit(observed_bits_, cells_.size(), [&](std::size_t physical) {
    indices.push_back(physical);
  });
  return ChunkFromPhysicalIndices(indices, stamp_ns_, generation_);
}

RollingOccupancyCellChunk RollingOccupancyGrid::ObservedCells() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return ObservedCellsLocked();
}

RollingOccupancyCellChunk RollingOccupancyGrid::LastRolledOut() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return last_rolled_out_;
}

RollingOccupancyUpdateStats RollingOccupancyGrid::LastStats() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return last_stats_;
}

RollingOccupancyConfig RollingOccupancyGrid::Config() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return config_;
}

std::uint64_t RollingOccupancyGrid::Generation() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return generation_;
}

}  // namespace lingtu::maps::layers
