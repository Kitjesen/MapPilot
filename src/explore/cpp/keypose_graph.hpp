#pragma once

#include "explore_contract.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace lingtu::explore::detail {

struct KeyposeGraphConfig {
  double min_node_distance_m{0.75};
  double connect_distance_m{6.0};
  std::size_t max_nodes{4096U};
  std::size_t max_edges{16384U};
  std::size_t max_neighbor_links{6U};
};

struct KeyposeGraphStats {
  std::size_t nodes{0U};
  std::size_t edges{0U};
};

class KeyposeGraph {
 public:
  explicit KeyposeGraph(KeyposeGraphConfig config = {});
  ~KeyposeGraph();

  KeyposeGraph(const KeyposeGraph& other);
  KeyposeGraph& operator=(const KeyposeGraph& other);
  KeyposeGraph(KeyposeGraph&& other) noexcept;
  KeyposeGraph& operator=(KeyposeGraph&& other) noexcept;

  void Reset();
  [[nodiscard]] bool Update(
      const Pose2D& robot,
      const Grid2D& grid,
      std::uint64_t generation,
      const ExploreCancelCheck& cancel,
      std::string* reason);

  [[nodiscard]] std::vector<Pose2D> RouteHome() const;
  [[nodiscard]] const Pose2D* Home() const;
  [[nodiscard]] KeyposeGraphStats Stats() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lingtu::explore::detail
