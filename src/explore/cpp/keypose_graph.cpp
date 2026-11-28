#include "keypose_graph.hpp"

#include <stdexcept>
#include <utility>

#include "explore_ffi_bridge.hpp"

namespace lingtu::explore::detail {

struct KeyposeGraph::Impl {
  explicit Impl(LtExploreKeyposeGraphHandle* raw) : handle(raw) { RefreshHome(); }
  ~Impl() { lt_explore_keypose_graph_destroy(handle); }

  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete;

  void RefreshHome() {
    LtExplorePose2D pose{};
    if (handle != nullptr && lt_explore_keypose_graph_home(handle, &pose) == 1) {
      home_cache = ffi::FromPose(pose);
      has_home = true;
    } else {
      has_home = false;
    }
  }

  LtExploreKeyposeGraphHandle* handle{nullptr};
  Pose2D home_cache{};
  bool has_home{false};
};

KeyposeGraph::KeyposeGraph(KeyposeGraphConfig config) {
  ffi::EnsureAbiMatch();
  const LtExploreKeyposeConfig c_cfg{
      config.min_node_distance_m,
      config.connect_distance_m,
      config.max_nodes,
      config.max_edges,
      config.max_neighbor_links,
  };
  LtExploreKeyposeGraphHandle* raw = lt_explore_keypose_graph_create(&c_cfg);
  if (raw == nullptr) {
    const char* err = lt_explore_last_error();
    throw std::invalid_argument(err != nullptr && err[0] != '\0'
                                    ? err
                                    : "invalid keypose graph configuration");
  }
  impl_ = std::make_unique<Impl>(raw);
}

KeyposeGraph::~KeyposeGraph() = default;
KeyposeGraph::KeyposeGraph(KeyposeGraph&& other) noexcept = default;
KeyposeGraph& KeyposeGraph::operator=(KeyposeGraph&& other) noexcept = default;

KeyposeGraph::KeyposeGraph(const KeyposeGraph& other) {
  if (other.impl_ && other.impl_->handle != nullptr) {
    LtExploreKeyposeGraphHandle* cloned = lt_explore_keypose_graph_clone(other.impl_->handle);
    if (cloned == nullptr) {
      throw std::runtime_error("failed to clone keypose graph");
    }
    impl_ = std::make_unique<Impl>(cloned);
  }
}

KeyposeGraph& KeyposeGraph::operator=(const KeyposeGraph& other) {
  if (this != &other) {
    KeyposeGraph copy(other);
    impl_ = std::move(copy.impl_);
  }
  return *this;
}

void KeyposeGraph::Reset() {
  if (impl_ && impl_->handle != nullptr) {
    lt_explore_keypose_graph_reset(impl_->handle);
    impl_->has_home = false;
  }
}

bool KeyposeGraph::Update(
    const Pose2D& robot,
    const Grid2D& grid,
    std::uint64_t generation,
    const ExploreCancelCheck& cancel,
    std::string* reason) {
  if (!impl_ || impl_->handle == nullptr) {
    if (reason != nullptr) {
      *reason = "invalid_keypose_input";
    }
    return false;
  }
  const LtExplorePose2D c_robot = ffi::ToPose(robot);
  const LtExploreGridView c_grid = ffi::ToGridView(grid);
  char reason_buf[64]{};
  const int32_t rc = lt_explore_keypose_graph_update(
      impl_->handle,
      &c_robot,
      &c_grid,
      generation,
      cancel ? &ffi::CancelTrampoline : nullptr,
      cancel ? &cancel : nullptr,
      reason_buf,
      sizeof(reason_buf));
  if (rc == LT_EXPLORE_OK) {
    impl_->RefreshHome();
    return true;
  }
  if (reason != nullptr) {
    *reason = reason_buf[0] != '\0' ? std::string(reason_buf) : "keypose_update_failed";
  }
  return false;
}

std::vector<Pose2D> KeyposeGraph::RouteHome() const {
  if (!impl_ || impl_->handle == nullptr) {
    return {};
  }
  const KeyposeGraphStats stats = Stats();
  if (stats.nodes == 0U) {
    return {};
  }
  std::vector<LtExplorePose2D> buf(stats.nodes);
  const int64_t count = lt_explore_keypose_graph_route_home(impl_->handle, buf.data(), buf.size());
  if (count <= 0) {
    return {};
  }
  std::vector<Pose2D> route;
  route.reserve(static_cast<std::size_t>(count));
  for (int64_t i = 0; i < count; ++i) {
    route.push_back(ffi::FromPose(buf[static_cast<std::size_t>(i)]));
  }
  return route;
}

const Pose2D* KeyposeGraph::Home() const {
  return (impl_ && impl_->has_home) ? &impl_->home_cache : nullptr;
}

KeyposeGraphStats KeyposeGraph::Stats() const {
  LtExploreKeyposeStats stats{};
  if (impl_ && impl_->handle != nullptr) {
    lt_explore_keypose_graph_stats(impl_->handle, &stats);
  }
  return {stats.nodes, stats.edges};
}

}  // namespace lingtu::explore::detail
