#include "input/active/octomap.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <system_error>
#include <unordered_set>
#include <utility>


#include "lingtu/maps/no_go.hpp"
#include "nav/cpp/planning/global/octoplanner/octoplanner3d_core.hpp"
#include "nav/cpp/platform/runtime.hpp"

namespace lingtu::nav::endpoint {
namespace {

constexpr std::uintmax_t kDirectReadSavedMapMinBytes = 16U * 1024U * 1024U;
constexpr const char *kContentEpochFilename = ".content_epoch";

struct OwnedSnapshots {
  std::mutex mutex;
  std::unordered_set<std::string> paths;
};

OwnedSnapshots &ownedSnapshots() {
  static auto *registry = new OwnedSnapshots();
  return *registry;
}

void registerOwnedSnapshot(const std::filesystem::path &path) {
  std::lock_guard<std::mutex> lock(ownedSnapshots().mutex);
  ownedSnapshots().paths.insert(path.string());
}

bool takeOwnedSnapshot(const std::filesystem::path &path) {
  std::lock_guard<std::mutex> lock(ownedSnapshots().mutex);
  return ownedSnapshots().paths.erase(path.string()) > 0U;
}

bool isImmutableSavedMapArtifact(const std::filesystem::path &source,
                                 const lingtu::nav::plan::MapIdentity &identity,
                                 std::uintmax_t size) {
  std::error_code error;
  const auto map_dir = source.parent_path();
  if (std::filesystem::exists(map_dir / ".build_lock", error) || error) {
    return false;
  }
  // Committed saved-map directories publish `.content_epoch` as their final
  // atomic commit point and forbid in-place mutation of active saved maps.
  const auto epoch_path = map_dir / kContentEpochFilename;
  if (std::filesystem::is_regular_file(epoch_path, error) && !error) {
    std::ifstream epoch_file(epoch_path, std::ios::binary);
    std::int64_t persisted_epoch = 0;
    std::string trailing;
    if ((epoch_file >> persisted_epoch) && !(epoch_file >> trailing) &&
        persisted_epoch == identity.content_epoch) {
      return true;
    }
    return false;
  }
  // Avoid copying multi-megabyte saved maps (e.g. 187 MB map.pcd) to `/tmp` on
  // every startup while keeping small mutable test fixtures on private snapshots.
  return size >= kDirectReadSavedMapMinBytes;
}

std::filesystem::path copyPrivateSnapshot(const std::filesystem::path &source,
                                          std::string *error) {
  static std::atomic<std::uint64_t> sequence{0U};
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto process_id = lingtu::nav::platform::processId();
  const auto extension = source.extension().string();
  const auto suffix = extension.empty() ? std::string(".pcd") : extension;
  for (int attempt = 0; attempt < 16; ++attempt) {
    const auto target = std::filesystem::temp_directory_path() /
                        ("lingtu-nav-octomap-" + std::to_string(process_id) + "-" +
                         std::to_string(stamp) + "-" +
                         std::to_string(sequence.fetch_add(1U)) + suffix);
    std::error_code ec;
    if (!std::filesystem::copy_file(source, target, std::filesystem::copy_options::none, ec)) {
      if (ec == std::errc::file_exists) {
        continue;
      }
      if (error != nullptr) {
        *error = "failed to snapshot octomap: " + ec.message();
      }
      return {};
    }
    return target;
  }
  if (error != nullptr) {
    *error = "failed to allocate a private octomap snapshot";
  }
  return {};
}

bool sameFileState(const std::filesystem::path &path,
                   std::uintmax_t size,
                   std::filesystem::file_time_type modified) {
  std::error_code error;
  return std::filesystem::file_size(path, error) == size && !error &&
         std::filesystem::last_write_time(path, error) == modified && !error;
}

}  // namespace

ValidatedOctomap::ValidatedOctomap(std::filesystem::path load_path,
                                   lingtu::nav::plan::MapIdentity identity,
                                   std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> no_go_regions)
    : load_path_(std::move(load_path)), identity_(std::move(identity)),
      no_go_regions_(std::move(no_go_regions)) {}

ValidatedOctomap::~ValidatedOctomap() {
  if (takeOwnedSnapshot(load_path_)) {
    std::error_code error;
    std::filesystem::remove(load_path_, error);
  }
}

ActiveOctomapGateResult ActiveOctomapGate::prepare(
    const std::filesystem::path &configured_octomap_path) const {
  const auto bound = currentIdentity(configured_octomap_path);
  if (!bound.ok()) {
    return {nullptr, bound.reason};
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (cached_artifact_ && std::filesystem::is_regular_file(cached_artifact_->loadPath())) {
    return {cached_artifact_, {}};
  }

  std::error_code error;
  const auto source = std::filesystem::canonical(configured_octomap_path, error);
  const auto size = std::filesystem::file_size(source, error);
  if (error) {
    return {nullptr, "cannot read configured octomap: " + error.message()};
  }
  const auto modified = std::filesystem::last_write_time(source, error);
  if (error) {
    return {nullptr, "cannot inspect configured octomap: " + error.message()};
  }
  std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> no_go_regions;
  try {
    no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
        lingtu::maps::ReadNoGoRegions(source.parent_path()));
  } catch (const std::exception& error) {
    return {nullptr, std::string("cannot load no-go regions: ") + error.what()};
  }
  if (isImmutableSavedMapArtifact(source, *bound.identity, size)) {
    if (!sameFileState(source, size, modified)) {
      return {nullptr, "octomap changed while it was being loaded"};
    }
    cached_artifact_ = std::shared_ptr<const ValidatedOctomap>(
        new ValidatedOctomap(source, *bound.identity, std::move(no_go_regions)));
    return {cached_artifact_, {}};
  }
  std::string copy_error;
  auto snapshot = copyPrivateSnapshot(source, &copy_error);
  if (snapshot.empty()) {
    return {nullptr, copy_error};
  }
  if (!sameFileState(source, size, modified)) {
    std::filesystem::remove(snapshot, error);
    return {nullptr, "octomap changed while it was being loaded"};
  }
  // Keep the source stamp so persistent preparation survives private snapshots.
  std::filesystem::last_write_time(snapshot, modified, error);
  if (error) {
    std::fprintf(stderr,"navd snapshot stamp not preserved; prepared cache may rebuild: %s\n",
                 error.message().c_str());
  }
  registerOwnedSnapshot(snapshot);
  cached_artifact_ = std::shared_ptr<const ValidatedOctomap>(
      new ValidatedOctomap(std::move(snapshot), *bound.identity, std::move(no_go_regions)));
  return {cached_artifact_, {}};
}

lingtu::nav::plan::GlobalPlanResult runWithActiveOctomap(
    const ActiveOctomapGate &gate, const std::filesystem::path &configured_octomap_path,
    const lingtu::nav::plan::GlobalPlanRequest &request,
    const lingtu::nav::plan::GlobalPlanCancelCheck &cancel_check, const OctomapPlanner &planner) {
  if (cancel_check && cancel_check()) {
    lingtu::nav::plan::GlobalPlanResult result;
    result.cancelled = true;
    result.options = request.options;
    return result;
  }
  auto prepared = gate.prepare(configured_octomap_path);
  if (!prepared.ok()) {
    throw std::runtime_error("active_octomap_gate_rejected: " + prepared.reason);
  }
  auto constrained = request;
  constrained.no_go_regions = prepared.artifact->noGoRegions();
  auto result = planner(prepared.artifact->loadPath(), prepared.artifact->identity(),
                        constrained, cancel_check);
  result.map_identity = prepared.artifact->identity();
  return result;
}

lingtu::nav::plan::GlobalPlanResult runWithActiveOctomap(
    const ActiveOctomapGate &gate, const std::filesystem::path &configured_octomap_path,
    const lingtu::nav::plan::GlobalPlanRequest &request,
    const lingtu::nav::plan::GlobalPlanCancelCheck &cancel_check) {
  return runWithActiveOctomap(
      gate, configured_octomap_path, request, cancel_check,
      [](const auto &map_path, const auto &, const auto &plan_request, const auto &cancel) {
        return octoplanner3d::runtime::runPlan(map_path, plan_request, cancel);
      });
}

}  // namespace lingtu::nav::endpoint
