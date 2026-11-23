#include "map_chunks.hpp"
#include "native_relocalizer.hpp"

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
using namespace lingtu::slam;

void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void appendRoom(pcl::PointCloud<pcl::PointXYZI>& cloud, float ox, float oy) {
  // Unequal walls, floor, and pillar constrain x, y, z, yaw for ICP.
  for (int i = 0; i < 90; ++i) {
    for (int j = 0; j < 35; ++j) {
      pcl::PointXYZI p{};
      p.x = ox - 2.0F + i * 0.065F;
      p.y = oy - 1.6F;
      p.z = -0.4F + j * 0.075F;
      cloud.push_back(p);

      p.x = ox - 2.0F;
      p.y = oy - 1.6F + i * 0.049F;
      cloud.push_back(p);

      p.x = ox - 2.0F + i * 0.065F;
      p.y = oy - 1.6F + j * 0.12F;
      p.z = -0.4F;
      cloud.push_back(p);

      if (i < 30) {
        p.x = ox + 0.8F + 0.23F * std::cos(i * 0.21F);
        p.y = oy + 0.4F + 0.23F * std::sin(i * 0.21F);
        p.z = -0.4F + j * 0.075F;
        cloud.push_back(p);
      }
    }
  }
}

Cloud makeRoomScan(float ox, float oy, const Eigen::Matrix4f& map_body) {
  pcl::PointCloud<pcl::PointXYZI> room;
  appendRoom(room, ox, oy);
  Cloud out;
  out.frame_id = "body";
  const Eigen::Matrix4f inverse = map_body.inverse();
  out.points.reserve(room.points.size());
  for (const auto& pt : room.points) {
    const Eigen::Vector4f local = inverse * Eigen::Vector4f(pt.x, pt.y, pt.z, 1.0F);
    PointXYZIT item{};
    item.x = local.x();
    item.y = local.y();
    item.z = local.z();
    out.points.push_back(item);
  }
  return out;
}

}  // namespace

int main() {
  try {
    // Build a large synthetic multi-room map (> 120k default chunk threshold)
    // spanning 0..110 m in XY with distinct rooms at (0, 0) and (100, 100).
    pcl::PointCloud<pcl::PointXYZI> big_map;
    appendRoom(big_map, 0.0F, 0.0F);
    appendRoom(big_map, 100.0F, 100.0F);
    // Add corridor / background geometry across intermediate tiles so total > 130,000 points.
    for (int tile = 1; tile <= 4; ++tile) {
      const float base = static_cast<float>(tile) * 20.0F;
      for (int i = 0; i < 180; ++i) {
        for (int j = 0; j < 160; ++j) {
          pcl::PointXYZI p{};
          p.x = base + static_cast<float>(i) * 0.09F;
          p.y = base + static_cast<float>(j) * 0.09F;
          p.z = -0.4F;
          big_map.push_back(p);
        }
      }
    }
    require(big_map.points.size() > SpatialChunkStore::kDefaultMinPointsForChunking,
            "synthetic map must exceed default chunking threshold");

    const auto dir = std::filesystem::temp_directory_path() /
        ("lingtu-map-chunks-test-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(dir);
    const auto pcd_path = dir / "map.pcd";
    require(pcl::io::savePCDFileBinary(pcd_path.string(), big_map) == 0,
            "failed to save synthetic large PCD");

    // 1. Cold open builds .chunks/manifest.bin + binary tiles.
    SpatialChunkStore cold_store;
    const auto t0 = std::chrono::steady_clock::now();
    const auto cold = cold_store.openOrBuild(pcd_path);
    const double cold_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    require(cold.ok && cold.chunked && cold.built_fresh,
            "cold openOrBuild must partition large map into spatial chunks");
    require(cold.metadata.point_count == big_map.points.size(),
            "manifest point count must match source PCD");
    require(cold_store.totalTileCount() >= 6U, "expected multiple spatial tiles");

    // 2. Warm open hits manifest.bin directly without re-parsing map.pcd.
    SpatialChunkStore warm_store;
    const auto t1 = std::chrono::steady_clock::now();
    const auto warm = warm_store.openOrBuild(pcd_path);
    const double warm_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t1).count();
    require(warm.ok && warm.chunked && !warm.built_fresh,
            "warm openOrBuild must reuse cached chunk manifest");
    require(warm.metadata.point_count == big_map.points.size(),
            "warm manifest point count mismatch");

    // 3. Radius streaming loads ONLY the local neighborhood around (0, 0).
    const auto near_origin = warm_store.loadRadius(0.0, 0.0, 20.0);
    require(near_origin && !near_origin->empty(), "expected local points around origin");
    require(near_origin->points.size() < big_map.points.size() / 4U,
            "local chunk window must stay bounded well below whole-map size");
    for (const auto& pt : near_origin->points) {
      require(std::hypot(pt.x, pt.y) <= 22.5, "distant point leaked into origin radius load");
    }

    // 4. NativeRelocalizer loads chunked map with bounded active window,
    //    relocalizes at (0, 0), then dynamically streams across 100 m to (100, 100).
    NativeRelocalizer relocalizer;
    std::string load_msg;
    const auto t2 = std::chrono::steady_clock::now();
    require(relocalizer.loadMap(pcd_path.string(), &load_msg), "chunked loadMap failed");
    const double load_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t2).count();
    require(relocalizer.isChunked(), "large map should run in chunked streaming mode");
    require(relocalizer.activeWindowPoints() < big_map.points.size(),
            "active KD-tree window must be smaller than total map");

    Eigen::Matrix4f pose_a = Eigen::Matrix4f::Identity();
    pose_a(0, 3) = 0.15F;
    pose_a(1, 3) = -0.10F;
    Pose3d guess_a;
    guess_a.x = 0.0;
    guess_a.y = 0.0;
    const auto res_a = relocalizer.relocalize(makeRoomScan(0.0F, 0.0F, pose_a), guess_a, Pose3d{});
    require(res_a.success, "seeded relocalization in room A failed");
    require(std::hypot(res_a.map_body.x - 0.15, res_a.map_body.y + 0.10) < 0.05,
            "room A relocalization pose error too large");

    // Trigger dynamic streaming 100 m away into room B.
    relocalizer.prefetchAround(100.0, 100.0);
    Eigen::Matrix4f pose_b = Eigen::Matrix4f::Identity();
    pose_b(0, 3) = 100.18F;
    pose_b(1, 3) = 99.85F;
    Pose3d guess_b;
    guess_b.x = 100.0;
    guess_b.y = 100.0;
    const auto res_b = relocalizer.relocalize(makeRoomScan(100.0F, 100.0F, pose_b), guess_b, Pose3d{});
    require(res_b.success, "dynamic cross-chunk relocalization in room B failed");
    require(std::hypot(res_b.map_body.x - 100.18, res_b.map_body.y - 99.85) < 0.05,
            "room B relocalization pose error too large");

    // 5. 100 m continuous-motion multi-chunk + concurrent prefetchAround() / relocalize()
    //    stress test proving zero map_generation_mismatch and < 0.05 m error under
    //    lock-free double-buffered window swaps.
    pcl::PointCloud<pcl::PointXYZI> corridor_map;
    for (int station = 0; station <= 5; ++station) {
      appendRoom(corridor_map, static_cast<float>(station) * 20.0F, 0.0F);
    }
    // Add corridor floor/wall geometry along x in [0, 100] so total exceeds default 120k threshold
    // while keeping each 45 m active window well below total map size.
    for (int ix = 0; ix < 1000; ++ix) {
      for (int iy = 0; iy < 62; ++iy) {
        pcl::PointXYZI p{};
        p.x = static_cast<float>(ix) * 0.1F;
        p.y = -3.1F + static_cast<float>(iy) * 0.1F;
        p.z = -0.4F;
        corridor_map.push_back(p);
      }
    }
    require(corridor_map.points.size() > SpatialChunkStore::kDefaultMinPointsForChunking,
            "100m corridor map must exceed default chunking threshold");

    const auto corridor_dir = dir / "corridor_100m";
    std::filesystem::create_directories(corridor_dir);
    const auto corridor_pcd = corridor_dir / "map.pcd";
    require(pcl::io::savePCDFileBinary(corridor_pcd.string(), corridor_map) == 0,
            "failed to save 100m corridor PCD");

    NativeRelocalizer stress_relocalizer;
    std::string stress_msg;
    require(stress_relocalizer.loadMap(corridor_pcd.string(), &stress_msg),
            "failed to load 100m corridor map");
    require(stress_relocalizer.isChunked(), "100m corridor map must run in chunked mode");
    require(stress_relocalizer.activeWindowPoints() < corridor_map.points.size(),
            "100m corridor active window must remain smaller than whole map");

    // Seed active window near station 0 before starting continuous traversal.
    stress_relocalizer.prefetchAround(0.0, 0.0);

    std::atomic<bool> prefetch_running{true};
    std::atomic<double> cursor_x{0.0};
    std::atomic<std::size_t> prefetch_calls{0U};
    std::thread prefetch_worker([&]() {
      bool flip = false;
      while (prefetch_running.load(std::memory_order_acquire)) {
        const double cx = cursor_x.load(std::memory_order_acquire);
        // Alternating +/-12 m exceeds the 10 m recenter threshold (forcing async
        // double-buffered KD-tree rebuilds and pointer swaps) while keeping cx
        // safely inside the 45 m active window radius.
        const double target_x = cx + (flip ? 12.0 : -12.0);
        flip = !flip;
        stress_relocalizer.prefetchAround(target_x, 0.0);
        prefetch_calls.fetch_add(1U, std::memory_order_relaxed);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }
    });

    struct ThreadJoinGuard {
      std::atomic<bool>& running;
      std::thread& worker;
      ~ThreadJoinGuard() {
        running.store(false, std::memory_order_release);
        if (worker.joinable()) {
          worker.join();
        }
      }
    } join_guard{prefetch_running, prefetch_worker};

    std::size_t generation_mismatches = 0U;
    std::size_t relocalize_count = 0U;
    double max_xy_err = 0.0;
    double max_z_err = 0.0;

    for (int station = 0; station <= 5; ++station) {
      const float ox = static_cast<float>(station) * 20.0F;
      // Simulate continuous 5 m motion updates approaching each 20 m chunk station.
      if (station > 0) {
        for (int step = 1; step <= 4; ++step) {
          const double mx = static_cast<double>((station - 1) * 20 + step * 5);
          cursor_x.store(mx, std::memory_order_release);
          stress_relocalizer.prefetchAround(mx, 0.0);
        }
      } else {
        cursor_x.store(0.0, std::memory_order_release);
      }

      for (int pass = 0; pass < 2; ++pass) {
        const bool refine_prediction = (pass == 1);
        const float dx = refine_prediction ? -0.12F : 0.16F;
        const float dy = refine_prediction ? 0.09F : -0.11F;
        const float yaw = refine_prediction ? -0.04F : 0.05F;

        Eigen::Matrix4f truth = Eigen::Matrix4f::Identity();
        truth.block<3, 3>(0, 0) =
            Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
        truth(0, 3) = ox + dx;
        truth(1, 3) = dy;

        Pose3d guess;
        guess.x = static_cast<double>(ox);
        guess.y = 0.0;
        guess.z = 0.0;

        const auto res = stress_relocalizer.relocalize(
            makeRoomScan(ox, 0.0F, truth), guess, Pose3d{}, refine_prediction);
        ++relocalize_count;
        if (res.message == "native_relocalizer_map_generation_mismatch") {
          ++generation_mismatches;
        }
        require(res.message != "native_relocalizer_map_generation_mismatch",
                "lock-free swap must never produce map_generation_mismatch");
        require(res.success,
                ("100m stress relocalize failed at x=" + std::to_string(ox) +
                 " pass=" + std::to_string(pass) + " msg=" + res.message).c_str());

        const double xy_err = std::hypot(
            res.map_body.x - static_cast<double>(truth(0, 3)),
            res.map_body.y - static_cast<double>(truth(1, 3)));
        const double z_err = std::abs(res.map_body.z - static_cast<double>(truth(2, 3)));
        max_xy_err = std::max(max_xy_err, xy_err);
        max_z_err = std::max(max_z_err, z_err);
        require(xy_err < 0.05, "100m stress XY error exceeded 0.05m");
        require(z_err < 0.05, "100m stress Z error exceeded 0.05m");
      }
    }

    prefetch_running.store(false, std::memory_order_release);
    prefetch_worker.join();
    require(generation_mismatches == 0U, "expected zero map_generation_mismatch");
    require(prefetch_calls.load() > 0U, "concurrent prefetch worker did not execute");

    std::cout << "test_map_chunks PASS total_points=" << big_map.points.size()
              << " tiles=" << cold_store.totalTileCount()
              << " active_window_points=" << relocalizer.activeWindowPoints()
              << " cold_ms=" << cold_ms
              << " warm_ms=" << warm_ms
              << " relocalizer_load_ms=" << load_ms
              << " stress_100m_runs=" << relocalize_count
              << " stress_prefetch_calls=" << prefetch_calls.load()
              << " stress_gen_mismatches=" << generation_mismatches
              << " stress_max_xy_err_m=" << max_xy_err
              << " stress_max_z_err_m=" << max_z_err << '\n';

    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
    return 0;
  } catch (const std::exception& exc) {
    std::cerr << "test_map_chunks FAIL: " << exc.what() << '\n';
    return 1;
  }
}
