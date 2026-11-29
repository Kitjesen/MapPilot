#include "native/dds_module.hpp"

#include "native/navigation_fixture_observation.hpp"

#include "transport/zenoh/bus.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lingtu::drivers::lidar {

class DdsModule::Impl {
 public:
  Impl(
      int domain_id,
      std::string lidar_frame,
      std::string imu_frame,
      bool navigation_fixture,
      DdsOutput output,
      bool publish_raw_packets,
      std::optional<NavigationFixtureMapIdentity> navigation_fixture_map_identity)
      : lidar_frame_(std::move(lidar_frame)),
        imu_frame_(std::move(imu_frame)),
        navigation_fixture_(navigation_fixture),
        navigation_fixture_map_identity_(std::move(navigation_fixture_map_identity)),
        output_(output),
        publish_raw_packets_(publish_raw_packets),
        diagnostics_enabled_(diagnostics_enabled_from_environment()),
        map_frame_(navigation_fixture_map_identity_.has_value()
                       ? navigation_fixture_map_identity_->frame_id
                       : "map"),
        session_(domain_id) {
    if (navigation_fixture_ && output_ == DdsOutput::Imu) {
      throw std::runtime_error("navigation fixture requires lidar DDS output");
    }
    if (output_ != DdsOutput::Imu) {
      lidar_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::LivoxFrame>(
          session_, lingtu::message::kLidarRawFrame);
      if (publish_raw_packets_) {
        raw_packet_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::LivoxFrame>(
            session_, lingtu::message::kLidarRawPacket);
      }
      odom_prior_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::Odometry>(
          session_,
          lingtu::message::kSlamOdomPrior.dds_topic,
          lingtu::dds::QosProfile::SensorStream);
      log_writer_qos("raw_frame");
      if (publish_raw_packets_) {
        log_writer_qos("raw_packet");
      }
    }
    if (output_ != DdsOutput::Lidar) {
      imu_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::Imu>(
          session_,
          lingtu::message::kImuRaw.dds_topic,
          lingtu::dds::QosProfile::SensorStream);
    }

    if (navigation_fixture_) {
      slam_odom_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::Odometry>(
          session_, lingtu::message::kSlamOdometry);
      tf_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::TFMessage>(
          session_, lingtu::message::kTf);
      registered_cloud_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::PointCloud2>(
          session_, lingtu::message::kSlamRegisteredCloud);
      localization_health_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::Text>(
          session_, lingtu::message::kSlamLocalizationHealth);
      map_observation_writer_ = lingtu::zenoh_bus::Publisher<lingtu::msg::MapObservation>(
          session_, lingtu::message::kSlamMapObservation);
    }
  }

  void publish_cloud(
      std::uint8_t lidar_id,
      std::uint64_t timestamp_ns,
      const std::vector<Point>& points) {
    require_lidar();
    publish_cloud_to(lidar_writer_, "raw_frame", lidar_id, timestamp_ns, points);
  }

  void publish_raw_packet(
      std::uint8_t lidar_id,
      std::uint64_t timestamp_ns,
      const std::vector<Point>& points) {
    require_lidar();
    if (!publish_raw_packets_) {
      return;
    }
    publish_cloud_to(
        raw_packet_writer_, "raw_packet", lidar_id, timestamp_ns, points);
  }

  void publish_imu(std::uint64_t timestamp_ns, const ImuSample& imu) {
    if (output_ == DdsOutput::Lidar) {
      throw std::runtime_error("IMU publishing is disabled");
    }
    std::lock_guard<std::mutex> lock(write_mutex_);
    lingtu::msg::Imu msg{};
    fill_header(msg.header, timestamp_ns, imu_frame_);
    msg.orientation.w = 1.0;
    msg.angular_velocity.x = imu.gyro_x;
    msg.angular_velocity.y = imu.gyro_y;
    msg.angular_velocity.z = imu.gyro_z;
    msg.linear_acceleration.x = imu.acc_x;
    msg.linear_acceleration.y = imu.acc_y;
    msg.linear_acceleration.z = imu.acc_z;
    publish_checked(imu_writer_, msg, "zenoh_publish(imu)");
  }

  void publish_odom_prior(std::uint64_t timestamp_ns, const OdomPrior& prior) {
    require_lidar();
    if (navigation_fixture_ && !observation_state_.recordPose(timestamp_ns, prior)) {
      return;
    }
    std::lock_guard<std::mutex> lock(write_mutex_);
    lingtu::msg::Odometry msg{};
    fill_odometry(msg, timestamp_ns, prior);
    publish_checked(odom_prior_writer_, msg, "zenoh_publish(odom_prior)");

    if (!navigation_fixture_) {
      return;
    }

    if (prior.has_velocity != 0) {
      const auto body_velocity = NavigationFixtureObservationState::bodyVelocity(prior);
      msg.twist.twist.linear.x = body_velocity[0];
      msg.twist.twist.linear.y = body_velocity[1];
      msg.twist.twist.linear.z = body_velocity[2];
    }
    publish_checked(slam_odom_writer_, msg, "zenoh_publish(slam_odom)");

    lingtu::msg::TransformStamped transform{};
    fill_header(transform.header, timestamp_ns, map_frame_);
    transform.child_frame_id = odom_frame_;
    transform.transform.rotation.w = 1.0;
    lingtu::msg::TFMessage tf{};
    tf.transforms.push_back(std::move(transform));
    publish_checked(tf_writer_, tf, "zenoh_publish(tf)");

    lingtu::msg::Text health{};
    health.data =
        "{\"state\":\"TRACKING\",\"ts\":" +
        std::to_string(static_cast<double>(timestamp_ns) / 1000000000.0) +
        ",\"source\":\"mujoco_navigation_fixture\"}";
    publish_checked(
        localization_health_writer_, health, "zenoh_publish(localization_health)");
  }

  void publish_registered_cloud(
      std::uint64_t timestamp_ns,
      const std::vector<Point>& points,
      std::optional<std::array<double, 3>> sensor_origin_world) {
    require_lidar();
    if (!navigation_fixture_) {
      throw std::runtime_error(
          "registered cloud publishing requires navigation fixture mode");
    }

    const NavigationFixtureObservation observation =
        observation_state_.matchScan(timestamp_ns);

    constexpr std::uint32_t point_step = 16;
    const auto width = static_cast<std::uint32_t>(points.size());
    const auto row_step = point_step * width;
    std::vector<std::uint8_t> data(static_cast<std::size_t>(row_step));
    for (std::size_t i = 0; i < points.size(); ++i) {
      const std::size_t base = i * point_step;
      write_float(data, base + 0, points[i].x);
      write_float(data, base + 4, points[i].y);
      write_float(data, base + 8, points[i].z);
      write_float(data, base + 12, points[i].intensity);
    }

    lingtu::msg::PointCloud2 msg{};
    fill_header(msg.header, timestamp_ns, body_frame_);
    msg.height = 1;
    msg.width = width;
    msg.fields = make_point_fields();
    msg.is_bigendian = false;
    msg.point_step = point_step;
    msg.row_step = row_step;
    msg.data = std::move(data);
    msg.is_dense = false;

    std::lock_guard<std::mutex> lock(write_mutex_);
    publish_checked(
        registered_cloud_writer_, msg, "zenoh_publish(registered_cloud)");

    lingtu::msg::MapObservation map_observation{};
    fill_header(map_observation.header, timestamp_ns, map_frame_);
    if (navigation_fixture_map_identity_.has_value()) {
      map_observation.reference_map_id = navigation_fixture_map_identity_->map_id;
      map_observation.reference_map_content_epoch =
          navigation_fixture_map_identity_->content_epoch;
    }
    map_observation.observation_sequence = observation.sequence;
    map_observation.reset_epoch = observation.reset_epoch;
    map_observation.sensor_frame = body_frame_;
    map_observation.map_sensor.translation.x = observation.pose.x;
    map_observation.map_sensor.translation.y = observation.pose.y;
    map_observation.map_sensor.translation.z = observation.pose.z;
    map_observation.map_sensor.rotation.x = observation.pose.qx;
    map_observation.map_sensor.rotation.y = observation.pose.qy;
    map_observation.map_sensor.rotation.z = observation.pose.qz;
    map_observation.map_sensor.rotation.w = observation.pose.qw;
    // Scan coordinates remain body-local; ray clearing starts at the LiDAR site.
    const auto origin = sensor_origin_world.value_or(
        std::array<double, 3>{observation.pose.x, observation.pose.y, observation.pose.z});
    map_observation.sensor_origin.x = origin[0];
    map_observation.sensor_origin.y = origin[1];
    map_observation.sensor_origin.z = origin[2];
    map_observation.scan = std::move(msg);
    map_observation.pose_confidence = 1.0F;
    map_observation.localization_quality = 1.0F;
    map_observation.pose_state = fixture_pose_state_;
    map_observation.pose_reason = fixture_pose_reason_;
    publish_checked(
        map_observation_writer_, map_observation, "zenoh_publish(map_observation)");
  }

 private:
  void require_lidar() const {
    if (output_ == DdsOutput::Imu) {
      throw std::runtime_error("lidar publishing is disabled");
    }
  }

  template <typename Msg>
  static void publish_checked(
      const lingtu::zenoh_bus::Publisher<Msg>& pub,
      const Msg& msg,
      const char* what) {
    if (!pub.publish(msg)) {
      throw std::runtime_error(
          std::string(what) + ": " + lingtu::zenoh_bus::last_error());
    }
  }

  void fill_odometry(
      lingtu::msg::Odometry& msg,
      std::uint64_t timestamp_ns,
      const OdomPrior& prior) const {
    fill_header(msg.header, timestamp_ns, odom_frame_);
    msg.child_frame_id = body_frame_;
    msg.pose.pose.position.x = prior.x;
    msg.pose.pose.position.y = prior.y;
    msg.pose.pose.position.z = prior.z;
    msg.pose.pose.orientation.x = prior.qx;
    msg.pose.pose.orientation.y = prior.qy;
    msg.pose.pose.orientation.z = prior.qz;
    msg.pose.pose.orientation.w = prior.qw;
    if (prior.has_velocity != 0) {
      msg.twist.twist.linear.x = prior.vx;
      msg.twist.twist.linear.y = prior.vy;
      msg.twist.twist.linear.z = prior.vz;
    }
    if (prior.has_angular_velocity != 0) {
      msg.twist.twist.angular.x = prior.wx;
      msg.twist.twist.angular.y = prior.wy;
      msg.twist.twist.angular.z = prior.wz;
    }
  }

  static void write_float(
      std::vector<std::uint8_t>& data,
      std::size_t offset,
      float value) {
    std::memcpy(data.data() + offset, &value, sizeof(value));
  }

  static std::vector<lingtu::msg::PointField> make_point_fields() {
    std::vector<lingtu::msg::PointField> fields(4);
    fields[0] = {"x", 0, 7, 1};
    fields[1] = {"y", 4, 7, 1};
    fields[2] = {"z", 8, 7, 1};
    fields[3] = {"intensity", 12, 7, 1};
    return fields;
  }

  static void encode_livox_frame_cdr(
      lingtu::cdr::Writer& w,
      std::uint64_t timestamp_ns,
      const std::string& frame_id,
      std::uint8_t lidar_id,
      const std::vector<Point>& points) {
    w.write_scalar<std::int32_t>(static_cast<std::int32_t>(timestamp_ns / 1000000000ULL));
    w.write_scalar<std::uint32_t>(static_cast<std::uint32_t>(timestamp_ns % 1000000000ULL));
    w.write_string(frame_id);
    w.write_scalar<std::uint64_t>(timestamp_ns);
    w.write_scalar<std::uint32_t>(static_cast<std::uint32_t>(points.size()));
    w.write_u8(lidar_id);
    w.write_u8(0U);
    w.write_u8(0U);
    w.write_u8(0U);
    w.write_scalar<std::uint32_t>(static_cast<std::uint32_t>(points.size()));
    for (const auto& point : points) {
      w.write_scalar<std::uint32_t>(point.offset_time_ns);
      w.write_scalar<float>(point.x);
      w.write_scalar<float>(point.y);
      w.write_scalar<float>(point.z);
      w.write_u8(static_cast<std::uint8_t>(point.intensity));
      w.write_u8(point.tag);
      w.write_u8(point.line);
    }
  }

  void publish_cloud_to(
      const lingtu::zenoh_bus::Publisher<lingtu::msg::LivoxFrame>& writer,
      const char* stream,
      std::uint8_t lidar_id,
      std::uint64_t timestamp_ns,
      const std::vector<Point>& points) {
    auto counter = lingtu::cdr::Writer::counter();
    encode_livox_frame_cdr(counter, timestamp_ns, lidar_frame_, lidar_id, points);
    const std::size_t encoded_len = counter.size();

    std::lock_guard<std::mutex> lock(write_mutex_);
    auto send = [&]() {
      return writer.publish_in_place(
          encoded_len, timestamp_ns, [&](std::uint8_t* dst, std::size_t cap) {
            auto w = lingtu::cdr::Writer::in_place(dst, cap);
            encode_livox_frame_cdr(w, timestamp_ns, lidar_frame_, lidar_id, points);
          });
    };
    if (!diagnostics_enabled_) {
      if (!send()) {
        throw std::runtime_error(
            "zenoh_publish(livox): " + lingtu::zenoh_bus::last_error());
      }
      return;
    }

    const auto write_started = std::chrono::steady_clock::now();
    const bool ok = send();
    const auto write_finished = std::chrono::steady_clock::now();
    const double write_duration_ms =
        std::chrono::duration<double, std::milli>(
            write_finished - write_started)
            .count();

    const std::uint32_t matched = writer.matched_subscribers();
    constexpr std::uint64_t kLivoxPointPayloadBytes = 24;
    const std::uint64_t payload_bytes =
        static_cast<std::uint64_t>(points.size()) *
        kLivoxPointPayloadBytes;
    const int rc = ok ? 0 : -1;
    const std::string err = ok ? "OK" : lingtu::zenoh_bus::last_error();
    std::fprintf(
        stderr,
        "{\"event\":\"livox_dds_write\",\"stream\":\"%s\","
        "\"rc\":%d,\"rc_name\":\"%s\",\"duration_ms\":%.6f,"
        "\"point_count\":%u,\"payload_bytes\":%llu,"
        "\"publication_matched_query_rc\":0,"
        "\"publication_matched_query_rc_name\":\"OK\","
        "\"publication_matched_current_count\":%u}\n",
        stream,
        rc,
        err.c_str(),
        write_duration_ms,
        static_cast<unsigned>(points.size()),
        static_cast<unsigned long long>(payload_bytes),
        matched);
    if (!ok) {
      throw std::runtime_error("zenoh_publish(livox): " + err);
    }
  }

  static bool diagnostics_enabled_from_environment() {
    const char* value =
        std::getenv("LINGTU_LIVOX_DDS_WRITE_DIAGNOSTICS");
    return value != nullptr && std::strcmp(value, "1") == 0;
  }

  void log_writer_qos(const char* stream) const {
    if (!diagnostics_enabled_) {
      return;
    }
    std::fprintf(
        stderr,
        "{\"event\":\"livox_dds_writer_qos\",\"stream\":\"%s\","
        "\"profile\":\"RawLidarStream\",\"transport\":\"zenoh\","
        "\"shm_enabled\":%s,\"get_qos_rc\":0,\"get_qos_rc_name\":\"OK\","
        "\"reliability\":\"BEST_EFFORT\",\"durability\":\"VOLATILE\","
        "\"history\":\"KEEP_LAST\",\"depth\":1,\"lifespan_ms\":-1,"
        "\"resource_limits\":{\"present\":false,\"max_samples\":-1,"
        "\"max_instances\":-1,\"max_samples_per_instance\":-1}}\n",
        stream,
        session_.shm_enabled() ? "true" : "false");
  }

  static void fill_header(
      lingtu::msg::Header& header,
      std::uint64_t timestamp_ns,
      const std::string& frame_id) {
    header.stamp.sec = static_cast<std::int32_t>(timestamp_ns / 1000000000ULL);
    header.stamp.nanosec = static_cast<std::uint32_t>(timestamp_ns % 1000000000ULL);
    header.frame_id = frame_id;
  }

  std::string lidar_frame_;
  std::string imu_frame_;
  bool navigation_fixture_{false};
  std::optional<NavigationFixtureMapIdentity> navigation_fixture_map_identity_;
  DdsOutput output_{DdsOutput::All};
  bool publish_raw_packets_{true};
  bool diagnostics_enabled_{false};
  std::string map_frame_{"map"};
  std::string odom_frame_{"odom"};
  std::string body_frame_{"body"};
  std::string fixture_pose_state_{"TRACKING"};
  std::string fixture_pose_reason_{"mujoco_navigation_fixture"};
  NavigationFixtureObservationState observation_state_;
  // Session must outlive every Publisher declared below.
  lingtu::zenoh_bus::Session session_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::LivoxFrame> lidar_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::LivoxFrame> raw_packet_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::Imu> imu_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::Odometry> odom_prior_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::Odometry> slam_odom_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::TFMessage> tf_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::PointCloud2> registered_cloud_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::Text> localization_health_writer_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::MapObservation> map_observation_writer_;
  std::mutex write_mutex_;
};

DdsModule::DdsModule(
    int domain_id,
    std::string lidar_frame,
    std::string imu_frame,
    bool navigation_fixture,
    DdsOutput output,
    bool publish_raw_packets,
    std::optional<NavigationFixtureMapIdentity> navigation_fixture_map_identity)
    : impl_(std::make_unique<Impl>(
          domain_id,
          std::move(lidar_frame),
          std::move(imu_frame),
          navigation_fixture,
          output,
          publish_raw_packets,
          std::move(navigation_fixture_map_identity))) {}

DdsModule::~DdsModule() = default;

void DdsModule::publish_cloud(
    std::uint8_t lidar_id,
    std::uint64_t timestamp_ns,
    const std::vector<Point>& points) {
  impl_->publish_cloud(lidar_id, timestamp_ns, points);
}

void DdsModule::publish_raw_packet(
    std::uint8_t lidar_id,
    std::uint64_t timestamp_ns,
    const std::vector<Point>& points) {
  impl_->publish_raw_packet(lidar_id, timestamp_ns, points);
}

void DdsModule::publish_imu(std::uint64_t timestamp_ns, const ImuSample& imu) {
  impl_->publish_imu(timestamp_ns, imu);
}

void DdsModule::publish_odom_prior(
    std::uint64_t timestamp_ns,
    const OdomPrior& prior) {
  impl_->publish_odom_prior(timestamp_ns, prior);
}

void DdsModule::publish_registered_cloud(
    std::uint64_t timestamp_ns,
    const std::vector<Point>& points,
    std::optional<std::array<double, 3>> sensor_origin_world) {
  impl_->publish_registered_cloud(timestamp_ns, points, sensor_origin_world);
}

}  // namespace lingtu::drivers::lidar
