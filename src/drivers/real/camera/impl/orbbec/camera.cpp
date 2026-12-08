#include "camera.hpp"

#include <libobsensor/ObSensor.hpp>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

namespace lingtu::drivers::orbbec {
namespace {

std::string safe_cstr(const char *value) {
  return value == nullptr ? std::string{} : std::string(value);
}

int env_int(const char *name, int fallback) {
  const char *val = std::getenv(name);
  if (val == nullptr || *val == '\0') {
    return fallback;
  }
  try {
    return std::stoi(val);
  } catch (...) {
    return fallback;
  }
}

bool env_bool(const char *name, bool fallback) {
  const char *val = std::getenv(name);
  if (val == nullptr || *val == '\0') {
    return fallback;
  }
  const std::string s(val);
  if (s == "1" || s == "true" || s == "TRUE" || s == "yes" || s == "on") {
    return true;
  }
  if (s == "0" || s == "false" || s == "FALSE" || s == "no" || s == "off") {
    return false;
  }
  return fallback;
}

void apply_power_tuning(const std::shared_ptr<ob::Device> &device) {
  if (!device) {
    return;
  }
  const int laser_ctrl = env_int("LINGTU_ORBBEC_LASER_CONTROL", -1);
  const int laser_level = env_int("LINGTU_ORBBEC_LASER_ENERGY_LEVEL", -1);
  try {
    if (laser_level >= 0 &&
        device->isPropertySupported(OB_PROP_LASER_ENERGY_LEVEL_INT, OB_PERMISSION_WRITE)) {
      device->setIntProperty(OB_PROP_LASER_ENERGY_LEVEL_INT, laser_level);
    }
    if (laser_ctrl >= 0 &&
        device->isPropertySupported(OB_PROP_LASER_CONTROL_INT, OB_PERMISSION_WRITE)) {
      device->setIntProperty(OB_PROP_LASER_CONTROL_INT, laser_ctrl);
    }
  } catch (const std::exception &e) {
    std::cerr << "orbbec power tuning warning: " << e.what() << std::endl;
  } catch (...) {
  }
}

bool supports_hw_d2c(
    ob::Pipeline &pipeline,
    const CameraConfig &options,
    bool use_mjpg) {
  try {
    const auto color_profiles = pipeline.getStreamProfileList(OB_SENSOR_COLOR);
    if (!color_profiles) {
      return false;
    }
    const auto color_profile = color_profiles->getVideoStreamProfile(
        static_cast<int>(options.color.width),
        static_cast<int>(options.color.height),
        use_mjpg ? OB_FORMAT_MJPG : OB_FORMAT_RGB,
        static_cast<int>(options.color.fps));
    if (!color_profile) {
      return false;
    }
    const auto d2c_profiles =
        pipeline.getD2CDepthProfileList(color_profile, ALIGN_D2C_HW_MODE);
    if (!d2c_profiles) {
      return false;
    }
    const uint32_t count = d2c_profiles->getCount();
    for (uint32_t i = 0; i < count; ++i) {
      const auto sp = d2c_profiles->getProfile(i);
      const auto vsp = sp ? sp->as<ob::VideoStreamProfile>() : nullptr;
      if (vsp &&
          vsp->getWidth() == options.depth.width &&
          vsp->getHeight() == options.depth.height &&
          vsp->getFormat() == OB_FORMAT_Y16 &&
          vsp->getFps() == options.depth.fps) {
        return true;
      }
    }
  } catch (const std::exception &) {
    return false;
  }
  return false;
}

std::shared_ptr<ob::Config> make_streams(
    const CameraConfig &options,
    bool use_mjpg,
    OBAlignMode align_mode) {
  auto config = std::make_shared<ob::Config>();
  config->enableVideoStream(
      OB_STREAM_COLOR,
      options.color.width,
      options.color.height,
      options.color.fps,
      use_mjpg ? OB_FORMAT_MJPG : OB_FORMAT_RGB);
  if (options.depth.width > 0 && options.depth.height > 0 && options.depth.fps > 0) {
    config->enableVideoStream(
        OB_STREAM_DEPTH,
        options.depth.width,
        options.depth.height,
        options.depth.fps,
        OB_FORMAT_Y16);
    config->setAlignMode(align_mode);
    config->setFrameAggregateOutputMode(
        OB_FRAME_AGGREGATE_OUTPUT_ALL_TYPE_FRAME_REQUIRE);
  }
  return config;
}

PixelFormat color_format(OBFormat format) {
  if (format == OB_FORMAT_RGB) {
    return PixelFormat::kRgb8;
  }
  if (format == OB_FORMAT_BGR) {
    return PixelFormat::kBgr8;
  }
  return PixelFormat::kUnknown;
}

bool is_depth_format(OBFormat format) {
  return format == OB_FORMAT_Y16 || format == OB_FORMAT_Z16;
}

Frame color_frame(const std::shared_ptr<ob::ColorFrame> &color) {
  if (!color) {
    return {};
  }
  const auto format = color_format(color->getFormat());
  if (format == PixelFormat::kUnknown) {
    return {};
  }

  Frame view;
  view.width = color->getWidth();
  view.height = color->getHeight();
  view.channels = 3;
  view.format = format;
  view.data = color->getData();
  view.data_size = color->getDataSize();
  view.owner = std::shared_ptr<const void>(color, static_cast<const void *>(color.get()));
  return view;
}

Frame depth_frame(const std::shared_ptr<ob::DepthFrame> &depth) {
  if (!depth || !is_depth_format(depth->getFormat())) {
    return {};
  }

  Frame view;
  view.width = depth->getWidth();
  view.height = depth->getHeight();
  view.channels = 1;
  view.format = PixelFormat::kDepthU16;
  view.data = depth->getData();
  view.data_size = depth->getDataSize();
  view.owner = std::shared_ptr<const void>(depth, static_cast<const void *>(depth.get()));
  return view;
}

double depth_scale(const std::shared_ptr<ob::DepthFrame> &depth) {
  if (!depth) {
    return 0.001;
  }
  return static_cast<double>(depth->getValueScale()) * 0.001;
}

DeviceInfo device_info(const std::shared_ptr<ob::Device> &device) {
  if (!device) {
    return {};
  }
  const auto info = device->getDeviceInfo();
  if (!info) {
    return {};
  }

  DeviceInfo out;
  out.name = safe_cstr(info->getName());
  out.serial_number = safe_cstr(info->getSerialNumber());
  out.firmware_version = safe_cstr(info->getFirmwareVersion());
  out.connection_type = safe_cstr(info->getConnectionType());
  out.uid = safe_cstr(info->getUid());
  out.pid = info->getPid();
  out.vid = info->getVid();
  return out;
}

void check_product_id(const DeviceInfo &info, int product_id) {
  if (product_id != 0 && info.pid != product_id) {
    throw std::runtime_error("selected Orbbec device product_id does not match");
  }
}

std::shared_ptr<ob::Device> open_device(
    ob::Context &context,
    const CameraConfig &config) {
  const auto start = std::chrono::steady_clock::now();
  const auto timeout = std::chrono::milliseconds(config.connect_timeout_ms);
  std::string last_error = "no Orbbec device found";

  while (true) {
    auto list = context.queryDeviceList();
    const uint32_t count = list ? list->getCount() : 0;
    if (count > 0) {
      try {
        if (!config.serial_number.empty()) {
          auto device = list->getDeviceBySN(config.serial_number.c_str());
          check_product_id(device_info(device), config.product_id);
          return device;
        }
        if (!config.uid.empty()) {
          auto device = list->getDeviceByUid(config.uid.c_str());
          check_product_id(device_info(device), config.product_id);
          return device;
        }
        if (config.product_id != 0) {
          for (uint32_t i = 0; i < count; ++i) {
            if (list->getPid(i) == config.product_id) {
              return list->getDevice(i);
            }
          }
          last_error = "no Orbbec device matched product_id";
        } else {
          const uint32_t index = config.use_device_index ? config.device_index : 0;
          if (index < count) {
            return list->getDevice(index);
          }
          last_error = "Orbbec device_index out of range";
        }
      } catch (const std::exception &exc) {
        last_error = exc.what();
      }
    }

    if (std::chrono::steady_clock::now() - start >= timeout) {
      throw std::runtime_error(last_error);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

}  // namespace

struct Camera::Impl {
  std::unique_ptr<ob::Context> context;
  std::shared_ptr<ob::Device> device;
  std::unique_ptr<ob::Pipeline> pipeline;
  std::unique_ptr<ob::FormatConvertFilter> mjpg_to_rgb;
  std::unique_ptr<ob::Align> sw_align;
  OBCameraParam camera_param{};
  CameraConfig config;
  DeviceInfo device_info;
  bool use_mjpg = false;
  bool connected = false;
};

Camera::Camera() : impl_(std::make_unique<Impl>()) {}

Camera::~Camera() {
  disconnect();
}

Camera::Camera(Camera &&) noexcept = default;

Camera &Camera::operator=(Camera &&) noexcept = default;

void Camera::connect(const CameraConfig &config) {
  disconnect();
  impl_->config = config;
  impl_->use_mjpg = env_bool("LINGTU_ORBBEC_COLOR_MJPG", false);
  if (config.sdk_config_path.empty()) {
    impl_->context = std::make_unique<ob::Context>();
  } else {
    impl_->context = std::make_unique<ob::Context>(config.sdk_config_path.c_str());
  }
  impl_->device = open_device(*impl_->context, config);
  apply_power_tuning(impl_->device);
  impl_->pipeline = std::make_unique<ob::Pipeline>(impl_->device);
  if (config.enable_frame_sync) {
    impl_->pipeline->enableFrameSync();
  }
  if (impl_->use_mjpg) {
    impl_->mjpg_to_rgb = std::make_unique<ob::FormatConvertFilter>();
    impl_->mjpg_to_rgb->setFormatConvertType(FORMAT_MJPG_TO_RGB);
  }
  const bool depth_enabled =
      config.depth.width > 0 && config.depth.height > 0 && config.depth.fps > 0;
  if (depth_enabled) {
    bool hw_started = false;
    if (supports_hw_d2c(*impl_->pipeline, config, impl_->use_mjpg)) {
      try {
        impl_->pipeline->start(make_streams(config, impl_->use_mjpg, ALIGN_D2C_HW_MODE));
        hw_started = true;
      } catch (const std::exception &e) {
        std::cerr << "orbbec hardware D2C align start failed, falling back to software align: "
                  << e.what() << std::endl;
      }
    }
    if (!hw_started) {
      std::cerr << "orbbec hardware D2C align unsupported; using software ob::Align(OB_STREAM_COLOR)"
                << std::endl;
      impl_->pipeline->start(make_streams(config, impl_->use_mjpg, ALIGN_DISABLE));
      impl_->sw_align = std::make_unique<ob::Align>(OB_STREAM_COLOR);
    }
  } else {
    impl_->pipeline->start(make_streams(config, impl_->use_mjpg, ALIGN_DISABLE));
  }
  apply_power_tuning(impl_->device);
  impl_->camera_param = {};
  try {
    impl_->camera_param = impl_->pipeline->getCameraParam();
  } catch (const std::exception &e) {
    if (depth_enabled) {
      throw;
    }
    std::cerr << "orbbec color-only camera_param warning: " << e.what() << std::endl;
  }
  impl_->device_info = device_info(impl_->pipeline->getDevice());
  impl_->connected = true;
}

void Camera::disconnect() noexcept {
  if (!impl_) {
    return;
  }
  if (impl_->pipeline && impl_->connected) {
    try {
      impl_->pipeline->stop();
    } catch (...) {
    }
  }
  impl_->sw_align.reset();
  impl_->mjpg_to_rgb.reset();
  impl_->pipeline.reset();
  impl_->device.reset();
  impl_->context.reset();
  impl_->connected = false;
}

bool Camera::is_connected() const noexcept {
  return impl_ != nullptr && impl_->connected;
}

DeviceInfo Camera::info() const {
  if (!is_connected()) {
    throw std::runtime_error("Orbbec device is not connected");
  }
  return impl_->device_info;
}

Intrinsics Camera::intrinsics(double depth_scale_m) const {
  if (!is_connected()) {
    throw std::runtime_error("Orbbec device is not connected");
  }

  const auto intr = impl_->camera_param.rgbIntrinsic;
  Intrinsics out;
  out.width = intr.width ? intr.width : impl_->config.color.width;
  out.height = intr.height ? intr.height : impl_->config.color.height;
  out.fx = intr.fx;
  out.fy = intr.fy;
  out.cx = intr.cx;
  out.cy = intr.cy;
  out.depth_scale_m = depth_scale_m;
  const auto dist = impl_->camera_param.rgbDistortion;
  out.dist_k1 = dist.k1;
  out.dist_k2 = dist.k2;
  out.dist_p1 = dist.p1;
  out.dist_p2 = dist.p2;
  out.dist_k3 = dist.k3;
  return out;
}

Frames Camera::read(uint32_t timeout_ms) {
  if (!is_connected()) {
    throw std::runtime_error("Orbbec device is not connected");
  }

  auto frameset = impl_->pipeline->waitForFrames(timeout_ms);
  if (!frameset) {
    return {};
  }

  auto color = frameset->colorFrame();
  auto depth = frameset->depthFrame();
  if (impl_->sw_align && depth) {
    auto aligned = impl_->sw_align->process(frameset);
    auto aligned_set = aligned ? aligned->as<ob::FrameSet>() : nullptr;
    depth = aligned_set ? aligned_set->depthFrame() : nullptr;
  }
  if (color && color->getFormat() == OB_FORMAT_MJPG && impl_->mjpg_to_rgb) {
    auto converted = impl_->mjpg_to_rgb->process(color);
    color = converted ? converted->as<ob::ColorFrame>() : nullptr;
  }

  Frames out;
  out.color = color_frame(color);
  out.depth = depth_frame(depth);
  out.depth_scale_m = depth_scale(depth);
  return out;
}

}  // namespace lingtu::drivers::orbbec
