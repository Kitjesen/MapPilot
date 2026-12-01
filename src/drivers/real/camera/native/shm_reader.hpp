#pragma once

#include "shm_frame_ring.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lingtu::drivers::camera::shm {

struct ColorFrame {
  std::uint64_t source_generation{0};
  std::uint64_t sequence{0};
  std::uint64_t timestamp_ns{0};
  std::uint32_t width{0};
  std::uint32_t height{0};
  std::uint32_t stride{0};
  std::uint32_t flags{0};
  std::string encoding;
  std::string frame_id;
  std::vector<std::uint8_t> payload;

  bool upright() const noexcept { return (flags & kFlagUpright) != 0; }
};

class ColorReader {
 public:
  explicit ColorReader(std::string name) : name_(std::move(name)) {
    if (name_.size() < 2 || name_.front() != '/' ||
        name_.find('/', 1) != std::string::npos ||
        name_.find('\0') != std::string::npos) {
      throw std::invalid_argument(
          "camera POSIX SHM name must have exactly one leading slash");
    }
    shm_path_ = "/dev/shm" + name_;
  }

  ColorReader(const ColorReader&) = delete;
  ColorReader& operator=(const ColorReader&) = delete;
  ColorReader(ColorReader&&) = delete;
  ColorReader& operator=(ColorReader&&) = delete;
  ~ColorReader() { closeMapping(); }

  bool readLatest(ColorFrame& out, std::uint64_t now_ns, std::uint64_t max_age_ns) {
    if (!ensureMapped()) {
      return false;
    }
    const auto* header = static_cast<const SharedHeader*>(mapping_);
    SharedHeader snapshot{};
    std::memcpy(&snapshot, header, sizeof(snapshot));
    snapshot.published_sequence =
        __atomic_load_n(&header->published_sequence, __ATOMIC_ACQUIRE);
    snapshot.source_generation =
        __atomic_load_n(&header->source_generation, __ATOMIC_ACQUIRE);
    snapshot.active_slot =
        __atomic_load_n(&header->active_slot, __ATOMIC_ACQUIRE);
    if (!validHeader(snapshot)) {
      return false;
    }
    const std::size_t slot_size = sizeof(SlotHeader) + snapshot.slot_capacity;
    if (snapshot.slot_count >
        (std::numeric_limits<std::size_t>::max() - sizeof(SharedHeader)) / slot_size) {
      return false;
    }
    const std::size_t expected_size =
        sizeof(SharedHeader) + static_cast<std::size_t>(snapshot.slot_count) * slot_size;
    if (mapping_size_ != expected_size ||
        snapshot.source_generation == 0 || snapshot.published_sequence == 0) {
      return false;
    }
    if (snapshot.source_generation == last_generation_ &&
        snapshot.published_sequence <= last_sequence_) {
      return false;
    }

    const std::uint64_t sequence = snapshot.published_sequence;
    const std::uint32_t slot_index =
        static_cast<std::uint32_t>((sequence - 1u) % snapshot.slot_count);
    const std::size_t slot_offset =
        sizeof(SharedHeader) + static_cast<std::size_t>(slot_index) * slot_size;
    const auto* slot_ptr = reinterpret_cast<const SlotHeader*>(
        static_cast<const std::uint8_t*>(mapping_) + slot_offset);

    const std::uint64_t expected_guard = sequence * 2u;
    const std::uint64_t begin_guard = __atomic_load_n(&slot_ptr->guard_begin, __ATOMIC_ACQUIRE);
    SlotHeader slot{};
    std::memcpy(&slot, slot_ptr, sizeof(slot));
    const std::uint64_t end_guard = __atomic_load_n(&slot_ptr->guard_end, __ATOMIC_ACQUIRE);
    if (sequence > std::numeric_limits<std::uint64_t>::max() / 2u ||
        begin_guard != expected_guard || end_guard != expected_guard ||
        (begin_guard & 1u) != 0 || slot.sequence != sequence ||
        slot.schema_version != kSchemaVersion || slot.header_size != sizeof(SlotHeader) ||
        slot.stream_kind != static_cast<std::uint16_t>(StreamKind::kColor) ||
        slot.payload_capacity != snapshot.slot_capacity ||
        slot.payload_size > snapshot.slot_capacity) {
      return false;
    }

    if (slot.encoding_size == 0 || slot.encoding_size >= sizeof(slot.encoding) ||
        slot.encoding[slot.encoding_size] != '\0') {
      return false;
    }
    const std::string encoding(slot.encoding, slot.encoding_size);
    if (!validColorLayout(encoding, slot)) {
      return false;
    }
    const void* frame_id_end = std::memchr(slot.frame_id, '\0', sizeof(slot.frame_id));
    if (frame_id_end == nullptr || slot.timestamp_ns == 0) {
      return false;
    }
    if (now_ns < slot.timestamp_ns ||
        (max_age_ns != 0 && now_ns - slot.timestamp_ns > max_age_ns)) {
      return false;
    }

    const auto* payload_ptr =
        reinterpret_cast<const std::uint8_t*>(slot_ptr) + sizeof(SlotHeader);
    std::vector<std::uint8_t> payload(slot.payload_size);
    if (!payload.empty()) {
      std::memcpy(payload.data(), payload_ptr, payload.size());
    }
    std::atomic_thread_fence(std::memory_order_acquire);

    const std::uint64_t final_begin = __atomic_load_n(&slot_ptr->guard_begin, __ATOMIC_ACQUIRE);
    const std::uint64_t final_end = __atomic_load_n(&slot_ptr->guard_end, __ATOMIC_ACQUIRE);
    const std::uint64_t final_gen =
        __atomic_load_n(&header->source_generation, __ATOMIC_ACQUIRE);
    const std::uint32_t final_count = header->slot_count;
    const std::uint32_t final_cap = header->slot_capacity;
    if (final_begin != expected_guard || final_end != expected_guard ||
        final_gen != snapshot.source_generation ||
        final_count != snapshot.slot_count ||
        final_cap != snapshot.slot_capacity) {
      return false;
    }

    ColorFrame frame;
    frame.source_generation = snapshot.source_generation;
    frame.sequence = sequence;
    frame.timestamp_ns = slot.timestamp_ns;
    frame.width = slot.width;
    frame.height = slot.height;
    frame.stride = slot.stride;
    frame.flags = slot.flags;
    frame.encoding = encoding;
    frame.frame_id.assign(
        slot.frame_id,
        static_cast<std::size_t>(
            static_cast<const char*>(frame_id_end) - slot.frame_id));
    frame.payload = std::move(payload);
    out = std::move(frame);
    last_generation_ = snapshot.source_generation;
    last_sequence_ = sequence;
    return true;
  }

 private:
  bool ensureMapped() {
    struct stat st {};
    if (::stat(shm_path_.c_str(), &st) != 0) {
      if (errno == ENOENT) {
        closeMapping();
        return false;
      }
      throwSystemError("stat");
    }
    if (st.st_size < static_cast<off_t>(sizeof(SharedHeader))) {
      closeMapping();
      return false;
    }
    const auto file_size = static_cast<std::size_t>(st.st_size);
    if (mapping_ != nullptr && mapped_dev_ == st.st_dev &&
        mapped_ino_ == st.st_ino && mapping_size_ == file_size) {
      return true;
    }

    closeMapping();
    const int fd = ::shm_open(name_.c_str(), O_RDONLY | O_CLOEXEC, 0);
    if (fd < 0) {
      if (errno == ENOENT) {
        return false;
      }
      throwSystemError("shm_open");
    }
    struct stat fd_st {};
    if (::fstat(fd, &fd_st) != 0) {
      const int saved = errno;
      ::close(fd);
      errno = saved;
      throwSystemError("fstat");
    }
    if (fd_st.st_size < static_cast<off_t>(sizeof(SharedHeader))) {
      ::close(fd);
      return false;
    }
    const auto map_size = static_cast<std::size_t>(fd_st.st_size);
    void* ptr = ::mmap(nullptr, map_size, PROT_READ, MAP_SHARED, fd, 0);
    const int map_errno = errno;
    ::close(fd);
    if (ptr == MAP_FAILED) {
      errno = map_errno;
      throwSystemError("mmap");
    }
    mapping_ = ptr;
    mapping_size_ = map_size;
    mapped_dev_ = fd_st.st_dev;
    mapped_ino_ = fd_st.st_ino;
    return true;
  }

  void closeMapping() noexcept {
    if (mapping_ != nullptr) {
      ::munmap(mapping_, mapping_size_);
      mapping_ = nullptr;
      mapping_size_ = 0;
      mapped_dev_ = 0;
      mapped_ino_ = 0;
    }
  }

  static bool validColorLayout(const std::string& encoding, const SlotHeader& slot) {
    if (slot.width == 0 || slot.height == 0 || slot.stride == 0) {
      return false;
    }
    if (encoding == "nv12") {
      if ((slot.width & 1u) != 0 || (slot.height & 1u) != 0 ||
          slot.stride < slot.width) {
        return false;
      }
      const std::size_t total_rows =
          static_cast<std::size_t>(slot.height) + slot.height / 2u;
      return total_rows <= std::numeric_limits<std::size_t>::max() / slot.stride &&
          slot.payload_size == static_cast<std::size_t>(slot.stride) * total_rows;
    }
    if (encoding != "rgb8" && encoding != "bgr8") {
      return false;
    }
    return slot.width <= std::numeric_limits<std::uint32_t>::max() / 3u &&
        slot.stride >= slot.width * 3u &&
        slot.height <= std::numeric_limits<std::size_t>::max() / slot.stride &&
        slot.payload_size == static_cast<std::size_t>(slot.stride) * slot.height;
  }

  static bool validHeader(const SharedHeader& header) {
    return std::memcmp(header.magic, kMagic, sizeof(kMagic)) == 0 &&
        header.schema_version == kSchemaVersion &&
        header.header_size == sizeof(SharedHeader) &&
        header.slot_header_size == sizeof(SlotHeader) && header.slot_count >= 2 &&
        header.slot_capacity > 0 && header.active_slot < header.slot_count;
  }

  [[noreturn]] static void throwSystemError(const char* operation) {
    throw std::runtime_error(
        std::string("camera SHM reader ") + operation + " failed: " + std::strerror(errno));
  }

  std::string name_;
  std::string shm_path_;
  void* mapping_{nullptr};
  std::size_t mapping_size_{0};
  dev_t mapped_dev_{0};
  ino_t mapped_ino_{0};
  std::uint64_t last_generation_{0};
  std::uint64_t last_sequence_{0};
};

}  // namespace lingtu::drivers::camera::shm
