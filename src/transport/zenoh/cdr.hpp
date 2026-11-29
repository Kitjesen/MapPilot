#pragma once
// Zero-dependency OMG XCDR1 Little-Endian wire codec for LingTu Zenoh messages.
// Encapsulation header: [0x00, 0x01, 0x00, 0x00] (CDR_LE). Alignment offsets
// are measured relative to payload start (byte 4), matching ROS 2 rmw_zenoh
// and Foxglove Studio CDR framing.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace lingtu::cdr {

inline constexpr std::array<std::uint8_t, 4> kCdrLeHeader = {0x00U, 0x01U, 0x00U, 0x00U};

class Writer {
 public:
  explicit Writer(std::size_t reserve_bytes = 256U) : mode_(Mode::kVec) {
    buf_.reserve(reserve_bytes);
    buf_.insert(buf_.end(), kCdrLeHeader.begin(), kCdrLeHeader.end());
  }

  static Writer counter() noexcept {
    Writer w(Mode::kCounter);
    w.pos_ = kCdrLeHeader.size();
    return w;
  }

  static Writer in_place(std::uint8_t* dst, std::size_t cap) {
    if (dst == nullptr || cap < kCdrLeHeader.size()) {
      throw std::runtime_error("cdr in-place buffer too small");
    }
    Writer w(Mode::kInPlace);
    w.dst_ = dst;
    w.cap_ = cap;
    std::memcpy(dst, kCdrLeHeader.data(), kCdrLeHeader.size());
    w.pos_ = kCdrLeHeader.size();
    return w;
  }

  std::size_t size() const noexcept {
    return mode_ == Mode::kVec ? buf_.size() : pos_;
  }

  void align(std::size_t n) {
    const std::size_t payload = size() - kCdrLeHeader.size();
    const std::size_t rem = payload % n;
    if (rem != 0U) {
      append_zeros(n - rem);
    }
  }

  void write_bool(bool v) { write_u8(v ? 1U : 0U); }
  void write_u8(std::uint8_t v) { append_bytes(&v, 1U); }

  template <typename T>
  void write_scalar(T v) {
    static_assert(std::is_trivially_copyable_v<T>);
    if constexpr (sizeof(T) > 1U) {
      align(sizeof(T));
    }
    append_bytes(&v, sizeof(T));
  }

  void write_string(const std::string& s) {
    const auto len_with_nul = static_cast<std::uint32_t>(s.size() + 1U);
    write_scalar<std::uint32_t>(len_with_nul);
    if (!s.empty()) {
      append_bytes(s.data(), s.size());
    }
    write_u8(0U);
  }

  void write_bytes(const std::vector<std::uint8_t>& v) {
    write_scalar<std::uint32_t>(static_cast<std::uint32_t>(v.size()));
    if (!v.empty()) {
      append_bytes(v.data(), v.size());
    }
  }

  template <typename T>
  void write_scalar_vec(const std::vector<T>& v) {
    static_assert(std::is_arithmetic_v<T>);
    write_scalar<std::uint32_t>(static_cast<std::uint32_t>(v.size()));
    if (!v.empty()) {
      if constexpr (sizeof(T) > 1U) {
        align(sizeof(T));
      }
      append_bytes(v.data(), v.size() * sizeof(T));
    }
  }

  std::vector<std::uint8_t> finish() && noexcept { return std::move(buf_); }
  const std::vector<std::uint8_t>& bytes() const noexcept { return buf_; }

 private:
  enum class Mode { kVec, kInPlace, kCounter };

  explicit Writer(Mode mode) noexcept : mode_(mode) {}

  void append_bytes(const void* src, std::size_t n) {
    if (n == 0U) return;
    if (mode_ == Mode::kVec) {
      const std::size_t cur = buf_.size();
      buf_.resize(cur + n);
      std::memcpy(buf_.data() + cur, src, n);
    } else if (mode_ == Mode::kInPlace) {
      if (pos_ + n > cap_) {
        throw std::runtime_error("cdr in-place buffer overflow");
      }
      std::memcpy(dst_ + pos_, src, n);
      pos_ += n;
    } else {
      pos_ += n;
    }
  }

  void append_zeros(std::size_t n) {
    if (n == 0U) return;
    if (mode_ == Mode::kVec) {
      buf_.resize(buf_.size() + n, 0U);
    } else if (mode_ == Mode::kInPlace) {
      if (pos_ + n > cap_) {
        throw std::runtime_error("cdr in-place buffer overflow");
      }
      std::memset(dst_ + pos_, 0, n);
      pos_ += n;
    } else {
      pos_ += n;
    }
  }

  Mode mode_{Mode::kVec};
  std::vector<std::uint8_t> buf_;
  std::uint8_t* dst_{nullptr};
  std::size_t cap_{0U};
  std::size_t pos_{0U};
};

class Reader {
 public:
  Reader(const std::uint8_t* data, std::size_t size) : data_(data), size_(size) {
    if (data_ == nullptr || size_ < 4U) {
      throw std::runtime_error("cdr buffer shorter than 4-byte encapsulation header");
    }
    if (data_[0] != 0x00U || data_[1] != 0x01U) {
      throw std::runtime_error("unsupported cdr encapsulation (expected CDR_LE 0x0001)");
    }
    pos_ = 4U;
  }

  void align(std::size_t n) {
    const std::size_t payload = pos_ - 4U;
    const std::size_t rem = payload % n;
    if (rem != 0U) {
      const std::size_t pad = n - rem;
      if (pad > remaining()) {
        throw std::runtime_error("cdr buffer truncated during alignment");
      }
      pos_ += pad;
    }
  }

  bool read_bool() { return read_u8() != 0U; }

  std::uint8_t read_u8() {
    if (remaining() < 1U) {
      throw std::runtime_error("cdr buffer truncated reading u8");
    }
    return data_[pos_++];
  }

  template <typename T>
  T read_scalar() {
    static_assert(std::is_trivially_copyable_v<T>);
    if constexpr (sizeof(T) > 1U) {
      align(sizeof(T));
    }
    if (remaining() < sizeof(T)) {
      throw std::runtime_error("cdr buffer truncated reading scalar");
    }
    T v{};
    std::memcpy(&v, data_ + pos_, sizeof(T));
    pos_ += sizeof(T);
    return v;
  }

  std::string read_string() {
    const std::uint32_t len = read_scalar<std::uint32_t>();
    if (len > remaining()) {
      throw std::runtime_error("cdr string length exceeds buffer");
    }
    if (len == 0U) {
      return {};
    }
    const char* start = reinterpret_cast<const char*>(data_ + pos_);
    pos_ += len;
    const std::size_t str_len = (start[len - 1U] == '\0') ? (len - 1U) : len;
    return std::string(start, str_len);
  }

  std::vector<std::uint8_t> read_bytes(std::size_t max_len = 0U) {
    const std::uint32_t count = read_scalar<std::uint32_t>();
    if ((max_len > 0U && count > max_len) || count > remaining()) {
      throw std::runtime_error("cdr byte sequence exceeds bounds");
    }
    std::vector<std::uint8_t> out(count);
    if (count > 0U) {
      std::memcpy(out.data(), data_ + pos_, count);
      pos_ += count;
    }
    return out;
  }

  template <typename T>
  std::vector<T> read_scalar_vec(std::size_t max_len = 0U) {
    static_assert(std::is_arithmetic_v<T>);
    const std::uint32_t count = read_scalar<std::uint32_t>();
    if (max_len > 0U && count > max_len) {
      throw std::runtime_error("cdr scalar sequence exceeds IDL max bound");
    }
    if (count == 0U) {
      return {};
    }
    if constexpr (sizeof(T) > 1U) {
      align(sizeof(T));
    }
    const std::size_t bytes = static_cast<std::size_t>(count) * sizeof(T);
    if (bytes > remaining()) {
      throw std::runtime_error("cdr scalar sequence exceeds buffer");
    }
    std::vector<T> out(count);
    std::memcpy(out.data(), data_ + pos_, bytes);
    pos_ += bytes;
    return out;
  }

  std::size_t remaining() const noexcept { return size_ - pos_; }

 private:
  const std::uint8_t* data_;
  std::size_t size_;
  std::size_t pos_{0U};
};

}  // namespace lingtu::cdr
