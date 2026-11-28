#include "perception/inspection/native_bridge.h"

#include "message/generated/topics.hpp"
#include "transport/zenoh/bus.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

thread_local std::string g_last_error;

double nowSeconds() {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}

void fillHeader(lingtu::msg::Header& header, double stamp_s, const char* frame_id) {
  if (!std::isfinite(stamp_s) || stamp_s <= 0.0) {
    stamp_s = nowSeconds();
  }
  header.stamp.sec = static_cast<std::int32_t>(stamp_s);
  header.stamp.nanosec =
      static_cast<std::uint32_t>((stamp_s - static_cast<double>(header.stamp.sec)) * 1e9);
  header.frame_id = frame_id ? frame_id : "";
}

double headerStampSeconds(const lingtu::msg::Header& header) {
  return static_cast<double>(header.stamp.sec) +
      static_cast<double>(header.stamp.nanosec) * 1e-9;
}

bool copyBounded(char* destination, std::size_t capacity, const std::string& value) {
  if (destination == nullptr || capacity == 0U || value.size() >= capacity) {
    return false;
  }
  std::memcpy(destination, value.c_str(), value.size() + 1U);
  return true;
}

std::string boundedString(const char* value, std::size_t capacity, const char* field) {
  if (value == nullptr) return "";
  const std::size_t length = strnlen(value, capacity);
  if (length == capacity) {
    throw std::runtime_error(std::string(field) + " exceeds fixed ABI buffer");
  }
  return std::string(value, length);
}

class EvidenceBridge {
 public:
  explicit EvidenceBridge(int32_t domain_id)
      : session_(domain_id),
        request_reader_(session_, lingtu::message::kNavInspectionEvidenceRequest),
        result_writer_(session_, lingtu::message::kNavInspectionEvidenceResult) {}

  int32_t takeRequest(LingtuInspectionEvidenceRequest* output) {
    if (output == nullptr) {
      setError("output request pointer is null");
      return -1;
    }
    try {
      auto sample = request_reader_.take();
      if (!sample) {
        return 0;
      }
      const auto& wire = sample->value;
      LingtuInspectionEvidenceRequest next{};
      const bool ok =
          copyBounded(next.request_id, sizeof(next.request_id), wire.request_id) &&
          copyBounded(next.task_id, sizeof(next.task_id), wire.task_id) &&
          copyBounded(next.route_id, sizeof(next.route_id), wire.route_id) &&
          copyBounded(next.map_id, sizeof(next.map_id), wire.map_id) &&
          copyBounded(next.action, sizeof(next.action), wire.action);
      next.requested_at_s = headerStampSeconds(wire.header);
      next.route_revision = wire.route_revision;
      next.map_content_epoch = wire.map_content_epoch;
      next.point_index = wire.point_index;
      next.deadline_s = wire.deadline_s;
      if (!ok) {
        setError("inspection evidence request string exceeds fixed ABI buffer");
        return -1;
      }
      *output = next;
      clearError();
      return 1;
    } catch (const std::exception& exc) {
      setError(exc.what());
      return -1;
    }
  }

  int32_t writeResult(const LingtuInspectionEvidenceResult* result) {
    if (result == nullptr) {
      setError("result pointer is null");
      return -1;
    }
    try {
      lingtu::msg::InspectionEvidenceResult wire{};
      fillHeader(wire.header, result->result_at_s, "map");
      wire.request_id =
          boundedString(result->request_id, sizeof(result->request_id), "request_id");
      wire.evidence_id =
          boundedString(result->evidence_id, sizeof(result->evidence_id), "evidence_id");
      wire.persisted = result->persisted != 0;
      wire.reason = boundedString(result->reason, sizeof(result->reason), "reason");
      wire.analysis_verdict = boundedString(
          result->analysis_verdict,
          sizeof(result->analysis_verdict),
          "analysis_verdict");
      if (!result_writer_.publish(wire)) {
        setError(std::string("zenoh_publish(inspection_evidence_result): ") +
                 lingtu::zenoh_bus::last_error());
        return -1;
      }
      clearError();
      return 0;
    } catch (const std::exception& exc) {
      setError(exc.what());
      return -1;
    }
  }

  const char* lastError() const noexcept { return last_error_.c_str(); }

 private:
  void clearError() { last_error_.clear(); }
  void setError(std::string value) {
    last_error_ = std::move(value);
    g_last_error = last_error_;
  }

  lingtu::zenoh_bus::Session session_;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::InspectionEvidenceRequest> request_reader_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::InspectionEvidenceResult> result_writer_;
  std::string last_error_;
};

EvidenceBridge* asBridge(void* handle) {
  return static_cast<EvidenceBridge*>(handle);
}

}  // namespace

extern "C" LINGTU_INSPECTION_EVIDENCE_BRIDGE_API uint32_t
lingtu_inspection_evidence_bridge_abi_version(void) {
  return LINGTU_INSPECTION_EVIDENCE_ABI_VERSION;
}

extern "C" LINGTU_INSPECTION_EVIDENCE_BRIDGE_API void*
lingtu_inspection_evidence_bridge_create(int32_t domain_id) {
  try {
    g_last_error.clear();
    return new EvidenceBridge(domain_id);
  } catch (const std::exception& exc) {
    g_last_error = exc.what();
    return nullptr;
  }
}

extern "C" LINGTU_INSPECTION_EVIDENCE_BRIDGE_API void
lingtu_inspection_evidence_bridge_destroy(void* handle) {
  delete asBridge(handle);
}

extern "C" LINGTU_INSPECTION_EVIDENCE_BRIDGE_API int32_t
lingtu_inspection_evidence_bridge_take_request(
    void* handle,
    LingtuInspectionEvidenceRequest* output) {
  if (handle == nullptr) {
    g_last_error = "bridge handle is null";
    return -1;
  }
  try {
    return asBridge(handle)->takeRequest(output);
  } catch (const std::exception& exc) {
    g_last_error = exc.what();
    return -1;
  }
}

extern "C" LINGTU_INSPECTION_EVIDENCE_BRIDGE_API int32_t
lingtu_inspection_evidence_bridge_write_result(
    void* handle,
    const LingtuInspectionEvidenceResult* result) {
  if (handle == nullptr) {
    g_last_error = "bridge handle is null";
    return -1;
  }
  return asBridge(handle)->writeResult(result);
}

extern "C" LINGTU_INSPECTION_EVIDENCE_BRIDGE_API const char*
lingtu_inspection_evidence_bridge_last_error(void* handle) {
  if (handle == nullptr) {
    return g_last_error.c_str();
  }
  return asBridge(handle)->lastError();
}
