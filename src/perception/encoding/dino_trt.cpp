#include <NvInfer.h>
#include <cuda_fp16.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr std::int64_t kDescriptorElements = 384;
constexpr int kMinInputSide = 64;
constexpr int kMaxInputSide = 1024;
constexpr int kMaxSupportedBatch = 64;

class Logger final : public nvinfer1::ILogger {
 public:
  void log(Severity severity, const char* message) noexcept override {
    if (severity <= Severity::kERROR && message != nullptr) {
      std::fprintf(stderr, "lingtu_dino_trt: %s\n", message);
    }
  }
};

template <typename T>
struct TrtDestroy {
  void operator()(T* value) const noexcept {
    if (value != nullptr) {
      value->destroy();
    }
  }
};

std::int64_t Volume(const nvinfer1::Dims& dims) {
  std::int64_t volume = 1;
  for (int index = 0; index < dims.nbDims; ++index) {
    if (dims.d[index] <= 0) {
      return -1;
    }
    volume *= dims.d[index];
  }
  return volume;
}

bool HasDynamicDim(const nvinfer1::Dims& dims) {
  for (int index = 0; index < dims.nbDims; ++index) {
    if (dims.d[index] < 0) return true;
  }
  return false;
}

bool IsSquareInputShape(const nvinfer1::Dims& dims) {
  return dims.nbDims == 4 && (dims.d[0] == 1 || dims.d[0] == -1) && dims.d[1] == 3 &&
         dims.d[2] >= kMinInputSide && dims.d[2] <= kMaxInputSide && dims.d[3] == dims.d[2];
}

bool IsDescriptorShape(const nvinfer1::Dims& dims, bool dynamic_batch) {
  if (dims.nbDims != 2 || dims.d[1] != kDescriptorElements) return false;
  return dynamic_batch ? (dims.d[0] == -1) : (dims.d[0] == 1);
}

std::size_t ElementSize(nvinfer1::DataType type) {
  switch (type) {
    case nvinfer1::DataType::kFLOAT:
      return sizeof(float);
    case nvinfer1::DataType::kHALF:
      return sizeof(__half);
    case nvinfer1::DataType::kINT8:
      return sizeof(std::int8_t);
    case nvinfer1::DataType::kINT32:
      return sizeof(std::int32_t);
    case nvinfer1::DataType::kBOOL:
      return sizeof(bool);
    default:
      return 0;
  }
}

class DinoEngine {
 public:
  explicit DinoEngine(const char* engine_path) {
    std::ifstream engine_file(engine_path, std::ios::binary | std::ios::ate);
    if (!engine_file) {
      throw std::runtime_error("cannot open TensorRT engine");
    }
    const auto size = engine_file.tellg();
    if (size <= 0) {
      throw std::runtime_error("empty TensorRT engine");
    }
    engine_file.seekg(0, std::ios::beg);
    std::vector<char> bytes(static_cast<std::size_t>(size));
    if (!engine_file.read(bytes.data(), static_cast<std::streamsize>(size))) {
      throw std::runtime_error("cannot read TensorRT engine");
    }

    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (!runtime_) {
      throw std::runtime_error("cannot create TensorRT runtime");
    }
    engine_.reset(runtime_->deserializeCudaEngine(bytes.data(), bytes.size()));
    if (!engine_) {
      throw std::runtime_error("cannot deserialize TensorRT engine");
    }
    context_.reset(engine_->createExecutionContext());
    if (!context_) {
      throw std::runtime_error("cannot create TensorRT execution context");
    }

    const int binding_count = engine_->getNbBindings();
    for (int binding = 0; binding < binding_count; ++binding) {
      if (!engine_->bindingIsInput(binding)) continue;
      if (input_index_ != -1) {
        throw std::runtime_error("unexpected multiple DINO TensorRT inputs");
      }
      if (engine_->getBindingDataType(binding) != nvinfer1::DataType::kFLOAT) {
        throw std::runtime_error("DINO TensorRT input must be float32");
      }
      const auto dims = engine_->getBindingDimensions(binding);
      if (!IsSquareInputShape(dims)) {
        throw std::runtime_error("unexpected DINO TensorRT input contract");
      }
      input_index_ = binding;
      input_size_ = dims.d[2];
      dynamic_batch_ = (dims.d[0] == -1);
      if (dynamic_batch_) {
        const auto min_d =
            engine_->getProfileDimensions(binding, 0, nvinfer1::OptProfileSelector::kMIN);
        const auto max_d =
            engine_->getProfileDimensions(binding, 0, nvinfer1::OptProfileSelector::kMAX);
        if (min_d.nbDims != 4 || max_d.nbDims != 4 || min_d.d[0] != 1 || max_d.d[0] < 1) {
          throw std::runtime_error("invalid DINO TensorRT dynamic batch optimization profile");
        }
        max_batch_ = std::min<int>(max_d.d[0], kMaxSupportedBatch);
      } else {
        max_batch_ = 1;
      }
    }
    if (input_index_ < 0) {
      throw std::runtime_error("DINO TensorRT engine has no input binding");
    }

    int named_descriptor = -1;
    int shape_descriptor = -1;
    bool descriptor_shape_ambiguous = false;
    for (int binding = 0; binding < binding_count; ++binding) {
      if (engine_->bindingIsInput(binding)) continue;
      const auto dims = engine_->getBindingDimensions(binding);
      if (ElementSize(engine_->getBindingDataType(binding)) == 0) {
        throw std::runtime_error("unsupported DINO TensorRT output binding type");
      }
      if (IsDescriptorShape(dims, dynamic_batch_)) {
        const std::string name = engine_->getBindingName(binding);
        if (name == "descriptor") {
          named_descriptor = binding;
        }
        if (shape_descriptor == -1) {
          shape_descriptor = binding;
        } else {
          descriptor_shape_ambiguous = true;
        }
      }
    }
    const int descriptor_candidate =
        named_descriptor >= 0
            ? named_descriptor
            : (descriptor_shape_ambiguous ? -1 : shape_descriptor);
    if (descriptor_candidate < 0) {
      throw std::runtime_error("DINO TensorRT bindings do not expose one descriptor");
    }
    descriptor_index_ = descriptor_candidate;
    descriptor_type_ = engine_->getBindingDataType(descriptor_index_);
    if (descriptor_type_ != nvinfer1::DataType::kFLOAT &&
        descriptor_type_ != nvinfer1::DataType::kHALF) {
      throw std::runtime_error("unsupported DINO descriptor type");
    }

    // For dynamic-batch engines, set max batch on context once so every output binding
    // reports its worst-case allocation shape.
    if (dynamic_batch_) {
      nvinfer1::Dims4 max_in_dims{max_batch_, 3, input_size_, input_size_};
      if (!context_->setBindingDimensions(input_index_, max_in_dims)) {
        throw std::runtime_error("failed to set DINO max batch dimensions");
      }
      last_batch_ = max_batch_;
    }

    if (cudaStreamCreate(&stream_) != cudaSuccess) {
      throw std::runtime_error("cannot create DINO CUDA stream");
    }
    bindings_.assign(static_cast<std::size_t>(binding_count), nullptr);
    for (int binding = 0; binding < binding_count; ++binding) {
      const auto dims = dynamic_batch_ ? context_->getBindingDimensions(binding)
                                       : engine_->getBindingDimensions(binding);
      const auto volume = Volume(dims);
      const auto elem_size = ElementSize(engine_->getBindingDataType(binding));
      if (volume <= 0 || HasDynamicDim(dims) || elem_size == 0) {
        ReleaseCuda();
        throw std::runtime_error("unresolved DINO TensorRT binding dimensions");
      }
      const auto alloc_bytes = static_cast<std::size_t>(volume) * elem_size;
      if (cudaMalloc(&bindings_[binding], alloc_bytes) != cudaSuccess) {
        ReleaseCuda();
        throw std::runtime_error("cannot allocate DINO TensorRT binding");
      }
    }

    per_item_input_elems_ = static_cast<std::size_t>(3) * static_cast<std::size_t>(input_size_) *
                            static_cast<std::size_t>(input_size_);
    const std::size_t max_in_bytes =
        static_cast<std::size_t>(max_batch_) * per_item_input_elems_ * sizeof(float);
    const std::size_t max_out_bytes = static_cast<std::size_t>(max_batch_) *
                                      static_cast<std::size_t>(kDescriptorElements) *
                                      ElementSize(descriptor_type_);
    if (cudaHostAlloc(reinterpret_cast<void**>(&host_input_), max_in_bytes,
                      cudaHostAllocDefault) != cudaSuccess ||
        cudaHostAlloc(&host_output_, max_out_bytes, cudaHostAllocDefault) != cudaSuccess) {
      ReleaseCuda();
      throw std::runtime_error("cannot allocate DINO pinned host buffers");
    }
  }

  ~DinoEngine() { ReleaseCuda(); }

  int InputSize() const noexcept { return input_size_; }
  int MaxBatch() const noexcept { return max_batch_; }
  float* InputBuffer() noexcept { return host_input_; }

  int EncodeBatch(const float* pixels, int batch_size, float* descriptors) noexcept {
    if (pixels == nullptr || descriptors == nullptr || batch_size <= 0) {
      return 1;
    }
    if (pixels == host_input_ && batch_size > max_batch_) {
      return 1;
    }
    int offset = 0;
    while (offset < batch_size) {
      const int chunk = std::min(batch_size - offset, max_batch_);
      if (dynamic_batch_ && chunk != last_batch_) {
        nvinfer1::Dims4 in_dims{chunk, 3, input_size_, input_size_};
        if (!context_->setBindingDimensions(input_index_, in_dims)) {
          return 6;
        }
        last_batch_ = chunk;
      }
      const std::size_t chunk_in_elems = static_cast<std::size_t>(chunk) * per_item_input_elems_;
      const std::size_t chunk_in_bytes = chunk_in_elems * sizeof(float);
      const float* src = pixels + static_cast<std::size_t>(offset) * per_item_input_elems_;
      if (src != host_input_) {
        std::memcpy(host_input_, src, chunk_in_bytes);
      }

      if (cudaMemcpyAsync(bindings_[input_index_], host_input_, chunk_in_bytes,
                          cudaMemcpyHostToDevice, stream_) != cudaSuccess) {
        return 2;
      }
      if (!context_->enqueueV2(bindings_.data(), stream_, nullptr)) {
        return 3;
      }
      const std::size_t chunk_out_elems =
          static_cast<std::size_t>(chunk) * static_cast<std::size_t>(kDescriptorElements);
      const std::size_t chunk_out_bytes = chunk_out_elems * ElementSize(descriptor_type_);
      if (cudaMemcpyAsync(host_output_, bindings_[descriptor_index_], chunk_out_bytes,
                          cudaMemcpyDeviceToHost, stream_) != cudaSuccess) {
        return 4;
      }
      if (cudaStreamSynchronize(stream_) != cudaSuccess) {
        return 5;
      }

      float* dst = descriptors +
                   static_cast<std::size_t>(offset) * static_cast<std::size_t>(kDescriptorElements);
      if (descriptor_type_ == nvinfer1::DataType::kFLOAT) {
        std::memcpy(dst, host_output_, chunk_out_elems * sizeof(float));
      } else {
        const auto* half_ptr = static_cast<const __half*>(host_output_);
        for (std::size_t index = 0; index < chunk_out_elems; ++index) {
          dst[index] = __half2float(half_ptr[index]);
        }
      }
      offset += chunk;
    }
    return 0;
  }

 private:
  void ReleaseCuda() noexcept {
    if (host_input_ != nullptr) {
      cudaFreeHost(host_input_);
      host_input_ = nullptr;
    }
    if (host_output_ != nullptr) {
      cudaFreeHost(host_output_);
      host_output_ = nullptr;
    }
    if (stream_ != nullptr) {
      cudaStreamDestroy(stream_);
      stream_ = nullptr;
    }
    for (void* binding : bindings_) {
      if (binding != nullptr) {
        cudaFree(binding);
      }
    }
    bindings_.clear();
  }

  Logger logger_;
  std::unique_ptr<nvinfer1::IRuntime, TrtDestroy<nvinfer1::IRuntime>> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine, TrtDestroy<nvinfer1::ICudaEngine>> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext, TrtDestroy<nvinfer1::IExecutionContext>> context_;
  std::vector<void*> bindings_;
  int input_index_ = -1;
  int descriptor_index_ = -1;
  int input_size_ = 336;
  int max_batch_ = 1;
  int last_batch_ = 0;
  bool dynamic_batch_ = false;
  std::size_t per_item_input_elems_ = 0;
  nvinfer1::DataType descriptor_type_ = nvinfer1::DataType::kFLOAT;
  float* host_input_ = nullptr;
  void* host_output_ = nullptr;
  cudaStream_t stream_ = nullptr;
};

}  // namespace

extern "C" void* dino_create(const char* engine_path) noexcept {
  if (engine_path == nullptr) {
    return nullptr;
  }
  try {
    return new DinoEngine(engine_path);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "lingtu_dino_trt: %s\n", error.what());
    return nullptr;
  } catch (...) {
    return nullptr;
  }
}

extern "C" int dino_input_size(void* handle) noexcept {
  if (handle == nullptr) return 0;
  return static_cast<DinoEngine*>(handle)->InputSize();
}

extern "C" int dino_max_batch(void* handle) noexcept {
  if (handle == nullptr) return 0;
  return static_cast<DinoEngine*>(handle)->MaxBatch();
}

extern "C" float* dino_input_buffer(void* handle) noexcept {
  if (handle == nullptr) return nullptr;
  return static_cast<DinoEngine*>(handle)->InputBuffer();
}

extern "C" int dino_encode(void* handle, const float* pixels, float* descriptor) noexcept {
  if (handle == nullptr) {
    return 1;
  }
  return static_cast<DinoEngine*>(handle)->EncodeBatch(pixels, 1, descriptor);
}

extern "C" int dino_encode_batch(void* handle, const float* pixels, int batch_size,
                                 float* descriptors) noexcept {
  if (handle == nullptr) {
    return 1;
  }
  return static_cast<DinoEngine*>(handle)->EncodeBatch(pixels, batch_size, descriptors);
}

extern "C" void dino_destroy(void* handle) noexcept {
  delete static_cast<DinoEngine*>(handle);
}
