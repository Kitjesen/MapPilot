#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <cstdio>
#include <cstdint>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

class Logger final : public nvinfer1::ILogger {
 public:
  void log(Severity severity, const char* message) noexcept override {
    if (severity <= Severity::kERROR && message != nullptr) {
      std::fprintf(stderr, "lingtu_glass_trt: %s\n", message);
    }
  }
};

template <typename T>
struct TrtDestroy {
  void operator()(T* value) const noexcept {
    if (value != nullptr) value->destroy();
  }
};

std::int64_t Volume(const nvinfer1::Dims& dims) {
  std::int64_t volume = 1;
  for (int i = 0; i < dims.nbDims; ++i) {
    if (dims.d[i] <= 0) return -1;
    volume *= dims.d[i];
  }
  return volume;
}

void CopyDims4(const nvinfer1::Dims& dims, std::int32_t out[4]) {
  out[0] = 1;
  out[1] = 1;
  out[2] = 1;
  out[3] = 1;
  if (dims.nbDims == 4) {
    for (int i = 0; i < 4; ++i) out[i] = dims.d[i];
  } else if (dims.nbDims == 3) {
    out[0] = dims.d[0];
    out[1] = 1;
    out[2] = dims.d[1];
    out[3] = dims.d[2];
  } else if (dims.nbDims == 2) {
    out[2] = dims.d[0];
    out[3] = dims.d[1];
  }
}

class GlassTrtEngine {
 public:
  explicit GlassTrtEngine(const char* engine_path) {
    std::ifstream stream(engine_path, std::ios::binary | std::ios::ate);
    if (!stream) throw std::runtime_error("cannot open TensorRT engine");
    const auto size = stream.tellg();
    if (size <= 0) throw std::runtime_error("empty TensorRT engine");
    stream.seekg(0, std::ios::beg);
    std::vector<char> bytes(static_cast<std::size_t>(size));
    if (!stream.read(bytes.data(), static_cast<std::streamsize>(size))) {
      throw std::runtime_error("cannot read TensorRT engine");
    }

    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (!runtime_) throw std::runtime_error("cannot create TensorRT runtime");
    engine_.reset(runtime_->deserializeCudaEngine(bytes.data(), bytes.size()));
    if (!engine_) throw std::runtime_error("cannot deserialize TensorRT engine");
    context_.reset(engine_->createExecutionContext());
    if (!context_) throw std::runtime_error("cannot create TensorRT execution context");

    const int count = engine_->getNbBindings();
    bindings_.assign(static_cast<std::size_t>(count), nullptr);
    for (int b = 0; b < count; ++b) {
      const auto dims = engine_->getBindingDimensions(b);
      const auto dtype = engine_->getBindingDataType(b);
      const auto vol = Volume(dims);
      if (dtype != nvinfer1::DataType::kFLOAT || vol <= 0) {
        throw std::runtime_error("glass engine requires static float32 I/O bindings");
      }
      if (engine_->bindingIsInput(b)) {
        if (input_index_ != -1 || dims.nbDims != 4 || dims.d[0] != 1 || dims.d[1] != 3) {
          throw std::runtime_error("unexpected glass TensorRT input dims");
        }
        input_index_ = b;
        input_elems_ = vol;
        CopyDims4(dims, in_dims_);
      } else {
        if (output_index_ != -1 || dims.nbDims < 2 || dims.nbDims > 4) {
          throw std::runtime_error("unexpected glass TensorRT output dims");
        }
        output_index_ = b;
        output_elems_ = vol;
        CopyDims4(dims, out_dims_);
      }
    }
    if (input_index_ < 0 || output_index_ < 0) {
      throw std::runtime_error("glass TensorRT bindings incomplete");
    }
    if (cudaStreamCreate(&stream_) != cudaSuccess) {
      throw std::runtime_error("cannot create CUDA stream");
    }
    for (int b = 0; b < count; ++b) {
      const auto nbytes =
          static_cast<std::size_t>(Volume(engine_->getBindingDimensions(b))) * sizeof(float);
      if (cudaMalloc(&bindings_[b], nbytes) != cudaSuccess) {
        for (void* ptr : bindings_) {
          if (ptr != nullptr) cudaFree(ptr);
        }
        bindings_.clear();
        cudaStreamDestroy(stream_);
        stream_ = nullptr;
        throw std::runtime_error("cannot allocate TensorRT device buffer");
      }
    }
  }

  ~GlassTrtEngine() {
    for (void* ptr : bindings_) {
      if (ptr != nullptr) cudaFree(ptr);
    }
    if (stream_ != nullptr) cudaStreamDestroy(stream_);
  }

  void GetDims(std::int32_t in_dims[4], std::int32_t out_dims[4]) const noexcept {
    for (int i = 0; i < 4; ++i) {
      if (in_dims != nullptr) in_dims[i] = in_dims_[i];
      if (out_dims != nullptr) out_dims[i] = out_dims_[i];
    }
  }

  int Infer(const float* input, float* output) noexcept {
    if (input == nullptr || output == nullptr) return 1;
    if (cudaMemcpyAsync(bindings_[input_index_], input,
                        static_cast<std::size_t>(input_elems_) * sizeof(float),
                        cudaMemcpyHostToDevice, stream_) != cudaSuccess) {
      return 2;
    }
    if (!context_->enqueueV2(bindings_.data(), stream_, nullptr)) return 3;
    if (cudaMemcpyAsync(output, bindings_[output_index_],
                        static_cast<std::size_t>(output_elems_) * sizeof(float),
                        cudaMemcpyDeviceToHost, stream_) != cudaSuccess) {
      return 4;
    }
    if (cudaStreamSynchronize(stream_) != cudaSuccess) return 5;
    return 0;
  }

 private:
  Logger logger_;
  std::unique_ptr<nvinfer1::IRuntime, TrtDestroy<nvinfer1::IRuntime>> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine, TrtDestroy<nvinfer1::ICudaEngine>> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext, TrtDestroy<nvinfer1::IExecutionContext>> context_;
  std::vector<void*> bindings_;
  int input_index_ = -1;
  int output_index_ = -1;
  std::int64_t input_elems_ = 0;
  std::int64_t output_elems_ = 0;
  std::int32_t in_dims_[4] = {1, 3, 0, 0};
  std::int32_t out_dims_[4] = {1, 1, 0, 0};
  cudaStream_t stream_ = nullptr;
};

}  // namespace

extern "C" void* glass_trt_create(const char* engine_path) noexcept {
  if (engine_path == nullptr) return nullptr;
  try {
    return new GlassTrtEngine(engine_path);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "lingtu_glass_trt: %s\n", error.what());
    return nullptr;
  } catch (...) {
    return nullptr;
  }
}

extern "C" int glass_trt_dims(
    void* handle, std::int32_t* in_dims4, std::int32_t* out_dims4) noexcept {
  if (handle == nullptr) return 1;
  static_cast<GlassTrtEngine*>(handle)->GetDims(in_dims4, out_dims4);
  return 0;
}

extern "C" int glass_trt_infer(void* handle, const float* input, float* output) noexcept {
  if (handle == nullptr) return 1;
  return static_cast<GlassTrtEngine*>(handle)->Infer(input, output);
}

extern "C" void glass_trt_destroy(void* handle) noexcept {
  delete static_cast<GlassTrtEngine*>(handle);
}
