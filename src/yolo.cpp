// yolo.cpp - SDK 对外门面实现
//
//   Config 便捷构造 -> Detector::create(加载模型 + 参数校验)
//   Detector::predict(统一前处理 -> 后端推理 -> 统一后处理)
//   Detector::benchmark(预热 + 多次计时)
//
// 各框架只实现 detail::Backend::infer()（加载模型 + 纯前向），
// 图像相关的所有逻辑（letterbox / 解码 / NMS）都在 yolo_ops.cpp 中统一处理。

#include "yolo_internal.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <fstream>
#include <string>

namespace yolo {

// ---------------------------------------------------------------------------
// 枚举转字符串
// ---------------------------------------------------------------------------

// 后端显示名统一为小写短名：ncnn / mnn / dnn（与 cfg、CLI、结果文件名一致）
const char* to_string(Backend backend) {
    switch (backend) {
        case Backend::NCNN:      return "ncnn";
        case Backend::MNN:       return "mnn";
        case Backend::OpenCVDNN: return "dnn";
        default:                 return "auto";
    }
}

const char* to_string(ModelType model_type) {
    switch (model_type) {
        case ModelType::YOLOv8: return "YOLOv8";
        case ModelType::YOLO11: return "YOLO11";
        case ModelType::YOLO26: return "YOLO26";
        default:                return "auto";
    }
}

// ---------------------------------------------------------------------------
// Config 便捷构造
// ---------------------------------------------------------------------------

Config Config::from_model(const std::string& path, ModelType type) {
    Config cfg;
    cfg.model_path = path;
    cfg.model_type = type;
    return cfg;
}

Config Config::from_ncnn(const std::string& param_path, const std::string& bin_path,
                         ModelType type) {
    Config cfg;
    cfg.backend = Backend::NCNN;
    cfg.model_path = param_path;
    cfg.weights_path = bin_path;
    cfg.model_type = type;
    return cfg;
}

Config Config::from_mnn(const std::string& mnn_path, ModelType type) {
    Config cfg;
    cfg.backend = Backend::MNN;
    cfg.model_path = mnn_path;
    cfg.model_type = type;
    return cfg;
}

Config Config::from_onnx(const std::string& onnx_path, ModelType type) {
    Config cfg;
    cfg.backend = Backend::OpenCVDNN;
    cfg.model_path = onnx_path;
    cfg.model_type = type;
    return cfg;
}

// ---------------------------------------------------------------------------
// 内部工具
// ---------------------------------------------------------------------------

namespace {

bool ends_with_ci(const std::string& text, const std::string& suffix) {
    if (text.size() < suffix.size()) return false;
    const size_t off = text.size() - suffix.size();
    for (size_t i = 0; i < suffix.size(); i++) {
        if (tolower((unsigned char)text[off + i]) !=
            tolower((unsigned char)suffix[i]))
            return false;
    }
    return true;
}

std::string replace_suffix(const std::string& text, const std::string& suffix,
                           const std::string& replacement) {
    if (ends_with_ci(text, suffix))
        return text.substr(0, text.size() - suffix.size()) + replacement;
    return text + replacement;
}

bool file_exists(const std::string& path) {
    std::ifstream file(path.c_str(), std::ios::binary);
    return file.good();
}

Backend infer_backend_from_suffix(const std::string& path) {
    if (ends_with_ci(path, ".param") || ends_with_ci(path, ".bin")) return Backend::NCNN;
    if (ends_with_ci(path, ".mnn")) return Backend::MNN;
    if (ends_with_ci(path, ".onnx")) return Backend::OpenCVDNN;
    return Backend::Auto;
}

double elapsed_ms(std::chrono::steady_clock::time_point begin,
                  std::chrono::steady_clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

}  // namespace

// ---------------------------------------------------------------------------
// Detector
// ---------------------------------------------------------------------------

struct Detector::Impl {
    Config cfg;
    Backend backend_type = Backend::Auto;
    std::unique_ptr<detail::Backend> backend;
    std::vector<float> input_buffer;
};

Detector::Detector(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Detector::~Detector() = default;

std::unique_ptr<Detector> Detector::create(const Config& cfg_in) {
    if (cfg_in.model_path.empty())
        throw Error("yolo: model_path is empty");
    if (cfg_in.input_size <= 0)
        throw Error("yolo: input_size must be > 0");
    if (cfg_in.conf_threshold < 0.f || cfg_in.conf_threshold > 1.f)
        throw Error("yolo: conf_threshold must be in [0, 1]");
    if (cfg_in.nms_threshold <= 0.f || cfg_in.nms_threshold > 1.f)
        throw Error("yolo: nms_threshold must be in (0, 1]");

    Config cfg = cfg_in;
    if (cfg.num_threads <= 0) cfg.num_threads = 4;

    Backend backend_type = cfg.backend;
    if (backend_type == Backend::Auto) {
        backend_type = infer_backend_from_suffix(cfg.model_path);
        if (backend_type == Backend::Auto) {
            throw Error("yolo: cannot infer backend from model suffix, "
                        "set Config::backend explicitly: " + cfg.model_path);
        }
    }

    std::unique_ptr<detail::Backend> backend;
    try {
        switch (backend_type) {
            case Backend::NCNN: {
#ifdef YOLO_ENABLE_NCNN
                // 兼容只给 .param 或只给 .bin，自动补齐另一份
                if (ends_with_ci(cfg.model_path, ".bin")) {
                    if (cfg.weights_path.empty()) cfg.weights_path = cfg.model_path;
                    cfg.model_path = replace_suffix(cfg.model_path, ".bin", ".param");
                } else if (cfg.weights_path.empty()) {
                    cfg.weights_path = replace_suffix(cfg.model_path, ".param", ".bin");
                }
                if (!file_exists(cfg.model_path))
                    throw Error("yolo: ncnn param not found: " + cfg.model_path);
                if (!file_exists(cfg.weights_path))
                    throw Error("yolo: ncnn weights not found: " + cfg.weights_path);
                backend = detail::create_ncnn(cfg);
#else
                throw Error("yolo: ncnn backend is not enabled in this build");
#endif
                break;
            }
            case Backend::MNN: {
#ifdef YOLO_ENABLE_MNN
                if (!file_exists(cfg.model_path))
                    throw Error("yolo: mnn model not found: " + cfg.model_path);
                backend = detail::create_mnn(cfg);
#else
                throw Error("yolo: mnn backend is not enabled in this build");
#endif
                break;
            }
            case Backend::OpenCVDNN: {
#ifdef YOLO_ENABLE_DNN
                if (!file_exists(cfg.model_path))
                    throw Error("yolo: dnn onnx model not found: " + cfg.model_path);
                backend = detail::create_dnn(cfg);
#else
                throw Error("yolo: dnn backend is not enabled in this build");
#endif
                break;
            }
            default:
                throw Error("yolo: invalid backend");
        }
    } catch (const Error&) {
        throw;
    } catch (const std::exception& e) {
        throw Error(e.what());
    }
    if (!backend) throw Error("yolo: failed to create backend");

    cfg.backend = backend_type;
    std::unique_ptr<Impl> impl(new Impl);
    impl->cfg = cfg;
    impl->backend_type = backend_type;
    impl->backend = std::move(backend);
    return std::unique_ptr<Detector>(new Detector(std::move(impl)));
}

Result Detector::predict(const cv::Mat& image) {
    if (image.empty()) throw Error("yolo: empty image");

    // 1) 统一前处理
    const auto t0 = std::chrono::steady_clock::now();
    detail::LetterboxMeta meta;
    detail::preprocess(image, impl_->cfg.input_size, impl_->input_buffer, meta);
    const auto t1 = std::chrono::steady_clock::now();

    // 2) 所选框架纯前向推理
    detail::RawOutput raw;
    try {
        impl_->backend->infer(impl_->input_buffer.data(), raw);
    } catch (const Error&) {
        throw;
    } catch (const std::exception& e) {
        throw Error(e.what());
    }
    const auto t2 = std::chrono::steady_clock::now();

    // 3) 统一后处理（解码 + NMS）
    Result result;
    result.detections =
        detail::postprocess(raw, impl_->cfg, meta, image.cols, image.rows);
    const auto t3 = std::chrono::steady_clock::now();

    result.timing.preprocess_ms = elapsed_ms(t0, t1);
    result.timing.infer_ms = raw.infer_ms;
    result.timing.postprocess_ms = elapsed_ms(t2, t3);
    return result;
}

Detector::Benchmark Detector::benchmark(const cv::Mat& image, int runs, int warmup) {
    if (runs < 1) runs = 1;
    if (warmup < 0) warmup = 0;
    for (int i = 0; i < warmup; i++) (void)predict(image);

    Benchmark bench;
    bench.min_infer_ms = 1e18;
    double sum_infer = 0.0;
    double sum_preprocess = 0.0;
    double sum_postprocess = 0.0;
    bench.runs_infer_ms.reserve((size_t)runs);

    for (int i = 0; i < runs; i++) {
        bench.result = predict(image);
        const Timing& t = bench.result.timing;
        bench.runs_infer_ms.push_back(t.infer_ms);
        bench.min_infer_ms = std::min(bench.min_infer_ms, t.infer_ms);
        sum_infer += t.infer_ms;
        sum_preprocess += t.preprocess_ms;
        sum_postprocess += t.postprocess_ms;
    }
    bench.avg_infer_ms = sum_infer / runs;
    bench.avg_preprocess_ms = sum_preprocess / runs;
    bench.avg_postprocess_ms = sum_postprocess / runs;
    return bench;
}

const Config& Detector::config() const {
    return impl_->cfg;
}

}  // namespace yolo
