// test/yolo_test.cpp - YOLO 模型全矩阵测试（YOLOv8n / YOLO11n / YOLO26n × ncnn / mnn / dnn）
//
// 默认依次跑完 3 个模型 × 3 个框架 = 9 组推理，任一组失败不影响其余组，
// 全部通过返回 0，否则返回 1。
//
// 模型目录 <models-dir> 内文件命名（默认 /mnt/UDISK/test_models）:
//   yolov8n.ncnn.param / yolov8n.ncnn.bin
//   yolo11n.ncnn.param / yolo11n.ncnn.bin
//   yolo26n.ncnn.param / yolo26n.ncnn.bin
//   yolov8n.mnn / yolo11n.mnn / yolo26n.mnn
//   yolov8n.onnx / yolo11n.onnx / yolo26n.onnx
//
// 用法:
//   ./yolo_test                                        # 默认 /mnt/UDISK/test_models + /opt/yolo/bus.jpg
//   ./yolo_test --models-dir ./test_models --image ./bus.jpg
//   ./yolo_test --out-dir /mnt/UDISK/test_out          # 保存 9 张标注结果图
//   ./yolo_test --conf 0.25 --nms 0.45 --threads 4 --bench 3

#include <yolo/yolo.hpp>

#include <opencv2/imgcodecs.hpp>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
#endif

namespace {

struct Options {
    std::string models_dir = "/mnt/UDISK/test_models";
    std::string image_path = "/opt/yolo/bus.jpg";
    std::string out_dir;          // 为空时不保存标注图
    float conf = 0.25f;
    float nms = 0.45f;
    int threads = 4;
    int input_size = 640;
    int bench_runs = 0;           // >0 时用 Detector::benchmark 计时
};

void print_usage(const char* program) {
    std::printf(
        "Usage: %s [options]\n"
        "  --models-dir DIR   模型目录（默认 /mnt/UDISK/test_models）\n"
        "  --image FILE       测试图片（默认 /opt/yolo/bus.jpg）\n"
        "  --out-dir DIR      保存标注结果图到该目录（可选）\n"
        "  --conf F           置信度阈值（默认 0.25）\n"
        "  --nms F            NMS 阈值（默认 0.45）\n"
        "  --threads N        推理线程数（默认 4）\n"
        "  --input N          网络输入边长（默认 640）\n"
        "  --bench N          每个组合先预热 1 次再连续推理 N 次取平均（默认 0=单次）\n"
        "  -h, --help         显示帮助\n",
        program);
}

bool parse_float(const char* text, float& out) {
    char* end = nullptr;
    out = std::strtof(text, &end);
    return end != text && *end == '\0';
}

bool parse_int(const char* text, int& out) {
    char* end = nullptr;
    long value = std::strtol(text, &end, 10);
    if (end == text || *end != '\0') return false;
    out = (int)value;
    return true;
}

bool parse_args(int argc, char** argv, Options& opt) {
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            std::exit(0);
        }
        const bool has_value = (i + 1 < argc);
        if (arg == "--models-dir" && has_value) {
            opt.models_dir = argv[++i];
        } else if (arg == "--image" && has_value) {
            opt.image_path = argv[++i];
        } else if (arg == "--out-dir" && has_value) {
            opt.out_dir = argv[++i];
        } else if (arg == "--conf" && has_value) {
            if (!parse_float(argv[++i], opt.conf)) return false;
        } else if (arg == "--nms" && has_value) {
            if (!parse_float(argv[++i], opt.nms)) return false;
        } else if (arg == "--threads" && has_value) {
            if (!parse_int(argv[++i], opt.threads)) return false;
        } else if (arg == "--input" && has_value) {
            if (!parse_int(argv[++i], opt.input_size)) return false;
        } else if (arg == "--bench" && has_value) {
            if (!parse_int(argv[++i], opt.bench_runs)) return false;
        } else {
            return false;
        }
    }
    return true;
}

bool file_exists(const std::string& path) {
    FILE* file = std::fopen(path.c_str(), "rb");
    if (!file) return false;
    std::fclose(file);
    return true;
}

std::string join_path(const std::string& dir, const std::string& name) {
    if (dir.empty()) return name;
    if (dir.back() == '/' || dir.back() == '\\') return dir + name;
    return dir + "/" + name;
}

struct ModelSpec {
    const char* name;
    yolo::ModelType type;
};

struct BackendSpec {
    const char* name;
    yolo::Backend backend;
};

const ModelSpec kModels[] = {
    {"yolov8n", yolo::ModelType::YOLOv8},
    {"yolo11n", yolo::ModelType::YOLO11},
    {"yolo26n", yolo::ModelType::YOLO26},
};

const BackendSpec kBackends[] = {
    {"ncnn", yolo::Backend::NCNN},
    {"mnn", yolo::Backend::MNN},
    {"dnn", yolo::Backend::OpenCVDNN},
};

// 按模型名 + 框架名拼接文件路径并构造 Config；缺文件时返回 false
bool make_config(const ModelSpec& model, const BackendSpec& backend,
                 const Options& opt, yolo::Config& cfg, std::string& error) {
    const std::string base = join_path(opt.models_dir, model.name);
    if (backend.backend == yolo::Backend::NCNN) {
        const std::string param = base + ".ncnn.param";
        const std::string bin = base + ".ncnn.bin";
        if (!file_exists(param)) { error = "missing model file: " + param; return false; }
        if (!file_exists(bin)) { error = "missing model file: " + bin; return false; }
        cfg = yolo::Config::from_ncnn(param, bin, model.type);
    } else if (backend.backend == yolo::Backend::MNN) {
        const std::string path = base + ".mnn";
        if (!file_exists(path)) { error = "missing model file: " + path; return false; }
        cfg = yolo::Config::from_mnn(path, model.type);
    } else {
        const std::string path = base + ".onnx";
        if (!file_exists(path)) { error = "missing model file: " + path; return false; }
        cfg = yolo::Config::from_onnx(path, model.type);
    }
    cfg.input_size = opt.input_size;
    cfg.conf_threshold = opt.conf;
    cfg.nms_threshold = opt.nms;
    cfg.num_threads = opt.threads;
    return true;
}

struct CaseResult {
    std::string model;
    std::string backend;
    bool ok = false;
    int detections = 0;
    double preprocess_ms = 0.0;
    double infer_ms = 0.0;
    double postprocess_ms = 0.0;
    std::string error;
};

CaseResult run_case(const ModelSpec& model, const BackendSpec& backend,
                    const Options& opt, const cv::Mat& image) {
    CaseResult result;
    result.model = model.name;
    result.backend = backend.name;

    try {
        yolo::Config cfg;
        std::string error;
        if (!make_config(model, backend, opt, cfg, error)) {
            result.error = error;
            return result;
        }

        std::unique_ptr<yolo::Detector> detector = yolo::Detector::create(cfg);
        yolo::Result prediction;
        if (opt.bench_runs > 0) {
            yolo::Detector::Benchmark bench = detector->benchmark(image, opt.bench_runs, 1);
            prediction = bench.result;
            result.infer_ms = bench.avg_infer_ms;
            result.preprocess_ms = bench.avg_preprocess_ms;
            result.postprocess_ms = bench.avg_postprocess_ms;
        } else {
            prediction = detector->predict(image);
            result.infer_ms = prediction.timing.infer_ms;
            result.preprocess_ms = prediction.timing.preprocess_ms;
            result.postprocess_ms = prediction.timing.postprocess_ms;
        }

        result.detections = (int)prediction.detections.size();
        if (!opt.out_dir.empty()) {
#ifndef _WIN32
            mkdir(opt.out_dir.c_str(), 0755);
#endif
            const std::string out_path = join_path(
                opt.out_dir, std::string("yolo_") + model.name + "_" + backend.name + ".jpg");
            cv::Mat vis = yolo::annotate(image, prediction, backend.name);
            if (!cv::imwrite(out_path, vis)) {
                result.error = "save annotated image failed: " + out_path;
                return result;
            }
        }
        result.ok = true;
    } catch (const std::exception& e) {
        result.error = e.what();
    }
    return result;
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    if (!parse_args(argc, argv, opt)) {
        print_usage(argv[0]);
        return 2;
    }
    if (opt.threads < 1 || opt.input_size < 32 || opt.bench_runs < 0) {
        std::fprintf(stderr, "yolo_test: invalid argument value\n");
        return 2;
    }

    cv::Mat image = cv::imread(opt.image_path, cv::IMREAD_COLOR);
    if (image.empty()) {
        std::fprintf(stderr, "yolo_test: load image failed: %s\n", opt.image_path.c_str());
        return 1;
    }

    const size_t total = (sizeof(kModels) / sizeof(kModels[0])) *
                         (sizeof(kBackends) / sizeof(kBackends[0]));
    std::printf("===== YOLO 模型全矩阵测试 (%zu 组: 3 模型 x 3 框架) =====\n",
                total);
    std::printf("models-dir: %s\n", opt.models_dir.c_str());
    std::printf("image     : %s (%dx%d)\n", opt.image_path.c_str(), image.cols, image.rows);
    std::printf("conf=%.2f nms=%.2f threads=%d input=%d%s\n\n",
                opt.conf, opt.nms, opt.threads, opt.input_size,
                opt.bench_runs > 0 ? " (benchmark 模式)" : "");

    std::vector<CaseResult> results;
    size_t index = 0;
    for (size_t mi = 0; mi < sizeof(kModels) / sizeof(kModels[0]); mi++) {
        for (size_t bi = 0; bi < sizeof(kBackends) / sizeof(kBackends[0]); bi++) {
            index++;
            std::printf("[%zu/%zu] %-8s x %-4s ... ", index, total,
                        kModels[mi].name, kBackends[bi].name);
            std::fflush(stdout);
            CaseResult result = run_case(kModels[mi], kBackends[bi], opt, image);
            if (result.ok) {
                std::printf("PASS  det=%-2d pre=%.1fms infer=%.1fms post=%.1fms\n",
                            result.detections, result.preprocess_ms,
                            result.infer_ms, result.postprocess_ms);
            } else {
                std::printf("FAIL  %s\n", result.error.c_str());
            }
            results.push_back(result);
        }
    }

    int passed = 0;
    std::printf("\n==================== 汇总 ====================\n");
    std::printf("%-8s %-5s %-6s %4s %11s %11s %11s\n",
                "model", "frame", "result", "det", "pre(ms)", "infer(ms)", "post(ms)");
    for (size_t i = 0; i < results.size(); i++) {
        const CaseResult& r = results[i];
        if (r.ok) {
            passed++;
            std::printf("%-8s %-5s %-6s %4d %11.1f %11.1f %11.1f\n",
                        r.model.c_str(), r.backend.c_str(), "PASS",
                        r.detections, r.preprocess_ms, r.infer_ms, r.postprocess_ms);
        } else {
            std::printf("%-8s %-5s %-6s %4s  %s\n",
                        r.model.c_str(), r.backend.c_str(), "FAIL", "-", r.error.c_str());
        }
    }
    std::printf("==============================================\n");
    std::printf("结果: %d/%zu 通过%s\n", passed, total,
                passed == (int)total ? "" : "（存在失败项）");
    return passed == (int)total ? 0 : 1;
}
