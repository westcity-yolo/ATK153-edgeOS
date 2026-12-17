// yolo.hpp - 统一的嵌入式 YOLO 检测 API（三框架：ncnn / mnn / dnn）
//
// 设计原则:
//   1. 一个门面类 yolo::Detector 对外，用户只关心 Config -> create -> predict
//   2. 预处理(letterbox) / 后处理(解码 + NMS) 全框架统一，位于 SDK 内部
//   3. 三个推理框架各自独立后端，只负责「加载模型 + 纯前向推理」
//   4. 配置只有 yolo::Config 一种入口；cfg 文件解析留在 examples 层
//
// 最小用法:
//
//     yolo::Config cfg = yolo::Config::from_ncnn(
//         "yolov8n.ncnn.param", "", yolo::ModelType::YOLOv8);
//     auto det = yolo::Detector::create(cfg);
//     cv::Mat img = cv::imread("bus.jpg");
//     yolo::Result r = det->predict(img);
//     cv::imwrite("result.jpg", yolo::annotate(img, r));
//
// 模型类别必须使用全称: YOLOv8 / YOLO11 / YOLO26。
// 框架名统一为小写短名 ncnn / mnn / dnn（cfg、命令行、日志、结果文件名一致）。
// 未显式指定的后端由 model_path 后缀自动判断:
//     .param / .bin -> ncnn，.mnn -> mnn，.onnx -> dnn

#ifndef YOLO_YOLO_HPP
#define YOLO_YOLO_HPP

#include <opencv2/core.hpp>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace yolo {

// ---------------------------------------------------------------------------
// 异常类型: SDK 内所有失败统一抛 yolo::Error（继承 std::runtime_error）
// ---------------------------------------------------------------------------

class Error : public std::runtime_error {
public:
    explicit Error(const std::string& message) : std::runtime_error(message) {}
};

// ---------------------------------------------------------------------------
// 基础枚举
// ---------------------------------------------------------------------------

enum class Backend {
    Auto,        // 按 model_path 后缀自动选择
    NCNN,        // ncnn  (.param + .bin)
    MNN,         // mnn   (.mnn)
    OpenCVDNN,   // dnn   (OpenCV DNN, .onnx，需 opset <= 12)
};

const char* to_string(Backend backend);

// 模型结构类别（决定后处理头如何解码）
//   Auto   : 自动判断（按输出通道数区分 DFL / 已解码头）
//   YOLOv8 : [1, 4+nc, anchors] 通道主序，DFL(reg_max=16)
//   YOLO11 : 同 YOLOv8，兼容 ncnn 旧版 DFL 导出
//   YOLO26 : reg_max=1 无 DFL，端到端输出
enum class ModelType {
    Auto,
    YOLOv8,
    YOLO11,
    YOLO26,
};

const char* to_string(ModelType model_type);

// ---------------------------------------------------------------------------
// 检测结果
// ---------------------------------------------------------------------------

// 检测框: 原图像素坐标，保证 x1 <= x2，y1 <= y2
struct Box {
    float x1 = 0.f;
    float y1 = 0.f;
    float x2 = 0.f;
    float y2 = 0.f;

    float width() const { return x2 - x1; }
    float height() const { return y2 - y1; }
    float area() const { return (x2 - x1) * (y2 - y1); }
};

struct Detection {
    Box box;
    int class_id = -1;
    float confidence = 0.f;
    std::string name;   // 来自 Config::labels；未配置时回退 COCO 80 类名
};

// 耗时明细（单位 ms）：infer_ms 只统计框架纯前向
struct Timing {
    double preprocess_ms = 0.0;
    double infer_ms = 0.0;
    double postprocess_ms = 0.0;

    double total_ms() const { return preprocess_ms + infer_ms + postprocess_ms; }
};

struct Result {
    std::vector<Detection> detections;   // 置信度降序
    Timing timing;
};

// ---------------------------------------------------------------------------
// 推理配置
// ---------------------------------------------------------------------------

struct Config {
    // ---- 模型 ----
    Backend backend = Backend::Auto;       // 默认按 model_path 后缀自动选择
    ModelType model_type = ModelType::Auto;

    std::string model_path;                // ncnn: .param  mnn: .mnn  dnn: .onnx
    std::string weights_path;              // ncnn: .bin（留空时自动取同前缀 .bin）

    int input_size = 640;                  // 网络输入边长（正方形）
    int num_classes = 0;                   // 0=自动：labels 非空取 labels.size()，否则按通道推断
    std::vector<std::string> labels;       // 类别标签表；为空时按 COCO 80 类命名

    // ---- 后处理 ----
    float conf_threshold = 0.25f;          // 置信度阈值 [0, 1]
    float nms_threshold = 0.45f;           // 类内 NMS IoU 阈值 (0, 1]

    // ---- 运行 ----
    int num_threads = 4;                   // CPU 线程数（ncnn / mnn）

    // 便捷构造: 只填模型路径，其余用默认值
    static Config from_model(const std::string& path,
                             ModelType type = ModelType::Auto);
    static Config from_ncnn(const std::string& param_path,
                            const std::string& bin_path = std::string(),
                            ModelType type = ModelType::Auto);
    static Config from_mnn(const std::string& mnn_path,
                           ModelType type = ModelType::Auto);
    static Config from_onnx(const std::string& onnx_path,
                            ModelType type = ModelType::Auto);
};

// ---------------------------------------------------------------------------
// Detector: 统一门面。create 加载模型，predict 完成 前处理 -> 推理 -> 后处理
// 注意: 内部持有框架 session，非线程安全；多线程请每线程一个实例
// ---------------------------------------------------------------------------

class Detector {
public:
    // 加载模型；失败抛 yolo::Error（含具体原因）
    static std::unique_ptr<Detector> create(const Config& cfg);

    ~Detector();
    Detector(const Detector&) = delete;
    Detector& operator=(const Detector&) = delete;

    // 单张图推理。输入 BGR cv::Mat（CV_8UC3 / CV_8UC1 / CV_8UC4 均可）
    Result predict(const cv::Mat& image);

    // 性能测试结果
    struct Benchmark {
        Result result;                    // 最后一次推理结果
        double avg_infer_ms = 0.0;        // 纯前向平均耗时
        double min_infer_ms = 0.0;        // 纯前向最小耗时
        double avg_preprocess_ms = 0.0;   // 前处理平均耗时
        double avg_postprocess_ms = 0.0;  // 后处理平均耗时
        std::vector<double> runs_infer_ms;
    };

    // 预热 warmup 次，再连续推理 runs 次取统计；runs < 1 时按 1 处理
    Benchmark benchmark(const cv::Mat& image, int runs = 3, int warmup = 1);

    // 实际生效的配置（含自动推导后的 backend / ncnn weights_path）
    const Config& config() const;

private:
    struct Impl;
    explicit Detector(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

// ---------------------------------------------------------------------------
// 公共工具
// ---------------------------------------------------------------------------

// COCO 80 类名（越界返回 ""）
const char* coco_name(int class_id);

// 在图像上画框 + 类别/置信度标签 + 可选左上角标题；返回新图，不修改原图
cv::Mat annotate(const cv::Mat& image, const Result& result,
                 const std::string& banner = std::string());

}  // namespace yolo

#endif  // YOLO_YOLO_HPP
