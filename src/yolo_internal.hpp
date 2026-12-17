// yolo_internal.hpp - 库内部接口（不对外暴露）
#ifndef YOLO_INTERNAL_HPP
#define YOLO_INTERNAL_HPP

#include <yolo/yolo.hpp>

#include <vector>

namespace yolo {
namespace detail {

// 预处理几何信息：网络输入坐标系 -> 原图坐标系
struct LetterboxMeta {
    int   input_w = 0;
    int   input_h = 0;
    int   pad_x   = 0;
    int   pad_y   = 0;
    float scale   = 1.f;   // 原图 -> 网络输入的缩放比例
};

// 后端推理的原始输出（统一为通道主序）：
//   data 按 [channels, anchors] 连续存放
//   - 已解码输出: channels = 4 + nc，bbox 为 cx,cy,w,h（输入图像素坐标）
//   - DFL 原始输出: channels = 4 * reg_max + nc（如 144），bbox 为分布 logits
struct RawOutput {
    std::vector<float> data;
    int    channels   = 0;
    int    anchors    = 0;
    double infer_ms   = 0.0;   // 仅前向耗时
};

// 各后端统一接口：只做「加载 + 纯前向推理」，不碰图像 IO / 预处理 / 后处理
class Backend {
public:
    virtual ~Backend() = default;

    // 输入 in: 已归一化的 NCHW float blob，数据为 [3][input_size][input_size]，RGB, /255
    // 输出 out: 原始输出张量（通道主序）
    virtual void infer(const float* in_chw, RawOutput& out) = 0;
};

// 各后端工厂（未启用的后端返回 nullptr）
std::unique_ptr<Backend> create_ncnn(const Config& cfg);
std::unique_ptr<Backend> create_mnn(const Config& cfg);
std::unique_ptr<Backend> create_dnn(const Config& cfg);

// 统一前处理: BGR -> letterbox 方形 RGB -> NCHW float(/255)
// 输入 image 为 BGR；输出 out_chw 大小 3*input_size*input_size
void preprocess(const cv::Mat& image, int input_size, std::vector<float>& out_chw,
                LetterboxMeta& meta);

// 统一后处理: 原始张量 -> 解码(兼容 DFL / 已解码 / YOLO26) -> NMS
std::vector<Detection> postprocess(const RawOutput& raw, const Config& cfg,
                                   const LetterboxMeta& meta, int img_w, int img_h);

}  // namespace detail
}  // namespace yolo

#endif  // YOLO_INTERNAL_HPP
