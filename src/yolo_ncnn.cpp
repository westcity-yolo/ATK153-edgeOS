// yolo_ncnn.cpp - ncnn 推理后端（只负责加载模型 + 纯前向推理）
//
// 输入 : 统一后的 NCHW float/RGB 平面数据（由 yolo.cpp 预处理好，已 /255）
// 输出 : 通道主序 [channels, anchors]
//   兼容两种导出:
//     - ultralytics>=8.4 内联解码: out[w=anchors, h=4+nc]，这里转置成 [channels, anchors]
//     - 旧版 pnnx 导出:            out[w=4*16+nc, h=anchors]，这里转置成 [channels, anchors]
//       （DFL 解码统一交给 yolo.cpp 后处理）

#include "yolo_internal.hpp"

#ifdef YOLO_ENABLE_NCNN

#include "net.h"

#include <chrono>
#include <cstring>
#include <stdexcept>

namespace yolo {
namespace detail {
namespace {

class NcnnBackend : public Backend {
public:
    explicit NcnnBackend(const Config& cfg) : cfg_(cfg) {
        net_.opt.use_vulkan_compute = false;   // CPU only
        if (cfg_.num_threads > 0) net_.opt.num_threads = cfg_.num_threads;

        if (net_.load_param(cfg_.model_path.c_str()) != 0)
            throw std::runtime_error("ncnn: load_param failed: " + cfg_.model_path);
        if (cfg_.weights_path.empty())
            throw std::runtime_error("ncnn: weights_path (.bin) is required");
        if (net_.load_model(cfg_.weights_path.c_str()) != 0)
            throw std::runtime_error("ncnn: load_model failed: " + cfg_.weights_path);

        // 优先用模型自带的输入/输出 blob 名；缺省回退 pnnx 导出的 in0/out0
        if (!net_.input_names().empty() && net_.input_names()[0])
            input_name_ = net_.input_names()[0];
        if (!net_.output_names().empty() && net_.output_names()[0])
            output_name_ = net_.output_names()[0];

        // 预分配输入 Mat，避免每帧重复申请
        input_mat_.create(cfg_.input_size, cfg_.input_size, 3);
    }

    void infer(const float* in_chw, RawOutput& out) override {
        const int T = cfg_.input_size;
        const size_t plane = (size_t)T * T;

        // NCHW float -> ncnn::Mat(w,h,c) 平面
        for (int c = 0; c < 3; c++)
            memcpy(input_mat_.channel(c), in_chw + (size_t)c * plane, plane * sizeof(float));

        ncnn::Extractor ex = net_.create_extractor();
        if (ex.input(input_name_.c_str(), input_mat_) != 0)
            throw std::runtime_error("ncnn: input blob not found: " + input_name_);

        ncnn::Mat raw;
        auto t0 = std::chrono::steady_clock::now();
        const int ret = ex.extract(output_name_.c_str(), raw);
        auto t1 = std::chrono::steady_clock::now();
        if (ret != 0 || raw.empty())
            throw std::runtime_error("ncnn: extract failed, output blob: " + output_name_);

        out.infer_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        if (raw.elempack != 1) {
            ncnn::Mat unpacked;
            ncnn::convert_packing(raw, unpacked, 1);
            if (unpacked.empty())
                throw std::runtime_error("ncnn: convert_packing failed");
            raw = unpacked;
        }
        if (raw.dims != 2)
            throw std::runtime_error("ncnn: unexpected output dims (expect 2)");

        if (raw.w > raw.h) {
            // 新格式: w=anchors, h=channels；raw.row(c) 即通道 c 的连续 anchors
            out.channels = raw.h;
            out.anchors  = raw.w;
            out.data.resize((size_t)out.channels * out.anchors);
            for (int c = 0; c < out.channels; c++)
                memcpy(out.data.data() + (size_t)c * out.anchors, raw.row(c),
                       (size_t)out.anchors * sizeof(float));
        } else {
            // 旧格式: w=channels(如144), h=anchors；锚点主序 -> 通道主序
            out.channels = raw.w;
            out.anchors  = raw.h;
            out.data.resize((size_t)out.channels * out.anchors);
            for (int a = 0; a < out.anchors; a++) {
                const float* row = raw.row(a);
                for (int c = 0; c < out.channels; c++)
                    out.data[(size_t)c * out.anchors + a] = row[c];
            }
        }
    }

private:
    Config cfg_;
    ncnn::Net net_;
    ncnn::Mat input_mat_;
    std::string input_name_  = "in0";
    std::string output_name_ = "out0";
};

}  // namespace

std::unique_ptr<Backend> create_ncnn(const Config& cfg) {
    return std::unique_ptr<Backend>(new NcnnBackend(cfg));
}

}  // namespace detail
}  // namespace yolo

#endif  // YOLO_ENABLE_NCNN
