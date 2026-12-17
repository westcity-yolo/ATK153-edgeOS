// yolo_dnn.cpp - dnn 推理后端（OpenCV DNN，只负责加载模型 + 纯前向推理）
//
// 输入 : 统一后的 NCHW float/RGB 平面数据（直接作为 cv::dnn blob [1,3,T,T]）
// 输出 : 通道主序 [channels, anchors]
//
// 注意 : YOLO11 的 Split 节点在 OpenCV 4.x 里会被 fusion 错误合并，
//        必须 enableFusion(false)。

#include "yolo_internal.hpp"

#ifdef YOLO_ENABLE_DNN

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

#include <chrono>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace yolo {
namespace detail {
namespace {

class DnnBackend : public Backend {
public:
    explicit DnnBackend(const Config& cfg) : cfg_(cfg) {
        try {
            net_ = cv::dnn::readNetFromONNX(cfg_.model_path);
        } catch (const cv::Exception& e) {
            throw std::runtime_error(std::string("dnn: readNetFromONNX failed: ") +
                                     e.what());
        }
        if (net_.empty()) throw std::runtime_error("dnn: empty net: " + cfg_.model_path);
        net_.enableFusion(false);
        net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    }

    void infer(const float* in_chw, RawOutput& out) override {
        const int T = cfg_.input_size;
        int sz[4] = {1, 3, T, T};
        // 仅包装内存（不拷贝），setInput 内部会拷入网络
        cv::Mat blob(4, sz, CV_32F, const_cast<float*>(in_chw));
        net_.setInput(blob);

        auto t0 = std::chrono::steady_clock::now();
        cv::Mat result = net_.forward();
        auto t1 = std::chrono::steady_clock::now();
        if (result.empty()) throw std::runtime_error("dnn: forward() returned empty");
        out.infer_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        if (!result.isContinuous()) result = result.clone();
        int channels = 0;
        if (result.dims == 3 && result.size[0] == 1) channels = result.size[1];
        else if (result.dims == 4 && result.size[0] == 1) channels = result.size[1];
        else if (result.dims == 2) channels = result.rows;
        if (channels <= 0) throw std::runtime_error("dnn: bad output shape");
        const int anchors = (int)(result.total() / (size_t)channels);
        if (anchors <= 0) throw std::runtime_error("dnn: bad output anchors");

        out.channels = channels;
        out.anchors  = anchors;
        out.data.resize((size_t)channels * anchors);
        memcpy(out.data.data(), result.ptr<float>(), (size_t)channels * anchors * sizeof(float));
    }

private:
    Config cfg_;
    cv::dnn::Net net_;
};

}  // namespace

std::unique_ptr<Backend> create_dnn(const Config& cfg) {
    return std::unique_ptr<Backend>(new DnnBackend(cfg));
}

}  // namespace detail
}  // namespace yolo

#endif  // YOLO_ENABLE_DNN
