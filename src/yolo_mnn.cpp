// yolo_mnn.cpp - mnn 推理后端（只负责加载模型 + 纯前向推理）
//
// 输入 : 统一后的 NCHW float/RGB 平面数据（由 yolo.cpp 预处理好，已 /255）
// 输出 : 通道主序 [channels, anchors]
// 注意 : mnn 默认张量布局为 NC4HWC4，输入用 CAFFE(NCHW) host 张量
//        copyFromHostTensor 喂入，且每次 runSession 后输入设备内存会被回收，
//        所以每一轮 infer 都必须重新 copyFromHostTensor。

#include "yolo_internal.hpp"

#ifdef YOLO_ENABLE_MNN

#include <MNN/Interpreter.hpp>
#include <MNN/Tensor.hpp>

#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>

namespace yolo {
namespace detail {
namespace {

class MnnBackend : public Backend {
public:
    explicit MnnBackend(const Config& cfg) : cfg_(cfg) {
        net_.reset(MNN::Interpreter::createFromFile(cfg_.model_path.c_str()));
        if (!net_) throw std::runtime_error("mnn: load model failed: " + cfg_.model_path);

        MNN::ScheduleConfig sc;
        sc.type = MNN_FORWARD_CPU;
        sc.numThread = cfg_.num_threads > 0 ? cfg_.num_threads : 4;
        session_ = net_->createSession(sc);
        if (!session_) throw std::runtime_error("mnn: createSession failed");

        const int T = cfg_.input_size;
        MNN::Tensor* input = net_->getSessionInput(session_, nullptr);
        if (!input) throw std::runtime_error("mnn: session has no input tensor");
        net_->resizeTensor(input, {1, 3, T, T});
        net_->resizeSession(session_);

        input = net_->getSessionInput(session_, nullptr);
        if (!input) throw std::runtime_error("mnn: session input lost after resize");
        input_host_.reset(new MNN::Tensor(input, MNN::Tensor::CAFFE));
        if (!input_host_->host<float>())
            throw std::runtime_error("mnn: allocate input host tensor failed");
    }

    ~MnnBackend() override {
        input_host_.reset();
        if (net_ && session_) net_->releaseSession(session_);
    }

    void infer(const float* in_chw, RawOutput& out) override {
        const int T = cfg_.input_size;
        const size_t bytes = (size_t)3 * T * T * sizeof(float);

        // 每轮重新喂输入（CAFFE/NCHW -> 设备张量）
        memcpy(input_host_->host<float>(), in_chw, bytes);
        MNN::Tensor* input = net_->getSessionInput(session_, nullptr);
        if (!input) throw std::runtime_error("mnn: input tensor missing");
        input->copyFromHostTensor(input_host_.get());

        auto t0 = std::chrono::steady_clock::now();
        const int run_ret = net_->runSession(session_);
        auto t1 = std::chrono::steady_clock::now();
        if (run_ret != 0) throw std::runtime_error("mnn: runSession failed");
        out.infer_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        MNN::Tensor* output = net_->getSessionOutput(session_, nullptr);
        if (!output) throw std::runtime_error("mnn: session has no output tensor");
        // 输出按 CAFFE(NCHW) 拷回 host，统一成通道主序
        MNN::Tensor out_host(output, MNN::Tensor::CAFFE);
        output->copyToHostTensor(&out_host);

        const int channels = out_host.channel();
        if (channels <= 0) throw std::runtime_error("mnn: bad output channels");
        const int anchors = (int)(out_host.elementSize() / (size_t)channels);
        if (anchors <= 0) throw std::runtime_error("mnn: bad output anchors");
        out.channels = channels;
        out.anchors  = anchors;
        out.data.resize((size_t)channels * anchors);
        memcpy(out.data.data(), out_host.host<float>(),
               (size_t)channels * anchors * sizeof(float));
    }

private:
    Config cfg_;
    std::shared_ptr<MNN::Interpreter> net_;
    MNN::Session* session_ = nullptr;
    std::unique_ptr<MNN::Tensor> input_host_;
};

}  // namespace

std::unique_ptr<Backend> create_mnn(const Config& cfg) {
    return std::unique_ptr<Backend>(new MnnBackend(cfg));
}

}  // namespace detail
}  // namespace yolo

#endif  // YOLO_ENABLE_MNN
