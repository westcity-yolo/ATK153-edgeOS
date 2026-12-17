// yolo_ops.cpp - 全框架统一的图像前处理与检测后处理
//
//   preprocess()  : BGR cv::Mat -> letterbox(114 灰边) -> RGB /255 -> NCHW float
//   postprocess() : 通道主序输出 -> 解码(DFL / 已解码) -> 地图坐标还原 -> 类内 NMS

#include "yolo_internal.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>

namespace yolo {

namespace {

const char* kCocoNames[80] = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator",
    "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush"
};

const std::string& label_of(const Config& cfg, int cls) {
    static const std::string kEmpty;
    if (cls < 0) return kEmpty;
    if (!cfg.labels.empty()) {
        if (cls < (int)cfg.labels.size()) return cfg.labels[cls];
        return kEmpty;
    }
    static const std::vector<std::string> kCoco(kCocoNames, kCocoNames + 80);
    if (cls < 80) return kCoco[cls];
    return kEmpty;
}

// 解析类别数 nc:
//   1) Config::num_classes 显式指定
//   2) 否则取 labels.size()
//   3) 否则按输出通道推断（标准 COCO 80 类优先；DFL 4*16+nc / 已解码 4+nc）
int resolve_num_classes(const Config& cfg, int channels) {
    int nc = 0;
    if (cfg.num_classes > 0) {
        nc = cfg.num_classes;
    } else if (!cfg.labels.empty()) {
        nc = (int)cfg.labels.size();
    } else if (channels == 4 + 80 || channels == 4 * 16 + 80) {
        nc = 80;
    } else if (cfg.model_type == ModelType::YOLO26) {
        nc = channels - 4;
    } else if (channels > 64) {
        nc = channels - 64;   // DFL: 4*16 + nc
    } else {
        nc = channels - 4;    // 已解码: 4 + nc
    }
    return nc < 0 ? 0 : nc;
}

// cxcywh(网络输入坐标) -> xyxy(原图像素坐标，裁剪到图像范围)
Detection map_box(float cx, float cy, float bw, float bh, int cls, float score,
                  const Config& cfg, const detail::LetterboxMeta& meta,
                  int img_w, int img_h) {
    float x0 = (cx - bw * 0.5f - (float)meta.pad_x) / meta.scale;
    float y0 = (cy - bh * 0.5f - (float)meta.pad_y) / meta.scale;
    float x1 = (cx + bw * 0.5f - (float)meta.pad_x) / meta.scale;
    float y1 = (cy + bh * 0.5f - (float)meta.pad_y) / meta.scale;

    const float max_x = (float)std::max(0, img_w - 1);
    const float max_y = (float)std::max(0, img_h - 1);
    x0 = std::max(0.f, std::min(x0, max_x));
    y0 = std::max(0.f, std::min(y0, max_y));
    x1 = std::max(0.f, std::min(x1, max_x));
    y1 = std::max(0.f, std::min(y1, max_y));

    Detection d;
    d.box.x1 = x0;
    d.box.y1 = y0;
    d.box.x2 = x1;
    d.box.y2 = y1;
    d.class_id = cls;
    d.confidence = score;
    d.name = label_of(cfg, cls);
    return d;
}

bool iou_over(const Box& a, const Box& b, float threshold) {
    const float ix0 = std::max(a.x1, b.x1);
    const float iy0 = std::max(a.y1, b.y1);
    const float ix1 = std::min(a.x2, b.x2);
    const float iy1 = std::min(a.y2, b.y2);
    const float inter = std::max(0.f, ix1 - ix0) * std::max(0.f, iy1 - iy0);
    const float uni = a.area() + b.area() - inter;
    return uni > 0.f && inter / uni > threshold;
}

// 类内 NMS（跨类别不抑制）
std::vector<Detection> nms(std::vector<Detection>& proposals, float threshold) {
    std::stable_sort(proposals.begin(), proposals.end(),
                     [](const Detection& a, const Detection& b) {
                         return a.confidence > b.confidence;
                     });
    std::vector<Detection> keep;
    keep.reserve(proposals.size());
    for (const auto& p : proposals) {
        bool suppressed = false;
        for (const auto& k : keep) {
            if (p.class_id != k.class_id) continue;
            if (iou_over(p.box, k.box, threshold)) {
                suppressed = true;
                break;
            }
        }
        if (!suppressed) keep.push_back(p);
    }
    return keep;
}

// 已解码输出: [4+nc, anchors]，bbox=cx,cy,w,h，类别分数已 sigmoid
void decode_plain(const detail::RawOutput& raw, const Config& cfg, int nc,
                  const detail::LetterboxMeta& meta, int img_w, int img_h,
                  std::vector<Detection>& proposals) {
    const float* data = raw.data.data();
    const int anchors = raw.anchors;
    const int num_class = std::min(nc, raw.channels - 4);
    const float* x_row = data;
    const float* y_row = data + (size_t)anchors;
    const float* w_row = data + (size_t)2 * anchors;
    const float* h_row = data + (size_t)3 * anchors;

    for (int a = 0; a < anchors; a++) {
        int label = -1;
        float score = -FLT_MAX;
        for (int c = 0; c < num_class; c++) {
            const float s = data[(size_t)(4 + c) * anchors + a];
            if (s > score) { score = s; label = c; }
        }
        if (score < cfg.conf_threshold) continue;
        proposals.push_back(map_box(x_row[a], y_row[a], w_row[a], h_row[a],
                                    label, score, cfg, meta, img_w, img_h));
    }
}

// DFL 原始输出（如 ncnn 旧导出）: bbox 为 4 个方向 * reg_max 个离散分布
void decode_dfl(const detail::RawOutput& raw, const Config& cfg, int nc,
                const detail::LetterboxMeta& meta, int img_w, int img_h,
                std::vector<Detection>& proposals) {
    const float* data = raw.data.data();
    const int anchors = raw.anchors;
    const int reg_total = raw.channels - nc;
    const int reg_max = reg_total / 4;

    struct Grid { int stride, gx, gy; };
    const Grid grids[3] = {
        {8,  meta.input_w / 8,  meta.input_h / 8},
        {16, meta.input_w / 16, meta.input_h / 16},
        {32, meta.input_w / 32, meta.input_h / 32},
    };

    int offset = 0;
    for (int gi = 0; gi < 3; gi++) {
        const int stride = grids[gi].stride;
        const int gx = grids[gi].gx;
        const int gy = grids[gi].gy;
        for (int y = 0; y < gy; y++) {
            for (int x = 0; x < gx; x++) {
                const int a = offset + y * gx + x;
                if (a >= anchors) break;

                int label = -1;
                float logit = -FLT_MAX;
                for (int c = 0; c < nc; c++) {
                    const float s = data[(size_t)(reg_total + c) * anchors + a];
                    if (s > logit) { logit = s; label = c; }
                }
                const float score = 1.f / (1.f + expf(-logit));
                if (score < cfg.conf_threshold) continue;

                float dist[4];
                for (int k = 0; k < 4; k++) {
                    float mx = -FLT_MAX;
                    for (int l = 0; l < reg_max; l++)
                        mx = std::max(mx, data[(size_t)(k * reg_max + l) * anchors + a]);
                    float sum = 0.f, acc = 0.f;
                    for (int l = 0; l < reg_max; l++) {
                        const float e =
                            expf(data[(size_t)(k * reg_max + l) * anchors + a] - mx);
                        sum += e;
                        acc += l * e;
                    }
                    dist[k] = sum > 0.f ? (acc / sum) * stride : 0.f;
                }
                const float cx = (x + 0.5f) * stride;
                const float cy = (y + 0.5f) * stride;
                proposals.push_back(map_box(cx, cy, dist[0] + dist[2], dist[1] + dist[3],
                                            label, score, cfg, meta, img_w, img_h));
            }
        }
        offset += gx * gy;
    }
}

}  // namespace

const char* coco_name(int class_id) {
    if (class_id < 0 || class_id >= 80) return "";
    return kCocoNames[class_id];
}

namespace detail {

void preprocess(const cv::Mat& image, int input_size, std::vector<float>& out_chw,
                LetterboxMeta& meta) {
    if (image.empty()) throw Error("yolo: empty image");

    cv::Mat bgr;
    if (image.channels() == 1) cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
    else if (image.channels() == 4) cv::cvtColor(image, bgr, cv::COLOR_BGRA2BGR);
    else bgr = image;
    if (bgr.depth() != CV_8U) bgr.convertTo(bgr, CV_8U);

    const int src_w = bgr.cols;
    const int src_h = bgr.rows;
    const float scale = (float)input_size / (float)std::max(src_w, src_h);
    int rw = std::max(1, (int)std::lround(src_w * scale));
    int rh = std::max(1, (int)std::lround(src_h * scale));
    rw = std::min(rw, input_size);
    rh = std::min(rh, input_size);

    meta.input_w = input_size;
    meta.input_h = input_size;
    meta.scale = scale;
    meta.pad_x = (input_size - rw) / 2;
    meta.pad_y = (input_size - rh) / 2;

    // 114 灰底 + 居中贴图（OpenCV letterbox）
    cv::Mat canvas(input_size, input_size, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Mat resized;
    cv::resize(bgr, resized, cv::Size(rw, rh), 0, 0, cv::INTER_LINEAR);
    resized.copyTo(canvas(cv::Rect(meta.pad_x, meta.pad_y, rw, rh)));

    // BGR -> RGB, /255, HWC -> CHW（每通道一个连续平面）
    cv::Mat rgb, rgb_f;
    cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);
    rgb.convertTo(rgb_f, CV_32F, 1.0 / 255.0);
    std::vector<cv::Mat> ch;
    cv::split(rgb_f, ch);
    const size_t plane = (size_t)input_size * input_size;
    out_chw.resize(3 * plane);
    for (int c = 0; c < 3; c++)
        memcpy(out_chw.data() + (size_t)c * plane, ch[c].ptr<float>(), plane * sizeof(float));
}

std::vector<Detection> postprocess(const RawOutput& raw, const Config& cfg,
                                   const LetterboxMeta& meta, int img_w, int img_h) {
    const int channels = raw.channels;
    const int anchors = raw.anchors;
    if (channels <= 0 || anchors <= 0 ||
        raw.data.size() < (size_t)channels * anchors)
        return {};

    const int nc = resolve_num_classes(cfg, channels);
    const int reg_total = channels - nc;

    std::vector<Detection> proposals;
    proposals.reserve(256);

    if (reg_total == 4) {
        decode_plain(raw, cfg, nc, meta, img_w, img_h, proposals);
    } else if (reg_total > 4 && reg_total % 4 == 0) {
        decode_dfl(raw, cfg, nc, meta, img_w, img_h, proposals);
    } else if (channels > 4) {
        // 未知通道组合：按 4+nc 已解码格式容错处理
        decode_plain(raw, cfg, channels - 4, meta, img_w, img_h, proposals);
    }
    return nms(proposals, cfg.nms_threshold);
}

}  // namespace detail
}  // namespace yolo
