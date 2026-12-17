// yolo_draw.cpp - OpenCV 绘制检测框 + 标签 + 标题栏

#include <yolo/yolo.hpp>

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace yolo {

namespace {

cv::Scalar class_color(int id) {
    static const cv::Scalar kPalette[] = {
        cv::Scalar(0, 200, 0),     cv::Scalar(255, 120, 0),  cv::Scalar(0, 120, 255),
        cv::Scalar(200, 0, 200),   cv::Scalar(0, 200, 200),  cv::Scalar(200, 200, 0),
        cv::Scalar(80, 80, 255),   cv::Scalar(255, 80, 80),  cv::Scalar(80, 255, 80),
        cv::Scalar(180, 105, 255),
    };
    const int n = (int)(sizeof(kPalette) / sizeof(kPalette[0]));
    if (id < 0) id = 0;
    return kPalette[id % n];
}

}  // namespace

cv::Mat annotate(const cv::Mat& image, const Result& result, const std::string& banner) {
    if (image.empty()) return cv::Mat();
    cv::Mat vis = image.clone();
    if (vis.channels() == 1) cv::cvtColor(vis, vis, cv::COLOR_GRAY2BGR);
    else if (vis.channels() == 4) cv::cvtColor(vis, vis, cv::COLOR_BGRA2BGR);

    const int w = vis.cols, h = vis.rows;
    const int thick = std::max(1, (int)std::lround(std::min(w, h) / 320.0));
    const double font_scale = std::max(0.4, std::min(w, h) / 1200.0);
    const int font_face = cv::FONT_HERSHEY_SIMPLEX;

    for (const auto& d : result.detections) {
        const cv::Scalar color = class_color(d.class_id);
        cv::Point p1((int)std::lround(d.box.x1), (int)std::lround(d.box.y1));
        cv::Point p2((int)std::lround(d.box.x2), (int)std::lround(d.box.y2));
        cv::rectangle(vis, p1, p2, color, thick, cv::LINE_AA);

        char text[160];
        const char* name = d.name.empty() ? "obj" : d.name.c_str();
        snprintf(text, sizeof(text), "%s %.2f", name, d.confidence);

        int baseline = 0;
        cv::Size ts = cv::getTextSize(text, font_face, font_scale, 1, &baseline);
        int ty = p1.y - 4;
        if (ty - ts.height - baseline < 0) ty = p2.y + ts.height + 4;
        ty = std::min(ty, h - 2);
        cv::Point org(p1.x, ty);
        if (org.x + ts.width > w) org.x = std::max(0, w - ts.width - 2);

        cv::rectangle(vis,
                      cv::Point(org.x, ty - ts.height - 2),
                      cv::Point(org.x + ts.width + 4, ty + baseline),
                      color, cv::FILLED);
        cv::putText(vis, text, cv::Point(org.x + 2, ty - 1), font_face, font_scale,
                    cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    }

    if (!banner.empty()) {
        const double bs = std::max(0.5, std::min(w, h) / 900.0);
        int baseline = 0;
        cv::Size ts = cv::getTextSize(banner, font_face, bs, 2, &baseline);
        cv::rectangle(vis, cv::Point(0, 0), cv::Point(ts.width + 16, ts.height + baseline + 12),
                      cv::Scalar(0, 0, 0), cv::FILLED);
        cv::putText(vis, banner, cv::Point(8, ts.height + 6), font_face, bs,
                    cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }
    return vis;
}

}  // namespace yolo
