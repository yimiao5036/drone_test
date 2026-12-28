#include "ocsort_pc/visualizer.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace ocsort_pc {
namespace {

// 与 Python 参考脚本一致的 BGR 颜色。
const cv::Scalar kColorHighDet(150, 150, 150);
const cv::Scalar kColorLowDet(0, 255, 255);
const cv::Scalar kColorLocked(0, 255, 0);
const cv::Scalar kColorOtherTrack(255, 0, 0);
const cv::Scalar kColorWhite(255, 255, 255);
const cv::Scalar kColorMuted(200, 200, 200);
const cv::Scalar kColorPause(0, 255, 255);
const cv::Scalar kColorBlack(0, 0, 0);

std::optional<cv::Rect> ClipBox(const Box& box, int width, int height) {
    if (width <= 0 || height <= 0) {
        return std::nullopt;
    }
    int x1 = static_cast<int>(std::lround(box.x1));
    int y1 = static_cast<int>(std::lround(box.y1));
    int x2 = static_cast<int>(std::lround(box.x2));
    int y2 = static_cast<int>(std::lround(box.y2));
    x1 = std::clamp(x1, 0, width - 1);
    y1 = std::clamp(y1, 0, height - 1);
    x2 = std::clamp(x2, 0, width - 1);
    y2 = std::clamp(y2, 0, height - 1);
    if (x2 <= x1 || y2 <= y1) {
        return std::nullopt;
    }
    return cv::Rect(cv::Point(x1, y1), cv::Point(x2, y2));
}

void PutLabel(cv::Mat& frame, const std::string& text, int x, int y,
              const cv::Scalar& color, double scale, int thickness) {
    const int height = frame.rows;
    const int width = frame.cols;
    int baseline = 0;
    const cv::Size text_size =
        cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness,
                        &baseline);
    x = std::clamp(x, 0, std::max(0, width - text_size.width - 2));
    y = std::max(text_size.height + 2, std::min(y, height - 2));
    const cv::Point origin(x, y);
    cv::putText(frame, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale,
                kColorBlack, thickness + 2, cv::LINE_AA);
    cv::putText(frame, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale, color,
                thickness, cv::LINE_AA);
}

void DrawDashedLine(cv::Mat& frame, const cv::Point& first,
                    const cv::Point& second, const cv::Scalar& color,
                    int thickness) {
    const double dx = static_cast<double>(second.x - first.x);
    const double dy = static_cast<double>(second.y - first.y);
    const double length = std::hypot(dx, dy);
    if (length <= 1e-6) {
        return;
    }
    constexpr double kDash = 9.0;
    constexpr double kGap = 6.0;
    const double step = kDash + kGap;
    const int count = static_cast<int>(length / step) + 1;
    for (int i = 0; i < count; ++i) {
        const double start_t = (static_cast<double>(i) * step) / length;
        const double end_t =
            std::min((static_cast<double>(i) * step + kDash) / length, 1.0);
        if (end_t <= start_t) {
            continue;
        }
        const cv::Point a(
            static_cast<int>(std::lround(first.x + dx * start_t)),
            static_cast<int>(std::lround(first.y + dy * start_t)));
        const cv::Point b(
            static_cast<int>(std::lround(first.x + dx * end_t)),
            static_cast<int>(std::lround(first.y + dy * end_t)));
        cv::line(frame, a, b, color, thickness, cv::LINE_AA);
    }
}

void DrawDashedRectangle(cv::Mat& frame, const cv::Rect& box,
                         const cv::Scalar& color, int thickness) {
    DrawDashedLine(frame, box.tl(), cv::Point(box.br().x, box.tl().y), color,
                   thickness);
    DrawDashedLine(frame, cv::Point(box.br().x, box.tl().y), box.br(), color,
                   thickness);
    DrawDashedLine(frame, box.br(), cv::Point(box.tl().x, box.br().y), color,
                   thickness);
    DrawDashedLine(frame, cv::Point(box.tl().x, box.br().y), box.tl(), color,
                   thickness);
}

cv::Scalar StateColor(LockState state) {
    switch (state) {
        case LockState::kLocked:
            return kColorLocked;
        case LockState::kCoasting:
            return kColorLowDet;
        case LockState::kSearching:
            return kColorWhite;
    }
    return kColorWhite;
}

void DrawTrail(cv::Mat& frame,
               const std::vector<std::pair<double, double>>& trail) {
    if (trail.size() < 2) {
        return;
    }
    const int width = frame.cols;
    const int height = frame.rows;
    std::vector<cv::Point> points;
    points.reserve(trail.size());
    for (const auto& point : trail) {
        const int x = std::clamp(
            static_cast<int>(std::lround(point.first)), 0, width - 1);
        const int y = std::clamp(
            static_cast<int>(std::lround(point.second)), 0, height - 1);
        points.emplace_back(x, y);
    }
    const std::vector<std::vector<cv::Point>> polylines{points};
    cv::polylines(frame, polylines, false, kColorLocked, 2, cv::LINE_AA);
}

void DrawStatusPanel(cv::Mat& frame, int frame_index, LockState state,
                     int locked_id, int lost_frames,
                     const std::optional<double>& yolo_ms, double oc_sort_ms,
                     int num_detections, int num_tracks) {
    const int width = frame.cols;
    const int height = frame.rows;
    if (width <= 0 || height <= 0) {
        return;
    }

    std::ostringstream yolo_text;
    if (yolo_ms.has_value()) {
        yolo_text << std::fixed << std::setprecision(2) << *yolo_ms;
    } else {
        yolo_text << "--";
    }
    std::ostringstream oc_text;
    oc_text << std::fixed << std::setprecision(3) << oc_sort_ms;

    const std::string locked_text =
        locked_id >= 0 ? std::to_string(locked_id) : "-";
    std::vector<std::pair<std::string, cv::Scalar>> lines;
    lines.emplace_back(
        "Frame: " + std::to_string(frame_index) +
            "   Dets: " + std::to_string(num_detections) +
            "   Tracks: " + std::to_string(num_tracks),
        kColorWhite);
    lines.emplace_back(
        std::string("State: ") + LockStateToString(state) +
            "   locked_id: " + locked_text +
            "   lost: " + std::to_string(lost_frames),
        StateColor(state));
    lines.emplace_back("YOLO: " + yolo_text.str() +
                           " ms   OC-SORT: " + oc_text.str() + " ms",
                       kColorWhite);
    lines.emplace_back("Space: pause/step   P: play   Q: quit", kColorMuted);

    double scale = 0.55;
    const int thickness = 1;
    const int available_width = std::max(80, width - 30);
    int widest = 0;
    while (scale > 0.30) {
        widest = 0;
        for (const auto& line : lines) {
            int baseline = 0;
            widest = std::max(
                widest,
                cv::getTextSize(line.first, cv::FONT_HERSHEY_SIMPLEX, scale,
                                thickness, &baseline)
                    .width);
        }
        if (widest + 20 <= available_width) {
            break;
        }
        scale -= 0.05;
    }
    int text_height = 0;
    for (const auto& line : lines) {
        int baseline = 0;
        text_height = std::max(
            text_height,
            cv::getTextSize(line.first, cv::FONT_HERSHEY_SIMPLEX, scale,
                            thickness, &baseline)
                .height);
    }
    const int line_height = text_height + 9;
    const int panel_width =
        std::min(width - 20, std::max(widest + 20, 120));
    const int panel_height =
        12 + static_cast<int>(lines.size()) * line_height;
    const int x0 = 10;
    const int y0 = 10;
    const int clipped_width = std::min(panel_width, width - x0 - 1);
    const int clipped_height = std::min(panel_height, height - y0 - 1);
    if (clipped_width <= 0 || clipped_height <= 0) {
        return;
    }

    const cv::Rect panel(x0, y0, clipped_width, clipped_height);
    cv::Mat roi = frame(panel);
    cv::Mat overlay = roi.clone();
    cv::rectangle(overlay, cv::Point(0, 0),
                  cv::Point(clipped_width - 1, clipped_height - 1),
                  kColorBlack, cv::FILLED);
    cv::addWeighted(overlay, 0.55, roi, 0.45, 0.0, roi);

    for (size_t i = 0; i < lines.size(); ++i) {
        const int y = y0 + 12 + text_height +
                      static_cast<int>(i) * line_height;
        if (y > height - 4) {
            break;
        }
        const cv::Point origin(x0 + 10, y);
        cv::putText(frame, lines[i].first, origin, cv::FONT_HERSHEY_SIMPLEX,
                    scale, kColorBlack, thickness + 2, cv::LINE_AA);
        cv::putText(frame, lines[i].first, origin, cv::FONT_HERSHEY_SIMPLEX,
                    scale, lines[i].second, thickness, cv::LINE_AA);
    }
}

}  // namespace

cv::Mat DrawOverlay(const cv::Mat& frame, const FrameResult& result,
                    int frame_index, const OverlayConfig& config) {
    cv::Mat annotated = frame.clone();
    const int width = annotated.cols;
    const int height = annotated.rows;

    // 1) 高分 YOLO 检测框：灰色细框先画在底层。
    if (config.draw_raw_detections) {
        for (const Detection& detection : result.detections) {
            if (detection.conf < config.det_thresh) {
                continue;
            }
            const auto box =
                ClipBox(detection.box(), width, height);
            if (!box.has_value()) {
                continue;
            }
            cv::rectangle(annotated, *box, kColorHighDet, 1, cv::LINE_AA);
        }
    }

    // 2) 未锁定的 OC-SORT 输出轨迹：蓝色细框 + ID。
    const int locked_id = result.locked_id.value_or(-1);
    const TrackOutput* locked_track = nullptr;
    if (config.show_unlocked_tracks) {
        for (const TrackOutput& track : result.tracks) {
            if (track.id == locked_id) {
                continue;
            }
            const auto box = ClipBox(track.box, width, height);
            if (!box.has_value()) {
                continue;
            }
            cv::rectangle(annotated, *box, kColorOtherTrack, 1, cv::LINE_AA);
            PutLabel(annotated, "id=" + std::to_string(track.id),
                     box->x + 1, box->y - 3, kColorOtherTrack, 0.48, 1);
        }
    }
    if (locked_id >= 0) {
        for (const TrackOutput& track : result.tracks) {
            if (track.id == locked_id) {
                locked_track = &track;
                break;
            }
        }
    }

    // 3) 最近 trail_length 帧尾迹。
    DrawTrail(annotated, result.trail);

    // 4) 锁定目标（绿色粗框）或 COASTING 预测框（绿色虚线）。
    if (result.state == LockState::kLocked && locked_track != nullptr) {
        const auto box = ClipBox(locked_track->box, width, height);
        if (box.has_value()) {
            cv::rectangle(annotated, *box, kColorLocked, 3, cv::LINE_AA);
            const int center_x = std::clamp(
                static_cast<int>(std::lround(locked_track->box.center_x())),
                0, width - 1);
            const int center_y = std::clamp(
                static_cast<int>(std::lround(locked_track->box.center_y())),
                0, height - 1);
            cv::circle(annotated, cv::Point(center_x, center_y), 5,
                       kColorLocked, cv::FILLED, cv::LINE_AA);
            PutLabel(annotated,
                     "LOCK id=" + std::to_string(locked_track->id),
                     box->x + 1, box->y - 5, kColorLocked, 0.55, 2);
        }
    } else if (result.state == LockState::kCoasting &&
               result.coast_box.has_value()) {
        const auto box = ClipBox(*result.coast_box, width, height);
        if (box.has_value()) {
            DrawDashedRectangle(annotated, *box, kColorLocked, 2);
            const int center_x = std::clamp(
                static_cast<int>(
                    std::lround(result.coast_box->center_x())),
                0, width - 1);
            const int center_y = std::clamp(
                static_cast<int>(
                    std::lround(result.coast_box->center_y())),
                0, height - 1);
            cv::circle(annotated, cv::Point(center_x, center_y), 4,
                       kColorLocked, 1, cv::LINE_AA);
            PutLabel(annotated,
                     "COAST id=" + std::to_string(locked_id) +
                         " lost=" + std::to_string(result.lost_frames),
                     box->x + 1, box->y - 5, kColorLocked, 0.52, 1);
        }
    }

    // 5) BYTE 低分检测框最后叠加，避免被粗轨迹框完全盖住。
    if (config.draw_raw_detections) {
        for (const Detection& detection : result.detections) {
            if (detection.conf < config.low_det_thresh ||
                detection.conf >= config.det_thresh) {
                continue;
            }
            const auto box =
                ClipBox(detection.box(), width, height);
            if (!box.has_value()) {
                continue;
            }
            cv::rectangle(annotated, *box, kColorLowDet, 1, cv::LINE_AA);
            int label_y = box->y + box->height + 12;
            if (label_y > height - 4) {
                label_y = box->y - 3;
            }
            char score_text[16];
            std::snprintf(score_text, sizeof(score_text), "%.2f",
                          detection.conf);
            PutLabel(annotated, score_text, box->x + 1, label_y, kColorLowDet,
                     0.45, 1);
        }
    }

    // 6) 左上角半透明状态面板。
    DrawStatusPanel(annotated, frame_index, result.state, locked_id,
                    result.lost_frames, result.yolo_ms, result.oc_sort_ms,
                    static_cast<int>(result.detections.size()),
                    static_cast<int>(result.tracks.size()));
    return annotated;
}

cv::Mat DrawPauseBanner(const cv::Mat& frame) {
    cv::Mat output = frame.clone();
    const int width = output.cols;
    const int height = output.rows;
    if (width <= 0 || height <= 0) {
        return output;
    }
    const std::string text =
        "PAUSED   Space: step 1 frame   P: play   Q: quit";
    double scale = 0.55;
    const int thickness = 1;
    cv::Size text_size;
    int baseline = 0;
    while (scale > 0.32) {
        text_size =
            cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness,
                            &baseline);
        if (text_size.width + 24 <= width - 20) {
            break;
        }
        scale -= 0.05;
    }
    text_size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale,
                                thickness, &baseline);
    const int x0 = 10;
    const int x1 = std::min(width - 1, x0 + text_size.width + 20);
    const int y1 = height - 10;
    const int y0 = std::max(0, y1 - text_size.height - 16);
    if (y1 > y0 && x1 > x0) {
        const cv::Rect banner(x0, y0, x1 - x0, y1 - y0);
        cv::Mat roi = output(banner);
        cv::Mat overlay = roi.clone();
        cv::rectangle(overlay, cv::Point(0, 0),
                      cv::Point(banner.width - 1, banner.height - 1),
                      kColorBlack, cv::FILLED);
        cv::addWeighted(overlay, 0.60, roi, 0.40, 0.0, roi);
        cv::putText(output, text,
                    cv::Point(x0 + 10, y0 + 8 + text_size.height),
                    cv::FONT_HERSHEY_SIMPLEX, scale, kColorPause, thickness,
                    cv::LINE_AA);
    }
    return output;
}

}  // namespace ocsort_pc
