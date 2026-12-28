#pragma once

// OpenCV 画面叠加：原始检测框、OC-SORT 轨迹、锁定目标与状态面板。

#include <opencv2/core.hpp>

#include "ocsort_pc/tracking_session.h"

namespace ocsort_pc {

struct OverlayConfig {
    double det_thresh = 0.45;
    double low_det_thresh = 0.10;
    bool draw_raw_detections = true;
    bool show_unlocked_tracks = true;
};

/// 在画面副本上绘制全部调试信息并返回。frame_index 为 0 起始的显示帧号。
cv::Mat DrawOverlay(const cv::Mat& frame, const FrameResult& result,
                    int frame_index, const OverlayConfig& config);

/// 暂停提示横幅只用于预览，不写入输出视频。
cv::Mat DrawPauseBanner(const cv::Mat& frame);

}  // namespace ocsort_pc
