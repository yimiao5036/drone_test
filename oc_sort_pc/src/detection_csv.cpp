#include "ocsort_pc/detection_csv.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace ocsort_pc {

DetectionCsvSource::DetectionCsvSource(const std::string& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("无法打开检测 CSV: " + path);
    }

    bool first_content_line = true;
    std::string line;
    int line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty()) {
            continue;
        }
        if (first_content_line) {
            first_content_line = false;
            if (line.rfind("frame", 0) == 0) {
                continue;
            }
        }

        std::stringstream stream(line);
        std::vector<std::string> fields;
        std::string field;
        while (std::getline(stream, field, ',')) {
            fields.push_back(field);
        }
        if (fields.size() < 6) {
            throw std::runtime_error(
                "检测 CSV 字段不足（需 frame,x1,y1,x2,y2,conf,cls_id），行 " +
                std::to_string(line_number));
        }

        try {
            const int frame_index = std::stoi(fields[0]);
            const double x1 = std::stod(fields[1]);
            const double y1 = std::stod(fields[2]);
            const double x2 = std::stod(fields[3]);
            const double y2 = std::stod(fields[4]);
            const double confidence = std::stod(fields[5]);
            const int class_id =
                fields.size() > 6 ? std::stoi(fields[6]) : 0;
            if (frame_index < 0 || class_id < 0) {
                throw std::runtime_error("帧号/类别不能为负");
            }
            if (!std::isfinite(x1) || !std::isfinite(y1) ||
                !std::isfinite(x2) || !std::isfinite(y2) ||
                !std::isfinite(confidence)) {
                throw std::runtime_error("检测包含非有限数值");
            }
            if (!(x2 > x1) || !(y2 > y1)) {
                continue;
            }
            drone::common::VisualDetectionBox box;
            box.class_id = static_cast<uint32_t>(class_id);
            box.confidence = static_cast<float>(confidence);
            box.x1 = static_cast<float>(x1);
            box.y1 = static_cast<float>(y1);
            box.x2 = static_cast<float>(x2);
            box.y2 = static_cast<float>(y2);
            detections_by_frame_[frame_index].push_back(box);
            ++row_count_;
            max_frame_index_ = std::max(max_frame_index_, frame_index);
        } catch (const std::runtime_error&) {
            throw;
        } catch (const std::exception& error) {
            throw std::runtime_error(
                "检测 CSV 解析失败，行 " + std::to_string(line_number) +
                ": " + error.what());
        }
    }
}

bool DetectionCsvSource::HasFrame(int frame_index) const {
    const auto it = detections_by_frame_.find(frame_index);
    return it != detections_by_frame_.end() && !it->second.empty();
}

drone::common::VisualTargetObservation
DetectionCsvSource::ObservationForFrame(int frame_index, int frame_width,
                                        int frame_height) const {
    drone::common::VisualTargetObservation observation;
    observation.frame_sequence = static_cast<uint64_t>(frame_index);
    observation.frame_width =
        static_cast<uint32_t>(std::max(0, frame_width));
    observation.frame_height =
        static_cast<uint32_t>(std::max(0, frame_height));
    // 离线 CSV 没有推理耗时，0 表示“不可用”（session 转为 nullopt）。
    observation.inference_time_ms = 0.0f;

    const auto it = detections_by_frame_.find(frame_index);
    if (it == detections_by_frame_.end() || it->second.empty()) {
        return observation;
    }
    observation.detections = it->second;
    observation.detected = true;
    observation.candidate_count =
        static_cast<uint32_t>(observation.detections.size());

    // 单目标字段保留置信度最高者，与主工程 YOLO 的字段语义一致。
    const drone::common::VisualDetectionBox* primary = nullptr;
    for (const drone::common::VisualDetectionBox& box :
         observation.detections) {
        if (primary == nullptr || box.confidence > primary->confidence) {
            primary = &box;
        }
    }
    if (primary != nullptr) {
        observation.class_id = primary->class_id;
        observation.confidence = primary->confidence;
        observation.bbox_x = primary->x1;
        observation.bbox_y = primary->y1;
        observation.bbox_w = primary->x2 - primary->x1;
        observation.bbox_h = primary->y2 - primary->y1;
        observation.center_pixel_x = 0.5f * (primary->x1 + primary->x2);
        observation.center_pixel_y = 0.5f * (primary->y1 + primary->y2);
    }
    return observation;
}

}  // namespace ocsort_pc
