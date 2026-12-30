// =============================================================================
// ocsort_test.cpp —— 主工程 OC-SORT 核心、锁定状态机、观测适配与会话单测
//
// 覆盖自 oc_sort_pc/tests 移植的全部核心算法回归，以及主工程新增的机载加固项：
//   - OcSort：空帧老化回收、ID 从 1 开始且跨 Reset 单调不复用、BYTE 低分续命但不新建、
//             min_hits 成熟度、ORU 跨缺失保 ID、IoU/GIoU/DIoU/CIoU/ct_dist、
//             kf_velocity 像素速度导出、10000 帧长飞 observations 缓存有界；
//   - KalmanFilter7：ORU 重连时当前实测只应用一次，与参考单次更新轨迹一致；
//   - LockStateMachine：center/area 选目标、锁定防抢占、COASTING 重连、超时跳 ID、尾迹；
//   - YoloObservationAdapter：类别/阈值/clamp/稳定降序、单目标回退；
//   - OcSortSession：VisualTargetObservation → OC-SORT → LockStateMachine 端到端。
// =============================================================================

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "common/types.h"
#include "perception/kalman_filter7.h"
#include "perception/lock_state_machine.h"
#include "perception/ocsort.h"
#include "perception/ocsort_geometry.h"
#include "perception/ocsort_session.h"
#include "perception/yolo_observation_adapter.h"

namespace drone::perception {
namespace {

OcSortBox MakeBox(double x1, double y1, double x2, double y2) {
    return OcSortBox{x1, y1, x2, y2};
}

OcSortDetection MakeDetection(double x1, double y1, double x2, double y2,
                              double confidence = 0.8, int class_id = 0) {
    OcSortDetection detection;
    detection.x1 = x1;
    detection.y1 = y1;
    detection.x2 = x2;
    detection.y2 = y2;
    detection.conf = confidence;
    detection.cls_id = class_id;
    return detection;
}

const TrackSnapshot* FindSnapshotById(const OcSort& tracker, int id) {
    for (const TrackSnapshot& snapshot : tracker.Snapshots()) {
        if (snapshot.id == id) {
            return &snapshot;
        }
    }
    return nullptr;
}

common::VisualDetectionBox MakeVisualDetection(double x1, double y1, double x2,
                                               double y2,
                                               double confidence = 0.8,
                                               int class_id = 0) {
    common::VisualDetectionBox box;
    box.class_id = static_cast<uint32_t>(class_id);
    box.confidence = static_cast<float>(confidence);
    box.x1 = static_cast<float>(x1);
    box.y1 = static_cast<float>(y1);
    box.x2 = static_cast<float>(x2);
    box.y2 = static_cast<float>(y2);
    return box;
}

common::VisualTargetObservation MakeObservation(
    int frame_index, int width, int height,
    std::vector<common::VisualDetectionBox> boxes,
    float inference_time_ms = 0.0f) {
    common::VisualTargetObservation observation;
    observation.frame_sequence = static_cast<uint64_t>(frame_index);
    observation.frame_width = static_cast<uint32_t>(width);
    observation.frame_height = static_cast<uint32_t>(height);
    observation.detected = !boxes.empty();
    observation.candidate_count = static_cast<uint32_t>(boxes.size());
    observation.inference_time_ms = inference_time_ms;
    observation.detections = std::move(boxes);
    const common::VisualDetectionBox* primary = nullptr;
    for (const common::VisualDetectionBox& box : observation.detections) {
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

TrackOutput MakeTrack(int id, const OcSortBox& box) {
    return TrackOutput{id, box};
}

TrackSnapshot MakeSnapshot(int id, const OcSortBox& box,
                           const OcSortBox& state_box, bool mature = true,
                           double score = 0.9) {
    TrackSnapshot snapshot;
    snapshot.id = id;
    snapshot.box = box;
    snapshot.state_box = state_box;
    snapshot.last_box = box;
    snapshot.score = score;
    snapshot.raw_confidence = score >= 0.0 ? score : 0.0;
    snapshot.has_last_observation = true;
    snapshot.mature = mature;
    snapshot.predicted = !mature;
    return snapshot;
}

OcSortConfig BaseOcSortConfig() {
    OcSortConfig config;
    config.det_thresh = 0.45;
    config.max_age = 10;
    config.min_hits = 1;
    config.iou_threshold = 0.20;
    config.delta_t = 3;
    config.inertia = 0.15;
    config.use_byte = true;
    config.low_det_thresh = 0.10;
    config.asso_metric = AssociationMetric::kIou;
    return config;
}

// ---------------------------------------------------------------------------
// OcSort 核心单测
// ---------------------------------------------------------------------------
TEST(OcSortTest, EmptyFramesAdvanceAgingAndRemoveAfterMaxAge) {
    OcSortConfig config = BaseOcSortConfig();
    config.max_age = 2;
    OcSort tracker(config);

    const auto first = tracker.Update({MakeDetection(10, 10, 30, 30, 0.9)});
    ASSERT_EQ(first.size(), 1u);
    EXPECT_EQ(first[0].id, 1);
    EXPECT_EQ(tracker.ActiveCount(), 1);

    for (int missing = 1; missing <= 2; ++missing) {
        tracker.Update({});
        EXPECT_EQ(tracker.ActiveCount(), 1);
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        EXPECT_EQ(tracker.Snapshots()[0].time_since_update, missing);
        EXPECT_TRUE(tracker.Snapshots()[0].predicted);
    }

    tracker.Update({});
    EXPECT_EQ(tracker.ActiveCount(), 0);
    EXPECT_TRUE(tracker.Snapshots().empty());
    EXPECT_EQ(tracker.FrameCount(), 4);
}

TEST(OcSortTest, IdsStartAtOneAndStayMonotonicAcrossReset) {
    OcSort tracker(BaseOcSortConfig());
    auto outputs = tracker.Update({MakeDetection(10, 10, 30, 30, 0.9)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
    EXPECT_EQ(tracker.FrameCount(), 1);

    tracker.Reset();
    EXPECT_EQ(tracker.FrameCount(), 0);
    EXPECT_EQ(tracker.ActiveCount(), 0);
    outputs = tracker.Update({MakeDetection(50, 50, 70, 70, 0.9)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 2)
        << "Reset 后 track_id 必须单调不复用，避免协调器按数值 ID 漏判换轨（P1-11）";

    // 多目标再 Reset：新 ID 继续递增，且同一帧内两条轨迹 ID 不冲突。
    tracker.Reset();
    outputs = tracker.Update({MakeDetection(50, 50, 70, 70, 0.9),
                              MakeDetection(200, 50, 220, 70, 0.9)});
    ASSERT_EQ(outputs.size(), 2u);
    EXPECT_NE(outputs[0].id, outputs[1].id);
    EXPECT_GE(outputs[0].id, 3);
    EXPECT_GE(outputs[1].id, 3);
}

TEST(OcSortTest, ByteLowScoreCanExtendTrackButCannotCreateOne) {
    OcSortConfig config = BaseOcSortConfig();
    OcSort tracker(config);
    tracker.Update({MakeDetection(10, 10, 30, 30, 0.9)});
    auto outputs = tracker.Update({MakeDetection(10, 10, 30, 30, 0.3)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
    EXPECT_EQ(tracker.ActiveCount(), 1);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_NEAR(tracker.Snapshots()[0].score, 0.3, 1e-12);

    OcSort fresh_tracker(config);
    outputs = fresh_tracker.Update({MakeDetection(10, 10, 30, 30, 0.3)});
    EXPECT_TRUE(outputs.empty());
    EXPECT_EQ(fresh_tracker.ActiveCount(), 0);

    OcSortConfig no_byte_config = config;
    no_byte_config.use_byte = false;
    OcSort no_byte_tracker(no_byte_config);
    outputs = no_byte_tracker.Update({MakeDetection(10, 10, 30, 30, 0.3)});
    EXPECT_TRUE(outputs.empty());
    EXPECT_EQ(no_byte_tracker.ActiveCount(), 0);
}

TEST(OcSortTest, MinHitsControlsMaturityAndOnlyConfirmedTracksOutput) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    OcSort tracker(config);

    // 帧 1~2 未满 min_hits=3：未确认、不对外输出，处于起批态（ACQUIRING）。
    for (int frame = 1; frame <= 2; ++frame) {
        const auto outputs = tracker.Update({MakeDetection(20, 20, 60, 60, 0.8)});
        EXPECT_TRUE(outputs.empty());
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        const TrackSnapshot& snapshot = tracker.Snapshots()[0];
        EXPECT_FALSE(snapshot.confirmed);
        EXPECT_FALSE(snapshot.mature);
        EXPECT_EQ(snapshot.hit_streak, frame);
        EXPECT_EQ(snapshot.hits, frame);
        EXPECT_NEAR(snapshot.score, 0.8, 1e-12);
    }

    // 第 3 帧连续高分命中达到 min_hits=3：确认并成熟，开始对外输出。
    const auto outputs = tracker.Update({MakeDetection(20, 20, 60, 60, 0.8)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    const TrackSnapshot& snapshot = tracker.Snapshots()[0];
    EXPECT_TRUE(snapshot.confirmed);
    EXPECT_TRUE(snapshot.mature);
    EXPECT_EQ(snapshot.hit_streak, 3);
    EXPECT_EQ(snapshot.hits, 3);
}

TEST(OcSortTest, ByteLowScoreCannotMatureUnconfirmedBackgroundGlitch) {
    // 复现 0049 日志背景误锁：静止背景单帧跳到 0.36 >= det_thresh(0.35)，随后连续
    // 多帧低分 0.15~0.28。未确认轨迹禁止被 BYTE 续命，必须永远不能成熟锁定。
    OcSortConfig config = BaseOcSortConfig();
    config.det_thresh = 0.35;
    config.low_det_thresh = 0.10;
    config.min_hits = 3;
    OcSort tracker(config);

    auto out = tracker.Update({MakeDetection(510, 340, 600, 386, 0.36)});
    EXPECT_TRUE(out.empty());
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_FALSE(tracker.Snapshots()[0].confirmed);

    for (int i = 0; i < 10; ++i) {
        out = tracker.Update({MakeDetection(510, 340, 600, 386, 0.22)});
        EXPECT_TRUE(out.empty());
        for (const auto& s : tracker.Snapshots()) {
            EXPECT_FALSE(s.confirmed);
            EXPECT_FALSE(s.mature);
        }
    }
}

TEST(OcSortTest, ConfirmedTrackReconnectsInSingleFrameAfterBriefMiss) {
    // 复现 0049 日志重连卡死：min_hits=3 确认锁定后漏检 2 帧，随后只需 1 帧命中
    // （高分或 BYTE 低分）即刻恢复对外输出，不再强迫重凑 3 帧。
    OcSortConfig config = BaseOcSortConfig();
    config.det_thresh = 0.35;
    config.min_hits = 3;
    OcSort tracker(config);
    LockStateMachine fsm(LockStateMachineConfig{});

    for (int i = 0; i < 3; ++i) {
        const auto out = tracker.Update({MakeDetection(400, 300, 500, 400, 0.7)});
        fsm.Update(out, tracker.Snapshots(), 1280, 720);
    }
    ASSERT_EQ(fsm.State(), LockState::kLocked);
    ASSERT_EQ(fsm.LockedId(), 1);

    // 漏检 2 帧进入 COASTING
    for (int i = 0; i < 2; ++i) {
        const auto out = tracker.Update({});
        EXPECT_EQ(fsm.Update(out, tracker.Snapshots(), 1280, 720),
                  LockState::kCoasting);
    }

    // 第 1 帧 BYTE 低分重现即立刻恢复 LOCKED，无需等满 3 帧
    const auto reacquired =
        tracker.Update({MakeDetection(404, 302, 504, 402, 0.18)});
    ASSERT_EQ(reacquired.size(), 1u);
    EXPECT_EQ(reacquired[0].id, 1);
    EXPECT_EQ(fsm.Update(reacquired, tracker.Snapshots(), 1280, 720),
              LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 1);
    EXPECT_EQ(fsm.LostFrames(), 0);
}

TEST(OcSortTest, CoastingFreezesScaleVelocityAndDampsCenterDrift) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 20;
    OcSort tracker(config);

    // 连续 4 帧快速向右下方移动并迅速放大，建立明显 (vx, vy, vs)
    tracker.Update({MakeDetection(200, 200, 300, 280, 0.8)});
    tracker.Update({MakeDetection(220, 215, 340, 310, 0.8)});
    tracker.Update({MakeDetection(240, 230, 380, 340, 0.8)});
    tracker.Update({MakeDetection(260, 245, 420, 370, 0.8)});
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    const OcSortBox before_coast = tracker.Snapshots()[0].state_box;
    const double area_before = before_coast.width() * before_coast.height();

    // 连续 15 帧 Coasting：第 1 帧之后面积速度冻结，框面积不持续暴涨；中心速度在
    // 前 4 次预测保持完整速度，第 5 次起清零冻结，总位移上界 = 4×速度（与旧几何
    // 衰减的 4×速度上界一致），不会无界漂出画面。
    const double vx_before_coast = tracker.Snapshots()[0].kf_velocity[0];
    ASSERT_GT(std::fabs(vx_before_coast), 10.0);
    double area_after_first = 0.0;
    double center_x_after_fourth = 0.0;
    for (int miss = 1; miss <= 15; ++miss) {
        tracker.Update({});
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        const OcSortBox& sb = tracker.Snapshots()[0].state_box;
        if (miss == 1) {
            area_after_first = sb.width() * sb.height();
        } else if (miss == 4) {
            center_x_after_fourth = sb.center_x();
            // 前 4 次预测保持完整速度：相对首帧预测框继续匀速外推。
            EXPECT_NEAR(sb.center_x() - before_coast.center_x(),
                        4.0 * vx_before_coast, 1e-6);
        } else {
            EXPECT_NEAR(sb.width() * sb.height(), area_after_first, 1.0)
                << "Coasting 期间面积应冻结不再膨胀 (miss=" << miss << ")";
            if (miss > 4) {
                EXPECT_NEAR(sb.center_x(), center_x_after_fourth, 1e-9)
                    << "第 5 次预测起中心速度清零，预测框位置冻结 (miss="
                    << miss << ")";
            }
        }
    }
    const TrackSnapshot& last = tracker.Snapshots()[0];
    EXPECT_LT(std::fabs(last.kf_velocity[0]), 1.0)
        << "长 Coasting 后水平像素速度应衰减收敛，不得无阻尼飞出画面";
    EXPECT_LT(std::fabs(last.kf_velocity[1]), 1.0);
    EXPECT_LT(last.state_box.center_x() - before_coast.center_x(), 120.0);
    EXPECT_LE(last.state_box.center_x() - before_coast.center_x(),
              4.0 * vx_before_coast + 1e-6)
        << "长 Coast 总漂移不得超过 4×速度上界";
    EXPECT_GT(area_after_first, area_before);
}

// 回归（2026-12-30 P1-9 审计复核）：旧实现每帧 ×0.75 衰减中心速度，100px/帧目标
// 漏检 3 帧后预测速度仅剩约 0.42×，预测框落后真实位置导致门控/IoU 拒配并换 ID。
// 新策略漏检后前 4 次预测保持完整中心速度（覆盖漏检 3 帧后的重连帧），长 Coast
// 从第 5 次预测起冻结中心速度，总漂移上界仍为 4×速度，不牺牲长时稳定性。
TEST(OcSortTest, CoastingPreservesFastTargetIdAcrossThreeMissedFrames) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 45;
    OcSort tracker(config);

    constexpr double kBoxSize = 120.0;
    constexpr double kSpeedPxPerFrame = 25.0;
    double center_x = 300.0;
    for (int frame = 1; frame <= 30; ++frame) {
        const auto outputs = tracker.Update({MakeDetection(
            center_x - kBoxSize * 0.5, 240.0, center_x + kBoxSize * 0.5,
            360.0, 0.9)});
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        EXPECT_EQ(tracker.Snapshots()[0].id, 1);
        if (frame >= 3) {
            ASSERT_EQ(outputs.size(), 1u);
            EXPECT_EQ(outputs[0].id, 1);
        }
        center_x += kSpeedPxPerFrame;
    }
    ASSERT_GT(tracker.Snapshots()[0].kf_velocity[0], 20.0);
    const double last_observed_x = tracker.Snapshots()[0].last_box.center_x();
    const double state_x_before_coast =
        tracker.Snapshots()[0].state_box.center_x();
    const double vx_before_coast = tracker.Snapshots()[0].kf_velocity[0];

    // 连续漏检 3 帧：预测框应按恒速度外推到真实位置（而不是衰减到 0.42×速度）。
    for (int missed = 1; missed <= 3; ++missed) {
        EXPECT_TRUE(tracker.Update({}).empty());
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        EXPECT_EQ(tracker.Snapshots()[0].id, 1);
        EXPECT_EQ(tracker.Snapshots()[0].time_since_update, missed);
        EXPECT_NEAR(tracker.Snapshots()[0].state_box.center_x(),
                    state_x_before_coast +
                        static_cast<double>(missed) * vx_before_coast,
                    1e-6)
            << "漏检 " << missed << " 帧后应保持匀速外推 (missed=" << missed
            << ")";
    }

    // 第 4 帧重连：真实位置 = 最后观测 + 4×速度，应与原轨迹 1 关联而非新建轨迹。
    center_x += 3.0 * kSpeedPxPerFrame;
    EXPECT_NEAR(center_x - last_observed_x, 4.0 * kSpeedPxPerFrame, 1e-9);
    const auto reacquired = tracker.Update({MakeDetection(
        center_x - kBoxSize * 0.5, 240.0, center_x + kBoxSize * 0.5, 360.0,
        0.9)});
    ASSERT_EQ(reacquired.size(), 1u);
    EXPECT_EQ(reacquired[0].id, 1)
        << "高速目标漏检 3 帧后重连必须保持原 ID（新策略不应衰减预测速度）";
    EXPECT_EQ(tracker.ActiveCount(), 1);
    const TrackSnapshot& snapshot = tracker.Snapshots()[0];
    EXPECT_EQ(snapshot.id, 1);
    EXPECT_EQ(snapshot.time_since_update, 0);
    EXPECT_TRUE(snapshot.confirmed);
    EXPECT_NEAR(snapshot.last_box.center_x(), center_x, 1e-9);
    EXPECT_NEAR(snapshot.state_box.center_x(), center_x, 2.0);
    EXPECT_GT(snapshot.kf_velocity[0], 20.0)
        << "ORU 重连后应恢复真实正向速度";
}

TEST(OcSortTest, OruKeepsIdAcrossMissingFramesAndRecoversVelocity) {
    OcSortConfig config = BaseOcSortConfig();
    config.max_age = 10;
    OcSort tracker(config);
    // 匀速向右 10 px/帧，中间缺失 3 帧后重连，ORU 回放恢复正确位置与正向速度。
    tracker.Update({MakeDetection(100, 100, 140, 140, 0.9)});
    tracker.Update({MakeDetection(110, 100, 150, 140, 0.9)});
    tracker.Update({MakeDetection(120, 100, 160, 140, 0.9)});
    for (int missing = 0; missing < 3; ++missing) {
        tracker.Update({});
    }
    EXPECT_EQ(tracker.ActiveCount(), 1);
    const auto outputs =
        tracker.Update({MakeDetection(160, 100, 200, 140, 0.9)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_EQ(tracker.Snapshots()[0].hit_streak, 1);
    EXPECT_GT(tracker.Snapshots()[0].kf_velocity[0], 5.0);
    EXPECT_NEAR(tracker.Snapshots()[0].kf_velocity[1], 0.0, 2.0);
}

TEST(OcSortTest, LongRunMemoryStaysBoundedAcrossTenThousandFrames) {
    OcSortConfig config = BaseOcSortConfig();
    config.delta_t = 3;
    config.max_age = 20;
    OcSort tracker(config);

    // 连续运行 10000 帧（含周期性短缺失与 ORU 重连），验证 observations 缓存有界且状态有限。
    double x = 100.0;
    for (int frame = 0; frame < 10000; ++frame) {
        if (frame % 50 >= 47) {
            tracker.Update({});
        } else {
            x = 100.0 + 40.0 * std::sin(static_cast<double>(frame) * 0.02);
            tracker.Update({MakeDetection(x, 100.0, x + 60.0, 160.0, 0.85)});
        }
        EXPECT_LE(tracker.MaxObservationCacheSize(),
                  static_cast<std::size_t>(config.delta_t + 1));
    }
    ASSERT_EQ(tracker.ActiveCount(), 1);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_EQ(tracker.Snapshots()[0].id, 1);
    EXPECT_TRUE(IsFinite(tracker.Snapshots()[0].state_box));
    EXPECT_TRUE(std::isfinite(tracker.Snapshots()[0].kf_velocity[0]));
    EXPECT_TRUE(std::isfinite(tracker.Snapshots()[0].kf_velocity[1]));
}

// ---------------------------------------------------------------------------
// OcSort 更新前野值/误关联门控回归
// ---------------------------------------------------------------------------
TEST(OcSortTest, GateRejectsSingleFrameLargeMisassociationBeforeKalmanUpdate) {
    // 160x160 框上 55px/-35px 跳变与原预测框 IoU≈0.345 > 0.2：旧逻辑会直接
    // TrackUpdate→kf.Update，使 state_box 瞬跳约 40px、速度飙升到约 (11,-7)px/帧。
    // 新门控必须把它等价为“本帧漏检”→ 原轨迹 Coast、状态与参考漏检轨迹逐项一致。
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 10;
    OcSort tracker(config);
    OcSort reference(config);

    const OcSortBox target_box = MakeBox(560, 280, 720, 440);  // 中心 (640,360)
    const OcSortBox jump_box = MakeBox(615, 245, 775, 405);    // +55,-35
    ASSERT_GT(ComputeOcSortIou(target_box, jump_box), config.iou_threshold);

    for (int frame = 1; frame <= 5; ++frame) {
        tracker.Update({MakeDetection(560, 280, 720, 440, 0.9)});
        reference.Update({MakeDetection(560, 280, 720, 440, 0.9)});
    }
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    ASSERT_EQ(reference.Snapshots().size(), 1u);
    const TrackSnapshot* before = FindSnapshotById(tracker, 1);
    ASSERT_NE(before, nullptr);
    EXPECT_NEAR(before->state_box.center_x(), 640.0, 1e-9);
    EXPECT_NEAR(before->state_box.center_y(), 360.0, 1e-9);
    EXPECT_NEAR(before->kf_velocity[0], 0.0, 1e-12);
    EXPECT_NEAR(before->kf_velocity[1], 0.0, 1e-12);

    // 第 6 帧单帧大误关联：参考轨迹喂空帧模拟漏检。
    const auto outlier_output =
        tracker.Update({MakeDetection(615, 245, 775, 405, 0.9)});
    reference.Update({});
    EXPECT_TRUE(outlier_output.empty());
    ASSERT_EQ(tracker.Snapshots().size(), 2u);
    ASSERT_EQ(reference.Snapshots().size(), 1u);
    const TrackSnapshot* gated = FindSnapshotById(tracker, 1);
    const TrackSnapshot* coasted = FindSnapshotById(reference, 1);
    ASSERT_NE(gated, nullptr);
    ASSERT_NE(coasted, nullptr);
    EXPECT_EQ(gated->time_since_update, 1);
    EXPECT_TRUE(gated->predicted);
    EXPECT_FALSE(gated->mature);
    EXPECT_EQ(gated->hits, 5);
    EXPECT_TRUE(gated->has_last_observation);
    EXPECT_NEAR(gated->last_box.x1, 560.0, 1e-9);
    EXPECT_NEAR(gated->last_box.y1, 280.0, 1e-9);
    EXPECT_NEAR(gated->last_box.x2, 720.0, 1e-9);
    EXPECT_NEAR(gated->last_box.y2, 440.0, 1e-9);
    // 原轨迹状态必须与“漏检一帧”完全一致，而非被 55/-35 观测拉动。
    EXPECT_NEAR(gated->state_box.x1, coasted->state_box.x1, 1e-9);
    EXPECT_NEAR(gated->state_box.y1, coasted->state_box.y1, 1e-9);
    EXPECT_NEAR(gated->state_box.x2, coasted->state_box.x2, 1e-9);
    EXPECT_NEAR(gated->state_box.y2, coasted->state_box.y2, 1e-9);
    EXPECT_NEAR(gated->kf_velocity[0], coasted->kf_velocity[0], 1e-9);
    EXPECT_NEAR(gated->kf_velocity[1], coasted->kf_velocity[1], 1e-9);
    EXPECT_NEAR(gated->state_box.center_x(), 640.0, 1e-6);
    EXPECT_NEAR(gated->state_box.center_y(), 360.0, 1e-6);
    EXPECT_NEAR(gated->kf_velocity[0], 0.0, 1e-9);
    EXPECT_NEAR(gated->kf_velocity[1], 0.0, 1e-9);

    // 高分未匹配检测可生成未确认新轨，但不得对外输出，也不能确认为误目标。
    const TrackSnapshot* ghost = FindSnapshotById(tracker, 2);
    ASSERT_NE(ghost, nullptr);
    EXPECT_EQ(ghost->hits, 1);
    EXPECT_FALSE(ghost->confirmed);
    EXPECT_FALSE(ghost->mature);
    EXPECT_NEAR(ghost->state_box.center_x(), 695.0, 1e-9);
    EXPECT_NEAR(ghost->state_box.center_y(), 325.0, 1e-9);

    // 第 7 帧真观测回到原位：同 ID 重连，状态仍与参考（漏检一帧后重连）一致。
    const auto reacquired =
        tracker.Update({MakeDetection(560, 280, 720, 440, 0.9)});
    reference.Update({MakeDetection(560, 280, 720, 440, 0.9)});
    ASSERT_EQ(reacquired.size(), 1u);
    EXPECT_EQ(reacquired[0].id, 1);
    EXPECT_NEAR(reacquired[0].box.center_x(), 640.0, 1e-9);
    EXPECT_NEAR(reacquired[0].box.center_y(), 360.0, 1e-9);
    const TrackSnapshot* recovered = FindSnapshotById(tracker, 1);
    const TrackSnapshot* reference_recovered =
        FindSnapshotById(reference, 1);
    ASSERT_NE(recovered, nullptr);
    ASSERT_NE(reference_recovered, nullptr);
    EXPECT_EQ(recovered->time_since_update, 0);
    EXPECT_EQ(recovered->hit_streak, 1);
    EXPECT_TRUE(recovered->confirmed);
    EXPECT_NEAR(recovered->state_box.center_x(), 640.0, 1e-6);
    EXPECT_NEAR(recovered->state_box.center_y(), 360.0, 1e-6);
    EXPECT_NEAR(recovered->state_box.x1, reference_recovered->state_box.x1,
                1e-9);
    EXPECT_NEAR(recovered->state_box.y1, reference_recovered->state_box.y1,
                1e-9);
    EXPECT_NEAR(recovered->state_box.x2, reference_recovered->state_box.x2,
                1e-9);
    EXPECT_NEAR(recovered->state_box.y2, reference_recovered->state_box.y2,
                1e-9);
    EXPECT_NEAR(recovered->kf_velocity[0],
                reference_recovered->kf_velocity[0], 1e-9);
    EXPECT_NEAR(recovered->kf_velocity[1],
                reference_recovered->kf_velocity[1], 1e-9);
}

TEST(OcSortTest, GateAllowsMildJitterToKeepUpdatingSameTrack) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 10;
    OcSort tracker(config);

    const double jitter_x[] = {0.0,  2.0, -2.0, 1.0,  -1.0, 3.0,
                               -3.0, 1.5, -1.5, 2.0,  -2.0, 0.0};
    const double jitter_y[] = {0.0, -1.0, 2.0, 1.0, -2.0, -2.0,
                               2.0, 1.0,  -1.0, 2.0, 1.0,  -1.0};
    constexpr int kFrames = 12;
    for (int frame = 1; frame <= kFrames; ++frame) {
        const double center_x = 400.0 + jitter_x[frame - 1];
        const double center_y = 300.0 + jitter_y[frame - 1];
        const auto outputs = tracker.Update(
            {MakeDetection(center_x - 50.0, center_y - 40.0,
                           center_x + 50.0, center_y + 40.0, 0.85)});
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        if (frame >= 3) {
            ASSERT_EQ(outputs.size(), 1u) << "frame=" << frame;
            EXPECT_EQ(outputs[0].id, 1);
        } else {
            EXPECT_TRUE(outputs.empty());
        }
        const TrackSnapshot& snapshot = tracker.Snapshots()[0];
        EXPECT_EQ(snapshot.id, 1);
        EXPECT_EQ(snapshot.time_since_update, 0);
        EXPECT_EQ(snapshot.hit_streak, frame);
        EXPECT_NEAR(snapshot.last_box.center_x(), center_x, 1e-9);
        EXPECT_NEAR(snapshot.last_box.center_y(), center_y, 1e-9);
        EXPECT_NEAR(snapshot.state_box.center_x(), center_x, 6.0);
        EXPECT_NEAR(snapshot.state_box.center_y(), center_y, 6.0);
        EXPECT_EQ(snapshot.mature, frame >= 3);
    }
    ASSERT_EQ(tracker.ActiveCount(), 1);
    EXPECT_NEAR(tracker.Snapshots()[0].kf_velocity[0], 0.0, 3.0);
    EXPECT_NEAR(tracker.Snapshots()[0].kf_velocity[1], 0.0, 3.0);
}

TEST(OcSortTest, GateRejectsSingleFrameScaleOutlierOnActiveTrack) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 10;
    OcSort tracker(config);

    const OcSortBox target_box = MakeBox(560, 280, 720, 440);  // 160x160
    const OcSortBox scaled_box = MakeBox(464, 184, 816, 536);  // 352x352
    // 同心大幅放大：IoU≈0.2066 仍高于 iou_threshold，但宽高比 2.2 超出尺度门控。
    ASSERT_GT(ComputeOcSortIou(target_box, scaled_box),
              config.iou_threshold);
    ASSERT_GT(scaled_box.width() / target_box.width(),
              kOcSortGateMaxScaleRatio);
    for (int frame = 1; frame <= 5; ++frame) {
        tracker.Update({MakeDetection(560, 280, 720, 440, 0.9)});
    }
    const auto rejected =
        tracker.Update({MakeDetection(464, 184, 816, 536, 0.9)});
    EXPECT_TRUE(rejected.empty());
    const TrackSnapshot* gated = FindSnapshotById(tracker, 1);
    ASSERT_NE(gated, nullptr);
    EXPECT_EQ(gated->time_since_update, 1);
    EXPECT_TRUE(gated->predicted);
    EXPECT_NEAR(gated->state_box.width(), 160.0, 1e-6);
    EXPECT_NEAR(gated->state_box.height(), 160.0, 1e-6);
    EXPECT_NEAR(gated->last_box.width(), 160.0, 1e-6);
    EXPECT_NEAR(gated->last_box.height(), 160.0, 1e-6);
}

TEST(OcSortTest, GateAcceptsRealFastManeuverOnSameTrack) {
    // 120px 框目标从 10px/帧加速到 25px/帧：单帧最大新息 15px 仍在门控内，
    // 应保持同一轨迹并逐步抬高 KF 速度，而不是误拒成野值或换 ID。
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 10;
    OcSort tracker(config);

    double center_x = 300.0;
    int frame = 0;
    for (int i = 0; i < 8; ++i) {
        ++frame;
        const auto outputs = tracker.Update(
            {MakeDetection(center_x - 60.0, 240.0, center_x + 60.0, 360.0,
                           0.9)});
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        EXPECT_EQ(tracker.Snapshots()[0].id, 1);
        EXPECT_EQ(tracker.Snapshots()[0].time_since_update, 0);
        if (frame >= 3) {
            ASSERT_EQ(outputs.size(), 1u);
            EXPECT_EQ(outputs[0].id, 1);
        }
        center_x += 10.0;
    }
    for (int i = 0; i < 8; ++i) {
        ++frame;
        const auto outputs = tracker.Update(
            {MakeDetection(center_x - 60.0, 240.0, center_x + 60.0, 360.0,
                           0.9)});
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        EXPECT_EQ(tracker.Snapshots()[0].id, 1);
        EXPECT_EQ(tracker.Snapshots()[0].time_since_update, 0);
        EXPECT_EQ(tracker.Snapshots()[0].hit_streak, frame);
        ASSERT_EQ(outputs.size(), 1u);
        EXPECT_EQ(outputs[0].id, 1);
        center_x += 25.0;
    }
    EXPECT_GT(tracker.Snapshots()[0].kf_velocity[0], 15.0);
    EXPECT_TRUE(tracker.Snapshots()[0].mature);
}

TEST(OcSortTest, GateSustainedStepConfirmsNewTrackAndLockRelocks) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 4;
    OcSort tracker(config);
    LockStateMachineConfig lock_config;
    lock_config.max_lost_frames = 2;
    LockStateMachine fsm(lock_config);

    for (int frame = 1; frame <= 3; ++frame) {
        const auto outputs =
            tracker.Update({MakeDetection(560, 280, 720, 440, 0.9)});
        const LockState state =
            fsm.Update(outputs, tracker.Snapshots(), 1280, 720);
        if (frame == 3) {
            ASSERT_EQ(state, LockState::kLocked);
        }
    }
    ASSERT_EQ(fsm.LockedId(), 1);

    // 第 4 帧起目标持续出现在 +55,-35 新位置：旧轨迹保持 Coast 不动，
    // 新位置检测先形成未确认新轨，连续命中 3 帧后确认并接替锁定。
    const auto frame4 =
        tracker.Update({MakeDetection(615, 245, 775, 405, 0.9)});
    EXPECT_TRUE(frame4.empty());
    EXPECT_EQ(fsm.Update(frame4, tracker.Snapshots(), 1280, 720),
              LockState::kCoasting);
    EXPECT_EQ(fsm.LostFrames(), 1);
    const TrackSnapshot* old_track = FindSnapshotById(tracker, 1);
    ASSERT_NE(old_track, nullptr);
    EXPECT_EQ(old_track->time_since_update, 1);
    EXPECT_NEAR(old_track->state_box.center_x(), 640.0, 1e-6);
    EXPECT_NEAR(old_track->state_box.center_y(), 360.0, 1e-6);
    const TrackSnapshot* new_track = FindSnapshotById(tracker, 2);
    ASSERT_NE(new_track, nullptr);
    EXPECT_FALSE(new_track->confirmed);
    EXPECT_EQ(new_track->hits, 1);

    const auto frame5 =
        tracker.Update({MakeDetection(615, 245, 775, 405, 0.9)});
    EXPECT_TRUE(frame5.empty());
    EXPECT_EQ(fsm.Update(frame5, tracker.Snapshots(), 1280, 720),
              LockState::kCoasting);
    EXPECT_EQ(fsm.LostFrames(), 2);
    new_track = FindSnapshotById(tracker, 2);
    ASSERT_NE(new_track, nullptr);
    EXPECT_FALSE(new_track->confirmed);
    EXPECT_EQ(new_track->hit_streak, 2);

    const auto frame6 =
        tracker.Update({MakeDetection(615, 245, 775, 405, 0.9)});
    ASSERT_EQ(frame6.size(), 1u);
    EXPECT_EQ(frame6[0].id, 2);
    EXPECT_EQ(fsm.Update(frame6, tracker.Snapshots(), 1280, 720),
              LockState::kSearching);
    EXPECT_EQ(fsm.TimeoutResetCount(), 1);
    EXPECT_FALSE(fsm.LockedId().has_value());
    old_track = FindSnapshotById(tracker, 1);
    ASSERT_NE(old_track, nullptr);
    EXPECT_EQ(old_track->time_since_update, 3);
    EXPECT_NEAR(old_track->state_box.center_x(), 640.0, 1e-6);
    EXPECT_NEAR(old_track->state_box.center_y(), 360.0, 1e-6);
    new_track = FindSnapshotById(tracker, 2);
    ASSERT_NE(new_track, nullptr);
    EXPECT_TRUE(new_track->confirmed);
    EXPECT_TRUE(new_track->mature);
    EXPECT_EQ(new_track->hit_streak, 3);
    EXPECT_NEAR(new_track->state_box.center_x(), 695.0, 1e-6);
    EXPECT_NEAR(new_track->state_box.center_y(), 325.0, 1e-6);

    const auto frame7 =
        tracker.Update({MakeDetection(615, 245, 775, 405, 0.9)});
    ASSERT_EQ(frame7.size(), 1u);
    EXPECT_EQ(frame7[0].id, 2);
    EXPECT_EQ(fsm.Update(frame7, tracker.Snapshots(), 1280, 720),
              LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 2);

    const auto frame8 =
        tracker.Update({MakeDetection(615, 245, 775, 405, 0.9)});
    ASSERT_EQ(frame8.size(), 1u);
    EXPECT_EQ(frame8[0].id, 2);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_EQ(tracker.Snapshots()[0].id, 2);
}

TEST(OcSortTest, GateAppliesToByteLowScoreReconnect) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 20;
    config.use_byte = true;
    OcSort tracker(config);

    const OcSortBox target_box = MakeBox(560, 280, 720, 440);
    const OcSortBox jump_box = MakeBox(615, 245, 775, 405);
    ASSERT_GT(ComputeOcSortIou(target_box, jump_box), config.iou_threshold);
    for (int frame = 1; frame <= 4; ++frame) {
        tracker.Update({MakeDetection(560, 280, 720, 440, 0.9)});
    }
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_TRUE(tracker.Snapshots()[0].mature);

    // 漏检 1 帧后，低分 BYTE 观测单帧大跳变同样不得续命/更新 KF。
    EXPECT_TRUE(tracker.Update({}).empty());
    const auto rejected =
        tracker.Update({MakeDetection(615, 245, 775, 405, 0.18)});
    EXPECT_TRUE(rejected.empty());
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    const TrackSnapshot& gated = tracker.Snapshots()[0];
    EXPECT_EQ(gated.id, 1);
    EXPECT_EQ(gated.time_since_update, 2);
    EXPECT_TRUE(gated.predicted);
    EXPECT_NEAR(gated.state_box.center_x(), 640.0, 1e-6);
    EXPECT_NEAR(gated.state_box.center_y(), 360.0, 1e-6);
    EXPECT_NEAR(gated.last_box.center_x(), 640.0, 1e-6);
    EXPECT_NEAR(gated.last_box.center_y(), 360.0, 1e-6);
    EXPECT_NEAR(gated.score, 0.9, 1e-12);

    // 下一帧低分观测回到原位：BYTE 正常重连同一 ID。
    const auto reconnected =
        tracker.Update({MakeDetection(560, 280, 720, 440, 0.18)});
    ASSERT_EQ(reconnected.size(), 1u);
    EXPECT_EQ(reconnected[0].id, 1);
    const TrackSnapshot* snapshot = FindSnapshotById(tracker, 1);
    ASSERT_NE(snapshot, nullptr);
    EXPECT_EQ(snapshot->time_since_update, 0);
    EXPECT_NEAR(snapshot->score, 0.18, 1e-12);
    EXPECT_NEAR(snapshot->state_box.center_x(), 640.0, 1e-6);
    EXPECT_NEAR(snapshot->state_box.center_y(), 360.0, 1e-6);
}

TEST(OcSortTest, GateAppliesToOcrReassociation) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 3;
    config.max_age = 30;
    OcSort tracker(config);

    // 匀速 10px/帧的 40px 框跑 10 帧建立速度与连续观测。
    double center_x = 100.0;
    for (int frame = 1; frame <= 10; ++frame) {
        const auto outputs = tracker.Update(
            {MakeDetection(center_x - 20.0, 180.0, center_x + 20.0, 220.0,
                           0.9)});
        if (frame >= 3) {
            ASSERT_EQ(outputs.size(), 1u);
            EXPECT_EQ(outputs[0].id, 1);
        }
        center_x += 10.0;
    }
    const OcSortBox stale_detection = MakeBox(170, 180, 210, 220);  // 中心 190
    const TrackSnapshot* moving = FindSnapshotById(tracker, 1);
    ASSERT_NE(moving, nullptr);
    EXPECT_NEAR(moving->last_box.center_x(), 190.0, 1e-9);
    EXPECT_GT(moving->kf_velocity[0], 8.0);

    // 连续漏检 10 帧：预测框按速度外推，last_box 仍停留在 190。
    for (int missing = 0; missing < 10; ++missing) {
        EXPECT_TRUE(tracker.Update({}).empty());
    }
    const TrackSnapshot* coasting = FindSnapshotById(tracker, 1);
    ASSERT_NE(coasting, nullptr);
    EXPECT_EQ(coasting->time_since_update, 10);
    EXPECT_NEAR(coasting->last_box.center_x(), 190.0, 1e-9);
    EXPECT_GT(coasting->state_box.center_x(), 220.0);
    // 主关联用预测框（IoU 已低于门限），OCR 用 last_box（IoU=1）会命中——
    // 更新前门控必须在 OCR 路径同样拦截，防止旧观测把外推轨迹拽回。
    EXPECT_LT(ComputeOcSortIou(coasting->state_box, stale_detection),
              config.iou_threshold);
    EXPECT_NEAR(ComputeOcSortIou(coasting->last_box, stale_detection), 1.0,
                1e-12);

    const auto gated =
        tracker.Update({MakeDetection(170, 180, 210, 220, 0.9)});
    EXPECT_TRUE(gated.empty());
    const TrackSnapshot* after = FindSnapshotById(tracker, 1);
    ASSERT_NE(after, nullptr);
    EXPECT_EQ(after->time_since_update, 11);
    EXPECT_TRUE(after->predicted);
    EXPECT_EQ(after->hit_streak, 0);
    EXPECT_NEAR(after->last_box.center_x(), 190.0, 1e-9);
    EXPECT_GT(after->state_box.center_x(), 220.0);
    EXPECT_NEAR(after->state_box.center_x(), coasting->state_box.center_x(),
                1.0);
    const TrackSnapshot* fresh = FindSnapshotById(tracker, 2);
    ASSERT_NE(fresh, nullptr);
    EXPECT_FALSE(fresh->confirmed);
    EXPECT_NEAR(fresh->state_box.center_x(), 190.0, 1e-9);
}

TEST(OcSortTest, GateDoesNotStealDetectionAlreadyMatchedToAnotherTrack) {
    OcSortConfig config = BaseOcSortConfig();
    config.min_hits = 2;
    config.max_age = 10;
    OcSort tracker(config);
    LockStateMachine fsm(LockStateMachineConfig{});

    for (int frame = 1; frame <= 2; ++frame) {
        const auto outputs =
            tracker.Update({MakeDetection(100, 100, 200, 200, 0.9)});
        const LockState state =
            fsm.Update(outputs, tracker.Snapshots(), 1280, 720);
        if (frame == 2) {
            ASSERT_EQ(state, LockState::kLocked);
        }
    }
    ASSERT_EQ(fsm.LockedId(), 1);

    // 第 3 帧远处目标 B 出现，形成未确认轨迹 2；FSM 仍锁定轨迹 1。
    const auto frame3 = tracker.Update(
        {MakeDetection(100, 100, 200, 200, 0.9),
         MakeDetection(600, 100, 700, 200, 0.9)});
    ASSERT_EQ(frame3.size(), 1u);
    EXPECT_EQ(frame3[0].id, 1);
    EXPECT_EQ(fsm.Update(frame3, tracker.Snapshots(), 1280, 720),
              LockState::kLocked);
    ASSERT_EQ(tracker.ActiveCount(), 2);

    // 第 4 帧 A、B 同时可见：B 达到 min_hits=2 确认，FSM 仍锁定 A。
    const auto frame4 = tracker.Update(
        {MakeDetection(100, 100, 200, 200, 0.9),
         MakeDetection(600, 100, 700, 200, 0.9)});
    ASSERT_EQ(frame4.size(), 2u);
    EXPECT_EQ(fsm.Update(frame4, tracker.Snapshots(), 1280, 720),
              LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 1);

    // 第 5 帧只有 B：检测 B 已与轨迹 2 关联，锁定轨迹 1 不得抢回，必须 Coast。
    const auto frame5 =
        tracker.Update({MakeDetection(600, 100, 700, 200, 0.9)});
    ASSERT_EQ(frame5.size(), 1u);
    EXPECT_EQ(frame5[0].id, 2);
    EXPECT_EQ(fsm.Update(frame5, tracker.Snapshots(), 1280, 720),
              LockState::kCoasting);
    EXPECT_EQ(fsm.LockedId(), 1);
    EXPECT_EQ(fsm.LostFrames(), 1);
    const TrackSnapshot* track1 = FindSnapshotById(tracker, 1);
    ASSERT_NE(track1, nullptr);
    EXPECT_EQ(track1->time_since_update, 1);
    EXPECT_TRUE(track1->predicted);
    EXPECT_FALSE(track1->mature);
    EXPECT_NEAR(track1->state_box.center_x(), 150.0, 1e-6);
    EXPECT_NEAR(track1->state_box.center_y(), 150.0, 1e-6);
    EXPECT_NEAR(track1->last_box.center_x(), 150.0, 1e-6);
    const TrackSnapshot* track2 = FindSnapshotById(tracker, 2);
    ASSERT_NE(track2, nullptr);
    EXPECT_EQ(track2->time_since_update, 0);
    EXPECT_EQ(track2->hit_streak, 3);
    EXPECT_TRUE(track2->mature);
    EXPECT_NEAR(track2->last_box.center_x(), 650.0, 1e-6);
    EXPECT_NEAR(track2->last_box.center_y(), 150.0, 1e-6);
}

TEST(OcSortConfigTest, DefaultUpdateGateValuesMatchNamedConstants) {
    const OcSortConfig defaults;
    EXPECT_DOUBLE_EQ(defaults.gate_max_center_mahalanobis_sq,
                     kOcSortGateMaxCenterMahalanobisSq);
    EXPECT_DOUBLE_EQ(defaults.gate_center_noise_ratio,
                     kOcSortGateCenterNoiseRatio);
    EXPECT_DOUBLE_EQ(defaults.gate_min_center_noise_px,
                     kOcSortGateMinCenterNoisePx);
    EXPECT_DOUBLE_EQ(defaults.gate_min_scale_ratio,
                     kOcSortGateMinScaleRatio);
    EXPECT_DOUBLE_EQ(defaults.gate_max_scale_ratio,
                     kOcSortGateMaxScaleRatio);
}

TEST(OcSortConfigTest, RejectsInvalidUpdateGateValues) {
    const OcSortConfig base = BaseOcSortConfig();
    {
        OcSortConfig config = base;
        config.gate_max_center_mahalanobis_sq = 0.0;
        EXPECT_THROW(OcSort{config}, std::invalid_argument);
    }
    {
        OcSortConfig config = base;
        config.gate_max_center_mahalanobis_sq =
            std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(OcSort{config}, std::invalid_argument);
    }
    {
        OcSortConfig config = base;
        config.gate_center_noise_ratio = -0.1;
        EXPECT_THROW(OcSort{config}, std::invalid_argument);
    }
    {
        OcSortConfig config = base;
        config.gate_min_center_noise_px = -1.0;
        EXPECT_THROW(OcSort{config}, std::invalid_argument);
    }
    {
        OcSortConfig config = base;
        config.gate_min_scale_ratio = 0.0;
        EXPECT_THROW(OcSort{config}, std::invalid_argument);
    }
    {
        OcSortConfig config = base;
        config.gate_max_scale_ratio = 0.4;
        EXPECT_THROW(OcSort{config}, std::invalid_argument);
    }
    {
        OcSortConfig config = base;
        config.gate_min_center_noise_px = 0.0;
        config.gate_center_noise_ratio = 0.0;
        EXPECT_NO_THROW(OcSort{config});
    }
}

TEST(OcSortTest, SimilarityMetricsAndCenterDistanceMatrix) {
    const OcSortBox a = MakeBox(0, 0, 10, 10);
    const OcSortBox b = MakeBox(20, 0, 30, 10);
    EXPECT_NEAR(ComputeOcSortIou(a, a), 1.0, 1e-12);
    EXPECT_NEAR(ComputeOcSortGiou(a, a), 1.0, 1e-12);
    EXPECT_NEAR(ComputeOcSortDiou(a, a), 1.0, 1e-12);
    EXPECT_NEAR(ComputeOcSortCiou(a, a), 1.0, 1e-12);

    EXPECT_NEAR(ComputeOcSortIou(a, b), 0.0, 1e-12);
    EXPECT_NEAR(ComputeOcSortGiou(a, b), 1.0 / 3.0, 1e-12);
    EXPECT_NEAR(ComputeOcSortDiou(a, b), 0.3, 1e-12);
    EXPECT_GE(ComputeOcSortCiou(a, b), 0.0);
    EXPECT_LE(ComputeOcSortCiou(a, b), 1.0);

    const auto matrix = ComputeOcSortSimilarityMatrix(
        AssociationMetric::kCenterDistance, {a}, {a, b});
    ASSERT_EQ(matrix.size(), 1u);
    ASSERT_EQ(matrix[0].size(), 2u);
    EXPECT_NEAR(matrix[0][0], 1.0, 1e-12);
    EXPECT_NEAR(matrix[0][1], 0.0, 1e-12);

    EXPECT_STREQ(
        AssociationMetricToString(ParseAssociationMetric("diou")), "diou");
    EXPECT_THROW(ParseAssociationMetric("unknown"), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// KalmanFilter7 ORU 重连回归
// ---------------------------------------------------------------------------
TEST(KalmanFilter7Test, ReconnectAppliesCurrentMeasurementOnlyOnce) {
    // 确定性 ORU 重连：z2 为漏检前最后一次实测，连续 3 帧漏检后重连，time_gap=4。
    // 旧实现 Unfreeze 回放末步已应用 current_z，Update 末尾又 ApplyMeasurement(z)
    // 一次，导致位置/速度被额外拉向当前实测且协方差过度收缩；这里与“每个观测只
    // 应用一次”的参考轨迹逐项对比 7 维状态。
    const OcSortBox init_box = MakeBox(80.0, 90.0, 120.0, 110.0);
    const KfMeasurement z1{120.0, 110.0, 800.0, 2.0};
    const KfMeasurement z2{130.0, 110.0, 800.0, 2.0};
    // 重连实测对应框宽 48、高 24：s=1152，r=2。
    const KfMeasurement z_reconnect{150.0, 130.0, 1152.0, 2.0};

    KalmanFilter7 actual_filter;
    actual_filter.Initiate(init_box);
    actual_filter.Predict();
    actual_filter.Update(z1);
    actual_filter.Predict();
    actual_filter.Update(z2);
    for (int missing = 0; missing < 3; ++missing) {
        actual_filter.Predict();
        actual_filter.UpdateMissing();
    }
    // 3 帧漏检 + 重连帧的 Predict 使 Unfreeze 回放间隔 time_gap=4。
    actual_filter.Predict();
    actual_filter.Update(z_reconnect);

    // 参考轨迹用公开 API 逐帧单次更新：z2 与重连实测之间按 ORU 的 w/h 线性插值
    // （每步宽 +2、高 +1、中心各 +5）得到 4 个虚拟观测，每个虚拟观测只应用一次，
    // 等价于无缺失帧的连续观测。
    KalmanFilter7 reference_filter;
    reference_filter.Initiate(init_box);
    reference_filter.Predict();
    reference_filter.Update(z1);
    reference_filter.Predict();
    reference_filter.Update(z2);
    const KfMeasurement virtual_boxes[] = {
        {135.0, 115.0, 882.0, 2.0},   // w=42, h=21
        {140.0, 120.0, 968.0, 2.0},   // w=44, h=22
        {145.0, 125.0, 1058.0, 2.0},  // w=46, h=23
        {150.0, 130.0, 1152.0, 2.0},  // w=48, h=24，与重连实测重合
    };
    for (const KfMeasurement& virtual_box : virtual_boxes) {
        reference_filter.Predict();
        reference_filter.Update(virtual_box);
    }

    // 新实现回放末步只做一次当前实测更新，状态应与参考轨迹一致；旧实现双更新在
    // cx/cy/s/vx/vy/vs 上均会产生明显偏差（实测 cx 偏 0.32 px、s 偏 12.6）。
    const KfState& actual_state = actual_filter.State();
    const KfState& reference_state = reference_filter.State();
    for (std::size_t i = 0; i < actual_state.size(); ++i) {
        EXPECT_NEAR(actual_state[i], reference_state[i], 1e-9)
            << "state[" << i << "] 与单次更新参考轨迹不一致";
    }
    EXPECT_TRUE(actual_filter.Observed());
}

// ---------------------------------------------------------------------------
// LockStateMachine 单测
// ---------------------------------------------------------------------------
TEST(LockStateMachineTest, LocksClosestToCenterWhenSearching) {
    LockStateMachine fsm(LockStateMachineConfig{});
    EXPECT_EQ(fsm.LockedIdValue(), -1);

    const OcSortBox near_box = MakeBox(45, 45, 55, 55);
    const OcSortBox far_box = MakeBox(0, 0, 40, 40);
    const std::vector<TrackOutput> tracks{
        MakeTrack(7, near_box), MakeTrack(8, far_box)};
    const std::vector<TrackSnapshot> infos{
        MakeSnapshot(7, near_box, near_box, true, 0.6),
        MakeSnapshot(8, far_box, far_box, true, 0.9),
    };
    EXPECT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 7);
    EXPECT_EQ(fsm.LostFrames(), 0);
}

TEST(LockStateMachineTest, AreaSelectionLocksLargestBox) {
    LockStateMachineConfig config;
    config.selection = LockSelection::kArea;
    LockStateMachine fsm(config);

    const OcSortBox small = MakeBox(45, 45, 55, 55);
    const OcSortBox large = MakeBox(0, 0, 40, 40);
    const std::vector<TrackOutput> tracks{
        MakeTrack(7, small), MakeTrack(8, large)};
    const std::vector<TrackSnapshot> infos{
        MakeSnapshot(7, small, small, true, 0.9),
        MakeSnapshot(8, large, large, true, 0.4),
    };
    EXPECT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 8);
}

TEST(LockStateMachineTest, LockedIgnoresNewIdAndCoastsUntilReconnect) {
    LockStateMachine fsm(LockStateMachineConfig{});
    const OcSortBox target = MakeBox(40, 40, 60, 60);
    const OcSortBox other = MakeBox(0, 0, 30, 30);
    const std::vector<TrackSnapshot> target_info{
        MakeSnapshot(7, target, target, true, 0.9)};
    ASSERT_EQ(fsm.Update({MakeTrack(7, target)}, target_info, 100, 100),
              LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 7);

    const OcSortBox coast_state = MakeBox(42, 40, 62, 60);
    const std::vector<TrackSnapshot> coast_infos{
        MakeSnapshot(7, target, coast_state, false, 0.9),
        MakeSnapshot(8, other, other, true, 0.9),
    };
    EXPECT_EQ(fsm.Update({MakeTrack(8, other)}, coast_infos, 100, 100),
              LockState::kCoasting);
    EXPECT_EQ(fsm.LockedId(), 7);
    EXPECT_EQ(fsm.LostFrames(), 1);
    ASSERT_TRUE(fsm.CoastBox().has_value());
    EXPECT_NEAR(fsm.CoastBox()->x1, coast_state.x1, 1e-12);
    EXPECT_NEAR(fsm.CoastBox()->x2, coast_state.x2, 1e-12);

    const std::vector<TrackSnapshot> reacquired_infos{
        MakeSnapshot(7, target, target, true, 0.9),
        MakeSnapshot(8, other, other, true, 0.9),
    };
    EXPECT_EQ(
        fsm.Update({MakeTrack(7, target), MakeTrack(8, other)},
                   reacquired_infos, 100, 100),
        LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 7);
    EXPECT_EQ(fsm.LostFrames(), 0);
    EXPECT_EQ(fsm.ReconnectCount(), 1);
    EXPECT_EQ(fsm.TimeoutResetCount(), 0);
    EXPECT_EQ(fsm.Trail().size(), 2u);
}

TEST(LockStateMachineTest, TimeoutResetsThenCountsIdSwitch) {
    LockStateMachineConfig config;
    config.max_lost_frames = 2;
    LockStateMachine fsm(config);
    const OcSortBox target = MakeBox(40, 40, 60, 60);
    const std::vector<TrackSnapshot> target_info{
        MakeSnapshot(7, target, target, true, 0.9)};
    ASSERT_EQ(fsm.Update({MakeTrack(7, target)}, target_info, 100, 100),
              LockState::kLocked);

    for (int missing = 1; missing <= 2; ++missing) {
        const std::vector<TrackSnapshot> coast_infos{
            MakeSnapshot(7, target, target, false, 0.9)};
        EXPECT_EQ(fsm.Update({}, coast_infos, 100, 100),
                  LockState::kCoasting);
        EXPECT_EQ(fsm.LostFrames(), missing);
    }
    const std::vector<TrackSnapshot> coast_infos{
        MakeSnapshot(7, target, target, false, 0.9)};
    EXPECT_EQ(fsm.Update({}, coast_infos, 100, 100), LockState::kSearching);
    EXPECT_EQ(fsm.TimeoutResetCount(), 1);
    EXPECT_FALSE(fsm.LockedId().has_value());
    EXPECT_EQ(fsm.LockedIdValue(), -1);
    EXPECT_EQ(fsm.LostFrames(), 0);
    EXPECT_TRUE(fsm.Trail().empty());

    const OcSortBox next = MakeBox(10, 10, 40, 40);
    const std::vector<TrackSnapshot> next_info{
        MakeSnapshot(8, next, next, true, 0.9)};
    EXPECT_EQ(fsm.Update({MakeTrack(8, next)}, next_info, 100, 100),
              LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 8);
    EXPECT_EQ(fsm.PostResetLockCount(), 1);
    EXPECT_EQ(fsm.IdSwitchCount(), 1);
    EXPECT_EQ(fsm.ReconnectCount(), 0);
}

TEST(LockStateMachineTest, TrailRespectsConfiguredLength) {
    LockStateMachineConfig config;
    config.trail_length = 2;
    LockStateMachine fsm(config);
    const OcSortBox target = MakeBox(40, 40, 60, 60);
    const std::vector<TrackOutput> tracks{MakeTrack(7, target)};
    const std::vector<TrackSnapshot> infos{
        MakeSnapshot(7, target, target, true, 0.9)};
    ASSERT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    ASSERT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    ASSERT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    EXPECT_EQ(fsm.Trail().size(), 2u);
}

// ---------------------------------------------------------------------------
// YoloObservationAdapter 与 OcSortSession 单测
// ---------------------------------------------------------------------------
TEST(YoloObservationAdapterTest, FiltersClassClampsAndSortsWithoutConfidenceCutoff) {
    const std::vector<common::VisualDetectionBox> boxes{
        MakeVisualDetection(10, 10, 30, 30, 0.5, 0),
        MakeVisualDetection(0, 0, 10, 10, 0.8, 1),
        MakeVisualDetection(-10, 10, 150, 90, 0.9, 0),
        MakeVisualDetection(20, 20, 30, 30, 0.05, 0),
        MakeVisualDetection(40, 40, 50, 50, 0.10, 0),
    };
    const auto observation = MakeObservation(0, 100, 80, boxes);
    const auto detections = AdaptYoloObservation(observation);
    // 适配层不再按置信度二次过滤：0.05/0.10 低分检测仍交给 OC-SORT 分层处理。
    ASSERT_EQ(detections.size(), 4u);
    EXPECT_NEAR(detections[0].conf, 0.9, 1e-6);
    EXPECT_NEAR(detections[0].x1, 0.0, 1e-6);
    EXPECT_NEAR(detections[0].y1, 10.0, 1e-6);
    EXPECT_NEAR(detections[0].x2, 100.0, 1e-6);
    EXPECT_NEAR(detections[0].y2, 80.0, 1e-6);
    EXPECT_EQ(detections[0].cls_id, 0);
    EXPECT_NEAR(detections[1].conf, 0.5, 1e-6);
    EXPECT_NEAR(detections[2].conf, 0.10, 1e-6);
    EXPECT_NEAR(detections[3].conf, 0.05, 1e-6);
}

TEST(YoloObservationAdapterTest, TargetClassMinusOneKeepsAllClassesAndFallback) {
    const std::vector<common::VisualDetectionBox> boxes{
        MakeVisualDetection(10, 10, 30, 30, 0.8, 0),
        MakeVisualDetection(40, 40, 60, 60, 0.7, 1),
    };
    YoloAdapterConfig config;
    config.target_class_id = -1;
    const auto detections =
        AdaptYoloObservation(MakeObservation(0, 100, 100, boxes), config);
    ASSERT_EQ(detections.size(), 2u);
    EXPECT_EQ(detections[0].cls_id, 0);
    EXPECT_EQ(detections[1].cls_id, 1);

    common::VisualTargetObservation fallback;
    fallback.frame_width = 100;
    fallback.frame_height = 100;
    fallback.detected = true;
    fallback.class_id = 0;
    fallback.confidence = 0.6f;
    fallback.center_pixel_x = 50.0f;
    fallback.center_pixel_y = 50.0f;
    const auto fb_dets = AdaptYoloObservation(fallback);
    ASSERT_EQ(fb_dets.size(), 1u);
    EXPECT_NEAR(fb_dets[0].x1, 40.0, 1e-6);
    EXPECT_NEAR(fb_dets[0].x2, 60.0, 1e-6);
}

TEST(OcSortSessionTest, MainObservationToOcSortToLockStateMachine) {
    OcSortSessionConfig config;
    config.ocsort = BaseOcSortConfig();
    config.ocsort.min_hits = 2;
    config.lock.max_lost_frames = 3;
    config.lock.trail_length = 30;
    config.adapter.target_class_id = 0;
    OcSortSession session(config);

    const auto frame0 = session.Process(MakeObservation(
        0, 100, 100, {MakeVisualDetection(40, 40, 60, 60, 0.8, 0)}, 12.5f));
    EXPECT_EQ(frame0.state, LockState::kSearching);
    EXPECT_FALSE(frame0.locked_id.has_value());
    EXPECT_TRUE(frame0.yolo_ms.has_value());
    EXPECT_NEAR(*frame0.yolo_ms, 12.5, 1e-9);

    const auto frame1 = session.Process(MakeObservation(
        1, 100, 100, {MakeVisualDetection(42, 40, 62, 60, 0.8, 0)}));
    EXPECT_EQ(frame1.state, LockState::kLocked);
    ASSERT_TRUE(frame1.locked_id.has_value());
    EXPECT_EQ(*frame1.locked_id, 1);

    const auto frame2 = session.Process(MakeObservation(2, 100, 100, {}));
    EXPECT_EQ(frame2.state, LockState::kCoasting);
    EXPECT_EQ(frame2.lost_frames, 1);
    EXPECT_TRUE(frame2.coast_box.has_value());

    const auto frame3 = session.Process(MakeObservation(
        3, 100, 100, {MakeVisualDetection(45, 40, 65, 60, 0.8, 0)}));
    EXPECT_EQ(frame3.state, LockState::kLocked);
    EXPECT_EQ(frame3.lost_frames, 0);
    EXPECT_EQ(session.Lock().ReconnectCount(), 1);

    session.Reset();
    EXPECT_EQ(session.Tracker().FrameCount(), 0);
    EXPECT_EQ(session.Lock().State(), LockState::kSearching);
    EXPECT_FALSE(session.Lock().LockedId().has_value());
}

}  // namespace
}  // namespace drone::perception
