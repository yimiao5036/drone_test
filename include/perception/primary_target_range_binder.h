#pragma once

// =============================================================================
// primary_target_range_binder.h —— 主目标视觉轨迹与双目测距的同帧同框绑定
//
// 背景（0035 复盘）：
//   StereoRanger 原始输出 track_id 恒 0（兼容模式可多框；生产模式已先按锁定
//   主目标原始框过滤，只测主目标一框）；
//   而状态机/S7 只需要“当前 LOCKED 主目标”的距离。多候选帧中若直接取最近有效
//   距离，可能把别的框的距离当成主目标距离。
//
// 职责：
//   - 消费 VisualTargetStatus（含主目标本帧实测原始框）与 StereoRanger 原始距离；
//   - 仅当距离样本与主目标实测框同帧、同类别、同框几何时，才发布绑定后的有效距离；
//   - 主目标本帧匹配到但测距无效/等待超时：发布 valid=false 的占位（保留主目标
//     track_id 与框），让下游测距失效计时按主目标口径推进；
//   - 预测帧没有本帧实测测距：仅可沿用同一 track_id、同一实测帧、仍在复用时效内
//     的上一条已绑定有效距离，且保留原 receive_time_ms，不伪造新鲜度；否则发无效占位；
//   - 主目标非 LOCKED/无实测原始框：发无效占位，绝不把旧轨迹距离当主目标距离。
//
// 输出 Topic<StereoTargetDistance> 的有效样本已改写 track_id 为主目标轨道 ID；
// 原始距离 Topic 不被修改（诊断 CSV 仍可记录全部候选）。
// =============================================================================

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>

#include "common/topic.h"
#include "common/types.h"

namespace drone::perception {

/// 主目标测距绑定配置。
struct PrimaryTargetRangeBinderConfig {
    /// 绑定线程节拍：负责等待同帧距离到达与复用超时判定。
    std::chrono::milliseconds control_period{10};
    /// 主目标实测 STATUS 到达后，等待同帧同框测距样本的最长时间。
    /// 双目批次闭合约 50ms + 处理耗时，取值需小于下游 distance_stale。
    std::chrono::milliseconds distance_wait{100};
    /// 预测帧可复用上一条已绑定有效距离的最大年龄（与下游距离超龄口径同阶）。
    std::chrono::milliseconds reuse_stale{500};
    /// 原始距离样本环形/队列保留时长（供视觉状态晚到时仍可配对）。
    std::chrono::milliseconds retention{1000};

    void Validate() const;
};

/// 判断一条双目测距样本是否对应主目标本帧实测的原始检测框。
/// 条件：主目标 raw_match_valid；frame_sequence 相同；class_id 相同；
/// 框中心欧氏距离与宽高差均不超过 kMatchTolerancePx。
inline constexpr double kPrimaryRangeBoxTolerancePx = 2.0;
bool RangeMatchesPrimaryRawBox(const common::VisualTargetStatus& visual,
                               const common::StereoTargetDistance& range);

/// 主目标测距绑定部件（独立工作线程；不产生控制意图）。
class PrimaryTargetRangeBinder final {
public:
    explicit PrimaryTargetRangeBinder(
        PrimaryTargetRangeBinderConfig config = PrimaryTargetRangeBinderConfig{});
    ~PrimaryTargetRangeBinder();

    PrimaryTargetRangeBinder(const PrimaryTargetRangeBinder&) = delete;
    PrimaryTargetRangeBinder& operator=(const PrimaryTargetRangeBinder&) = delete;

    /// 绑定视觉状态与原始双目距离输入；须在 Start 前调用。
    void SetVisualInput(common::Topic<common::VisualTargetStatus>& visual);
    void SetDistanceInput(common::Topic<common::StereoTargetDistance>& distance);

    /// 绑定后的主目标距离输出（失败/未匹配时为 valid=false 占位）。
    common::Topic<common::StereoTargetDistance>& BoundDistanceOutput();

    bool Start();
    void Stop();
    bool IsRunning() const;

    /// 累计收到的原始距离样本数、发布的绑定有效/无效消息数。
    std::uint64_t RawSampleCount() const;
    std::uint64_t BoundValidCount() const;
    std::uint64_t BoundInvalidCount() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::perception
