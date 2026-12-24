#pragma once

// 测试汇总的终端输出与 JSON 序列化。

#include <ostream>
#include <string>

#include "ocsort_pc/lock_state_machine.h"
#include "ocsort_pc/run_config.h"
#include "ocsort_pc/run_metrics.h"

namespace ocsort_pc {

/// 生成与 Python 参考脚本字段口径一致的摘要 JSON 文本。
std::string BuildSummaryJson(const PcTestConfig& config,
                             const RunMetrics& metrics,
                             const LockStateMachine& lock,
                             const VideoReport& video);

/// 创建父目录并写出摘要 JSON；失败时抛 std::runtime_error。
void WriteSummaryJson(const std::string& path, const PcTestConfig& config,
                      const RunMetrics& metrics, const LockStateMachine& lock,
                      const VideoReport& video);

/// 在终端输出与 Python 参考脚本一致的量化统计报告。
void PrintReport(const PcTestConfig& config, const RunMetrics& metrics,
                 const LockStateMachine& lock, const VideoReport& video,
                 std::ostream& out);

}  // namespace ocsort_pc
