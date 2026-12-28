#pragma once

// =============================================================================
// property_test.h —— 零外部依赖 C++17 基于安全不变量的随机状态测试（Stateful PBT）
//
// 设计目标：
//   - 用确定性 PRNG 生成大量随机事件序列，每步校验全局安全不变量；
//   - 一旦某条序列破坏不变量，自动执行 Delta-Debugging 缩减（Shrinking），
//     输出最小可复现动作序列与种子，便于直接定位与固化回归；
//   - 支持环境变量 DRONE_PBT_SEED=<uint64> 指定复现种子，默认多种子确定性执行。
// =============================================================================

#include <cstdint>
#include <cstdlib>
#include <functional>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace drone::test {

/// Stateful PBT 运行参数。
struct PbtConfig {
    std::size_t trials = 160;        ///< 随机序列轮数
    std::size_t min_steps = 20;      ///< 每轮最少步数
    std::size_t max_steps = 120;     ///< 每轮最多步数
    uint64_t base_seed = 0xD20E2026ULL;
};

/// 允许通过环境变量 DRONE_PBT_SEED 覆盖起始种子以精准复现。
inline uint64_t ResolvePbtBaseSeed(uint64_t default_seed) {
    if (const char* env = std::getenv("DRONE_PBT_SEED");
        env != nullptr && env[0] != '\0') {
        char* end = nullptr;
        const unsigned long long parsed = std::strtoull(env, &end, 0);
        if (end != env && *end == '\0') {
            return static_cast<uint64_t>(parsed);
        }
    }
    return default_seed;
}

/// 评估动作序列是否违背不变量。返回 std::nullopt 表示全部步骤满足不变量，
/// 否则返回失败描述（含出错步号与原因）。
template <typename Action, typename Runner>
std::optional<std::string> EvaluateSequence(const std::vector<Action>& actions,
                                            const Runner& run_sequence) {
    return run_sequence(actions);
}

/// 自动缩减失败序列：先二分截断尾部，再按块删除，最后逐项删除，
/// 尽可能收敛到最小可复现动作序列。
template <typename Action, typename Runner>
std::pair<std::vector<Action>, std::string> ShrinkFailure(
    std::vector<Action> failing, std::string failure_msg,
    const Runner& run_sequence) {
    // 1) 二分查找最早触发失败的前缀长度
    std::size_t lo = 1;
    std::size_t hi = failing.size();
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        std::vector<Action> prefix(failing.begin(),
                                   failing.begin() + static_cast<std::ptrdiff_t>(mid));
        if (auto err = EvaluateSequence(prefix, run_sequence); err.has_value()) {
            failing = std::move(prefix);
            failure_msg = std::move(*err);
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }

    // 2) Delta-Debugging：先删大块，再逐个删单步，直到无法再缩短
    std::size_t chunk = failing.size() / 2;
    while (chunk > 0) {
        bool shrunk = false;
        for (std::size_t i = 0; i < failing.size();) {
            const std::size_t end = std::min(failing.size(), i + chunk);
            if (failing.size() - (end - i) == 0) {
                break;
            }
            std::vector<Action> candidate;
            candidate.reserve(failing.size() - (end - i));
            candidate.insert(candidate.end(), failing.begin(),
                             failing.begin() + static_cast<std::ptrdiff_t>(i));
            candidate.insert(candidate.end(),
                             failing.begin() + static_cast<std::ptrdiff_t>(end),
                             failing.end());
            if (auto err = EvaluateSequence(candidate, run_sequence);
                err.has_value()) {
                failing = std::move(candidate);
                failure_msg = std::move(*err);
                shrunk = true;
                // 不自增 i，继续从当前位置尝试删除
            } else {
                i += chunk;
            }
        }
        if (!shrunk) {
            chunk /= 2;
        }
    }

    return {std::move(failing), std::move(failure_msg)};
}

/// 运行基于安全不变量的 Stateful PBT。
///
/// @tparam Action 动作值类型（可拷贝）
/// @param property_name 属性名称（用于失败诊断输出）
/// @param config 轮数、步数与基础种子
/// @param gen_action Action(std::mt19937_64& rng) 随机动作生成器
/// @param run_sequence std::optional<std::string>(const std::vector<Action>&)
///                     从干净初始态执行整条序列，违背不变量时返回中文错误描述
/// @param format_action std::string(const Action&) 动作可读格式化函数
template <typename Generator, typename Runner, typename Formatter>
void CheckStatefulProperty(const std::string& property_name,
                           const PbtConfig& config, Generator&& gen_action,
                           Runner&& run_sequence, Formatter&& format_action) {
    using Action = std::decay_t<decltype(gen_action(
        std::declval<std::mt19937_64&>()))>;
    const uint64_t base_seed = ResolvePbtBaseSeed(config.base_seed);
    for (std::size_t trial = 0; trial < config.trials; ++trial) {
        const uint64_t seed = base_seed + trial * 0x9E3779B97F4A7C15ULL;
        std::mt19937_64 rng(seed);
        std::uniform_int_distribution<std::size_t> len_dist(config.min_steps,
                                                            config.max_steps);
        const std::size_t steps = len_dist(rng);

        std::vector<Action> sequence;
        sequence.reserve(steps);
        for (std::size_t i = 0; i < steps; ++i) {
            sequence.push_back(gen_action(rng));
        }

        if (auto err = EvaluateSequence(sequence, run_sequence);
            err.has_value()) {
            const std::size_t raw_len = sequence.size();
            auto [minimal, min_err] =
                ShrinkFailure(std::move(sequence), std::move(*err), run_sequence);
            std::ostringstream oss;
            oss << "[PBT 失败] 属性=" << property_name
                << " trial=" << trial << " seed=0x" << std::hex << seed
                << std::dec << " 原始步数=" << raw_len
                << " 缩减后最小步数=" << minimal.size() << "\n"
                << "违背原因: " << min_err << "\n"
                << "最小复现序列:\n";
            for (std::size_t i = 0; i < minimal.size(); ++i) {
                oss << "  [" << i << "] " << format_action(minimal[i]) << "\n";
            }
            FAIL() << oss.str();
            return;
        }
    }
}

}  // namespace drone::test
