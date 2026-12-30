#include "common/logger.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <random>
#include <regex>
#include <sstream>
#include <string>

#include <spdlog/async.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/spdlog.h>

namespace drone::common {
namespace {

// 日志初始化数据流：配置目录/等级 → 创建递增文件名 → 初始化 spdlog 异步线程池 →
// 设置全局默认 logger，业务模块通过 SPDLOG_* 宏写入同一文件。

// 日志格式：时间(毫秒) / 级别(带颜色) / 线程 ID / 消息
constexpr char kLogPattern[] = "[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [t:%t] %v";

// 异步线程池参数：队列容量 8192 条，工作线程 1 个
constexpr std::size_t kAsyncQueueSize = 8192;
constexpr std::size_t kAsyncThreadCount = 1;

// 定期冲刷间隔（秒），避免进程异常退出时丢失过多日志
constexpr std::size_t kFlushIntervalSeconds = 3;

constexpr char kLoggerName[] = "drone_async_logger";

// 记录本次主日志的文件名前缀（如 "0013_20261204_114248"），供同名配对 CSV 使用
std::string g_current_run_stem;

// 本次运行的日志编号（如 13），供运行会话首/尾标记与时钟跳变提示使用
int g_current_run_number = 0;

// 系统时间早于 2020-01-01 UTC 视为不可信（RTC 未初始化或时间明显错误），
// 此时日志文件名不写时间，改用随机字符
constexpr std::time_t kTrustedTimeEpoch = 1577836800;

// 随机后缀长度（hex 字符个数）
constexpr std::size_t kRandomSuffixLength = 12;

/// 系统时间可信时返回 "yyyyMMdd_HHmmss"，否则返回空。
// 系统时钟只用于日志文件名；检测到未初始化 RTC 时返回空，避免产生误导性日期。
std::optional<std::string> FormatNowIfTrusted() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t time_now = std::chrono::system_clock::to_time_t(now);
    if (time_now < kTrustedTimeEpoch) {
        return std::nullopt;
    }

    std::tm local_time{};
#if defined(_WIN32)
    localtime_s(&local_time, &time_now);
#else
    localtime_r(&time_now, &local_time);
#endif

    std::ostringstream stream;
    stream << std::put_time(&local_time, "%Y%m%d_%H%M%S");
    return stream.str();
}

/// 生成指定长度的随机 hex 字符（用于系统时间不可信时的文件名后缀）。
// RTC 不可信时生成随机后缀，保证多次启动仍能创建不同日志文件。
std::string GenerateRandomHex(std::size_t length) {
    static constexpr char kHexDigits[] = "0123456789abcdef";
    std::random_device random_device;
    std::uniform_int_distribution<std::size_t> distribution(0, 15);

    std::string result;
    result.reserve(length);
    for (std::size_t i = 0; i < length; ++i) {
        result.push_back(kHexDigits[distribution(random_device)]);
    }
    return result;
}

/// 扫描日志目录，返回本次运行应使用的编号（已有最大编号 + 1，无则从 1 起）。
/// 编号取文件名开头 4 位数字，如 "0001_xxx.log" -> 1。
// 扫描已有日志文件名中的四位前缀，计算本次运行的下一个编号。
int FindNextRunNumber(const std::filesystem::path& dir) {
    int max_number = 0;
    std::error_code error;
    if (!std::filesystem::exists(dir, error)) {
        return 1;
    }

    const std::regex number_pattern(R"(^(\d{4})_)");
    for (const auto& entry : std::filesystem::directory_iterator(dir, error)) {
        if (!entry.is_regular_file()) {
            continue;
        }
        const std::string file_name = entry.path().filename().string();
        std::smatch match;
        if (std::regex_search(file_name, match, number_pattern)) {
            max_number = std::max(max_number, std::stoi(match[1]));
        }
    }
    return max_number + 1;
}

/// 组装本次运行的日志文件路径：<log_dir>/<编号>_<时间或随机字符>.log
// 创建日志目录并生成 <编号>_<可信时间或随机后缀>.log，绝不覆盖历史文件。
std::filesystem::path BuildLogFilePath(const std::string& log_dir) {
    const std::filesystem::path dir(log_dir);
    std::error_code error;
    std::filesystem::create_directories(dir, error);
    if (error) {
        throw std::runtime_error("创建日志目录失败: " + log_dir + " (" +
                                 error.message() + ")");
    }

    const int run_number = FindNextRunNumber(dir);
    g_current_run_number = run_number;
    const auto time_text = FormatNowIfTrusted();
    const std::string suffix =
        time_text.value_or(GenerateRandomHex(kRandomSuffixLength));

    std::ostringstream file_name;
    file_name << std::setw(4) << std::setfill('0') << run_number << '_'
              << suffix << ".log";
    return dir / file_name.str();
}

std::string FormatRunNumber(int run_number) {
    std::ostringstream stream;
    stream << std::setw(4) << std::setfill('0') << run_number;
    return stream.str();
}

/// 读取内核 boot_id 的前 8 位（去掉连字符），失败返回 "unknown"。
/// 仅用于日志首行标识本次开机，与墙钟可信度无关。
std::string ReadBootIdShort() {
    std::ifstream stream("/proc/sys/kernel/random/boot_id");
    std::string boot_id;
    if (!(stream >> boot_id)) {
        return "unknown";
    }
    boot_id.erase(std::remove(boot_id.begin(), boot_id.end(), '-'), boot_id.end());
    boot_id.resize(std::min<std::size_t>(8, boot_id.size()));
    return boot_id.empty() ? std::string("unknown") : boot_id;
}

/// 读取 /proc/uptime 的整数秒（开机后经过的单调时间），失败返回 -1。
long long ReadSystemUptimeSeconds() {
    std::ifstream stream("/proc/uptime");
    double uptime_seconds = 0.0;
    if (!(stream >> uptime_seconds)) {
        return -1;
    }
    return static_cast<long long>(uptime_seconds);
}

}  // namespace

std::string CurrentRunIdentifier() {
    return FormatRunNumber(g_current_run_number);
}

// 初始化全局异步文件日志。函数幂等，重复调用返回首次创建的 logger。
std::shared_ptr<spdlog::logger> InitializeAsyncLogger(
    const std::string& log_dir, spdlog::level::level_enum level) {
    // 幂等：已经初始化过则直接返回既有实例
    if (const auto existing = spdlog::get(kLoggerName)) {
        return existing;
    }

    const auto file_path = BuildLogFilePath(log_dir);
    g_current_run_stem = file_path.stem().string();

    // 初始化全局异步线程池（有界队列 + 独立工作线程）
    spdlog::init_thread_pool(kAsyncQueueSize, kAsyncThreadCount);

    // 创建异步文件 logger；truncate 为 false，绝不截断已有文件
    auto logger = spdlog::create_async<spdlog::sinks::basic_file_sink_mt>(
        kLoggerName, file_path.string(), false);
    logger->set_pattern(kLogPattern);
    // 日志等级由调用方（main 从 JSON 配置文件读取）决定
    logger->set_level(level);

    // 设为全局默认 logger，业务代码直接用 SPDLOG_* 宏
    spdlog::set_default_logger(logger);

    // WARN 及以上立刻冲刷，INFO 等级由定期冲刷兜底，减少异常退出时关键事件日志丢失
    logger->flush_on(spdlog::level::warn);
    spdlog::flush_every(std::chrono::seconds(kFlushIntervalSeconds));

    SPDLOG_INFO("异步文件日志已初始化: {} (等级={})", file_path.string(),
                spdlog::level::to_string_view(level));
    // 运行会话首标记：即使系统墙钟未校时/无网络，也能按编号与开机标识确认本次运行。
    const long long uptime_seconds = ReadSystemUptimeSeconds();
    const std::string uptime_text =
        uptime_seconds >= 0 ? std::to_string(uptime_seconds) + "s" : std::string("unknown");
    SPDLOG_INFO("========== 运行会话开始: run={} boot_id={} 开机后={} ==========",
                CurrentRunIdentifier(), ReadBootIdShort(), uptime_text);
    return logger;
}

std::shared_ptr<spdlog::logger> InitializeVisualTelemetryCsv(
    const std::string& log_dir, bool enabled) {
    if (!enabled) {
        return nullptr;
    }
    if (const auto existing = spdlog::get(kVisualTelemetryCsvLoggerName)) {
        return existing;
    }

    const std::filesystem::path dir(log_dir);
    std::error_code error;
    std::filesystem::create_directories(dir, error);
    if (error) {
        SPDLOG_WARN("创建视觉遥测 CSV 目录失败: {} ({})", log_dir,
                    error.message());
        return nullptr;
    }

    std::string stem = g_current_run_stem;
    if (stem.empty()) {
        stem = BuildLogFilePath(log_dir).stem().string();
    }
    const auto csv_path = dir / (stem + "_visual.csv");

    if (!spdlog::thread_pool()) {
        spdlog::init_thread_pool(kAsyncQueueSize, kAsyncThreadCount);
    }

    auto csv_logger = spdlog::create_async<spdlog::sinks::basic_file_sink_mt>(
        kVisualTelemetryCsvLoggerName, csv_path.string(), false);
    csv_logger->set_pattern("%v");
    csv_logger->set_level(spdlog::level::info);
    csv_logger->info(kVisualTelemetryCsvHeader);

    SPDLOG_INFO("视觉遥测异步 CSV 已初始化: {}", csv_path.string());
    return csv_logger;
}

std::shared_ptr<spdlog::logger> InitializeVisualDebugCsv(
    const std::string& log_dir, bool enabled) {
    if (!enabled) {
        return nullptr;
    }
    if (const auto existing = spdlog::get(kVisualDebugCsvLoggerName)) {
        return existing;
    }
    const std::filesystem::path dir(log_dir);
    std::error_code error;
    std::filesystem::create_directories(dir, error);
    if (error) {
        SPDLOG_WARN("创建视觉关联诊断 CSV 目录失败: {} ({})", log_dir,
                    error.message());
        return nullptr;
    }
    std::string stem = g_current_run_stem;
    if (stem.empty()) {
        stem = BuildLogFilePath(log_dir).stem().string();
    }
    const auto csv_path = dir / (stem + "_vision_debug.csv");
    if (!spdlog::thread_pool()) {
        spdlog::init_thread_pool(kAsyncQueueSize, kAsyncThreadCount);
    }
    auto csv_logger = spdlog::create_async<spdlog::sinks::basic_file_sink_mt>(
        kVisualDebugCsvLoggerName, csv_path.string(), false);
    csv_logger->set_pattern("%v");
    csv_logger->set_level(spdlog::level::info);
    csv_logger->info(kVisualDebugCsvHeader);
    SPDLOG_INFO("视觉-测距关联诊断异步 CSV 已初始化: {}", csv_path.string());
    return csv_logger;
}

}  // namespace drone::common
