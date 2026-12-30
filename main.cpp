#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <spdlog/spdlog.h>

extern "C" {
#include <libavformat/avformat.h>
}

#include "application/drone_application.h"
#include "common/logger.h"
#include "common/types.h"
#include "config/config.h"

namespace {

std::atomic<bool> g_stop{false};
std::atomic<int> g_stop_signal{0};

/// 收到地面站 65020 type=3/4 后，在停止模块前留给地面站链路刷出 65021 kAccepted 的宽限时间。
constexpr auto kLifecycleAckFlushDelay = std::chrono::milliseconds(300);

/// 关机前 sync() 后的落盘缓冲等待：给内核/存储留出把已关闭日志文件写完的时间。
constexpr auto kPoweroffSyncSettleDelay = std::chrono::seconds(1);

/// 墙钟与单调时钟的差值一次跳变达到该阈值，视为系统时钟被 step 校时（如 NTP）；
/// 仅记录一条 WARN 解释日志时间不连续，不参与任何控制或业务决策。
constexpr long long kClockJumpWarnThresholdMs = 2000;

void OnSignal(int signal_number) {
    g_stop_signal.store(signal_number, std::memory_order_release);
    g_stop.store(true, std::memory_order_release);
}

std::string ExecDir() {
    char buffer[4096];
    const ssize_t length = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
    if (length <= 0) {
        return ".";
    }
    buffer[length] = '\0';
    std::string path(buffer);
    const auto separator = path.find_last_of('/');
    return separator == std::string::npos ? "." : path.substr(0, separator);
}

std::string ParseRequestedConfig(int argc, char** argv) {
    if (argc == 1) {
        return {};
    }
    if (argc == 3 && std::string(argv[1]) == "--config") {
        return argv[2];
    }
    throw std::invalid_argument("用法: drone_control [--config <config.json>]");
}

std::string ResolveLogDirectory(const std::string& configured,
                                const std::string& executable_directory) {
    if (configured.empty() || configured.front() == '/') {
        return configured;
    }
    return executable_directory + '/' + configured;
}

/// 发起一次无交互、无 shell 注入风险的外部命令调用，返回子进程是否以状态 0 退出。
bool RunExecCommand(const char* executable, char* const argv[]) {
    if (::access(executable, X_OK) != 0) {
        return false;
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
        return false;
    }
    if (pid == 0) {
        ::execv(executable, argv);
        ::_exit(127);
    }
    int status = 0;
    while (::waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) {
            return false;
        }
    }
    return WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

/// 触发香橙派整机关机（poweroff）。
/// 优先通过 sudo -n 调用 deploy/install_drone_control.sh 配置的最小权限白名单命令，
/// 若当前进程本身为 root 则直接调用 systemctl/poweroff。
bool ExecuteHostPoweroff() {
    // 日志已由 spdlog::shutdown() 同步写完关闭；sync() 触发回写后再等 1 秒，
    // 给内核/存储留出落盘时间，随后才发起 systemctl poweroff。
    ::sync();
    std::this_thread::sleep_for(kPoweroffSyncSettleDelay);
    const bool is_root = (::geteuid() == 0);

    auto try_systemctl = [is_root](const char* systemctl_path) {
        if (::access(systemctl_path, X_OK) != 0) {
            return false;
        }
        if (is_root) {
            char* argv[] = {const_cast<char*>(systemctl_path),
                            const_cast<char*>("poweroff"), nullptr};
            return RunExecCommand(systemctl_path, argv);
        }
        char* argv[] = {const_cast<char*>("/usr/bin/sudo"),
                        const_cast<char*>("-n"),
                        const_cast<char*>(systemctl_path),
                        const_cast<char*>("poweroff"), nullptr};
        return RunExecCommand("/usr/bin/sudo", argv);
    };

    auto try_poweroff = [is_root](const char* poweroff_path) {
        if (::access(poweroff_path, X_OK) != 0) {
            return false;
        }
        if (is_root) {
            char* argv[] = {const_cast<char*>(poweroff_path), nullptr};
            return RunExecCommand(poweroff_path, argv);
        }
        char* argv[] = {const_cast<char*>("/usr/bin/sudo"),
                        const_cast<char*>("-n"),
                        const_cast<char*>(poweroff_path), nullptr};
        return RunExecCommand("/usr/bin/sudo", argv);
    };

    return try_systemctl("/usr/bin/systemctl") ||
           try_systemctl("/bin/systemctl") ||
           try_poweroff("/usr/sbin/poweroff") ||
           try_poweroff("/sbin/poweroff");
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const std::string executable_directory = ExecDir();
        const std::string config_path = drone::config::ResolveConfigPath(
            executable_directory, ParseRequestedConfig(argc, argv));
        drone::config::AppConfig config =
            drone::config::LoadAppConfig(config_path, executable_directory);

        const auto log_level = spdlog::level::from_str(config.log.level);
        const std::string resolved_log_dir =
            ResolveLogDirectory(config.log.directory, executable_directory);
        drone::common::InitializeAsyncLogger(resolved_log_dir, log_level);
        drone::common::InitializeVisualTelemetryCsv(
            resolved_log_dir, config.log.visual_csv_enabled);
        drone::common::InitializeVisualDebugCsv(
            resolved_log_dir, config.log.visual_csv_enabled);
        // 配置来源摘要：现场改完 JSON 重启后核对指纹/叶子键数是否变化，避免
        // 改了另一份配置或 extends 覆盖层未生效却误以为参数没起作用。
        std::string config_sources;
        for (const auto& source : config.source_summary.source_files) {
            if (!config_sources.empty()) {
                config_sources += " -> ";
            }
            config_sources += source;
        }
        SPDLOG_INFO(
            "正式主程序加载配置: path={} log_level={} fingerprint={} leaf_keys={} "
            "sources={}",
            config_path, spdlog::level::to_string_view(log_level),
            config.source_summary.merged_fingerprint,
            config.source_summary.merged_leaf_key_count, config_sources);

        // FFmpeg 网络子系统初始化（RTSP 拉流/推流的前提；Linux 上近似 no-op，
        // 但 FFmpeg 文档要求网络使用前调用；进程退出即回收，无需 deinit）
        (void)avformat_network_init();

        std::signal(SIGINT, OnSignal);
        std::signal(SIGTERM, OnSignal);
        std::signal(SIGHUP, OnSignal);

        drone::application::DroneApplication application(std::move(config));
        if (!application.Start()) {
            SPDLOG_ERROR("正式主程序启动失败：没有可运行模块");
            SPDLOG_INFO("========== 运行会话结束: run={} ==========",
                        drone::common::CurrentRunIdentifier());
            spdlog::shutdown();
            return 2;
        }

        SPDLOG_INFO("正式主程序运行中，按Ctrl+C停止");
        auto lifecycle_action = drone::common::HostLifecycleAction::kNone;
        // 日志时间戳取自系统墙钟，NTP step 校时或手动改时会整步跳变（单调时钟不受影响）。
        // 主循环只观测这一差值并记录一条 WARN 解释同一日志文件内的日期跳变。
        auto wall_minus_steady_ms = []() -> long long {
            return std::chrono::duration_cast<std::chrono::milliseconds>(
                       std::chrono::system_clock::now().time_since_epoch())
                       .count() -
                   std::chrono::duration_cast<std::chrono::milliseconds>(
                       std::chrono::steady_clock::now().time_since_epoch())
                       .count();
        };
        long long last_wall_minus_steady_ms = wall_minus_steady_ms();
        while (!g_stop.load(std::memory_order_acquire)) {
            lifecycle_action = application.PendingHostLifecycleAction();
            if (lifecycle_action != drone::common::HostLifecycleAction::kNone) {
                break;
            }
            const long long current_wall_minus_steady_ms = wall_minus_steady_ms();
            long long clock_offset_delta_ms =
                current_wall_minus_steady_ms - last_wall_minus_steady_ms;
            if (clock_offset_delta_ms < 0) {
                clock_offset_delta_ms = -clock_offset_delta_ms;
            }
            if (clock_offset_delta_ms >= kClockJumpWarnThresholdMs) {
                SPDLOG_WARN(
                    "检测到系统时钟跳变: 墙钟-单调时钟偏移 {}ms -> {}ms（本次运行 "
                    "run={}；日志时间戳随系统墙钟变化，请以运行编号区分会话）",
                    last_wall_minus_steady_ms, current_wall_minus_steady_ms,
                    drone::common::CurrentRunIdentifier());
            }
            last_wall_minus_steady_ms = current_wall_minus_steady_ms;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        if (lifecycle_action != drone::common::HostLifecycleAction::kNone) {
            const bool is_shutdown =
                lifecycle_action == drone::common::HostLifecycleAction::kShutdownHost;
            SPDLOG_WARN("正式主程序收到地面站{}指令，等待 {}ms 刷出 65021 回执后有序停止",
                        is_shutdown ? "整机关机" : "重启程序",
                        kLifecycleAckFlushDelay.count());
            std::this_thread::sleep_for(kLifecycleAckFlushDelay);
            application.Stop();
            if (is_shutdown) {
                SPDLOG_WARN("正式主程序已停止，刷新日志后执行系统整机关机（poweroff）");
                SPDLOG_INFO("========== 运行会话结束: run={} ==========",
                            drone::common::CurrentRunIdentifier());
                spdlog::shutdown();
                if (!ExecuteHostPoweroff()) {
                    std::cerr
                        << "正式主程序请求系统关机失败：请确认已运行 "
                           "deploy/install_drone_control.sh 配置免密 poweroff 权限"
                        << std::endl;
                }
                // 返回 0 避免 systemd 在关机过渡或未配置 sudoers 时误拉起新进程。
                return 0;
            }
            SPDLOG_WARN("正式主程序已停止，刷新日志并以退出码 {} 退出以触发服务重启",
                        drone::common::kAppRestartExitCode);
            SPDLOG_INFO("========== 运行会话结束: run={} ==========",
                        drone::common::CurrentRunIdentifier());
            spdlog::shutdown();
            return drone::common::kAppRestartExitCode;
        }

        SPDLOG_INFO("正式主程序收到退出信号: signal={}，开始有序停止",
                    g_stop_signal.load(std::memory_order_acquire));
        application.Stop();
        SPDLOG_INFO("正式主程序已停止，刷新日志后退出");
        SPDLOG_INFO("========== 运行会话结束: run={} ==========",
                    drone::common::CurrentRunIdentifier());
        spdlog::shutdown();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "正式主程序启动失败: " << error.what() << std::endl;
        spdlog::shutdown();
        return 1;
    }
}
