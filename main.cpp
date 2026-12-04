#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <sys/types.h>
#include <unistd.h>

#include <spdlog/spdlog.h>

extern "C" {
#include <libavformat/avformat.h>
}

#include "application/drone_application.h"
#include "common/logger.h"
#include "config/config.h"

namespace {

std::atomic<bool> g_stop{false};
std::atomic<int> g_stop_signal{0};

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
        SPDLOG_INFO("正式主程序加载配置: path={} log_level={}", config_path,
                    spdlog::level::to_string_view(log_level));

        // FFmpeg 网络子系统初始化（RTSP 拉流/推流的前提；Linux 上近似 no-op，
        // 但 FFmpeg 文档要求网络使用前调用；进程退出即回收，无需 deinit）
        (void)avformat_network_init();

        std::signal(SIGINT, OnSignal);
        std::signal(SIGTERM, OnSignal);
        std::signal(SIGHUP, OnSignal);

        drone::application::DroneApplication application(std::move(config));
        if (!application.Start()) {
            SPDLOG_ERROR("正式主程序启动失败：没有可运行模块");
            spdlog::shutdown();
            return 2;
        }

        SPDLOG_INFO("正式主程序运行中，按Ctrl+C停止");
        while (!g_stop.load(std::memory_order_acquire)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        SPDLOG_INFO("正式主程序收到退出信号: signal={}，开始有序停止",
                    g_stop_signal.load(std::memory_order_acquire));
        application.Stop();
        SPDLOG_INFO("正式主程序已停止，刷新日志后退出");
        spdlog::shutdown();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "正式主程序启动失败: " << error.what() << std::endl;
        spdlog::shutdown();
        return 1;
    }
}
