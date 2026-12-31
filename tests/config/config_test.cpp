#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "config/config.h"
#include "config/zone_store.h"
#include "communication/ground_station_link.h"

namespace {

using nlohmann::json;

std::string SourceConfigPath() {
    return std::string(TEST_SOURCE_DIR) + "/config/config.json";
}

json ReadSourceConfig() {
    std::ifstream input(SourceConfigPath());
    EXPECT_TRUE(input.is_open());
    return json::parse(input);
}

json ReadConfigFile(const std::string& path) {
    std::ifstream input(path);
    EXPECT_TRUE(input.is_open()) << path;
    return json::parse(input);
}

void CopyRectifyMatricesBeside(const std::filesystem::path& config_path) {
    // 预置校正矩阵与 config.json 同目录解析；临时配置也要有伴生矩阵文件
    // （仅 enable_stereo_ranging=true 的用例会读取）。
    const auto source = std::filesystem::path(TEST_SOURCE_DIR) / "config" /
                        "stereo_rectify_uvc_1280x720.json";
    if (!std::filesystem::exists(source)) {
        return;
    }
    std::filesystem::copy_file(
        source, config_path.parent_path() / "stereo_rectify_uvc_1280x720.json",
        std::filesystem::copy_options::overwrite_existing);
}

std::filesystem::path WriteTemporaryConfig(json value, const char* name) {
    // 按进程 PID 隔离临时目录，防止 ctest -j 并行执行多个 ConfigTest 进程时
    // 同时读写/删除 /tmp/stereo_rectify_uvc_1280x720.json 产生竞争。
    const auto dir = std::filesystem::temp_directory_path() /
                     ("drone_config_test_" + std::to_string(static_cast<long>(getpid())));
    std::filesystem::create_directories(dir);
    const auto path = dir / name;
    std::ofstream output(path);
    output << value.dump(2);
    output.close();
    CopyRectifyMatricesBeside(path);
    return path;
}

// 按 JSON 路径取期望值；键省略时回退调用方给的 C++ 默认值。
// 生产配置用例用它在 config.json 调参后自动跟随，不再把生产值抄进测试。
const json* FindConfigValue(const json& root,
                            std::initializer_list<const char*> path) {
    const json* current = &root;
    for (const char* key : path) {
        if (!current->is_object()) {
            return nullptr;
        }
        const auto it = current->find(key);
        if (it == current->end()) {
            return nullptr;
        }
        current = &*it;
    }
    return current;
}

template <typename T>
T ConfigValueOr(const json& root, std::initializer_list<const char*> path,
                const T& fallback) {
    const json* value = FindConfigValue(root, path);
    return value != nullptr ? value->get<T>() : fallback;
}

// extends 合并期望：子配置显式给出优先，否则取父配置，最后回退 C++ 默认。
template <typename T>
T ResolvedConfigValueOr(const json& child, const json& parent,
                        std::initializer_list<const char*> path,
                        const T& fallback) {
    if (const json* value = FindConfigValue(child, path)) {
        return value->get<T>();
    }
    return ConfigValueOr<T>(parent, path, fallback);
}

long long ConfigMsOr(const json& root,
                     std::initializer_list<const char*> path,
                     long long fallback) {
    const json* value = FindConfigValue(root, path);
    return value != nullptr ? value->get<long long>() : fallback;
}

// 控制链路节拍单一来源：三个毫秒周期均省略时由 S7 频率四舍五入派生。
long long ControlPeriodMsFromJson(const json& root) {
    const double hz = ConfigValueOr<double>(
        root, {"visual_tracking", "control", "frequency_hz"}, 30.0);
    EXPECT_GT(hz, 0.0);
    return static_cast<long long>(std::llround(1000.0 / hz));
}

long long ExplicitOrControlPeriodMs(
    const json& root, std::initializer_list<const char*> path) {
    if (const json* value = FindConfigValue(root, path)) {
        return value->get<long long>();
    }
    return ControlPeriodMsFromJson(root);
}

long long ResolvedExplicitOrControlPeriodMs(
    const json& child, const json& parent,
    std::initializer_list<const char*> path) {
    if (const json* value = FindConfigValue(child, path)) {
        return value->get<long long>();
    }
    if (const json* value = FindConfigValue(parent, path)) {
        return value->get<long long>();
    }
    const double hz = ResolvedConfigValueOr<double>(
        child, parent, {"visual_tracking", "control", "frequency_hz"}, 30.0);
    EXPECT_GT(hz, 0.0);
    return static_cast<long long>(std::llround(1000.0 / hz));
}

// 与生产实现一致的有效叶子计数：忽略 _comment/extends，数组按一个叶子计。
std::size_t EffectiveJsonLeaves(const json& value) {
    if (!value.is_object()) {
        return 1;
    }
    std::size_t count = 0;
    for (auto it = value.begin(); it != value.end(); ++it) {
        if (it.key() == "_comment" || it.key() == "extends") {
            continue;
        }
        count += EffectiveJsonLeaves(it.value());
    }
    return count;
}

std::vector<std::pair<uint32_t, int32_t>> IntervalRequestsFromJson(
    const json& items) {
    std::vector<std::pair<uint32_t, int32_t>> result;
    for (const auto& item : items) {
        result.emplace_back(item.at("message_id").get<uint32_t>(),
                            item.at("interval_us").get<int32_t>());
    }
    return result;
}

TEST(ConfigTest, LoadsCurrentProductionConfiguration) {
    const auto source = ReadSourceConfig();
    const auto config =
        drone::config::LoadAppConfig(SourceConfigPath(), "/opt/drone");
    const drone::config::AppConfig defaults;

    // 加载来源摘要：入口文件、有效叶子数、指纹（改注释不变，改有效值才变）。
    EXPECT_EQ(config.source_summary.entry_path, SourceConfigPath());
    ASSERT_EQ(config.source_summary.source_files.size(), 1u);
    EXPECT_EQ(config.source_summary.source_files.front(), SourceConfigPath());
    EXPECT_EQ(config.source_summary.merged_leaf_key_count,
              EffectiveJsonLeaves(source));
    EXPECT_EQ(config.source_summary.merged_fingerprint.size(), 16u);

    // runtime 开关以 JSON 为准（省略时用结构体默认）；只断言依赖约束，不锁死开关值。
    EXPECT_EQ(config.runtime.enable_video,
              ConfigValueOr<bool>(source, {"runtime", "enable_video"},
                                  defaults.runtime.enable_video));
    EXPECT_EQ(config.runtime.enable_px4,
              ConfigValueOr<bool>(source, {"runtime", "enable_px4"},
                                  defaults.runtime.enable_px4));
    EXPECT_EQ(config.runtime.enable_ground_station,
              ConfigValueOr<bool>(source, {"runtime", "enable_ground_station"},
                                  defaults.runtime.enable_ground_station));
    EXPECT_EQ(config.runtime.enable_target_estimator,
              ConfigValueOr<bool>(source, {"runtime", "enable_target_estimator"},
                                  defaults.runtime.enable_target_estimator));
    EXPECT_EQ(config.runtime.enable_visual_monitor,
              ConfigValueOr<bool>(source, {"runtime", "enable_visual_monitor"},
                                  defaults.runtime.enable_visual_monitor));
    // 已删除的旧开关不得重新出现在生产配置中；显式出现会 fail-fast（见旧键用例）。
    EXPECT_FALSE(source.at("runtime").contains("enable_visual_tracking"));
    EXPECT_EQ(config.runtime.enable_stereo_ranging,
              ConfigValueOr<bool>(source, {"runtime", "enable_stereo_ranging"},
                                  defaults.runtime.enable_stereo_ranging));
    EXPECT_EQ(config.runtime.enable_visual_position_fusion,
              ConfigValueOr<bool>(source,
                                  {"runtime", "enable_visual_position_fusion"},
                                  defaults.runtime.enable_visual_position_fusion));
    EXPECT_EQ(config.runtime.enable_control,
              ConfigValueOr<bool>(source, {"runtime", "enable_control"},
                                  defaults.runtime.enable_control));
    if (config.runtime.enable_control) {
        EXPECT_TRUE(config.runtime.enable_px4);
        EXPECT_TRUE(config.runtime.enable_ground_station);
    }
    if (config.runtime.enable_ground_station) {
        EXPECT_TRUE(config.runtime.enable_px4);
    }
    if (config.runtime.enable_stereo_ranging) {
        EXPECT_TRUE(config.runtime.enable_video);
        EXPECT_EQ(config.video_source.camera_source, "uvc");
        EXPECT_TRUE(config.video_source.stereo_split);
        EXPECT_TRUE(config.runtime.enable_visual_monitor);
    }
    if (config.runtime.enable_visual_position_fusion) {
        EXPECT_TRUE(config.runtime.enable_target_estimator);
        EXPECT_TRUE(config.runtime.enable_stereo_ranging);
        EXPECT_TRUE(config.runtime.enable_px4);
    }

    // 安全红线：仓库默认配置不得开启自动拦截或地面站直控发射。
    EXPECT_FALSE(config.actuator.gcs_fire_enabled);
    EXPECT_FALSE(config.interception.enabled);

    // 日志。
    EXPECT_EQ(config.log.directory,
              ConfigValueOr<std::string>(source, {"log", "dir"},
                                         defaults.log.directory));
    EXPECT_EQ(config.log.level,
              ConfigValueOr<std::string>(source, {"log", "level"},
                                         defaults.log.level));
    EXPECT_EQ(config.log.visual_csv_enabled,
              ConfigValueOr<bool>(source, {"log", "visual_csv_enabled"},
                                  defaults.log.visual_csv_enabled));

    // PX4：调参/串口值直接对照 JSON；省略时回退结构体默认。
    EXPECT_EQ(config.px4.transport,
              ConfigValueOr<std::string>(source, {"px4", "transport"},
                                         defaults.px4.transport));
    EXPECT_EQ(config.px4.setpoint_send_interval.count(),
              ExplicitOrControlPeriodMs(source,
                                        {"px4", "setpoint_send_interval_ms"}));
    EXPECT_EQ(config.px4.state_publish_interval.count(),
              ConfigMsOr(source, {"px4", "state_publish_interval_ms"},
                         defaults.px4.state_publish_interval.count()));
    EXPECT_EQ(config.px4.serial.device,
              ConfigValueOr<std::string>(source, {"px4", "serial", "device"},
                                         defaults.px4.serial.device));
    EXPECT_EQ(config.px4.serial.baud_rate,
              ConfigValueOr<int>(source, {"px4", "serial", "baud_rate"},
                                 defaults.px4.serial.baud_rate));
    EXPECT_EQ(config.px4.serial.read_timeout.count(),
              ConfigMsOr(source, {"px4", "serial", "read_timeout_ms"},
                         defaults.px4.serial.read_timeout.count()));

    ASSERT_TRUE(source.contains("px4"));
    const auto& px4_json = source.at("px4");
    if (px4_json.contains("one_shot_message_requests")) {
        const auto expected = px4_json.at("one_shot_message_requests")
                                  .get<std::vector<uint32_t>>();
        EXPECT_EQ(config.px4.one_shot_message_requests, expected);
    } else {
        EXPECT_EQ(config.px4.one_shot_message_requests,
                  drone::communication::DefaultPx4OneShotMessageRequests());
    }
    if (px4_json.contains("message_interval_requests")) {
        const auto& items = px4_json.at("message_interval_requests");
        const auto expected = IntervalRequestsFromJson(items);
        ASSERT_EQ(config.px4.message_interval_requests.size(), expected.size());
        for (std::size_t i = 0; i < expected.size(); ++i) {
            EXPECT_EQ(config.px4.message_interval_requests[i].message_id,
                      expected[i].first);
            EXPECT_EQ(config.px4.message_interval_requests[i].interval_us,
                      expected[i].second);
        }
        // 20ms（30/32）与 50ms（132）项的间隔必须与 JSON 完全一致，
        // 防止改 JSON 后解析器仍用旧兜底表。
        for (const uint32_t id : {30U, 32U, 132U}) {
            const auto expected_item = std::find_if(
                items.begin(), items.end(), [id](const json& item) {
                    return item.at("message_id").get<uint32_t>() == id;
                });
            const auto actual = std::find_if(
                config.px4.message_interval_requests.begin(),
                config.px4.message_interval_requests.end(),
                [id](const auto& item) { return item.message_id == id; });
            if (expected_item == items.end()) {
                continue;
            }
            ASSERT_NE(actual, config.px4.message_interval_requests.end());
            EXPECT_EQ(actual->interval_us,
                      expected_item->at("interval_us").get<int32_t>());
        }
    } else {
        const auto& expected =
            drone::communication::DefaultPx4MessageIntervalRequests();
        ASSERT_EQ(config.px4.message_interval_requests.size(), expected.size());
        for (std::size_t i = 0; i < expected.size(); ++i) {
            EXPECT_EQ(config.px4.message_interval_requests[i].message_id,
                      expected[i].message_id);
            EXPECT_EQ(config.px4.message_interval_requests[i].interval_us,
                      expected[i].interval_us);
        }
    }

    // 地面站：身份键必填，必须与 JSON 完全一致；串口/周期省略时取结构体默认。
    ASSERT_TRUE(source.contains("ground_station"));
    const auto& ground = source.at("ground_station");
    EXPECT_EQ(config.ground_station.aircraft_system_id,
              ground.at("aircraft_system_id").get<int>());
    EXPECT_EQ(config.ground_station.aircraft_component_id,
              ground.at("aircraft_component_id").get<int>());
    EXPECT_EQ(config.ground_station.aircraft_type,
              ground.at("aircraft_type").get<std::string>());
    EXPECT_EQ(config.ground_station.aircraft_number,
              ground.at("aircraft_number").get<int>());
    EXPECT_EQ(config.ground_station.callsign,
              ground.at("callsign").get<std::string>());
    EXPECT_EQ(config.ground_station.serial.device,
              ConfigValueOr<std::string>(source,
                                         {"ground_station", "serial", "device"},
                                         defaults.ground_station.serial.device));
    EXPECT_EQ(config.ground_station.serial.baud_rate,
              ConfigValueOr<int>(source,
                                 {"ground_station", "serial", "baud_rate"},
                                 defaults.ground_station.serial.baud_rate));
    EXPECT_EQ(config.ground_station.gps_send_interval.count(),
              ConfigMsOr(source, {"ground_station", "send_interval_ms", "gps"},
                         defaults.ground_station.gps_send_interval.count()));
    EXPECT_EQ(config.ground_station.home_send_interval.count(),
              ConfigMsOr(source, {"ground_station", "send_interval_ms", "home"},
                         defaults.ground_station.home_send_interval.count()));
    EXPECT_EQ(config.ground_station.tx_frame_min_gap.count(),
              ConfigMsOr(source, {"ground_station", "tx_frame_min_gap_ms"},
                         defaults.ground_station.tx_frame_min_gap.count()));
    EXPECT_EQ(config.ground_station.fence_report_frame_gap.count(),
              ConfigMsOr(source,
                         {"ground_station", "fence_report_frame_gap_ms"},
                         defaults.ground_station.fence_report_frame_gap.count()));

    // 视频/编码：源参数从 JSON 读取；UVC+拆分时分辨率/帧率由单一真源派生。
    EXPECT_EQ(config.video_source.camera_source,
              ConfigValueOr<std::string>(source, {"video", "camera_source"},
                                         defaults.video_source.camera_source));
    EXPECT_EQ(config.video_source.stereo_split,
              ConfigValueOr<bool>(source, {"video", "stereo_split"},
                                  defaults.video_source.stereo_split));
    EXPECT_EQ(config.uvc_camera.device,
              ConfigValueOr<std::string>(source, {"video", "uvc_device"},
                                         defaults.uvc_camera.device));
    EXPECT_EQ(config.uvc_camera.width,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"video", "uvc_width"},
                  static_cast<int>(defaults.uvc_camera.width))));
    EXPECT_EQ(config.uvc_camera.height,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"video", "uvc_height"},
                  static_cast<int>(defaults.uvc_camera.height))));
    EXPECT_EQ(config.uvc_camera.fps,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"video", "uvc_fps"},
                  static_cast<int>(defaults.uvc_camera.fps))));
    EXPECT_EQ(config.decoder.prefer_rga_dma_transfer,
              ConfigValueOr<bool>(source,
                                  {"video", "prefer_rga_dma_transfer"},
                                  defaults.decoder.prefer_rga_dma_transfer));
    EXPECT_EQ(config.stereo_splitter.prefer_rga,
              ConfigValueOr<bool>(
                  source, {"video", "stereo_crop_prefer_rga"},
                  defaults.stereo_splitter.prefer_rga));
    if (config.video_source.camera_source == "uvc") {
        EXPECT_EQ(config.stereo_splitter.width, config.uvc_camera.width);
        EXPECT_EQ(config.stereo_splitter.height, config.uvc_camera.height);
        EXPECT_EQ(config.decoder.width, config.uvc_camera.width);
        EXPECT_EQ(config.decoder.height, config.uvc_camera.height);
        if (config.video_source.stereo_split &&
            FindConfigValue(source, {"video", "width"}) == nullptr) {
            EXPECT_EQ(config.video_sender.encode.width,
                      config.uvc_camera.width / 2U);
        }
        if (FindConfigValue(source, {"video", "height"}) == nullptr) {
            EXPECT_EQ(config.video_sender.encode.height,
                      config.uvc_camera.height);
        }
        if (FindConfigValue(source, {"video", "fps"}) == nullptr) {
            EXPECT_EQ(static_cast<uint32_t>(config.video_sender.encode.fps),
                      config.uvc_camera.fps);
        }
    }
    EXPECT_FLOAT_EQ(config.yolo.conf_threshold,
                    ConfigValueOr<float>(source, {"yolo", "conf_threshold"},
                                         defaults.yolo.conf_threshold));
    EXPECT_EQ(config.yolo.input_queue_capacity,
              static_cast<std::size_t>(ConfigValueOr<int>(
                  source, {"yolo", "input_queue_capacity"},
                  static_cast<int>(defaults.yolo.input_queue_capacity))));
    EXPECT_EQ(config.yolo.npu_core_mode,
              ConfigValueOr<std::string>(source, {"yolo", "npu_core_mode"},
                                         defaults.yolo.npu_core_mode));
    if (FindConfigValue(source, {"yolo", "model_path"}) != nullptr) {
        EXPECT_EQ(config.yolo.model_path,
                  "/opt/drone/" +
                      ConfigValueOr<std::string>(source, {"yolo", "model_path"},
                                                 defaults.yolo.model_path));
    }

    // 控制器/估计器/视觉跟踪关键节拍与调参：直接对照 JSON（省略回退结构体默认）。
    EXPECT_EQ(config.controller.period.count(),
              ExplicitOrControlPeriodMs(source, {"controller", "period_ms"}));
    EXPECT_DOUBLE_EQ(config.controller.max_speed_mps,
                     ConfigValueOr<double>(source, {"controller", "max_speed_mps"},
                                           defaults.controller.max_speed_mps));
    EXPECT_EQ(config.target_estimator.publish_interval.count(),
              ExplicitOrControlPeriodMs(
                  source, {"target_estimator", "publish_interval_ms"}));
    EXPECT_DOUBLE_EQ(
        config.target_estimator.visual.max_innovation_m,
        ConfigValueOr<double>(source,
                              {"target_estimator", "visual", "max_innovation_m"},
                              defaults.target_estimator.visual.max_innovation_m));
    EXPECT_EQ(config.target_estimator.visual.innovation_max_age_ms.count(),
              ConfigMsOr(source,
                         {"target_estimator", "visual", "innovation_max_age_ms"},
                         defaults.target_estimator.visual.innovation_max_age_ms
                             .count()));
    EXPECT_DOUBLE_EQ(
        config.target_estimator.visual.mount.yaw_deg,
        ConfigValueOr<double>(source,
                              {"target_estimator", "visual", "mount_yaw_deg"},
                              defaults.target_estimator.visual.mount.yaw_deg));
    EXPECT_DOUBLE_EQ(
        config.target_estimator.visual.mount.y_m,
        ConfigValueOr<double>(source,
                              {"target_estimator", "visual", "mount_y_m"},
                              defaults.target_estimator.visual.mount.y_m));
    EXPECT_DOUBLE_EQ(config.visual_tracking.control.frequency_hz,
                     ConfigValueOr<double>(
                         source, {"visual_tracking", "control", "frequency_hz"},
                         defaults.visual_tracking.control.frequency_hz));
    EXPECT_EQ(config.visual_tracking.relative_estimator.max_coast_ms,
              ConfigMsOr(source,
                         {"visual_tracking", "relative_estimator", "max_coast_ms"},
                         defaults.visual_tracking.relative_estimator.max_coast_ms));
    EXPECT_EQ(
        config.visual_tracking.relative_estimator.max_range_coast_ms,
        ConfigMsOr(
            source,
            {"visual_tracking", "relative_estimator", "max_range_coast_ms"},
            defaults.visual_tracking.relative_estimator.max_range_coast_ms));
    EXPECT_EQ(
        config.visual_tracking.relative_estimator.range_bind_wait_ms,
        ConfigMsOr(
            source,
            {"visual_tracking", "relative_estimator", "range_bind_wait_ms"},
            defaults.visual_tracking.relative_estimator.range_bind_wait_ms));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.max_position_std_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "max_position_std_m"},
            defaults.visual_tracking.relative_estimator.max_position_std_m));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.max_forward_std_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "max_forward_std_m"},
            defaults.visual_tracking.relative_estimator.max_forward_std_m));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.max_velocity_std_mps,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "max_velocity_std_mps"},
            defaults.visual_tracking.relative_estimator.max_velocity_std_mps));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.process_accel_std_mps2,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator",
             "process_accel_std_mps2"},
            defaults.visual_tracking.relative_estimator.process_accel_std_mps2));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.los_angle_std_rad,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "los_angle_std_rad"},
            defaults.visual_tracking.relative_estimator.los_angle_std_rad));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.range_sigma_floor_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "range_sigma_floor_m"},
            defaults.visual_tracking.relative_estimator.range_sigma_floor_m));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.range_sigma_ratio,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "range_sigma_ratio"},
            defaults.visual_tracking.relative_estimator.range_sigma_ratio));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.measurement_gate_chi2,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator",
             "measurement_gate_chi2"},
            defaults.visual_tracking.relative_estimator.measurement_gate_chi2));
    EXPECT_EQ(
        config.visual_tracking.relative_estimator.init_confirm_frames,
        ConfigValueOr<int>(
            source,
            {"visual_tracking", "relative_estimator", "init_confirm_frames"},
            defaults.visual_tracking.relative_estimator.init_confirm_frames));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.init_max_step_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "init_max_step_m"},
            defaults.visual_tracking.relative_estimator.init_max_step_m));
    EXPECT_EQ(
        config.visual_tracking.relative_estimator.reset_confirm_frames,
        ConfigValueOr<int>(
            source,
            {"visual_tracking", "relative_estimator", "reset_confirm_frames"},
            defaults.visual_tracking.relative_estimator.reset_confirm_frames));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.reset_max_step_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "reset_max_step_m"},
            defaults.visual_tracking.relative_estimator.reset_max_step_m));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.min_range_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "min_range_m"},
            defaults.visual_tracking.relative_estimator.min_range_m));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.max_range_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "max_range_m"},
            defaults.visual_tracking.relative_estimator.max_range_m));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.min_forward_m,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator", "min_forward_m"},
            defaults.visual_tracking.relative_estimator.min_forward_m));
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.max_target_speed_mps,
        ConfigValueOr<double>(
            source,
            {"visual_tracking", "relative_estimator",
             "max_target_speed_mps"},
            defaults.visual_tracking.relative_estimator.max_target_speed_mps));
    EXPECT_EQ(config.visual_tracking.feedforward.enabled,
              ConfigValueOr<bool>(
                  source, {"visual_tracking", "feedforward", "enabled"},
                  defaults.visual_tracking.feedforward.enabled));
    EXPECT_DOUBLE_EQ(config.visual_tracking.heading.gain,
                     ConfigValueOr<double>(
                         source, {"visual_tracking", "heading", "gain"},
                         defaults.visual_tracking.heading.gain));
    EXPECT_DOUBLE_EQ(config.visual_tracking.heading.yaw_rate_limit_dps,
                     ConfigValueOr<double>(
                         source,
                         {"visual_tracking", "heading", "yaw_rate_limit_dps"},
                         defaults.visual_tracking.heading.yaw_rate_limit_dps));
    EXPECT_DOUBLE_EQ(config.visual_tracking.distance.kp,
                     ConfigValueOr<double>(
                         source, {"visual_tracking", "distance", "kp"},
                         defaults.visual_tracking.distance.kp));
    EXPECT_DOUBLE_EQ(config.visual_tracking.distance.ki,
                     ConfigValueOr<double>(
                         source, {"visual_tracking", "distance", "ki"},
                         defaults.visual_tracking.distance.ki));
    EXPECT_DOUBLE_EQ(config.visual_tracking.distance.kd,
                     ConfigValueOr<double>(
                         source, {"visual_tracking", "distance", "kd"},
                         defaults.visual_tracking.distance.kd));
    // 派生关系：显式配置 camera 时以 JSON 为准，否则从校正矩阵基准目 K_ref 派生。
    if (config.runtime.enable_stereo_ranging) {
        ASSERT_GT(config.stereo_rectify.fxb_m_px, 0.0);
        if (FindConfigValue(source, {"visual_tracking", "camera"}) == nullptr) {
            EXPECT_DOUBLE_EQ(config.visual_tracking.camera.fx_px,
                             config.stereo_rectify.k_ref[0]);
            EXPECT_DOUBLE_EQ(config.visual_tracking.camera.fy_px,
                             config.stereo_rectify.k_ref[4]);
            EXPECT_DOUBLE_EQ(config.visual_tracking.camera.cx_px,
                             config.stereo_rectify.k_ref[2]);
            EXPECT_DOUBLE_EQ(config.visual_tracking.camera.cy_px,
                             config.stereo_rectify.k_ref[5]);
            EXPECT_EQ(static_cast<int>(config.visual_tracking.camera.image_width),
                      config.stereo_rectify.view_width);
            EXPECT_EQ(static_cast<int>(config.visual_tracking.camera.image_height),
                      config.stereo_rectify.view_height);
        }
    }
    if (config.runtime.enable_visual_position_fusion) {
        EXPECT_TRUE(config.target_estimator.visual.enabled);
        EXPECT_DOUBLE_EQ(config.target_estimator.visual.fxb_m_px,
                         config.stereo_rectify.fxb_m_px);
    }
}

TEST(ConfigTest, Px4OmittedFieldsFallBackToComponentDefaults) {
    // 旧配置省略键兼容：PX4 串口/流表回退 px4_link.h 的组件默认；
    // setpoint 周期跟随 S7 控制频率派生（不再复制固定 33ms）。
    json value = ReadSourceConfig();
    ASSERT_TRUE(value.contains("px4"));
    value["px4"].erase("serial");
    value["px4"].erase("setpoint_send_interval_ms");
    value["px4"].erase("state_publish_interval_ms");
    value["px4"].erase("one_shot_message_requests");
    value["px4"].erase("message_interval_requests");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_px4_defaults.json");
    const auto config =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const drone::communication::Px4LinkConfig defaults;
    EXPECT_EQ(config.px4.serial.device, defaults.serial.device);
    EXPECT_EQ(config.px4.serial.baud_rate, defaults.serial.baud_rate);
    EXPECT_EQ(config.px4.serial.read_timeout, defaults.serial.read_timeout);
    EXPECT_EQ(config.px4.serial.write_timeout, defaults.serial.write_timeout);
    EXPECT_EQ(config.px4.setpoint_send_interval.count(),
              ControlPeriodMsFromJson(value));
    EXPECT_EQ(defaults.setpoint_send_interval.count(), 40);  // 直接构造兜底
    EXPECT_EQ(config.px4.state_publish_interval,
              defaults.state_publish_interval);
    EXPECT_EQ(config.px4.one_shot_message_requests,
              drone::communication::DefaultPx4OneShotMessageRequests());
    const auto& expected_intervals =
        drone::communication::DefaultPx4MessageIntervalRequests();
    ASSERT_EQ(config.px4.message_interval_requests.size(),
              expected_intervals.size());
    for (std::size_t i = 0; i < expected_intervals.size(); ++i) {
        EXPECT_EQ(config.px4.message_interval_requests[i].message_id,
                  expected_intervals[i].message_id);
        EXPECT_EQ(config.px4.message_interval_requests[i].interval_us,
                  expected_intervals[i].interval_us);
    }
    std::filesystem::remove(path);
}

TEST(ConfigTest, ControlCadenceDerivesFromS7FrequencyWithExplicitOverride) {
    // 单一节拍源：只改 S7 频率，控制器/估计器/PX4 setpoint 三个周期自动跟随。
    json value = ReadSourceConfig();
    ASSERT_TRUE(value.contains("visual_tracking"));
    value["visual_tracking"]["control"]["frequency_hz"] = 20.0;
    value["controller"].erase("period_ms");
    value["px4"].erase("setpoint_send_interval_ms");
    value["target_estimator"].erase("publish_interval_ms");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_cadence_20hz.json");
    const auto config =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.controller.period.count(), 50);
    EXPECT_EQ(config.target_estimator.publish_interval.count(), 50);
    EXPECT_EQ(config.px4.setpoint_send_interval.count(), 50);
    EXPECT_EQ(drone::config::LoadPx4LinkConfig(path.string())
                  .setpoint_send_interval.count(),
              50);
    std::filesystem::remove(path);

    // 显式实验覆写仍优先，且不影响其余两个派生值。
    value["controller"]["period_ms"] = 45;
    const auto override_path =
        WriteTemporaryConfig(value, "drone_config_cadence_override.json");
    const auto overridden =
        drone::config::LoadAppConfig(override_path.string(), "/opt/drone");
    EXPECT_EQ(overridden.controller.period.count(), 45);
    EXPECT_EQ(overridden.target_estimator.publish_interval.count(), 50);
    EXPECT_EQ(overridden.px4.setpoint_send_interval.count(), 50);
    std::filesystem::remove(override_path);
}

TEST(ConfigTest, Px4ParameterTimingParsesAndRejectsNonPositive) {
    // 这两个键此前只在结构体里存在、JSON 写了会被静默忽略；现补齐解析，
    // 避免“改了配置却不生效”的 shadow config。
    json value = ReadSourceConfig();
    value["px4"]["parameter_request_interval_ms"] = 750;
    value["px4"]["parameter_timeout_ms"] = 3000;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_px4_parameter_timing.json");
    const auto config =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.px4.parameter_request_interval.count(), 750);
    EXPECT_EQ(config.px4.parameter_timeout.count(), 3000);
    std::filesystem::remove(path);

    value["px4"]["parameter_timeout_ms"] = 0;
    const auto invalid_path =
        WriteTemporaryConfig(value, "drone_config_px4_parameter_timeout_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(invalid_path.string(),
                                                   "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(invalid_path);
}

TEST(ConfigTest, DefaultsVisualTrackingWhenSectionMissing) {
    json value = ReadSourceConfig();
    value.erase("visual_tracking");
    const auto path = WriteTemporaryConfig(value, "drone_config_vt_default.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    // 段缺席且启用双目测距时：camera 从校正矩阵基准目 K_ref 派生，其余回退默认值
    EXPECT_NEAR(config.visual_tracking.camera.fx_px, 1006.59, 0.01);
    EXPECT_NEAR(config.visual_tracking.camera.cy_px, 526.70, 0.01);
    EXPECT_EQ(config.visual_tracking.heading.mode,
              drone::control::HeadingMode::kRate);
    EXPECT_DOUBLE_EQ(config.visual_tracking.control.frequency_hz, 30.0);
    // 段缺席必须回退纯 P（积分为 0）——既有配置/回滚路径不得被新积分改变行为
    EXPECT_DOUBLE_EQ(config.visual_tracking.heading.integral_gain, 0.0);
    EXPECT_DOUBLE_EQ(config.visual_tracking.heading.integral_limit, 0.0);
    EXPECT_DOUBLE_EQ(config.visual_tracking.vertical.integral_gain, 0.0);
    EXPECT_DOUBLE_EQ(config.visual_tracking.vertical.integral_limit, 0.0);
    // 段缺席回退保守默认：前馈关闭，相对估计器回退结构体默认。
    const drone::config::AppConfig defaults;
    EXPECT_FALSE(config.visual_tracking.feedforward.enabled);
    EXPECT_EQ(config.visual_tracking.relative_estimator.max_coast_ms,
              defaults.visual_tracking.relative_estimator.max_coast_ms);
    EXPECT_EQ(config.visual_tracking.relative_estimator.max_range_coast_ms,
              defaults.visual_tracking.relative_estimator.max_range_coast_ms);
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.max_position_std_m,
        defaults.visual_tracking.relative_estimator.max_position_std_m);
    EXPECT_DOUBLE_EQ(
        config.visual_tracking.relative_estimator.measurement_gate_chi2,
        defaults.visual_tracking.relative_estimator.measurement_gate_chi2);
    EXPECT_EQ(config.visual_tracking.relative_estimator.init_confirm_frames,
              defaults.visual_tracking.relative_estimator.init_confirm_frames);
    EXPECT_EQ(config.visual_tracking.relative_estimator.reset_confirm_frames,
              defaults.visual_tracking.relative_estimator.reset_confirm_frames);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidVisualTrackingHeadingMode) {
    json value = ReadSourceConfig();
    value["visual_tracking"]["heading"]["mode"] = "invalid";
    const auto path = WriteTemporaryConfig(value, "drone_config_vt_mode_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ParsesVisualTrackingRelativeEstimator) {
    // 相对估计器字段显式覆写；整数字段接受整值浮点，浮点字段接受 JSON 整数。
    json value = ReadSourceConfig();
    auto& rel = value["visual_tracking"]["relative_estimator"];
    rel["max_coast_ms"] = 180;
    rel["max_range_coast_ms"] = 120.0;
    rel["max_position_std_m"] = 1;
    rel["max_forward_std_m"] = 0.4;
    rel["max_velocity_std_mps"] = 0.8;
    rel["process_accel_std_mps2"] = 6.5;
    rel["los_angle_std_rad"] = 0.008;
    rel["range_sigma_floor_m"] = 0.04;
    rel["range_sigma_ratio"] = 0.015;
    rel["measurement_gate_chi2"] = 11.345;
    rel["init_confirm_frames"] = 2;
    rel["init_max_step_m"] = 0.6;
    rel["reset_confirm_frames"] = 5.0;
    rel["reset_max_step_m"] = 0.9;
    rel["min_range_m"] = 0.25;
    rel["max_range_m"] = 18.0;
    rel["min_forward_m"] = 0.15;
    rel["max_target_speed_mps"] = 18.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_vt_relative_parse.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const auto& parsed = config.visual_tracking.relative_estimator;
    EXPECT_EQ(parsed.max_coast_ms, 180);
    EXPECT_EQ(parsed.max_range_coast_ms, 120);
    EXPECT_DOUBLE_EQ(parsed.max_position_std_m, 1.0);
    EXPECT_DOUBLE_EQ(parsed.max_forward_std_m, 0.4);
    EXPECT_DOUBLE_EQ(parsed.max_velocity_std_mps, 0.8);
    EXPECT_DOUBLE_EQ(parsed.process_accel_std_mps2, 6.5);
    EXPECT_DOUBLE_EQ(parsed.los_angle_std_rad, 0.008);
    EXPECT_DOUBLE_EQ(parsed.range_sigma_floor_m, 0.04);
    EXPECT_DOUBLE_EQ(parsed.range_sigma_ratio, 0.015);
    EXPECT_DOUBLE_EQ(parsed.measurement_gate_chi2, 11.345);
    EXPECT_EQ(parsed.init_confirm_frames, 2);
    EXPECT_DOUBLE_EQ(parsed.init_max_step_m, 0.6);
    EXPECT_EQ(parsed.reset_confirm_frames, 5);
    EXPECT_DOUBLE_EQ(parsed.reset_max_step_m, 0.9);
    EXPECT_DOUBLE_EQ(parsed.min_range_m, 0.25);
    EXPECT_DOUBLE_EQ(parsed.max_range_m, 18.0);
    EXPECT_DOUBLE_EQ(parsed.min_forward_m, 0.15);
    EXPECT_DOUBLE_EQ(parsed.max_target_speed_mps, 18.0);
    std::filesystem::remove(path);
}

TEST(ConfigTest, VisualTrackingRelativeEstimatorFallsBackToDefaults) {
    const drone::config::AppConfig defaults;
    const auto& expected = defaults.visual_tracking.relative_estimator;

    // 整组省略：全部字段回退结构体默认。
    json value = ReadSourceConfig();
    value["visual_tracking"].erase("relative_estimator");
    auto path = WriteTemporaryConfig(
        value, "drone_config_vt_relative_defaults.json");
    auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const auto& parsed = config.visual_tracking.relative_estimator;
    EXPECT_EQ(parsed.max_coast_ms, expected.max_coast_ms);
    EXPECT_EQ(parsed.max_range_coast_ms, expected.max_range_coast_ms);
    EXPECT_DOUBLE_EQ(parsed.max_position_std_m, expected.max_position_std_m);
    EXPECT_DOUBLE_EQ(parsed.max_forward_std_m, expected.max_forward_std_m);
    EXPECT_DOUBLE_EQ(parsed.max_velocity_std_mps,
                     expected.max_velocity_std_mps);
    EXPECT_DOUBLE_EQ(parsed.process_accel_std_mps2,
                     expected.process_accel_std_mps2);
    EXPECT_DOUBLE_EQ(parsed.los_angle_std_rad, expected.los_angle_std_rad);
    EXPECT_DOUBLE_EQ(parsed.range_sigma_floor_m, expected.range_sigma_floor_m);
    EXPECT_DOUBLE_EQ(parsed.range_sigma_ratio, expected.range_sigma_ratio);
    EXPECT_DOUBLE_EQ(parsed.measurement_gate_chi2,
                     expected.measurement_gate_chi2);
    EXPECT_EQ(parsed.init_confirm_frames, expected.init_confirm_frames);
    EXPECT_DOUBLE_EQ(parsed.init_max_step_m, expected.init_max_step_m);
    EXPECT_EQ(parsed.reset_confirm_frames, expected.reset_confirm_frames);
    EXPECT_DOUBLE_EQ(parsed.reset_max_step_m, expected.reset_max_step_m);
    EXPECT_DOUBLE_EQ(parsed.min_range_m, expected.min_range_m);
    EXPECT_DOUBLE_EQ(parsed.max_range_m, expected.max_range_m);
    EXPECT_DOUBLE_EQ(parsed.min_forward_m, expected.min_forward_m);
    EXPECT_DOUBLE_EQ(parsed.max_target_speed_mps, expected.max_target_speed_mps);
    std::filesystem::remove(path);

    // 部分覆写：只给出的键生效，未给出的逐项回退默认。
    json partial = ReadSourceConfig();
    partial["visual_tracking"]["relative_estimator"] = {{"max_coast_ms", 300}};
    path = WriteTemporaryConfig(partial,
                                "drone_config_vt_relative_partial.json");
    config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const auto& overridden = config.visual_tracking.relative_estimator;
    EXPECT_EQ(overridden.max_coast_ms, 300);
    EXPECT_EQ(overridden.max_range_coast_ms, expected.max_range_coast_ms);
    EXPECT_DOUBLE_EQ(overridden.max_position_std_m,
                     expected.max_position_std_m);
    EXPECT_DOUBLE_EQ(overridden.max_velocity_std_mps,
                     expected.max_velocity_std_mps);
    EXPECT_EQ(overridden.init_confirm_frames, expected.init_confirm_frames);
    EXPECT_DOUBLE_EQ(overridden.min_range_m, expected.min_range_m);
    EXPECT_DOUBLE_EQ(overridden.max_target_speed_mps,
                     expected.max_target_speed_mps);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidVisualTrackingRelativeEstimator) {
    const auto expect_rejected = [](json value, const char* name) {
        const auto path = WriteTemporaryConfig(std::move(value), name);
        EXPECT_THROW(
            (void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
            std::invalid_argument);
        std::filesystem::remove(path);
    };

    // 14 个浮点字段：负数与 0 均拒绝。
    for (const char* key : {
             "max_position_std_m", "max_forward_std_m", "max_velocity_std_mps",
             "process_accel_std_mps2", "los_angle_std_rad",
             "range_sigma_floor_m", "range_sigma_ratio",
             "measurement_gate_chi2", "init_max_step_m", "reset_max_step_m",
             "min_range_m", "max_range_m", "min_forward_m",
             "max_target_speed_mps"}) {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"][key] = -0.1;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_bad_negative.json");
    }
    for (const char* key : {"max_position_std_m", "max_velocity_std_mps",
                            "measurement_gate_chi2", "min_range_m",
                            "max_range_m"}) {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"][key] = 0.0;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_bad_zero.json");
    }

    // 4 个整数字段：负数拒绝；confirm frames 下限（init>=1、reset>=2）。
    for (const char* key : {"max_coast_ms", "max_range_coast_ms",
                            "init_confirm_frames", "reset_confirm_frames"}) {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"][key] = -1;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_bad_int.json");
    }
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"]["init_confirm_frames"] = 0;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_bad_init.json");
    }
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"]["reset_confirm_frames"] = 1;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_bad_reset.json");
    }
    // 整数字段不接受非整值浮点（避免静默截断）。
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"]["max_coast_ms"] = 250.5;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_fractional.json");
    }
    // 距离合法域方向反转 / 上下限相等。
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"]["min_range_m"] = 20.0;
        value["visual_tracking"]["relative_estimator"]["max_range_m"] = 0.3;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_bad_range.json");
    }
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"]["min_range_m"] = 5.0;
        value["visual_tracking"]["relative_estimator"]["max_range_m"] = 5.0;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_equal_range.json");
    }
    // 距离 Coast 上限不得超过位置 Coast 上限。
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"]["max_coast_ms"] = 200;
        value["visual_tracking"]["relative_estimator"]["max_range_coast_ms"] =
            250;
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_bad_coast.json");
    }
    // 分组必须是 JSON 对象。
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["relative_estimator"] = "legacy";
        expect_rejected(std::move(value),
                        "drone_config_vt_relative_not_object.json");
    }
}

TEST(ConfigTest, RejectsRemovedVisualTrackingLegacyKeys) {
    // 旧 prediction/input_filter 组、control 旧像素预测/前馈三键与 distance
    // no_distance_* 全部 fail-fast，避免旧配置被静默忽略。
    const auto expect_rejected = [](json value, const char* name) {
        const auto path = WriteTemporaryConfig(std::move(value), name);
        EXPECT_THROW(
            (void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
            std::invalid_argument);
        std::filesystem::remove(path);
    };
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["prediction"] = {{"enabled", true}};
        expect_rejected(std::move(value),
                        "drone_config_vt_legacy_prediction.json");
    }
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["input_filter"] = {{"enabled", true}};
        expect_rejected(std::move(value),
                        "drone_config_vt_legacy_input_filter.json");
    }
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["shadow"] = {{"frequency_hz", 20.0}};
        expect_rejected(std::move(value),
                        "drone_config_vt_legacy_shadow.json");
    }
    for (const char* key : {"prediction_lead_frames",
                            "velocity_feedforward_gain", "visual_fps_hz"}) {
        json value = ReadSourceConfig();
        value["visual_tracking"]["control"][key] = 1.0;
        expect_rejected(std::move(value),
                        "drone_config_vt_legacy_control_key.json");
    }
    for (const char* key : {"no_distance_action",
                            "no_distance_approach_limit_mps",
                            "no_distance_exit_grace_ms"}) {
        json value = ReadSourceConfig();
        value["visual_tracking"]["distance"][key] = 1;
        expect_rejected(std::move(value),
                        "drone_config_vt_legacy_distance_key.json");
    }
}

TEST(ConfigTest, RejectsVisualTrackingPrincipalPointOutOfFrame) {
    json value = ReadSourceConfig();
    value["visual_tracking"]["camera"]["cy_px"] = 5000.0;  // 超出画面高 720
    const auto path = WriteTemporaryConfig(value, "drone_config_vt_cy_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsStereoRangingWithoutVisualMonitor) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_visual_monitor"] = false;
    const auto path = WriteTemporaryConfig(value, "drone_config_vt_no_monitor.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, DefaultsRgaDmaTransferToDisabledWhenFieldMissing) {
    json value = ReadSourceConfig();
    value["video"].erase("prefer_rga_dma_transfer");
    const auto path = WriteTemporaryConfig(value, "drone_config_rga_dma_default.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_FALSE(config.decoder.prefer_rga_dma_transfer);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidYoloNpuCoreMode) {
    json value = ReadSourceConfig();
    value["yolo"]["npu_core_mode"] = "invalid";
    const auto path = WriteTemporaryConfig(value, "drone_config_yolo_core_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, DefaultsVideoSourceWhenFieldsMissing) {
    json value = ReadSourceConfig();
    value["video"].erase("camera_source");
    value["video"].erase("stereo_split");
    value["video"].erase("uvc_device");
    value["video"].erase("uvc_width");
    value["video"].erase("uvc_height");
    value["video"].erase("uvc_fps");
    // 本用例刻意移除 uvc/stereo_split，会破坏双目测距依赖链（另有专门用例
    // 覆盖该拒绝），故先关掉测距，聚焦视频源默认值。
    value["runtime"]["enable_stereo_ranging"] = false;
    // 视觉融合依赖测距，一并关闭（依赖链另有专门用例覆盖）
    value["runtime"]["enable_visual_position_fusion"] = false;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_video_source_default.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.video_source.camera_source, "rtsp");
    EXPECT_FALSE(config.video_source.stereo_split);
    EXPECT_EQ(config.uvc_camera.device, "/dev/video0");
    EXPECT_EQ(config.uvc_camera.width, 2560u);
    EXPECT_EQ(config.uvc_camera.height, 720u);
    EXPECT_EQ(config.uvc_camera.fps, 30u);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidCameraSource) {
    json value = ReadSourceConfig();
    value["video"]["camera_source"] = "usb";
    const auto path =
        WriteTemporaryConfig(value, "drone_config_camera_source_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsStereoSplitWithoutUvcSource) {
    json value = ReadSourceConfig();
    value["video"]["camera_source"] = "rtsp";
    value["video"]["stereo_split"] = true;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_split_without_uvc.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsOddUvcWidthForUvcSource) {
    json value = ReadSourceConfig();
    value["video"]["camera_source"] = "uvc";
    value["video"]["uvc_width"] = 2561;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_uvc_odd_width.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ParsesUvcStereoConfiguration) {
    json value = ReadSourceConfig();
    value["video"]["camera_source"] = "uvc";
    value["video"]["stereo_split"] = true;
    value["video"]["uvc_width"] = 3840;
    value["video"]["uvc_height"] = 1080;
    // 本用例测试 3840x1080 UVC 拆分解析，不提供对应的 1920x1080 双目校正矩阵
    value["runtime"]["enable_stereo_ranging"] = false;
    value["runtime"]["enable_visual_position_fusion"] = false;
    const auto path = WriteTemporaryConfig(value, "drone_config_uvc_stereo.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.video_source.camera_source, "uvc");
    EXPECT_TRUE(config.video_source.stereo_split);
    EXPECT_EQ(config.uvc_camera.width, 3840u);
    EXPECT_EQ(config.uvc_camera.height, 1080u);
    EXPECT_EQ(config.stereo_splitter.width, 3840u);
    EXPECT_EQ(config.stereo_splitter.height, 1080u);
    std::filesystem::remove(path);
}

// 阶段四装配门禁：enable_control=true 在依赖链（PX4+地面站）齐备且
// controller 配置 Validate 通过时允许加载（正式绑定仍是装配期行为，
// 仓库生产 config.json 永远保持 false）。
TEST(ConfigTest, AllowsControlWhenAssemblyPreconditionsMet) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_control"] = true;
    const auto path = WriteTemporaryConfig(value, "drone_config_control_allowed.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_TRUE(config.runtime.enable_control);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsControlWithoutGroundStation) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_control"] = true;
    value["runtime"]["enable_ground_station"] = false;
    // 摘掉依赖地面站的链路，确保拒绝原因只剩 enable_control 门禁本身。
    value["runtime"]["enable_target_estimator"] = false;
    value["runtime"]["enable_visual_position_fusion"] = false;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_control_without_ground.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsControlWithInvalidControllerConfig) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_control"] = true;
    // coast_timeout 必须大于 intent_timeout（默认 300ms），违反则 Validate 拒绝。
    value["controller"]["coast_timeout_ms"] = 100;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_control_invalid_controller.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsTargetEstimatorWithoutGroundStation) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_ground_station"] = false;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_estimator_without_ground.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsVisualMonitorWithoutVideo) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_video"] = false;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_visual_monitor_without_video.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidVisualMonitorThreshold) {
    json value = ReadSourceConfig();
    value["visual_monitor"]["ocsort"]["min_hits"] = 0;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_visual_monitor_threshold_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidStereoMaxBoxesPerFrame) {
    json value = ReadSourceConfig();
    value["stereo_ranger"]["max_boxes_per_frame"] = -1;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_stereo_max_boxes_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ParsesVisualMonitorOcSortLockAdapterOverrides) {
    json value = ReadSourceConfig();
    value["visual_monitor"]["ocsort"] = {
        {"det_thresh", 0.40},
        {"max_age", 60},
        {"min_hits", 4},
        {"iou_threshold", 0.25},
        {"delta_t", 4},
        {"asso_metric", "diou"},
        {"inertia", 0.20},
        {"use_byte", true},
        {"low_det_thresh", 0.12},
        {"gate_max_center_mahalanobis_sq", 16.0},
        {"gate_center_noise_ratio", 0.06},
        {"gate_min_center_noise_px", 4.0},
        {"gate_min_scale_ratio", 0.6},
        {"gate_max_scale_ratio", 1.8},
    };
    value["visual_monitor"]["lock"] = {
        {"max_lost_frames", 20},
        {"trail_length", 40},
        {"selection", "area"},
    };
    value["visual_monitor"]["adapter"] = {
        {"target_class_id", -1},
    };
    const auto path = WriteTemporaryConfig(
        value, "drone_config_visual_monitor_ocsort_overrides.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.det_thresh, 0.40);
    EXPECT_EQ(config.visual_monitor.ocsort.max_age, 60);
    EXPECT_EQ(config.visual_monitor.ocsort.min_hits, 4);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.iou_threshold, 0.25);
    EXPECT_EQ(config.visual_monitor.ocsort.delta_t, 4);
    EXPECT_EQ(config.visual_monitor.ocsort.asso_metric,
              drone::perception::AssociationMetric::kDiou);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.inertia, 0.20);
    EXPECT_TRUE(config.visual_monitor.ocsort.use_byte);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.low_det_thresh, 0.12);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.gate_max_center_mahalanobis_sq,
                     16.0);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.gate_center_noise_ratio, 0.06);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.gate_min_center_noise_px, 4.0);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.gate_min_scale_ratio, 0.6);
    EXPECT_DOUBLE_EQ(config.visual_monitor.ocsort.gate_max_scale_ratio, 1.8);
    EXPECT_EQ(config.visual_monitor.lock.max_lost_frames, 20);
    EXPECT_EQ(config.visual_monitor.lock.trail_length, 40);
    EXPECT_EQ(config.visual_monitor.lock.selection,
              drone::perception::LockSelection::kArea);
    EXPECT_EQ(config.visual_monitor.adapter.target_class_id, -1);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsLegacyVisualMonitorKeys) {
    for (const char* key :
         {"acquire_lock_frames", "lost_frames", "smoothing_alpha"}) {
        json value = ReadSourceConfig();
        value["visual_monitor"][key] = 0.5;
        const std::string filename =
            std::string("drone_config_legacy_visual_") + key + ".json";
        const auto path = WriteTemporaryConfig(value, filename.c_str());
        EXPECT_THROW(
            (void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
            std::invalid_argument)
            << "旧 visual_monitor 键应被拒绝: " << key;
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, RejectsInvalidVisualMonitorLogInterval) {
    json value = ReadSourceConfig();
    value["visual_monitor"]["status_log_interval_ms"] = 0;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_visual_monitor_log_interval_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidTargetEstimatorNoise) {
    json value = ReadSourceConfig();
    value["target_estimator"]["process_acceleration_std_mps2"] = 0.0;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_estimator_noise_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNonObjectCompositorSection) {
    json value = ReadSourceConfig();
    value["compositor"] = "legacy-string";
    const auto path = WriteTemporaryConfig(
        value, "drone_config_compositor_invalid_type.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsGroundStationWithoutPx4StateSource) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_px4"] = false;
    const auto path = WriteTemporaryConfig(value, "drone_config_ground_without_px4.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, AllowsMissingGroundStationSectionWhenDisabled) {
    json value = ReadSourceConfig();
    // 用例意图：地面站链路关闭时 ground_station 段可缺省。控制输出依赖地面站链路
    // （装配门禁），因此这里同步关闭 enable_control，只验“配置段可缺省”。
    value["runtime"]["enable_control"] = false;
    value["runtime"]["enable_ground_station"] = false;
    value["runtime"]["enable_target_estimator"] = false;
    // 视觉融合依赖目标估计器，一并关闭
    value["runtime"]["enable_visual_position_fusion"] = false;
    value.erase("ground_station");
    value["video"]["output_rtsp"] = "rtsp://127.0.0.1:8554/drone_out";
    const auto path = WriteTemporaryConfig(value, "drone_config_ground_disabled.json");

    EXPECT_NO_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"));
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidGroundStationSendInterval) {
    json value = ReadSourceConfig();
    value["ground_station"]["send_interval_ms"]["gps"] = 0;
    const auto path = WriteTemporaryConfig(value, "drone_config_ground_rate_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, GroundStationFrameGapsParseExplicitAndDefault) {
    // 回归：tx_frame_min_gap / fence_report_frame_gap 此前只在
    // GroundStationLinkConfig 中存在，ParseGroundStationConfig 未读取，JSON 写了
    // 会被静默忽略（shadow config）。
    const drone::config::AppConfig defaults;
    // 缺省值与头文件/文档一致：下行最小帧间隔 12ms、65022 分帧间隔 100ms。
    EXPECT_EQ(defaults.ground_station.tx_frame_min_gap.count(), 12);
    EXPECT_EQ(defaults.ground_station.fence_report_frame_gap.count(), 100);

    // 生产配置显式维护链路节拍（与默认一致）。
    {
        const auto config =
            drone::config::LoadAppConfig(SourceConfigPath(), "/opt/drone");
        EXPECT_EQ(config.ground_station.tx_frame_min_gap.count(), 12);
        EXPECT_EQ(config.ground_station.fence_report_frame_gap.count(), 100);
    }

    // 显式覆写必须生效，而不是静默回退默认。
    {
        json value = ReadSourceConfig();
        value["ground_station"]["tx_frame_min_gap_ms"] = 25;
        value["ground_station"]["fence_report_frame_gap_ms"] = 60;
        const auto path = WriteTemporaryConfig(
            value, "drone_config_ground_gaps_explicit.json");
        const auto config =
            drone::config::LoadAppConfig(path.string(), "/opt/drone");
        EXPECT_EQ(config.ground_station.tx_frame_min_gap.count(), 25);
        EXPECT_EQ(config.ground_station.fence_report_frame_gap.count(), 60);
        std::filesystem::remove(path);
    }

    // 省略键回退结构体默认（旧配置兼容）。
    {
        json value = ReadSourceConfig();
        value["ground_station"].erase("tx_frame_min_gap_ms");
        value["ground_station"].erase("fence_report_frame_gap_ms");
        const auto path = WriteTemporaryConfig(
            value, "drone_config_ground_gaps_default.json");
        const auto config =
            drone::config::LoadAppConfig(path.string(), "/opt/drone");
        EXPECT_EQ(config.ground_station.tx_frame_min_gap.count(), 12);
        EXPECT_EQ(config.ground_station.fence_report_frame_gap.count(), 100);
        std::filesystem::remove(path);
    }

    // 0 合法：关闭下行节拍 / 测试立即连发（语义见 ground_station_link.h）。
    {
        json value = ReadSourceConfig();
        value["ground_station"]["tx_frame_min_gap_ms"] = 0;
        value["ground_station"]["fence_report_frame_gap_ms"] = 0;
        const auto path = WriteTemporaryConfig(
            value, "drone_config_ground_gaps_zero.json");
        const auto config =
            drone::config::LoadAppConfig(path.string(), "/opt/drone");
        EXPECT_EQ(config.ground_station.tx_frame_min_gap.count(), 0);
        EXPECT_EQ(config.ground_station.fence_report_frame_gap.count(), 0);
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, RejectsInvalidGroundStationFrameGaps) {
    for (const char* key : {"tx_frame_min_gap_ms", "fence_report_frame_gap_ms"}) {
        // 负数非法：加载期 fail-fast，消息必须包含字段名。
        {
            json value = ReadSourceConfig();
            value["ground_station"][key] = -1;
            const auto path = WriteTemporaryConfig(
                value, "drone_config_ground_gap_negative.json");
            try {
                (void)drone::config::LoadAppConfig(path.string(), "/opt/drone");
                ADD_FAILURE() << key << "=-1 应被拒绝";
            } catch (const std::invalid_argument& error) {
                EXPECT_NE(std::string(error.what()).find(key),
                          std::string::npos)
                    << "错误消息必须包含字段名，实际: " << error.what();
            } catch (const std::exception& error) {
                ADD_FAILURE() << key
                              << "=-1 应抛 std::invalid_argument，实际: "
                              << error.what();
            }
            std::filesystem::remove(path);
        }
        // 非整数类型非法（严格按字段类型解析，字符串不被接受）。
        {
            json value = ReadSourceConfig();
            value["ground_station"][key] = "12";
            const auto path = WriteTemporaryConfig(
                value, "drone_config_ground_gap_type.json");
            EXPECT_THROW(
                (void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                std::exception);
            std::filesystem::remove(path);
        }
    }
}

TEST(ConfigTest, RejectsInvalidTimeSyncWindow) {
    json value = ReadSourceConfig();
    value["ground_station"]["time_sync"]["minimum_samples"] = 11;
    value["ground_station"]["time_sync"]["window_capacity"] = 10;
    const auto path = WriteTemporaryConfig(value, "drone_config_timesync_window.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsTimeSyncRttNotBelowTimeout) {
    json value = ReadSourceConfig();
    value["ground_station"]["time_sync"]["max_rtt_ms"] = 5000;
    value["ground_station"]["time_sync"]["sync_timeout_ms"] = 5000;
    const auto path = WriteTemporaryConfig(value, "drone_config_timesync_timeout.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, AcceptsRocketGroundStationIdentity) {
    json value = ReadSourceConfig();
    value["ground_station"]["aircraft_component_id"] = 26;
    value["ground_station"]["aircraft_type"] = "rocket";
    value["ground_station"]["callsign"] = "火箭-01";
    const auto path = WriteTemporaryConfig(value, "drone_config_rocket_identity.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.ground_station.aircraft_system_id, 1);
    EXPECT_EQ(config.ground_station.aircraft_component_id, 26);
    EXPECT_EQ(config.ground_station.aircraft_type, "rocket");
    EXPECT_EQ(config.ground_station.callsign, "火箭-01");
    EXPECT_EQ(config.video_sender.encode.url,
              "rtsp://127.0.0.1:8554/drone_26_1");
    EXPECT_EQ(config.px4.onboard_component_id, 191);
    std::filesystem::remove(path);
}

TEST(ConfigTest, AllowsExplicitVideoOutputWithoutIdentityPlaceholder) {
    json value = ReadSourceConfig();
    value["video"]["output_rtsp"] = "rtsp://127.0.0.1:8554/debug";
    const auto path = WriteTemporaryConfig(value, "drone_config_explicit_video.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.video_sender.encode.url, "rtsp://127.0.0.1:8554/debug");
    std::filesystem::remove(path);
}

TEST(ConfigTest, AcceptsJammerGroundStationIdentity) {
    json value = ReadSourceConfig();
    value["ground_station"]["aircraft_component_id"] = 27;
    value["ground_station"]["aircraft_type"] = "jammer";
    value["ground_station"]["callsign"] = "干扰-01";
    const auto path = WriteTemporaryConfig(value, "drone_config_jammer_identity.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.ground_station.aircraft_component_id, 27);
    EXPECT_EQ(config.ground_station.aircraft_type, "jammer");
    EXPECT_EQ(config.ground_station.callsign, "干扰-01");
    EXPECT_EQ(config.video_sender.encode.url,
              "rtsp://127.0.0.1:8554/drone_27_1");
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsLegacyHandoverLockFramesKey) {
    json value = ReadSourceConfig();
    value["handover"]["lock_frames"] = 10;
    const auto path = WriteTemporaryConfig(value, "drone_config_legacy_handover_lock.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsLegacyInterceptionLockFramesKey) {
    json value = ReadSourceConfig();
    value["interception"]["lock_frames"] = 10;
    const auto path = WriteTemporaryConfig(value, "drone_config_legacy_interception_lock.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsLegacyVisualMonitorLockFramesKey) {
    json value = ReadSourceConfig();
    value["visual_monitor"]["lock_frames"] = 5;
    const auto path = WriteTemporaryConfig(value, "drone_config_legacy_visual_lock.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsGroundStationTypeComponentMismatch) {
    json value = ReadSourceConfig();
    value["ground_station"]["aircraft_component_id"] = 26;
    value["ground_station"]["aircraft_type"] = "net_capture";
    const auto path = WriteTemporaryConfig(value, "drone_config_identity_mismatch.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsReservedGroundStationComponent) {
    json value = ReadSourceConfig();
    value["ground_station"]["aircraft_component_id"] = 28;
    value["ground_station"]["aircraft_type"] = "rocket";
    const auto path = WriteTemporaryConfig(value, "drone_config_reserved_identity.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsGroundStationNumberMismatch) {
    json value = ReadSourceConfig();
    value["ground_station"]["aircraft_system_id"] = 2;
    value["ground_station"]["aircraft_number"] = 1;
    const auto path = WriteTemporaryConfig(value, "drone_config_number_mismatch.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsUnexpectedGroundStationSourceIdentity) {
    json value = ReadSourceConfig();
    value["ground_station"]["ground_system_id"] = 254;
    const auto path = WriteTemporaryConfig(value, "drone_config_gcs_identity_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNonPositiveStatusSendInterval) {
    json value = ReadSourceConfig();
    value["ground_station"]["send_interval_ms"]["health"] = 0;
    const auto path = WriteTemporaryConfig(value, "drone_config_status_interval_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNegativeHealthTimeout) {
    json value = ReadSourceConfig();
    value["health"]["cpu_sample_period_ms"] = 0;
    const auto path = WriteTemporaryConfig(value, "drone_config_health_timeout_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, StereoRangerDefaultsWhenSectionAbsent) {
    json value = ReadSourceConfig();
    value.erase("stereo_ranger");
    value["runtime"].erase("enable_stereo_ranging");
    // 视觉融合依赖测距，一并关闭
    value["runtime"]["enable_visual_position_fusion"] = false;
    const auto path = WriteTemporaryConfig(value, "drone_config_stereo_default.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    // 段缺席回退默认值（即参考实现实测配置）
    EXPECT_DOUBLE_EQ(config.stereo_ranger.disp_min_px, 8.0);
    EXPECT_DOUBLE_EQ(config.stereo_ranger.disp_max_px, 160.0);
    EXPECT_EQ(config.stereo_ranger.coarse_stride, 2);
    EXPECT_EQ(config.stereo_ranger.census_win, 7);
    EXPECT_DOUBLE_EQ(config.stereo_ranger.near_pct, 90.0);
    EXPECT_FALSE(config.runtime.enable_stereo_ranging);
    // 未启用测距时不加载校正矩阵（禁用路径不依赖伴生文件）
    EXPECT_DOUBLE_EQ(config.stereo_rectify.fx_rect_px, 0.0);
    std::filesystem::remove(path);
}

TEST(ConfigTest, StereoRangerLoadsRectifyMatricesWhenEnabled) {
    // 生产配置启用测距：应从 config.json 同目录加载预置矩阵（复算值对拍）
    const auto config =
        drone::config::LoadAppConfig(SourceConfigPath(),
                                     std::string(TEST_SOURCE_DIR));
    ASSERT_TRUE(config.runtime.enable_stereo_ranging);
    EXPECT_EQ(config.stereo_rectify.view_width, 1280);
    EXPECT_EQ(config.stereo_rectify.view_height, 720);
    EXPECT_NEAR(config.stereo_rectify.fx_rect_px, 1057.3349, 1e-3);
    EXPECT_NEAR(config.stereo_rectify.baseline_m, 0.060120, 1e-6);
    EXPECT_NEAR(config.stereo_rectify.fxb_m_px, 63.5665, 1e-3);
    // 基准内参（SBS 右半 = 物理左目）主点应大于辅助（两目 cx 差约 54px）
    EXPECT_GT(config.stereo_rectify.k_ref[2], config.stereo_rectify.k_aux[2]);
}

TEST(ConfigTest, StereoRangerRejectsMissingRectifyMatricesWhenEnabled) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_stereo_ranging"] = true;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_stereo_no_matrices.json");
    // 删除伴生矩阵文件：启用测距时必须启动失败而非静默降级
    std::filesystem::remove(path.parent_path() /
                            "stereo_rectify_uvc_1280x720.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    CopyRectifyMatricesBeside(path);  // 恢复，避免影响其他用例
    std::filesystem::remove(path);
}

TEST(ConfigTest, VisualFusionParsesAndCopiesFxb) {
    // 生产配置启用融合时：fxb 由校正矩阵装配拷贝（单一真源，不进 JSON）；
    // 其余调参值对照 JSON，省略键回退结构体默认，避免改 JSON 后测试失配。
    const auto source = ReadSourceConfig();
    const auto config = drone::config::LoadAppConfig(SourceConfigPath(),
                                                     std::string(TEST_SOURCE_DIR));
    const drone::config::AppConfig defaults;
    if (config.runtime.enable_visual_position_fusion) {
        EXPECT_TRUE(config.target_estimator.visual.enabled);
        EXPECT_DOUBLE_EQ(config.target_estimator.visual.fxb_m_px,
                         config.stereo_rectify.fxb_m_px);
    }
    EXPECT_DOUBLE_EQ(
        config.target_estimator.visual.disparity_std_px,
        ConfigValueOr<double>(source,
                              {"target_estimator", "visual", "disparity_std_px"},
                              defaults.target_estimator.visual.disparity_std_px));
    EXPECT_DOUBLE_EQ(
        config.target_estimator.visual.max_innovation_m,
        ConfigValueOr<double>(source,
                              {"target_estimator", "visual", "max_innovation_m"},
                              defaults.target_estimator.visual.max_innovation_m));
    EXPECT_DOUBLE_EQ(
        config.target_estimator.visual.mount.yaw_deg,
        ConfigValueOr<double>(source,
                              {"target_estimator", "visual", "mount_yaw_deg"},
                              defaults.target_estimator.visual.mount.yaw_deg));
}

TEST(ConfigTest, VisualFusionRequiresEstimatorRangingAndPx4) {
    // 依赖链：目标估计器 + 双目测距 + PX4，任一缺失都必须拒绝
    {
        json value = ReadSourceConfig();
        value["runtime"]["enable_target_estimator"] = false;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_fusion_no_estimator.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    {
        json value = ReadSourceConfig();
        value["runtime"]["enable_stereo_ranging"] = false;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_fusion_no_stereo.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    {
        json value = ReadSourceConfig();
        value["runtime"]["enable_px4"] = false;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_fusion_no_px4.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, VisualFusionRejectsInvalidValues) {
    {
        json value = ReadSourceConfig();
        value["target_estimator"]["visual"]["disparity_std_px"] = 0.0;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_fusion_disp_std.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    {
        json value = ReadSourceConfig();
        value["target_estimator"]["visual"]["max_innovation_m"] = -1.0;
        const auto path = WriteTemporaryConfig(
            value, "drone_config_fusion_innov_invalid.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, StereoRangingRequiresUvcSplitAndVisualMonitor) {
    // 依赖链：enable_video + camera_source=uvc + stereo_split + enable_visual_monitor，
    // 任一环节缺失都必须拒绝。
    {
        json value = ReadSourceConfig();
        value["runtime"]["enable_stereo_ranging"] = true;
        value["video"]["stereo_split"] = false;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_stereo_no_split.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    {
        json value = ReadSourceConfig();
        value["runtime"]["enable_stereo_ranging"] = true;
        value["video"]["camera_source"] = "rtsp";
        value["video"]["stereo_split"] = false;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_stereo_rtsp.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    {
        json value = ReadSourceConfig();
        value["runtime"]["enable_stereo_ranging"] = true;
        value["runtime"]["enable_visual_monitor"] = false;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_stereo_no_monitor.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, RejectsRemovedRuntimeEnableVisualTrackingKey) {
    // runtime.enable_visual_tracking 已删除：视觉跟踪不再由独立开关控制，
    // S7 视觉伺服随视觉监控/控制链装配。无论旧键写 true 还是 false，
    // 出现即 fail-fast 并提示已删除，避免旧配置被静默忽略。
    for (bool flag : {true, false}) {
        json value = ReadSourceConfig();
        value["runtime"]["enable_visual_tracking"] = flag;
        const auto path = WriteTemporaryConfig(
            value, "drone_config_runtime_legacy_visual_tracking.json");
        try {
            (void)drone::config::LoadAppConfig(path.string(), "/opt/drone");
            ADD_FAILURE() << "旧键 enable_visual_tracking=" << flag
                          << " 应触发 fail-fast";
        } catch (const std::invalid_argument& error) {
            const std::string message = error.what();
            EXPECT_NE(message.find("enable_visual_tracking"),
                      std::string::npos)
                << "错误消息必须包含旧键名，实际: " << message;
            EXPECT_NE(message.find("已删除"), std::string::npos)
                << "错误消息必须提示已删除，实际: " << message;
        } catch (const std::exception& error) {
            ADD_FAILURE() << "旧键应抛 std::invalid_argument，实际: "
                          << error.what();
        }
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, StereoRangerRejectsInvalidValues) {
    {
        json value = ReadSourceConfig();
        value["stereo_ranger"]["disp_min_px"] = 0.0;
        const auto path =
            WriteTemporaryConfig(value, "drone_config_stereo_dispmin_invalid.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    {
        json value = ReadSourceConfig();
        value["stereo_ranger"]["disp_max_px"] = 8.0;  // 必须大于 disp_min
        const auto path =
            WriteTemporaryConfig(value, "drone_config_stereo_dispmax_invalid.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    {
        json value = ReadSourceConfig();
        value["stereo_ranger"]["census_win"] = 4;  // 仅支持 3/5/7
        const auto path =
            WriteTemporaryConfig(value, "drone_config_stereo_census_invalid.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, VisualTrackingStaleFieldsAreParsed) {
    // 回归：visual_stale_ms/distance_stale_ms/attitude_stale_ms 此前在
    // config.json 声明但 config.cpp 未解析，静默失效。
    json value = ReadSourceConfig();
    value["visual_tracking"]["control"]["distance_stale_ms"] = 250;
    const auto path = WriteTemporaryConfig(value, "drone_config_vt_stale.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const drone::config::AppConfig defaults;
    EXPECT_EQ(config.visual_tracking.control.distance_stale_ms, 250);
    EXPECT_EQ(config.visual_tracking.control.visual_stale_ms,
              defaults.visual_tracking.control.visual_stale_ms);
    EXPECT_EQ(config.visual_tracking.control.attitude_stale_ms,
              defaults.visual_tracking.control.attitude_stale_ms);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ControllerAndApproachParseFromProductionConfig) {
    // 生产配置的 controller/approach 等节：调参值从 config.json 读取期望，
    // 省略键回退 AppConfig 默认；不再把生产调参抄成测试常量。
    const auto source = ReadSourceConfig();
    const auto config =
        drone::config::LoadAppConfig(SourceConfigPath(), "/opt/drone");
    const drone::config::AppConfig defaults;

    EXPECT_EQ(config.controller.period.count(),
              ExplicitOrControlPeriodMs(source, {"controller", "period_ms"}));
    EXPECT_DOUBLE_EQ(config.controller.max_speed_mps,
                     ConfigValueOr<double>(source, {"controller", "max_speed_mps"},
                                           defaults.controller.max_speed_mps));
    EXPECT_EQ(config.controller.enable_position_velocity_feedforward,
              ConfigValueOr<bool>(source,
                                  {"controller", "enable_position_velocity_feedforward"},
                                  defaults.controller.enable_position_velocity_feedforward));
    // 上限省略时同源于 max_speed_mps；显式给出时按 JSON。
    EXPECT_DOUBLE_EQ(
        config.controller.max_feedforward_mps,
        ConfigValueOr<double>(source, {"controller", "max_feedforward_mps"},
                              config.controller.max_speed_mps));
    EXPECT_DOUBLE_EQ(
        config.controller.position_guide_speed_mps,
        ConfigValueOr<double>(source, {"controller", "position_guide_speed_mps"},
                              config.controller.max_speed_mps));
    EXPECT_DOUBLE_EQ(config.controller.position_guide_vz_mps,
                     ConfigValueOr<double>(source, {"controller", "position_guide_vz_mps"},
                                           defaults.controller.position_guide_vz_mps));

    // 接近段：standoff 不读 JSON（装配期由 handover.arrival_radius-0.1 推导），
    // 解析层保留头文件兜底；其余字段按 JSON 或默认。
    EXPECT_DOUBLE_EQ(config.approach.speed_law.standoff_m,
                     defaults.approach.speed_law.standoff_m);
    EXPECT_DOUBLE_EQ(
        config.approach.speed_law.brake_safety,
        ConfigValueOr<double>(source, {"approach", "speed_law", "brake_safety"},
                              defaults.approach.speed_law.brake_safety));
    EXPECT_EQ(config.approach.speed_law.speed_match,
              ConfigValueOr<bool>(source, {"approach", "speed_law", "speed_match"},
                                  defaults.approach.speed_law.speed_match));
    EXPECT_EQ(config.approach.speed_law.auto_boost,
              ConfigValueOr<bool>(source, {"approach", "speed_law", "auto_boost"},
                                  defaults.approach.speed_law.auto_boost));
    EXPECT_DOUBLE_EQ(
        config.approach.speed_law.ref_lead_s,
        ConfigValueOr<double>(source, {"approach", "speed_law", "ref_lead_s"},
                              defaults.approach.speed_law.ref_lead_s));
    EXPECT_DOUBLE_EQ(
        config.approach.speed_law.ref_lead_max_m,
        ConfigValueOr<double>(source, {"approach", "speed_law", "ref_lead_max_m"},
                              defaults.approach.speed_law.ref_lead_max_m));

    EXPECT_EQ(config.target_estimator.min_velocity_position_updates,
              static_cast<size_t>(ConfigValueOr<int>(
                  source, {"target_estimator", "min_velocity_position_updates"},
                  static_cast<int>(defaults.target_estimator
                                       .min_velocity_position_updates))));

    // 安全开关/默认策略：自动拦截默认关闭，返航默认开启作为发射后的收口。
    EXPECT_FALSE(config.interception.enabled);
    EXPECT_TRUE(config.return_home.enabled);
    EXPECT_EQ(config.interception.auto_authorize,
              ConfigValueOr<bool>(source, {"interception", "auto_authorize"},
                                  defaults.interception.auto_authorize));
    EXPECT_EQ(config.interception.enter_s9_lock_frames,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"interception", "enter_s9_lock_frames"},
                  static_cast<int>(defaults.interception.enter_s9_lock_frames))));
    EXPECT_DOUBLE_EQ(config.interception.min_range_m,
                     ConfigValueOr<double>(source, {"interception", "min_range_m"},
                                           defaults.interception.min_range_m));
    EXPECT_DOUBLE_EQ(config.interception.max_range_m,
                     ConfigValueOr<double>(source, {"interception", "max_range_m"},
                                           defaults.interception.max_range_m));
    EXPECT_DOUBLE_EQ(
        config.interception.min_battery_percent,
        ConfigValueOr<double>(source, {"interception", "min_battery_percent"},
                              defaults.interception.min_battery_percent));

    EXPECT_DOUBLE_EQ(config.return_home.altitude_m,
                     ConfigValueOr<double>(source, {"return_home", "altitude_m"},
                                           defaults.return_home.altitude_m));
    EXPECT_DOUBLE_EQ(config.return_home.final_zone_m,
                     ConfigValueOr<double>(source, {"return_home", "final_zone_m"},
                                           defaults.return_home.final_zone_m));
    EXPECT_DOUBLE_EQ(
        config.return_home.arrival_radius_m,
        ConfigValueOr<double>(source, {"return_home", "arrival_radius_m"},
                              defaults.return_home.arrival_radius_m));
    EXPECT_DOUBLE_EQ(
        config.return_home.arrival_speed_mps,
        ConfigValueOr<double>(source, {"return_home", "arrival_speed_mps"},
                              defaults.return_home.arrival_speed_mps));
    EXPECT_EQ(config.return_home.arrival_hold.count(),
              ConfigMsOr(source, {"return_home", "arrival_hold_ms"},
                         defaults.return_home.arrival_hold.count()));

    EXPECT_DOUBLE_EQ(config.handover.arrival_radius_m,
                     ConfigValueOr<double>(source, {"handover", "arrival_radius_m"},
                                           defaults.handover.arrival_radius_m));
    EXPECT_DOUBLE_EQ(config.handover.fow_margin_deg,
                     ConfigValueOr<double>(source, {"handover", "fow_margin_deg"},
                                           defaults.handover.fow_margin_deg));
    EXPECT_EQ(config.handover.enter_s6_lock_frames,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"handover", "enter_s6_lock_frames"},
                  static_cast<int>(defaults.handover.enter_s6_lock_frames))));
    EXPECT_EQ(config.handover.exit_lost_frames,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"handover", "exit_lost_frames"},
                  static_cast<int>(defaults.handover.exit_lost_frames))));
    EXPECT_EQ(config.handover.distance_lost_ms.count(),
              ConfigMsOr(source, {"handover", "distance_lost_ms"},
                         defaults.handover.distance_lost_ms.count()));
    EXPECT_EQ(config.handover.enter_s6_range_window_frames,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"handover", "enter_s6_range_window_frames"},
                  static_cast<int>(defaults.handover.enter_s6_range_window_frames))));
    EXPECT_EQ(config.handover.enter_s6_range_min_valid_frames,
              static_cast<uint32_t>(ConfigValueOr<int>(
                  source, {"handover", "enter_s6_range_min_valid_frames"},
                  static_cast<int>(defaults.handover.enter_s6_range_min_valid_frames))));
    EXPECT_EQ(config.handover.enter_s6_range_window_max_age.count(),
              ConfigMsOr(source, {"handover", "enter_s6_range_window_max_age_ms"},
                         defaults.handover.enter_s6_range_window_max_age.count()));
    EXPECT_DOUBLE_EQ(
        config.handover.enter_s6_range_max_jump_m,
        ConfigValueOr<double>(source, {"handover", "enter_s6_range_max_jump_m"},
                              defaults.handover.enter_s6_range_max_jump_m));
    EXPECT_EQ(config.handover.s6_revoke_grace.count(),
              ConfigMsOr(source, {"handover", "s6_revoke_grace_ms"},
                         defaults.handover.s6_revoke_grace.count()));

    EXPECT_EQ(config.target_estimator.visual.innovation_max_age_ms.count(),
              ConfigMsOr(source,
                         {"target_estimator", "visual", "innovation_max_age_ms"},
                         defaults.target_estimator.visual.innovation_max_age_ms
                             .count()));
    EXPECT_DOUBLE_EQ(
        config.target_estimator.visual.max_innovation_m,
        ConfigValueOr<double>(source,
                              {"target_estimator", "visual", "max_innovation_m"},
                              defaults.target_estimator.visual.max_innovation_m));

    EXPECT_EQ(config.stereo_ranger.size_geometry_gate_enabled,
              ConfigValueOr<bool>(source,
                                  {"stereo_ranger", "size_geometry_gate_enabled"},
                                  defaults.stereo_ranger.size_geometry_gate_enabled));
    EXPECT_DOUBLE_EQ(
        config.stereo_ranger.size_gate_min_target_extent_m,
        ConfigValueOr<double>(source,
                              {"stereo_ranger", "size_gate_min_target_extent_m"},
                              defaults.stereo_ranger.size_gate_min_target_extent_m));
    EXPECT_DOUBLE_EQ(
        config.stereo_ranger.size_gate_max_target_extent_m,
        ConfigValueOr<double>(source,
                              {"stereo_ranger", "size_gate_max_target_extent_m"},
                              defaults.stereo_ranger.size_gate_max_target_extent_m));
    EXPECT_EQ(config.stereo_ranger.low_texture_fallback_enabled,
              ConfigValueOr<bool>(source,
                                  {"stereo_ranger", "low_texture_fallback_enabled"},
                                  defaults.stereo_ranger.low_texture_fallback_enabled));
    EXPECT_DOUBLE_EQ(
        config.stereo_ranger.fallback_uniqueness_ratio,
        ConfigValueOr<double>(source, {"stereo_ranger", "fallback_uniqueness_ratio"},
                              defaults.stereo_ranger.fallback_uniqueness_ratio));
    EXPECT_DOUBLE_EQ(config.stereo_ranger.fallback_lr_tol_px,
                     ConfigValueOr<double>(source,
                                           {"stereo_ranger", "fallback_lr_tol_px"},
                                           defaults.stereo_ranger.fallback_lr_tol_px));
    EXPECT_DOUBLE_EQ(config.stereo_ranger.fallback_max_iqr_px,
                     ConfigValueOr<double>(source,
                                           {"stereo_ranger", "fallback_max_iqr_px"},
                                           defaults.stereo_ranger.fallback_max_iqr_px));

    EXPECT_EQ(config.controller.velocity_altitude_guard_enabled,
              ConfigValueOr<bool>(source,
                                  {"controller", "velocity_altitude_guard_enabled"},
                                  defaults.controller.velocity_altitude_guard_enabled));
    EXPECT_DOUBLE_EQ(
        config.controller.velocity_altitude_max_above_takeoff_m,
        ConfigValueOr<double>(
            source, {"controller", "velocity_altitude_max_above_takeoff_m"},
            defaults.controller.velocity_altitude_max_above_takeoff_m));
    EXPECT_DOUBLE_EQ(
        config.controller.velocity_altitude_min_above_takeoff_m,
        ConfigValueOr<double>(
            source, {"controller", "velocity_altitude_min_above_takeoff_m"},
            defaults.controller.velocity_altitude_min_above_takeoff_m));
    EXPECT_DOUBLE_EQ(
        config.controller.velocity_altitude_margin_m,
        ConfigValueOr<double>(source,
                              {"controller", "velocity_altitude_margin_m"},
                              defaults.controller.velocity_altitude_margin_m));
    EXPECT_DOUBLE_EQ(
        config.controller.velocity_altitude_brake_fraction,
        ConfigValueOr<double>(
            source, {"controller", "velocity_altitude_brake_fraction"},
            defaults.controller.velocity_altitude_brake_fraction));
    EXPECT_DOUBLE_EQ(
        config.controller.velocity_altitude_response_lag_s,
        ConfigValueOr<double>(
            source, {"controller", "velocity_altitude_response_lag_s"},
            defaults.controller.velocity_altitude_response_lag_s));
}

TEST(ConfigTest, ControllerAndApproachFallBackToDefaultsWhenAbsent) {
    // controller/approach 两节缺席时必须回退保守默认值：前馈关闭、上限 2.0；
    // 位置引导限速 6.0/1.5 与接近段 3.5/1.0/500ms（2026-11-02 P0/P1 默认）。
    json value = ReadSourceConfig();
    value.erase("controller");
    value.erase("approach");
    const auto path = WriteTemporaryConfig(value, "drone_config_no_controller.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    // controller 节缺席：其余 controller 参数回退保守默认；节拍仍跟随
    // visual_tracking.control.frequency_hz 单一来源，而不是固定 50ms。
    EXPECT_EQ(config.controller.period.count(),
              ControlPeriodMsFromJson(value));
    EXPECT_DOUBLE_EQ(config.controller.max_speed_mps, 2.0);
    EXPECT_FALSE(config.controller.enable_position_velocity_feedforward);
    EXPECT_DOUBLE_EQ(config.controller.max_feedforward_mps, 2.0);
    EXPECT_DOUBLE_EQ(config.controller.position_guide_speed_mps, 2.0);
    EXPECT_DOUBLE_EQ(config.controller.position_guide_vz_mps, 1.5);
    EXPECT_DOUBLE_EQ(config.approach.speed_law.standoff_m, 2.9);
    EXPECT_DOUBLE_EQ(config.approach.speed_law.ref_lead_s, 0.3);
    std::filesystem::remove(path);
}

TEST(ConfigTest, YoloDefaultsAlignWithByteWindowWhenSectionAbsent) {
    // yolo 节缺席时默认值与新的一致性校验兼容：0.10 ≤ low_det_thresh(0.10)，
    // 默认模型路径指向当前生产 v13 模型（2026-12-29 最终切换）。
    json value = ReadSourceConfig();
    value.erase("yolo");
    const auto path = WriteTemporaryConfig(value, "drone_config_no_yolo.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_FLOAT_EQ(config.yolo.conf_threshold, 0.10f);
    EXPECT_EQ(config.yolo.model_path,
              "/opt/drone/models/yolo26n-drone-v13-rk3588.rknn");
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNonPositiveHandoverDistanceLost) {
    // S7 测距失效退出计时门限必须为正：0 → 拒绝（否则进 S7 立即超时退出）
    json value = ReadSourceConfig();
    value["handover"]["distance_lost_ms"] = 0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_handover_distance_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsHandoverExitNotGreaterThanEnter) {
    // 迟滞关系强制：enter_s6_lock_frames=20、exit_lost_frames=10 → 拒绝
    json value = ReadSourceConfig();
    value["handover"]["enter_s6_lock_frames"] = 20;
    value["handover"]["exit_lost_frames"] = 10;
    const auto path = WriteTemporaryConfig(value, "drone_config_handover_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsYoloThresholdAboveByteLowWhenMonitorEnabled) {
    json value = ReadSourceConfig();
    value["yolo"]["conf_threshold"] = 0.20;
    // YOLO 输出已截到 0.20，BYTE 的 [0.10, 0.20) 续命区间实际不可用。
    const auto path = WriteTemporaryConfig(
        value, "drone_config_yolo_above_byte_low.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidRangeWindowAndVelocityAltitudeGuard) {
    // 测距窗口 min>window 必须加载期拒绝（门禁永不可能满足或语义混乱）。
    json value = ReadSourceConfig();
    value["handover"]["enter_s6_range_min_valid_frames"] = 9;
    auto path = WriteTemporaryConfig(value, "drone_config_range_window_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);

    // 速度模式高度带上限 <= 下限 / 制动降额超出 (0,1] 必须拒绝。
    value = ReadSourceConfig();
    value["controller"]["velocity_altitude_max_above_takeoff_m"] = 0.5;
    value["controller"]["velocity_altitude_min_above_takeoff_m"] = 1.0;
    path = WriteTemporaryConfig(value, "drone_config_alt_guard_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);

    value = ReadSourceConfig();
    value["controller"]["velocity_altitude_brake_fraction"] = 1.5;
    path = WriteTemporaryConfig(value, "drone_config_alt_brake_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);

    value = ReadSourceConfig();
    value["target_estimator"]["visual"]["innovation_max_age_ms"] = 0;
    path = WriteTemporaryConfig(value, "drone_config_innovation_age_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);

    value = ReadSourceConfig();
    value["handover"]["enter_s6_range_window_max_age_ms"] = 0;
    path = WriteTemporaryConfig(value, "drone_config_range_age_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);

    value = ReadSourceConfig();
    value["handover"]["enter_s6_range_max_jump_m"] = 0.0;
    path = WriteTemporaryConfig(value, "drone_config_range_jump_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsRemovedHandoverS7BridgeKey) {
    // S7 微桥接已移除；旧配置残留该键必须 fail-fast，防止静默忽略。
    json value = ReadSourceConfig();
    value["handover"]["s7_range_dropout_bridge_ms"] = 150;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_removed_s7_bridge.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, GcsNetFireDefaultsDisabled) {
    // 直控发射（65016）默认关闭：生产配置不声明 gcs_fire 字段时必须回退默认值，
    // 避免"装配即生效"把捕网通道挂到地面站任意帧上。
    const auto source = ReadSourceConfig();
    const auto config =
        drone::config::LoadAppConfig(SourceConfigPath(), "/opt/drone");
    const drone::config::AppConfig defaults;
    EXPECT_FALSE(config.actuator.gcs_fire_enabled);
    EXPECT_EQ(config.actuator.gcs_fire_cooldown.count(),
              ConfigMsOr(source, {"actuator", "gcs_fire_cooldown_ms"},
                         defaults.actuator.gcs_fire_cooldown.count()));

    // 显式删键：仍回退结构体默认 false + 默认冷却，而不是依赖 JSON 现值。
    ASSERT_TRUE(source.contains("actuator"));
    json value = source;
    value["actuator"].erase("gcs_fire_enabled");
    value["actuator"].erase("gcs_fire_cooldown_ms");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_gcs_fire_default.json");
    const auto fallback =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_FALSE(fallback.actuator.gcs_fire_enabled);
    EXPECT_EQ(fallback.actuator.gcs_fire_cooldown,
              drone::config::ActuatorConfig{}.gcs_fire_cooldown);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsGcsFireWithInterceptionBothEnabled) {
    // 直控发射与自动拦截共用同一执行器：同时开启必须在加载期 fail-fast。
    json value = ReadSourceConfig();
    value["actuator"]["gcs_fire_enabled"] = true;
    value["interception"]["enabled"] = true;
    const auto path = WriteTemporaryConfig(value, "drone_config_gcs_fire_mutex.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsGcsFireCooldownOutOfRange) {
    // 冷却下限 100ms：低于下限等同关闭防连点保护 → 拒绝。
    json value = ReadSourceConfig();
    value["actuator"]["gcs_fire_enabled"] = true;
    value["actuator"]["gcs_fire_cooldown_ms"] = 50;
    const auto path = WriteTemporaryConfig(value, "drone_config_gcs_fire_cooldown.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNonPositiveControllerLimits) {
    // max_speed_mps=0 → 拒绝
    json value = ReadSourceConfig();
    value["controller"]["max_speed_mps"] = 0.0;
    const auto path = WriteTemporaryConfig(value, "drone_config_controller_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ParsesFeedforwardConfig) {
    // P3：显式开关、独立前馈上限、KF 速度更新门限。
    json value = ReadSourceConfig();
    value["controller"]["enable_position_velocity_feedforward"] = true;
    value["controller"]["max_feedforward_mps"] = 3.5;
    value["target_estimator"]["min_velocity_position_updates"] = 7;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_feedforward.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_TRUE(config.controller.enable_position_velocity_feedforward);
    EXPECT_DOUBLE_EQ(config.controller.max_feedforward_mps, 3.5);
    EXPECT_EQ(config.target_estimator.min_velocity_position_updates, 7u);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNonPositiveFeedforwardLimit) {
    json value = ReadSourceConfig();
    value["controller"]["max_feedforward_mps"] = 0.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_feedforward_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsFeedforwardAboveMaxSpeed) {
    // 前馈是水平速度上限的一部分：超过 max_speed 只会被下游钳掉，配置期拒绝。
    json value = ReadSourceConfig();
    value["controller"]["max_speed_mps"] = 2.0;
    value["controller"]["max_feedforward_mps"] = 3.5;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_feedforward_above_speed.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsZeroVelocityUpdateThreshold) {
    json value = ReadSourceConfig();
    value["target_estimator"]["min_velocity_position_updates"] = 0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_velocity_updates_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ParsesInterceptionAndReturnHomeConfig) {
    json value = ReadSourceConfig();
    value["interception"]["enabled"] = true;
    value["interception"]["auto_authorize"] = false;
    value["interception"]["enter_s9_lock_frames"] = 7;
    value["interception"]["min_range_m"] = 3.5;
    value["interception"]["max_range_m"] = 14.0;
    value["visual_tracking"]["distance"]["d_exp_m"] = 4.0;
    value["interception"]["min_battery_percent"] = 35.0;
    value["interception"]["authorization_timeout_ms"] = 1500;
    value["return_home"]["enabled"] = true;
    value["return_home"]["altitude_m"] = 6.5;
    value["return_home"]["climb_rate_mps"] = 0.8;
    value["return_home"]["cruise_speed_mps"] = 4.5;
    value["return_home"]["accel_plan_mps2"] = 2.0;
    value["return_home"]["decel_plan_mps2"] = 2.5;
    value["return_home"]["brake_safety"] = 1.4;
    value["return_home"]["final_speed_mps"] = 1.2;
    value["return_home"]["final_zone_m"] = 8.0;
    value["return_home"]["arrival_radius_m"] = 1.5;
    value["return_home"]["arrival_vertical_m"] = 0.4;
    value["return_home"]["arrival_speed_mps"] = 0.3;
    value["return_home"]["arrival_hold_ms"] = 800;
    value["return_home"]["timeout_ms"] = 45000;
    value["return_home"]["fire_timeout_ms"] = 2500;
    value["return_home"]["command_retry_ms"] = 700;
    const auto path = WriteTemporaryConfig(
        value, "drone_config_interception_return.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_TRUE(config.interception.enabled);
    EXPECT_FALSE(config.interception.auto_authorize);
    EXPECT_EQ(config.interception.enter_s9_lock_frames, 7u);
    EXPECT_DOUBLE_EQ(config.interception.min_range_m, 3.5);
    EXPECT_DOUBLE_EQ(config.interception.max_range_m, 14.0);
    EXPECT_DOUBLE_EQ(config.interception.min_battery_percent, 35.0);
    EXPECT_EQ(config.interception.authorization_timeout,
              std::chrono::milliseconds(1500));
    EXPECT_TRUE(config.return_home.enabled);
    EXPECT_DOUBLE_EQ(config.return_home.altitude_m, 6.5);
    EXPECT_DOUBLE_EQ(config.return_home.climb_rate_mps, 0.8);
    EXPECT_DOUBLE_EQ(config.return_home.cruise_speed_mps, 4.5);
    EXPECT_DOUBLE_EQ(config.return_home.accel_plan_mps2, 2.0);
    EXPECT_DOUBLE_EQ(config.return_home.decel_plan_mps2, 2.5);
    EXPECT_DOUBLE_EQ(config.return_home.brake_safety, 1.4);
    EXPECT_DOUBLE_EQ(config.return_home.final_speed_mps, 1.2);
    EXPECT_DOUBLE_EQ(config.return_home.final_zone_m, 8.0);
    EXPECT_DOUBLE_EQ(config.return_home.arrival_radius_m, 1.5);
    EXPECT_DOUBLE_EQ(config.return_home.arrival_vertical_m, 0.4);
    EXPECT_DOUBLE_EQ(config.return_home.arrival_speed_mps, 0.3);
    EXPECT_EQ(config.return_home.arrival_hold, std::chrono::milliseconds(800));
    EXPECT_EQ(config.return_home.timeout, std::chrono::milliseconds(45000));
    EXPECT_EQ(config.return_home.fire_timeout, std::chrono::milliseconds(2500));
    EXPECT_EQ(config.return_home.command_retry, std::chrono::milliseconds(700));
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNonPositiveReturnClimbRate) {
    // 返航爬升率/巡航速度必须为正：0 或负数会让位置引导限速失效或反向推进。
    json value = ReadSourceConfig();
    value["return_home"]["climb_rate_mps"] = 0.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_return_climb_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidInterceptionRange) {
    json value = ReadSourceConfig();
    value["interception"]["min_range_m"] = 12.0;
    value["interception"]["max_range_m"] = 5.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_interception_range_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsDExpOutsideInterceptionWindow) {
    // S7 保持距离必须落在 S9 入口窗口内，否则 interception.enabled=true 时
    // S7 永远停在窗口外、S9 不可达（2026-11-11 审计结论）。
    json value = ReadSourceConfig();
    value["interception"]["enabled"] = true;
    value["interception"]["min_range_m"] = 2.0;
    value["interception"]["max_range_m"] = 8.0;
    value["visual_tracking"]["distance"]["d_exp_m"] = 10.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_dexp_outside_window.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInvalidReturnHomeAltitude) {
    json value = ReadSourceConfig();
    value["return_home"]["altitude_m"] = 0.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_return_home_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsInterceptionEnabledWithoutReturnHome) {
    json value = ReadSourceConfig();
    value["interception"]["enabled"] = true;
    value["return_home"]["enabled"] = false;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_interception_no_return.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 捕网执行器（actuator 节）：机载只保存 Actuator Set N 与归一化控制量；
// PWM 输出功能/映射区间在 PX4 侧配置。单发默认 -0.7 发射、0.0 待机。
TEST(ConfigTest, ActuatorSectionDefaultsParse) {
    // 缺省解析测试：整节缺席时回退 ActuatorConfig 结构体默认，不依赖生产 JSON。
    json value = ReadSourceConfig();
    value.erase("actuator");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_default.json");
    const auto config =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const drone::config::ActuatorConfig defaults;
    EXPECT_EQ(config.actuator.type, defaults.type);
    EXPECT_EQ(config.actuator.net_channel, defaults.net_channel);
    EXPECT_DOUBLE_EQ(config.actuator.net_fire_norm, defaults.net_fire_norm);
    EXPECT_DOUBLE_EQ(config.actuator.net_idle_norm, defaults.net_idle_norm);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ParsesActuatorSection) {
    json value = ReadSourceConfig();
    value["actuator"]["type"] = "single_pwm";
    value["actuator"]["net_channel"] = 5;
    value["actuator"]["net_fire_norm"] = -0.5;
    value["actuator"]["net_idle_norm"] = 0.1;
    const auto path = WriteTemporaryConfig(value, "drone_config_actuator.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.actuator.type, "single_pwm");
    EXPECT_EQ(config.actuator.net_channel, 5);
    EXPECT_DOUBLE_EQ(config.actuator.net_fire_norm, -0.5);
    EXPECT_DOUBLE_EQ(config.actuator.net_idle_norm, 0.1);
    std::filesystem::remove(path);
}

TEST(ConfigTest, AcceptsActuatorNormBoundaries) {
    drone::config::ActuatorConfig actuator;
    actuator.net_fire_norm = -1.0;
    actuator.net_idle_norm = 1.0;
    EXPECT_NO_THROW(actuator.Validate());
}

TEST(ConfigTest, RejectsUnsupportedActuatorType) {
    // 类型键为后续多发实现预留；未接入的类型必须 fail-fast，不能静默回退。
    json value = ReadSourceConfig();
    value["actuator"]["type"] = "multi_pwm";
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_type_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsActuatorChannelOutOfRange) {
    // MAV_CMD_DO_SET_ACTUATOR 仅 6 个执行器组：net_channel=7 → 拒绝
    json value = ReadSourceConfig();
    value["actuator"]["net_channel"] = 7;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_channel_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsActuatorNormOutOfRange) {
    // MAV_CMD_DO_SET_ACTUATOR 控制量为 -1..1；超出即拒绝。
    json value = ReadSourceConfig();
    value["actuator"]["net_fire_norm"] = 1.5;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_norm_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsEqualActuatorNorm) {
    json value = ReadSourceConfig();
    value["actuator"]["net_idle_norm"] = -0.7;  // 与发射值相同
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_equal_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 捕网执行器 ACK 复位时序：发射 ACK 后保持 reset_delay 再发复位，
// 复位 ACK 后再稳定 reset_settle 才回 Ready（多发用，单发默认 0）。
TEST(ConfigTest, ActuatorResetTimingDefaults) {
    // 删键解析：回退 ActuatorConfig 结构体默认时序。
    json value = ReadSourceConfig();
    value["actuator"].erase("reset_delay_ms");
    value["actuator"].erase("reset_settle_ms");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_timing_default.json");
    const auto config =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const drone::config::ActuatorConfig defaults;
    EXPECT_EQ(config.actuator.reset_delay, defaults.reset_delay);
    EXPECT_EQ(config.actuator.reset_settle, defaults.reset_settle);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ParsesActuatorResetTiming) {
    json value = ReadSourceConfig();
    value["actuator"]["reset_delay_ms"] = 1000;
    value["actuator"]["reset_settle_ms"] = 200;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_timing.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.actuator.reset_delay, std::chrono::milliseconds(1000));
    EXPECT_EQ(config.actuator.reset_settle, std::chrono::milliseconds(200));
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsNegativeActuatorResetTiming) {
    json value = ReadSourceConfig();
    value["actuator"]["reset_delay_ms"] = -1;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_actuator_timing_bad.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsConfigurationWithNoEnabledDataLink) {
    json value = ReadSourceConfig();
    value["runtime"]["enable_video"] = false;
    value["runtime"]["enable_px4"] = false;
    value["runtime"]["enable_ground_station"] = false;
    value["runtime"]["enable_target_estimator"] = false;
    value["runtime"]["enable_visual_monitor"] = false;
    const auto path = WriteTemporaryConfig(value, "drone_config_empty_runtime.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 自动起飞（takeoff 节，2026-10-22）：默认值与生产配置解析；
// 低电门限不使用本地电量百分比。
TEST(ConfigTest, TakeoffDefaultsAndParse) {
    // 缺省解析测试：整节缺席时逐项等于 TakeoffConfig 结构体默认。
    json value = ReadSourceConfig();
    value.erase("takeoff");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_takeoff_default.json");
    const auto config =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const drone::config::TakeoffConfig defaults;
    EXPECT_DOUBLE_EQ(config.takeoff.height_m, defaults.height_m);
    EXPECT_DOUBLE_EQ(config.takeoff.climb_rate_mps, defaults.climb_rate_mps);
    EXPECT_EQ(config.takeoff.bootstrap_lead, defaults.bootstrap_lead);
    EXPECT_EQ(config.takeoff.mode_timeout, defaults.mode_timeout);
    EXPECT_EQ(config.takeoff.arm_timeout, defaults.arm_timeout);
    EXPECT_EQ(config.takeoff.bootstrap_timeout, defaults.bootstrap_timeout);
    EXPECT_EQ(config.takeoff.target_hold_max, defaults.target_hold_max);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsBadTakeoffTimeouts) {
    json value = ReadSourceConfig();
    value["takeoff"]["bootstrap_timeout_ms"] = 4000;
    const auto path = WriteTemporaryConfig(value, "drone_config_takeoff_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 目标保持累计上限：非正数拒绝；缺席回退默认 60s（2026-10-22）。
TEST(ConfigTest, RejectsBadTakeoffHoldMax) {
    json value = ReadSourceConfig();
    value["takeoff"]["target_hold_max_ms"] = 0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_takeoff_hold_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, TakeoffHoldMaxDefaultsWhenAbsent) {
    json value = ReadSourceConfig();
    value["takeoff"].erase("target_hold_max_ms");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_takeoff_hold_default.json");
    const auto config =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.takeoff.target_hold_max,
              drone::config::TakeoffConfig{}.target_hold_max);
    std::filesystem::remove(path);
}

TEST(ConfigTest, NoLocalTakeoffBatteryPercent) {
    json value = ReadSourceConfig();
    EXPECT_FALSE(value["takeoff"].contains("min_battery_percent"));
}

// ---- 围栏与区域缓存（2026-10-29）----

TEST(ConfigTest, FenceDefaultsApplyWhenSectionMissing) {
    json value = ReadSourceConfig();
    value.erase("fence");
    const auto path = WriteTemporaryConfig(value, "drone_config_fence_default.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    // 段缺席时围栏默认**开启**（2026-10-29 维护者裁决：围栏只有多边形一种，
    // 开机按 fence.default_* 以 Home 为中心生成默认区域）。
    EXPECT_TRUE(config.fence.enabled);
    EXPECT_EQ(config.fence.violation_debounce.count(), 1500);
    EXPECT_DOUBLE_EQ(config.fence.boundary_margin_m, 1.0);
    EXPECT_DOUBLE_EQ(config.fence.boundary_warn_m, 10.0);
    // 越界深度容差/回界滞回/S5 贴边保持（2026-11-12）。
    EXPECT_DOUBLE_EQ(config.fence.violation_depth_m, 1.5);
    EXPECT_DOUBLE_EQ(config.fence.violation_hysteresis_m, 0.5);
    EXPECT_TRUE(config.fence.guide_hold_enabled);
    EXPECT_DOUBLE_EQ(config.fence.guide_hold_release_m, 2.0);
    EXPECT_DOUBLE_EQ(config.fence.guard_decel_mps2, 2.0);
    EXPECT_DOUBLE_EQ(config.fence.guard_reaction_s, 0.2);
    EXPECT_DOUBLE_EQ(config.fence.target_outside_release_m, 50.0);
    EXPECT_EQ(config.fence.target_outside_release_hold.count(), 10000);
    EXPECT_TRUE(config.fence.follow_zone_action);
    EXPECT_EQ(config.fence.violation_action, drone::common::FenceAction::kReturn);
    EXPECT_EQ(config.fence.status_period.count(), 1000);
    // 控制器围栏边距由 fence 节拷贝（控制器不自读 fence 节）。
    EXPECT_DOUBLE_EQ(config.controller.fence_margin_m, 1.0);
    std::filesystem::remove(path);
}

TEST(ConfigTest, FenceSectionOverridesDefaults) {
    json value = ReadSourceConfig();
    value["fence"]["enabled"] = true;
    value["fence"]["violation_debounce_ms"] = 800;
    value["fence"]["boundary_margin_m"] = 2.5;
    value["fence"]["boundary_warn_m"] = 15.0;
    value["fence"]["violation_depth_m"] = 2.0;
    value["fence"]["violation_hysteresis_m"] = 0.8;
    value["fence"]["guide_hold_enabled"] = false;
    value["fence"]["guide_hold_release_m"] = 3.0;
    value["fence"]["guard_decel_mps2"] = 2.5;
    value["fence"]["guard_reaction_s"] = 0.3;
    value["fence"]["target_outside_release_m"] = 40.0;
    value["fence"]["target_outside_release_hold_ms"] = 5000;
    value["fence"]["violation_action"] = 2;  // land
    const auto path = WriteTemporaryConfig(value, "drone_config_fence_override.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_TRUE(config.fence.enabled);
    EXPECT_EQ(config.fence.violation_debounce.count(), 800);
    EXPECT_DOUBLE_EQ(config.fence.boundary_margin_m, 2.5);
    EXPECT_DOUBLE_EQ(config.controller.fence_margin_m, 2.5);
    EXPECT_DOUBLE_EQ(config.fence.violation_depth_m, 2.0);
    EXPECT_DOUBLE_EQ(config.fence.violation_hysteresis_m, 0.8);
    EXPECT_FALSE(config.fence.guide_hold_enabled);
    EXPECT_DOUBLE_EQ(config.fence.guide_hold_release_m, 3.0);
    EXPECT_DOUBLE_EQ(config.fence.guard_decel_mps2, 2.5);
    EXPECT_DOUBLE_EQ(config.fence.guard_reaction_s, 0.3);
    EXPECT_DOUBLE_EQ(config.fence.target_outside_release_m, 40.0);
    EXPECT_EQ(config.fence.target_outside_release_hold.count(), 5000);
    EXPECT_EQ(config.fence.violation_action, drone::common::FenceAction::kLand);
    // 2026-12-03 P0-2：相对路径按可执行文件目录解析，不得拼成 config/config/zone.json。
    EXPECT_EQ(config.fence.zone_cache_path, "/opt/drone/config/zone.json");
    std::filesystem::remove(path);
}

// 2026-10-30 审查修复：fence.default_* 的 0/越界/倒挂值归一化。旧实现里
// default_zone_id/default_version=0 会让 EnsureDefaultFenceZone 永不生成区域
// （开机无围栏、也不落盘），半边长<=0 会让默认区域退化成空多边形，
// 高度带倒挂则把默认区域整段判为越界。
TEST(ConfigTest, FenceInvalidDefaultsNormalized) {
    json value = ReadSourceConfig();
    value["fence"]["default_zone_id"] = 0;
    value["fence"]["default_version"] = 0;
    value["fence"]["default_half_side_m"] = 0.0;
    value["fence"]["default_alt_min_m"] = 40.0;
    value["fence"]["default_alt_max_m"] = 10.0;
    value["fence"]["default_action"] = 9;  // 越界枚举（> kLand）
    const auto path =
        WriteTemporaryConfig(value, "drone_config_fence_invalid_defaults.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.fence.default_zone_id, 1);
    EXPECT_EQ(config.fence.default_version, 1);
    EXPECT_DOUBLE_EQ(config.fence.default_half_side_m, 100.0);
    // 高度带倒挂（min=40 > max=10）时下限回退 0、保留操作者给的上限 10。
    EXPECT_DOUBLE_EQ(config.fence.default_alt_min_m, 0.0);
    EXPECT_DOUBLE_EQ(config.fence.default_alt_max_m, 10.0);
    EXPECT_EQ(config.fence.default_action, drone::common::FenceAction::kReturn);
    std::filesystem::remove(path);
}

// 2026-11-12：回界滞回必须落在越界深度容差带内。滞回 > 深度会让清除阈值
// 跑到边界内侧，飞机停在界外但仍在容差内时一直累计越界时长，容差形同虚设。
TEST(ConfigTest, FenceHysteresisExceedsDepthRejected) {
    json value = ReadSourceConfig();
    value["fence"]["violation_depth_m"] = 1.0;
    value["fence"]["violation_hysteresis_m"] = 1.5;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_fence_hysteresis.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, FenceWarnDistanceBelowMarginRejected) {
    json value = ReadSourceConfig();
    value["fence"]["boundary_margin_m"] = 5.0;
    value["fence"]["boundary_warn_m"] = 2.0;
    const auto path = WriteTemporaryConfig(value, "drone_config_fence_warn.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 2026-11-12：末端低速档顶速不得高于巡航顶速（否则剖面自相矛盾）。
TEST(ConfigTest, ReturnHomeFinalSpeedAboveCruiseRejected) {
    json value = ReadSourceConfig();
    value["return_home"]["cruise_speed_mps"] = 2.0;
    value["return_home"]["final_speed_mps"] = 3.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_return_final_speed.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ReturnHomeHeadingModeValidated) {
    json value = ReadSourceConfig();
    value["return_home"]["heading_mode"] = 2;
    const auto path = WriteTemporaryConfig(value, "drone_config_heading_mode.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ReturnHomeHeadingDefaultsToVelocityDirection) {
    json value = ReadSourceConfig();
    value["return_home"].erase("heading_mode");
    const auto path = WriteTemporaryConfig(value, "drone_config_heading_default.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    const drone::config::ReturnHomeConfig defaults;
    EXPECT_EQ(config.return_home.heading_mode, defaults.heading_mode);
    EXPECT_DOUBLE_EQ(config.return_home.heading_rate_limit_dps,
                     defaults.heading_rate_limit_dps);
    EXPECT_DOUBLE_EQ(config.return_home.heading_accel_limit_dps2,
                     defaults.heading_accel_limit_dps2);
    std::filesystem::remove(path);
}

// 降落两段（landing 节，2026-12-23 分层降落重构）：生产配置解析 + 显式覆盖 + 老键静默忽略。
TEST(ConfigTest, LandingDefaultsAndParse) {
    // 缺省解析：整节缺席时逐项等于 LandingConfig 结构体默认，不读取生产调参值。
    {
        json value = ReadSourceConfig();
        value.erase("landing");
        const auto path = WriteTemporaryConfig(
            value, "drone_config_landing_default.json");
        const auto config =
            drone::config::LoadAppConfig(path.string(), "/opt/drone");
        const drone::config::LandingConfig defaults;
        EXPECT_EQ(config.landing.enabled, defaults.enabled);
        EXPECT_DOUBLE_EQ(config.landing.descend_target_ag_m,
                         defaults.descend_target_ag_m);
        EXPECT_DOUBLE_EQ(config.landing.descend_speed_mps,
                         defaults.descend_speed_mps);
        EXPECT_DOUBLE_EQ(config.landing.descend_slow_speed_mps,
                         defaults.descend_slow_speed_mps);
        EXPECT_DOUBLE_EQ(config.landing.descend_slow_zone_m,
                         defaults.descend_slow_zone_m);
        EXPECT_DOUBLE_EQ(config.landing.handover_alt_tolerance_m,
                         defaults.handover_alt_tolerance_m);
        EXPECT_DOUBLE_EQ(config.landing.handover_vz_mps,
                         defaults.handover_vz_mps);
        EXPECT_DOUBLE_EQ(config.landing.handover_horizontal_m,
                         defaults.handover_horizontal_m);
        EXPECT_EQ(config.landing.handover_hold, defaults.handover_hold);
        EXPECT_EQ(config.landing.descent_timeout, defaults.descent_timeout);
        std::filesystem::remove(path);
    }

    // 显式覆盖：全部给定值必须原样解析；老配置残留键静默忽略，不抛异常。
    json value = ReadSourceConfig();
    value["landing"] = json::object();
    value["landing"]["enabled"] = false;
    value["landing"]["descend_target_ag_m"] = 2.0;
    value["landing"]["descend_speed_mps"] = 1.0;
    value["landing"]["descend_slow_speed_mps"] = 0.4;
    value["landing"]["descend_slow_zone_m"] = 4.0;
    value["landing"]["handover_alt_tolerance_m"] = 0.25;
    value["landing"]["handover_vz_mps"] = 0.3;
    value["landing"]["handover_horizontal_m"] = 0.8;
    value["landing"]["handover_hold_ms"] = 800;
    value["landing"]["descent_timeout_ms"] = 60000;
    value["landing"]["baro_mismatch_m"] = 99.0;
    value["landing"]["baro_mismatch_hold_ms"] = 1;
    value["landing"]["landed_max_agl_m"] = 99.0;
    value["landing"]["landed_agl_timeout_ms"] = 1;
    value["landing"]["abort_on_mismatch"] = false;
    value["landing"]["require_height_consistency_m"] = 99.0;
    const auto path = WriteTemporaryConfig(value, "drone_config_landing_parse.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_FALSE(config.landing.enabled);
    EXPECT_DOUBLE_EQ(config.landing.descend_target_ag_m, 2.0);
    EXPECT_DOUBLE_EQ(config.landing.descend_speed_mps, 1.0);
    EXPECT_DOUBLE_EQ(config.landing.descend_slow_speed_mps, 0.4);
    EXPECT_DOUBLE_EQ(config.landing.descend_slow_zone_m, 4.0);
    EXPECT_DOUBLE_EQ(config.landing.handover_alt_tolerance_m, 0.25);
    EXPECT_DOUBLE_EQ(config.landing.handover_vz_mps, 0.3);
    EXPECT_DOUBLE_EQ(config.landing.handover_horizontal_m, 0.8);
    EXPECT_EQ(config.landing.handover_hold.count(), 800);
    EXPECT_EQ(config.landing.descent_timeout.count(), 60000);
    std::filesystem::remove(path);
}

// 低速档必须真的比主降速慢：否则"进入低空降速"这层保护名存实亡。
TEST(ConfigTest, LandingSlowSpeedNotBelowMainSpeedRejected) {
    json value = ReadSourceConfig();
    value["landing"]["descend_speed_mps"] = 0.5;
    value["landing"]["descend_slow_speed_mps"] = 0.5;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_landing_slow_speed.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 低速档切换高度必须高于交段高度：否则还没进低速档就已经交段。
TEST(ConfigTest, LandingSlowZoneNotAboveTargetRejected) {
    json value = ReadSourceConfig();
    value["landing"]["descend_target_ag_m"] = 2.0;
    value["landing"]["descend_slow_zone_m"] = 2.0;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_landing_slow_zone.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 测距雷达（radar 节，2026-11-18 P5）：四个键都能覆盖成给定值；整节缺席时
// 回退默认（enabled=false = 高度出口行为与 P5 之前逐位一致），并把配置映射成
// 高度出口判据参数（`ToGateParams()`，避免各处各写一份阈值）。
TEST(ConfigTest, RadarConfigParsesAllKeys) {
    json defaults_json = ReadSourceConfig();
    defaults_json.erase("radar");  // 整节缺席
    const auto defaults_path =
        WriteTemporaryConfig(defaults_json, "drone_config_radar_default.json");
    const auto defaults =
        drone::config::LoadAppConfig(defaults_path.string(), "/opt/drone");
    const drone::config::RadarConfig struct_defaults;
    EXPECT_FALSE(defaults.radar.enabled) << "硬件未到时默认不进高度链";
    EXPECT_FALSE(defaults.radar.preflight_required);
    EXPECT_EQ(defaults.radar.min_signal_quality,
              struct_defaults.min_signal_quality);
    EXPECT_EQ(defaults.radar.stale, struct_defaults.stale);
    const auto default_gate = defaults.radar.ToGateParams();
    EXPECT_EQ(default_gate.enabled, struct_defaults.enabled);
    EXPECT_EQ(default_gate.min_signal_quality,
              struct_defaults.min_signal_quality);
    EXPECT_EQ(default_gate.stale_ms,
              static_cast<uint32_t>(struct_defaults.stale.count()));
    std::filesystem::remove(defaults_path);

    json value = ReadSourceConfig();
    value["radar"] = json::object();
    value["radar"]["enabled"] = true;
    value["radar"]["preflight_required"] = true;
    value["radar"]["min_signal_quality"] = 45;
    value["radar"]["stale_ms"] = 500;
    const auto path = WriteTemporaryConfig(value, "drone_config_radar_parse.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_TRUE(config.radar.enabled);
    EXPECT_TRUE(config.radar.preflight_required);
    EXPECT_EQ(config.radar.min_signal_quality, 45U);
    EXPECT_EQ(config.radar.stale.count(), 500);
    const auto gate = config.radar.ToGateParams();
    EXPECT_TRUE(gate.enabled);
    EXPECT_EQ(gate.min_signal_quality, 45U);
    EXPECT_EQ(gate.stale_ms, 500U)
        << "stale(str::chrono) 必须映射成 RadarGateParams.stale_ms";
    std::filesystem::remove(path);
}

// "只装雷达不进高度链"是没意义的组合：门禁拿它卡起飞，就必须真的在用。
TEST(ConfigTest, RadarPreflightRequiredWithoutEnabledRejected) {
    json value = ReadSourceConfig();
    value["radar"] = json::object();
    value["radar"]["preflight_required"] = true;  // enabled 保持默认 false
    const auto path =
        WriteTemporaryConfig(value, "drone_config_radar_preflight.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 质量门槛范围 [0,100]：1 是 MAVLink 的 invalid 专用值（单独拒绝），
// 101 超百分比上限。101 必须先按 int 读再校验，否则塞进 uint8_t 会静默截断。
TEST(ConfigTest, RadarSignalQualityOutOfRangeRejected) {
    json one = ReadSourceConfig();
    one["radar"] = json::object();
    one["radar"]["min_signal_quality"] = 1;
    const auto one_path =
        WriteTemporaryConfig(one, "drone_config_radar_quality_one.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(one_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(one_path);

    json high = ReadSourceConfig();
    high["radar"] = json::object();
    high["radar"]["min_signal_quality"] = 101;
    const auto high_path =
        WriteTemporaryConfig(high, "drone_config_radar_quality_high.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(high_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(high_path);
}

// 时效下限 50ms：填成 10ms 等于永远过期（超量程时驱动干脆不发数据，
// 时效判据就是这条防线本身）。
TEST(ConfigTest, RadarStaleTooSmallRejected) {
    json value = ReadSourceConfig();
    value["radar"] = json::object();
    value["radar"]["enabled"] = true;
    value["radar"]["stale_ms"] = 10;
    const auto path = WriteTemporaryConfig(value, "drone_config_radar_stale.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 估计器异常观测配置（estimator_guard 节，2026-12-23 分层架构重构）：整节缺席时全部回退
// 默认值，且默认关闭（enabled=false；显式置 true 仅开启纯观测日志，不主动抢控或冻结）。
TEST(ConfigTest, EstimatorGuardDefaultsWhenSectionMissing) {
    json value = ReadSourceConfig();
    value.erase("estimator_guard");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_estimator_guard_default.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_FALSE(config.estimator_guard.enabled);
    EXPECT_DOUBLE_EQ(config.estimator_guard.z_jump_m, 2.0);
    EXPECT_DOUBLE_EQ(config.estimator_guard.z_jump_speed_margin_m, 0.1);
    EXPECT_DOUBLE_EQ(config.estimator_guard.xy_jump_m, 2.0);
    EXPECT_DOUBLE_EQ(config.estimator_guard.xy_jump_speed_margin_m, 0.3);
    EXPECT_DOUBLE_EQ(config.estimator_guard.height_mismatch_m, 0.0);
    EXPECT_DOUBLE_EQ(config.estimator_guard.radar_height_mismatch_m, 2.0);
    EXPECT_DOUBLE_EQ(config.estimator_guard.radar_compare_near_home_m, 10.0);
    EXPECT_EQ(config.estimator_guard.height_mismatch_hold.count(), 3000);
    EXPECT_EQ(config.estimator_guard.local_position_stale.count(), 1000);
    // 默认故障掩码 = 仅 bit11 ACCEL_ERROR（0x800），必选可用位 = 0x13。
    EXPECT_EQ(config.estimator_guard.bad_estimator_flag_mask, 0x800u);
    EXPECT_EQ(config.estimator_guard.required_estimator_flag_mask, 0x13u);
    // 默认悬停自愈返航配置（2026-12-10）：全自动、单次飞行最多 2 次、连续稳定 6s/总窗 20s。
    EXPECT_TRUE(config.estimator_guard.auto_recover_return);
    EXPECT_EQ(config.estimator_guard.max_recover_attempts, 2u);
    EXPECT_EQ(config.estimator_guard.recover_verify_hold.count(), 6000);
    EXPECT_EQ(config.estimator_guard.recover_verify_timeout.count(), 20000);
    EXPECT_DOUBLE_EQ(config.estimator_guard.recover_max_height_diff_m, 2.5);
    EXPECT_DOUBLE_EQ(config.estimator_guard.recover_max_horiz_speed_mps, 0.8);
    EXPECT_DOUBLE_EQ(config.estimator_guard.recover_max_vert_speed_mps, 0.5);
    EXPECT_DOUBLE_EQ(config.estimator_guard.recover_max_tilt_deg, 15.0);
    EXPECT_EQ(config.estimator_guard.recover_offboard_timeout.count(), 4000);
    std::filesystem::remove(path);
}

// 只写部分键时其余键回退默认；老配置残留的 escape_* 键静默忽略。
TEST(ConfigTest, EstimatorGuardPartialOverridesKeepDefaultsAndIgnoreLegacyEscape) {
    json value = ReadSourceConfig();
    json partial = json::object();
    partial["enabled"] = true;
    partial["z_jump_m"] = 1.2;
    partial["radar_height_mismatch_m"] = 1.8;
    // 老配置残留键应静默忽略，即使值越界也不报错。
    partial["escape_enabled"] = true;
    partial["escape_climb_mps"] = 99.0;
    partial["escape_climb_max_m"] = 99.0;
    partial["escape_climb_max_ms"] = 1;
    value["estimator_guard"] = partial;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_estimator_guard_partial.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_TRUE(config.estimator_guard.enabled);
    EXPECT_DOUBLE_EQ(config.estimator_guard.z_jump_m, 1.2);
    EXPECT_DOUBLE_EQ(config.estimator_guard.radar_height_mismatch_m, 1.8);
    // 未写的键仍是默认值。
    EXPECT_DOUBLE_EQ(config.estimator_guard.xy_jump_m, 2.0);
    EXPECT_DOUBLE_EQ(config.estimator_guard.height_mismatch_m, 0.0);
    EXPECT_DOUBLE_EQ(config.estimator_guard.radar_compare_near_home_m, 10.0);
    EXPECT_EQ(config.estimator_guard.height_mismatch_hold.count(), 3000);
    EXPECT_EQ(config.estimator_guard.local_position_stale.count(), 1000);
    EXPECT_EQ(config.estimator_guard.bad_estimator_flag_mask, 0x800u);
    EXPECT_EQ(config.estimator_guard.required_estimator_flag_mask, 0x13u);
    EXPECT_TRUE(config.estimator_guard.auto_recover_return);
    EXPECT_EQ(config.estimator_guard.max_recover_attempts, 2u);
    std::filesystem::remove(path);
}

// 越界阈值在加载期拒绝：填错一个数量级就是漏报或误报（比默认值更危险）。
TEST(ConfigTest, EstimatorGuardOutOfRangeRejected) {
    // z 单拍跳变门限 10 m：现场 9 m 的重置就漏报了。
    json jump = ReadSourceConfig();
    jump["estimator_guard"] = json::object();
    jump["estimator_guard"]["z_jump_m"] = 10.0;
    const auto jump_path =
        WriteTemporaryConfig(jump, "drone_config_estimator_guard_jump.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(jump_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(jump_path);

    // 高度不一致的 hold 50 ms：正常噪声抖一下就会切 HOLD（误报）。
    json hold = ReadSourceConfig();
    hold["estimator_guard"] = json::object();
    hold["estimator_guard"]["height_mismatch_hold_ms"] = 50;
    const auto hold_path =
        WriteTemporaryConfig(hold, "drone_config_estimator_guard_hold.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(hold_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(hold_path);

    // height_mismatch_m 非 0 且低于 0.5m 拒绝；显式 0.0 与 3.0 均放行。
    json baro_bad = ReadSourceConfig();
    baro_bad["estimator_guard"] = json::object();
    baro_bad["estimator_guard"]["height_mismatch_m"] = 0.2;
    const auto baro_bad_path = WriteTemporaryConfig(
        baro_bad, "drone_config_estimator_guard_baro_bad.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(baro_bad_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(baro_bad_path);

    json baro_ok = ReadSourceConfig();
    baro_ok["estimator_guard"] = json::object();
    baro_ok["estimator_guard"]["height_mismatch_m"] = 3.0;
    const auto baro_ok_path = WriteTemporaryConfig(
        baro_ok, "drone_config_estimator_guard_baro_ok.json");
    EXPECT_DOUBLE_EQ(
        drone::config::LoadAppConfig(baro_ok_path.string(), "/opt/drone")
            .estimator_guard.height_mismatch_m,
        3.0);
    std::filesystem::remove(baro_ok_path);

    // radar_height_mismatch_m 越界拒绝（下限 0.5m，上限 10.0m）。
    json radar_mismatch = ReadSourceConfig();
    radar_mismatch["estimator_guard"] = json::object();
    radar_mismatch["estimator_guard"]["radar_height_mismatch_m"] = 0.2;
    const auto radar_path = WriteTemporaryConfig(
        radar_mismatch, "drone_config_estimator_guard_radar_mismatch.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(radar_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(radar_path);

    // 悬停复核总窗不得小于连续稳定时长，最大自愈次数不得为负或超上限。
    json bad_recover = ReadSourceConfig();
    bad_recover["estimator_guard"] = json::object();
    bad_recover["estimator_guard"]["recover_verify_hold_ms"] = 8000;
    bad_recover["estimator_guard"]["recover_verify_timeout_ms"] = 5000;
    const auto recover_path = WriteTemporaryConfig(
        bad_recover, "drone_config_estimator_guard_bad_recover.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(recover_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(recover_path);

    json bad_attempts = ReadSourceConfig();
    bad_attempts["estimator_guard"] = json::object();
    bad_attempts["estimator_guard"]["max_recover_attempts"] = -1;
    const auto attempts_path = WriteTemporaryConfig(
        bad_attempts, "drone_config_estimator_guard_bad_attempts.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(attempts_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(attempts_path);
}

// flags 掩码：显式非 0 原样保存（位值由 ESTIMATOR_STATUS_FLAGS 定义），
// 显式 0 不被默认值覆盖（0 表示关闭该判据，本身有语义）。
TEST(ConfigTest, EstimatorGuardFlagMaskPreservedWhenExplicit) {
    json explicit_mask = ReadSourceConfig();
    json mask = json::object();
    mask["bad_estimator_flag_mask"] = 1;
    mask["required_estimator_flag_mask"] = 0x17;
    explicit_mask["estimator_guard"] = mask;
    const auto mask_path = WriteTemporaryConfig(
        explicit_mask, "drone_config_estimator_guard_masks.json");
    const auto masked =
        drone::config::LoadAppConfig(mask_path.string(), "/opt/drone");
    EXPECT_EQ(masked.estimator_guard.bad_estimator_flag_mask, 1u);
    EXPECT_EQ(masked.estimator_guard.required_estimator_flag_mask, 0x17u);
    std::filesystem::remove(mask_path);

    json zero_mask = ReadSourceConfig();
    json zero = json::object();
    zero["bad_estimator_flag_mask"] = 0;
    zero["required_estimator_flag_mask"] = 0;
    zero_mask["estimator_guard"] = zero;
    const auto zero_path = WriteTemporaryConfig(
        zero_mask, "drone_config_estimator_guard_masks_zero.json");
    const auto zeroed = drone::config::LoadAppConfig(zero_path.string(), "/opt/drone");
    EXPECT_EQ(zeroed.estimator_guard.bad_estimator_flag_mask, 0u);
    EXPECT_EQ(zeroed.estimator_guard.required_estimator_flag_mask, 0u);
    std::filesystem::remove(zero_path);
}

// 任务级重置动作（mission 节，2026-11-17 P4b）：整节缺席时全部回退默认值。
// 默认就是"清状态 + 重启 PX4"（reset_reboot_px4=true）；2026-11-04 的旧语义
// （只清状态、不重启）不是默认。
TEST(ConfigTest, MissionDefaultsWhenSectionMissing) {
    json value = ReadSourceConfig();
    value.erase("mission");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_mission_default.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_TRUE(config.mission.reset_reboot_px4);
    EXPECT_EQ(config.mission.reboot_timeout.count(), 90000);
    EXPECT_EQ(config.mission.reboot_retry, 3);
    EXPECT_EQ(config.mission.reboot_min_interval.count(), 30000);
    std::filesystem::remove(path);
}

// 只写部分键时其余键回退默认（回滚开关可以单独关，不必整节照抄）。
TEST(ConfigTest, MissionPartialOverrideKeepsDefaults) {
    json value = ReadSourceConfig();
    json partial = json::object();
    partial["reset_reboot_px4"] = false;
    partial["reboot_retry"] = 5;
    value["mission"] = partial;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_mission_partial.json");
    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_FALSE(config.mission.reset_reboot_px4);
    EXPECT_EQ(config.mission.reboot_retry, 5);
    // 未写的键仍是默认值。
    EXPECT_EQ(config.mission.reboot_timeout.count(), 90000);
    EXPECT_EQ(config.mission.reboot_min_interval.count(), 30000);
    std::filesystem::remove(path);
}

// 越界在加载期拒绝：超时太短会在飞控还没起来时判超时，重试 0 次等于不发 246。
TEST(ConfigTest, MissionOutOfRangeRejected) {
    // 重启超时 50 ms：低于下限（100 ms）——超时只影响诊断时机，下限放到 100 ms
    // 是为了让单测能用几百毫秒窗口覆盖超时分支，但不能填到"比一帧决策周期还短"。
    json timeout = ReadSourceConfig();
    timeout["mission"] = json::object();
    timeout["mission"]["reboot_timeout_ms"] = 50;
    const auto timeout_path =
        WriteTemporaryConfig(timeout, "drone_config_mission_timeout.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(timeout_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(timeout_path);

    // 重试 0 次：一条 246 都不发，"清状态 + 重启 PX4"的语义名存实亡。
    json retry = ReadSourceConfig();
    retry["mission"] = json::object();
    retry["mission"]["reboot_retry"] = 0;
    const auto retry_path =
        WriteTemporaryConfig(retry, "drone_config_mission_retry.json");
    EXPECT_THROW((void)drone::config::LoadAppConfig(retry_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(retry_path);
}

// ---- 围栏区域缓存（ZoneStore）测试辅助 ----

// 合法缓存基线：约 44m×39m 的矩形，满足 ValidateZone 的面积/边长/高度带要求。
drone::common::FenceZone MakeValidZoneCache() {
    drone::common::FenceZone zone;
    zone.protocol_version = 1;
    zone.zone_id = 7;
    zone.version = 3;
    zone.type = drone::common::FenceZoneType::kPolygon;
    zone.action = drone::common::FenceAction::kReturn;
    zone.altitude_reference = 1;
    zone.alt_min_m = 0.0;
    zone.alt_max_m = 100.0;
    zone.vertices = {{28.8605, 105.4958},
                     {28.8605, 105.4962},
                     {28.8601, 105.4962},
                     {28.8601, 105.4958}};
    return zone;
}

// 每个用例使用独立的临时目录，避免 ctest 并行/残留文件互相干扰。
std::filesystem::path MakeZoneStoreTestDir(const std::string& name) {
    const auto dir =
        std::filesystem::temp_directory_path() /
        ("drone_zone_store_" +
         std::to_string(static_cast<long>(getpid())) + "_" + name);
    std::filesystem::remove_all(dir);
    return dir;
}

// 直接写缓存 JSON（不经 Save），用于模拟旧缓存/被改坏的缓存并单测 Load 校验。
void WriteZoneCacheJson(const std::filesystem::path& path,
                        const drone::common::FenceZone& zone,
                        bool include_reference = true) {
    json root;
    root["schema"] = drone::config::ZoneStore::kSchemaVersion;
    root["protocol_version"] = zone.protocol_version;
    root["zone_id"] = zone.zone_id;
    root["version"] = zone.version;
    root["type"] = static_cast<int>(zone.type);
    const char* action = "return";
    if (zone.action == drone::common::FenceAction::kHold) {
        action = "hold";
    } else if (zone.action == drone::common::FenceAction::kLand) {
        action = "land";
    }
    root["action"] = action;
    root["altitude_reference"] = zone.altitude_reference;
    root["alt_min_m"] = zone.alt_min_m;
    root["alt_max_m"] = zone.alt_max_m;
    if (include_reference) {
        root["ref_lat_1e7"] = zone.ref_lat_1e7;
        root["ref_lon_1e7"] = zone.ref_lon_1e7;
    }
    json vertices = json::array();
    for (const auto& vertex : zone.vertices) {
        vertices.push_back({{"latitude_deg", vertex.latitude_deg},
                            {"longitude_deg", vertex.longitude_deg}});
    }
    root["vertices"] = vertices;
    std::ofstream output(path);
    output << root.dump(2);
}

// 生成 count 个互不重复、按圆周排列的凸多边形顶点（半径 100m，相邻边 >0.5m）。
std::vector<drone::common::FenceVertex> MakeConvexVertices(std::size_t count) {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kCenterLatDeg = 23.1200;
    constexpr double kCenterLonDeg = 113.1200;
    constexpr double kRadiusM = 100.0;
    constexpr double kMetersPerDegreeLat = 111320.0;
    const double meters_per_degree_lon =
        kMetersPerDegreeLat * std::cos(kCenterLatDeg * kPi / 180.0);
    std::vector<drone::common::FenceVertex> vertices;
    vertices.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double angle =
            2.0 * kPi * static_cast<double>(i) / static_cast<double>(count);
        drone::common::FenceVertex vertex;
        vertex.latitude_deg =
            kCenterLatDeg + kRadiusM * std::cos(angle) / kMetersPerDegreeLat;
        vertex.longitude_deg =
            kCenterLonDeg + kRadiusM * std::sin(angle) / meters_per_degree_lon;
        vertices.push_back(vertex);
    }
    return vertices;
}

TEST(ZoneStoreTest, SaveThenLoadRoundTrips) {
    const auto path =
        std::filesystem::temp_directory_path() / "drone_zone_roundtrip.json";
    std::filesystem::remove(path);

    drone::common::FenceZone zone;
    zone.protocol_version = 1;
    zone.zone_id = 7;
    zone.version = 3;
    zone.type = drone::common::FenceZoneType::kPolygon;
    zone.action = drone::common::FenceAction::kReturn;
    zone.altitude_reference = 1;
    zone.alt_min_m = 0.0;
    zone.alt_max_m = 100.0;
    zone.vertices = {{28.8605, 105.4958},
                     {28.8605, 105.4962},
                     {28.8601, 105.4962},
                     {28.8601, 105.4958}};
    ASSERT_TRUE(drone::config::ZoneStore::Save(path.string(), zone));

    const auto loaded = drone::config::ZoneStore::Load(path.string());
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(loaded->zone_id, 7U);
    EXPECT_EQ(loaded->version, 3U);
    EXPECT_EQ(loaded->action, drone::common::FenceAction::kReturn);
    EXPECT_EQ(loaded->altitude_reference, 1U);
    EXPECT_DOUBLE_EQ(loaded->alt_max_m, 100.0);
    ASSERT_EQ(loaded->vertices.size(), 4U);
    EXPECT_NEAR(loaded->vertices[0].latitude_deg, 28.8605, 1e-9);
    EXPECT_NEAR(loaded->vertices[2].longitude_deg, 105.4962, 1e-9);
    std::filesystem::remove(path);
}

// 2026-12-03 P2-1：配置层四类修正的回归用例（键位错配 / 假配置键 / 未透传 /
// 截断绕过校验）。
TEST(ConfigTest, StatusSendIntervalReadsFromSendIntervalMs) {
    // health/mission 周期与其它遥测周期同处 ground_station.send_interval_ms；
    // 旧实现读 ground_station.status_send_interval_ms，生产改配置一直不生效。
    json value = ReadSourceConfig();
    value["ground_station"]["send_interval_ms"]["health"] = 700;
    value["ground_station"]["send_interval_ms"]["mission"] = 300;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_status_interval_from_rates.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.ground_station.health_status_send_interval.count(), 700);
    EXPECT_EQ(config.ground_station.mission_status_send_interval.count(), 300);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ApproachStandoffIsNotReadFromJson) {
    // standoff 唯一来源是 handover.arrival_radius_m - 0.1（装配期注入）；
    // JSON 里的 approach.speed_law.standoff_m 必须被忽略，否则就是假配置键。
    json value = ReadSourceConfig();
    value["approach"]["speed_law"]["standoff_m"] = 9.9;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_standoff_ignored.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_DOUBLE_EQ(config.approach.speed_law.standoff_m, 2.9);
    std::filesystem::remove(path);
}

TEST(ConfigTest, VideoStrideAndReconnectForwardedToUvcAndSplitter) {
    json value = ReadSourceConfig();
    value["video"]["stride_alignment"] = 128;
    value["video"]["reconnect_delay_ms"] = 1500;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_video_stride_shared.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(config.decoder.stride_alignment, 128U);
    // UVC 采集与双目拆分同用一份 stride，避免下游按不同 stride 读脏列。
    EXPECT_EQ(config.stereo_splitter.stride_alignment, 128U);
    EXPECT_EQ(config.compositor.stride_alignment, 128U);
    // UVC 断流重连间隔与 RTSP 同源。
    EXPECT_EQ(config.uvc_camera.reconnect_delay.count(), 1500);
    EXPECT_EQ(config.camera.reconnect_delay.count(), 1500);
    std::filesystem::remove(path);
}

TEST(ConfigTest, Px4SectionOptionalWhenPx4Disabled) {
    // enable_px4=false（只跑视频/视觉）不再强制 px4 整节存在。
    json value = ReadSourceConfig();
    value.erase("px4");
    value["runtime"]["enable_px4"] = false;
    value["runtime"]["enable_control"] = false;
    value["runtime"]["enable_ground_station"] = false;
    value["runtime"]["enable_target_estimator"] = false;
    value["runtime"]["enable_visual_position_fusion"] = false;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_px4_section_optional.json");

    const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_FALSE(config.runtime.enable_px4);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsMissingPx4SectionWhenPx4Enabled) {
    // 反向保证：启用 PX4 时缺该节仍是硬错误。
    json value = ReadSourceConfig();
    value.erase("px4");
    const auto path =
        WriteTemporaryConfig(value, "drone_config_px4_section_required.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsOutOfRangeReturnHeadingMode) {
    // 257 曾被 static_cast<uint8_t> 截断成 1（合法值），配置写错无法发现。
    json value = ReadSourceConfig();
    value["return_home"]["heading_mode"] = 257;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_heading_mode_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(ConfigTest, RejectsOutOfRangeFenceDefaultZoneId) {
    // 65537 曾被 static_cast<uint16_t> 截断成 1，与地面站缓存的区域版本号撞车。
    json value = ReadSourceConfig();
    value["fence"]["default_zone_id"] = 65537;
    const auto path =
        WriteTemporaryConfig(value, "drone_config_fence_zone_id_invalid.json");

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove(path);
}

// 2026-12-03 JSON 瘦身：`extends` 配置继承（深度合并、相对路径、防环）。
namespace {

/// 把 value 写到 dir/name，返回完整路径。
std::filesystem::path WriteJsonFile(const std::filesystem::path& dir,
                                    const char* name, const json& value) {
    std::filesystem::create_directories(dir);
    const auto path = dir / name;
    std::ofstream output(path);
    output << value.dump(2);
    return path;
}

}  // namespace

TEST(ConfigTest, ExtendsInheritsParentAndOverridesOnlyChildKeys) {
    // 子配置只写差异项；其余全部继承父配置，且必须走完全相同的解析/校验路径。
    const auto dir =
        std::filesystem::temp_directory_path() / "drone_config_extends_ok";
    std::filesystem::remove_all(dir);
    json parent = ReadSourceConfig();
    parent["runtime"]["enable_control"] = false;
    parent["interception"]["max_range_m"] = 6.5;
    WriteJsonFile(dir, "parent.json", parent);

    json child = json::object();
    child["extends"] = "parent.json";
    child["interception"]["max_range_m"] = 7.5;
    const auto child_path = WriteJsonFile(dir, "child.json", child);
    CopyRectifyMatricesBeside(child_path);

    const auto config =
        drone::config::LoadAppConfig(child_path.string(), "/opt/drone");
    // 子配置覆盖生效
    EXPECT_DOUBLE_EQ(config.interception.max_range_m, 7.5);
    // 父配置的其余键被继承（enable_control 来自父配置的 false）
    EXPECT_FALSE(config.runtime.enable_control);
    EXPECT_TRUE(config.runtime.enable_px4);
    EXPECT_EQ(config.controller.period.count(), 33);
    std::filesystem::remove_all(dir);
}

TEST(ConfigTest, ExtendsDeepMergesNestedObjects) {
    // 嵌套对象逐键递归：子只覆盖个别叶子，父的兄弟键必须保留。
    const auto dir =
        std::filesystem::temp_directory_path() / "drone_config_extends_deep";
    std::filesystem::remove_all(dir);
    json parent = ReadSourceConfig();
    parent["fence"]["default_half_side_m"] = 60.0;
    parent["fence"]["default_alt_max_m"] = 45.0;
    WriteJsonFile(dir, "parent.json", parent);

    json child = json::object();
    child["extends"] = "parent.json";
    child["fence"]["default_alt_max_m"] = 33.0;
    const auto child_path = WriteJsonFile(dir, "child.json", child);
    CopyRectifyMatricesBeside(child_path);

    const auto config =
        drone::config::LoadAppConfig(child_path.string(), "/opt/drone");
    EXPECT_DOUBLE_EQ(config.fence.default_alt_max_m, 33.0);   // 子覆盖
    EXPECT_DOUBLE_EQ(config.fence.default_half_side_m, 60.0); // 父保留
    std::filesystem::remove_all(dir);
}

TEST(ConfigTest, ExtendsChainsMultipleLevels) {
    // 父配置自己也可以带 extends（最多 4 层）。
    const auto dir =
        std::filesystem::temp_directory_path() / "drone_config_extends_chain";
    std::filesystem::remove_all(dir);
    json grand = ReadSourceConfig();
    grand["handover"]["arrival_radius_m"] = 3.5;
    WriteJsonFile(dir, "grand.json", grand);

    json mid = json::object();
    mid["extends"] = "grand.json";
    mid["handover"]["arrival_vertical_m"] = 1.5;
    WriteJsonFile(dir, "mid.json", mid);

    json leaf = json::object();
    leaf["extends"] = "mid.json";
    leaf["handover"]["fow_margin_deg"] = 7.0;
    const auto leaf_path = WriteJsonFile(dir, "leaf.json", leaf);
    CopyRectifyMatricesBeside(leaf_path);

    const auto config =
        drone::config::LoadAppConfig(leaf_path.string(), "/opt/drone");
    EXPECT_DOUBLE_EQ(config.handover.arrival_radius_m, 3.5);
    EXPECT_DOUBLE_EQ(config.handover.arrival_vertical_m, 1.5);
    EXPECT_DOUBLE_EQ(config.handover.fow_margin_deg, 7.0);
    std::filesystem::remove_all(dir);
}

TEST(ConfigTest, ExtendsRejectsMissingParent) {
    const auto dir =
        std::filesystem::temp_directory_path() / "drone_config_extends_missing";
    std::filesystem::remove_all(dir);
    json child = json::object();
    child["extends"] = "does_not_exist.json";
    const auto child_path = WriteJsonFile(dir, "child.json", child);

    EXPECT_THROW((void)drone::config::LoadAppConfig(child_path.string(), "/opt/drone"),
                 std::runtime_error);
    std::filesystem::remove_all(dir);
}

TEST(ConfigTest, ExtendsRejectsNonStringValue) {
    const auto dir =
        std::filesystem::temp_directory_path() / "drone_config_extends_bad_type";
    std::filesystem::remove_all(dir);
    json child = json::object();
    child["extends"] = 42;
    const auto child_path = WriteJsonFile(dir, "child.json", child);

    EXPECT_THROW((void)drone::config::LoadAppConfig(child_path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove_all(dir);
}

TEST(ConfigTest, ExtendsRejectsCycleOverDepthLimit) {
    // 自引用：a.json extends a.json，靠层级上限判死并给可定位的错误。
    const auto dir =
        std::filesystem::temp_directory_path() / "drone_config_extends_cycle";
    std::filesystem::remove_all(dir);
    json self = json::object();
    self["extends"] = "self.json";
    const auto path = WriteJsonFile(dir, "self.json", self);

    EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                 std::invalid_argument);
    std::filesystem::remove_all(dir);
}

TEST(ConfigTest, ProductionSitlConfigsResolveThroughExtends) {
    // 仓库内全部 SITL 配置均走 extends 继承 config.json：期望值由
    // “子覆盖 → 父配置 → C++ 默认”动态解析，生产调参变化无需同步改测试；
    // 重点验证 SITL 差异项真正生效、继承未丢失派生关系。
    const std::string config_dir = std::string(TEST_SOURCE_DIR) + "/config";
    const json base = ReadSourceConfig();
    const drone::config::AppConfig defaults;
    auto resolved_ms = [&base](const json& child,
                               std::initializer_list<const char*> path,
                               long long fallback) -> long long {
        if (const json* value = FindConfigValue(child, path)) {
            return value->get<long long>();
        }
        return ConfigMsOr(base, path, fallback);
    };
    auto expect_derived_camera = [&base](const json& child,
                                         const std::string& label,
                                         const drone::config::AppConfig& config) {
        if (!config.runtime.enable_stereo_ranging ||
            FindConfigValue(child, {"visual_tracking", "camera"}) != nullptr ||
            FindConfigValue(base, {"visual_tracking", "camera"}) != nullptr) {
            return;
        }
        EXPECT_EQ(static_cast<int>(config.visual_tracking.camera.image_width),
                  config.stereo_rectify.view_width)
            << label;
        EXPECT_EQ(static_cast<int>(config.visual_tracking.camera.image_height),
                  config.stereo_rectify.view_height)
            << label;
        EXPECT_DOUBLE_EQ(config.visual_tracking.camera.fx_px,
                         config.stereo_rectify.k_ref[0])
            << label;
        EXPECT_DOUBLE_EQ(config.visual_tracking.camera.fy_px,
                         config.stereo_rectify.k_ref[4])
            << label;
        EXPECT_DOUBLE_EQ(config.visual_tracking.camera.cx_px,
                         config.stereo_rectify.k_ref[2])
            << label;
        EXPECT_DOUBLE_EQ(config.visual_tracking.camera.cy_px,
                         config.stereo_rectify.k_ref[5])
            << label;
    };

    // px4_sitl_assignment.json：继承主配置，仅覆盖指定差异项。
    const std::string assignment_file = config_dir + "/px4_sitl_assignment.json";
    const json assignment_json = ReadConfigFile(assignment_file);
    const auto assignment =
        drone::config::LoadAppConfig(assignment_file, "/opt/drone");
    EXPECT_EQ(assignment.px4.transport,
              ResolvedConfigValueOr<std::string>(
                  assignment_json, base, {"px4", "transport"},
                  defaults.px4.transport));
    EXPECT_EQ(assignment.runtime.enable_visual_position_fusion,
              ResolvedConfigValueOr<bool>(
                  assignment_json, base,
                  {"runtime", "enable_visual_position_fusion"},
                  defaults.runtime.enable_visual_position_fusion));
    EXPECT_EQ(assignment.radar.enabled,
              ResolvedConfigValueOr<bool>(assignment_json, base,
                                          {"radar", "enabled"},
                                          defaults.radar.enabled));
    EXPECT_EQ(assignment.ground_station.serial.device,
              ResolvedConfigValueOr<std::string>(
                  assignment_json, base,
                  {"ground_station", "serial", "device"},
                  defaults.ground_station.serial.device));
    EXPECT_DOUBLE_EQ(
        assignment.controller.max_speed_mps,
        ResolvedConfigValueOr<double>(assignment_json, base,
                                      {"controller", "max_speed_mps"},
                                      defaults.controller.max_speed_mps));
    EXPECT_DOUBLE_EQ(
        assignment.interception.max_range_m,
        ResolvedConfigValueOr<double>(assignment_json, base,
                                      {"interception", "max_range_m"},
                                      defaults.interception.max_range_m));
    expect_derived_camera(assignment_json, "assignment", assignment);

    // px4_sitl.json：SITL 整定覆盖项 + 共享的 PX4 解析路径。
    const std::string sitl_file = config_dir + "/px4_sitl.json";
    const json sitl_json = ReadConfigFile(sitl_file);
    const auto sitl = drone::config::LoadAppConfig(sitl_file, "/opt/drone");
    EXPECT_EQ(sitl.px4.transport,
              ResolvedConfigValueOr<std::string>(sitl_json, base,
                                                 {"px4", "transport"},
                                                 defaults.px4.transport));
    expect_derived_camera(sitl_json, "sitl", sitl);
    EXPECT_DOUBLE_EQ(sitl.controller.max_speed_mps,
                     ResolvedConfigValueOr<double>(
                         sitl_json, base, {"controller", "max_speed_mps"},
                         defaults.controller.max_speed_mps));
    EXPECT_DOUBLE_EQ(sitl.controller.max_accel_mps2,
                     ResolvedConfigValueOr<double>(
                         sitl_json, base, {"controller", "max_accel_mps2"},
                         defaults.controller.max_accel_mps2));
    EXPECT_EQ(sitl.controller.enable_position_velocity_feedforward,
              ResolvedConfigValueOr<bool>(
                  sitl_json, base,
                  {"controller", "enable_position_velocity_feedforward"},
                  defaults.controller.enable_position_velocity_feedforward));
    EXPECT_DOUBLE_EQ(sitl.visual_tracking.distance.d_exp_m,
                     ResolvedConfigValueOr<double>(
                         sitl_json, base,
                         {"visual_tracking", "distance", "d_exp_m"},
                         defaults.visual_tracking.distance.d_exp_m));
    EXPECT_EQ(sitl.handover.distance_lost_ms.count(),
              resolved_ms(sitl_json, {"handover", "distance_lost_ms"},
                          defaults.handover.distance_lost_ms.count()));

    // LoadPx4LinkConfig 与 LoadAppConfig 共享同一 extends+协议默认解析路径。
    const auto sitl_px4 = drone::config::LoadPx4LinkConfig(sitl_file);
    EXPECT_EQ(sitl_px4.transport,
              ResolvedConfigValueOr<std::string>(sitl_json, base,
                                                 {"px4", "transport"},
                                                 defaults.px4.transport));
    EXPECT_EQ(sitl_px4.setpoint_send_interval.count(),
              ResolvedExplicitOrControlPeriodMs(
                  sitl_json, base, {"px4", "setpoint_send_interval_ms"}));
    // 遥测请求表：条数与每一项都来自子配置/父配置的显式列表，未显式给出时
    // 才回退 DefaultPx4MessageIntervalRequests()（含 20ms 与 50ms 项）。
    std::vector<std::pair<uint32_t, int32_t>> expected_requests;
    if (const json* items =
            FindConfigValue(sitl_json, {"px4", "message_interval_requests"})) {
        expected_requests = IntervalRequestsFromJson(*items);
    } else if (const json* items =
                   FindConfigValue(base, {"px4", "message_interval_requests"})) {
        expected_requests = IntervalRequestsFromJson(*items);
    } else {
        for (const auto& item :
             drone::communication::DefaultPx4MessageIntervalRequests()) {
            expected_requests.emplace_back(item.message_id, item.interval_us);
        }
    }
    ASSERT_EQ(sitl_px4.message_interval_requests.size(),
              expected_requests.size());
    for (std::size_t i = 0; i < expected_requests.size(); ++i) {
        EXPECT_EQ(sitl_px4.message_interval_requests[i].message_id,
                  expected_requests[i].first);
        EXPECT_EQ(sitl_px4.message_interval_requests[i].interval_us,
                  expected_requests[i].second);
    }

    // px4_sitl_return.json：仅显式开启拦截并用父配置的返航/接近参数。
    const std::string return_file = config_dir + "/px4_sitl_return.json";
    const json return_json = ReadConfigFile(return_file);
    const auto sitl_return =
        drone::config::LoadAppConfig(return_file, "/opt/drone");
    EXPECT_EQ(sitl_return.px4.transport,
              ResolvedConfigValueOr<std::string>(
                  return_json, base, {"px4", "transport"},
                  defaults.px4.transport));
    EXPECT_EQ(sitl_return.interception.enabled,
              ResolvedConfigValueOr<bool>(return_json, base,
                                          {"interception", "enabled"},
                                          defaults.interception.enabled));
    expect_derived_camera(return_json, "return", sitl_return);
    EXPECT_DOUBLE_EQ(sitl_return.visual_tracking.distance.d_exp_m,
                     ResolvedConfigValueOr<double>(
                         return_json, base,
                         {"visual_tracking", "distance", "d_exp_m"},
                         defaults.visual_tracking.distance.d_exp_m));
    EXPECT_DOUBLE_EQ(sitl_return.controller.max_speed_mps,
                     ResolvedConfigValueOr<double>(
                         return_json, base, {"controller", "max_speed_mps"},
                         defaults.controller.max_speed_mps));
}

TEST(ConfigTest, RejectsStereoCameraIntrinsicsOrResolutionMismatch) {
    // 1) 误填物理右目 K_aux 内参（cx=620.73 偏 54px）必须加载期 fail-fast
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["camera"]["fx_px"] = 1007.82;
        value["visual_tracking"]["camera"]["fy_px"] = 1008.02;
        value["visual_tracking"]["camera"]["cx_px"] = 620.73;
        value["visual_tracking"]["camera"]["cy_px"] = 532.07;
        const auto path = WriteTemporaryConfig(value, "drone_config_wrong_eye_kaux.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    // 2) UVC 单目尺寸与校正矩阵 view 尺寸不一致必须拒绝
    {
        json value = ReadSourceConfig();
        value["video"]["uvc_width"] = 3840;
        value["video"]["uvc_height"] = 1080;
        const auto path = WriteTemporaryConfig(value, "drone_config_uvc_rectify_mismatch.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    // 3) visual_tracking.camera 分辨率与校正矩阵不一致必须拒绝
    {
        json value = ReadSourceConfig();
        value["visual_tracking"]["camera"]["image_width"] = 1920;
        value["visual_tracking"]["camera"]["image_height"] = 1080;
        const auto path = WriteTemporaryConfig(value, "drone_config_vt_rectify_mismatch.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
}

TEST(ConfigTest, RejectsNarrowCastWrapAroundAndNegativeUnsignedFields) {
    // fence.violation_action=257 不得截断成 1(kReturn) 绕过校验
    {
        json value = ReadSourceConfig();
        value["fence"]["violation_action"] = 257;
        const auto path = WriteTemporaryConfig(value, "drone_config_fence_action_wrap.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    // fence.default_action=256 不得截断成 0(kHold)，应按越界回退 kReturn(1)
    {
        json value = ReadSourceConfig();
        value["fence"]["default_action"] = 256;
        const auto path = WriteTemporaryConfig(value, "drone_config_fence_default_wrap.json");
        const auto config = drone::config::LoadAppConfig(path.string(), "/opt/drone");
        EXPECT_EQ(config.fence.default_action, drone::common::FenceAction::kReturn);
        std::filesystem::remove(path);
    }
    // handover.enter_s6_lock_frames 负数不得回绕成极大 uint32
    {
        json value = ReadSourceConfig();
        value["handover"]["enter_s6_lock_frames"] = -1;
        const auto path = WriteTemporaryConfig(value, "drone_config_handover_neg.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
    // video.width 负数不得回绕成极大 uint32
    {
        json value = ReadSourceConfig();
        value["video"]["width"] = -1280;
        const auto path = WriteTemporaryConfig(value, "drone_config_video_width_neg.json");
        EXPECT_THROW((void)drone::config::LoadAppConfig(path.string(), "/opt/drone"),
                     std::invalid_argument);
        std::filesystem::remove(path);
    }
}

// interception.enter_s9_lock_frames 曾由 64 位 size_t 直接窄化到 uint32_t：
// 4294967297 被截成 1 后通过 Validate。修复后先按 64 位整数校验
// 1..UINT32_MAX，非法值必须抛 std::invalid_argument 且消息含字段名。
TEST(ConfigTest, RejectsOutOfRangeEnterS9LockFramesWithoutNarrowing) {
    constexpr const char* kField = "interception.enter_s9_lock_frames";
    for (const int64_t invalid : {int64_t{0}, int64_t{4294967296LL},
                                  int64_t{4294967297LL}}) {
        SCOPED_TRACE("enter_s9_lock_frames=" + std::to_string(invalid));
        json value = ReadSourceConfig();
        value["interception"]["enter_s9_lock_frames"] = invalid;
        const auto path = WriteTemporaryConfig(
            value, "drone_config_interception_lock_frames_range.json");
        try {
            (void)drone::config::LoadAppConfig(path.string(), "/opt/drone");
            ADD_FAILURE() << "越界值应抛 std::invalid_argument";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(kField), std::string::npos)
                << "错误消息必须包含字段名，实际: " << error.what();
        } catch (const std::exception& error) {
            ADD_FAILURE() << "应抛 std::invalid_argument，实际: " << error.what();
        }
        std::filesystem::remove(path);
    }
    for (const uint32_t valid :
         {uint32_t{1}, std::numeric_limits<uint32_t>::max()}) {
        SCOPED_TRACE("enter_s9_lock_frames=" + std::to_string(valid));
        json value = ReadSourceConfig();
        value["interception"]["enter_s9_lock_frames"] = valid;
        const auto path = WriteTemporaryConfig(
            value, "drone_config_interception_lock_frames_valid.json");
        const auto config =
            drone::config::LoadAppConfig(path.string(), "/opt/drone");
        EXPECT_EQ(config.interception.enter_s9_lock_frames, valid);
        std::filesystem::remove(path);
    }
}

// 2026-12-03 视觉距离通道 PID 整定护栏（配合 config.json 参数调整）。
// 目标：把"靠经验和嘴说"的三条约束变成回归断言，防止以后随手调参把接近段调成危险值。
// 2026-12-18：生产同源 SITL 整定将 distance.kp 1.0→1.8。旧断言要求“纯 P 在
// 整个测距有效域都不超过 sqrt(2·ax·e)”，只适用于 kp≤sqrt(2·ax/e_max) 的旧参数；
// kp=1.8 时大误差段由 TrackingControlLaw 已有的 forward_cap/retreat_cap 包络
// 硬钳位接管。这里只做配置层权限核算：
//   ① 纯 P 不被包络截断的线性区 e_linear=2·ax/kp² 必须覆盖积分分离带，
//      否则积分带内 P 已失真，下面的积分权限没有意义；
//   ② 积分满幅与接近速度上限按线性区上界核算；
//   ③ 最大测距误差处的包络速度不得超过 approach_velocity_limit。
// 运行期是否真的按包络钳位由 TrackingControlLawTest 的生产参数行为测试验证，
// 本测试不重复同义反复的公式断言；禁止删除②③或放宽行为测试。
TEST(ConfigTest, VisualDistancePidRespectsBrakingEnvelopeAndIntegralAuthority) {
    const auto config =
        drone::config::LoadAppConfig(SourceConfigPath(), "/opt/drone");
    const auto& distance = config.visual_tracking.distance;
    const double accel = config.visual_tracking.accel_limit.ax_mps2;
    ASSERT_GT(accel, 0.0);

    // 测距有效域上界：z = fxb / disp，取 fxb 与 disp_min_px 的配置值（单一真源）。
    // 超出该距离后测距无效，由相对估计器 range_valid=false 冻结距离通道，
    // 不再受此 PID 控制。
    ASSERT_GT(config.stereo_rectify.fxb_m_px, 0.0);
    ASSERT_GT(config.stereo_ranger.disp_min_px, 0.0);
    const double range_max_m =
        config.stereo_rectify.fxb_m_px / config.stereo_ranger.disp_min_px;
    const double e_max = range_max_m - distance.d_exp_m;
    ASSERT_GT(e_max, 0.0) << "保持距离超过双目有效域，距离通道永远吃不到误差";

    // ① 纯 P 线性区上界：P 速度 kp·e 不超过运行期制动包络 sqrt(2a·e) 的最大误差
    //    e_linear = 2a/kp²（封顶 e_max）。要求它覆盖积分分离门限：门限内允许
    //    PID 累积，此区必须在线性区，避免"包络截断 P 后仍把误差归因于积分"。
    const double e_linear =
        std::min(e_max, 2.0 * accel / (distance.kp * distance.kp));
    ASSERT_GT(e_linear, 0.0);
    EXPECT_GE(e_linear, distance.integral_separation_m)
        << "kp=" << distance.kp << " 的纯P线性区上界 " << e_linear
        << "m 小于积分分离门限 " << distance.integral_separation_m
        << "m：积分带内 P 已被运行期包络截断，积分权限核算失真";
    // 最大误差处包络速度必须被前向速度上限覆盖；否则实际限速会早于包络
    // 截断远距接近，配置名不副实。也保证运行期包络始终是有效上限。
    const double envelope_full_mps = std::sqrt(2.0 * accel * e_max);
    EXPECT_LE(envelope_full_mps, distance.approach_velocity_limit_mps + 1e-9)
        << "最大误差处制动包络速度超过 approach_velocity_limit";

    // ② 积分必须在线性区内真能起作用：ki·integral_limit 就是积分项满幅。
    //    低于 P 满幅的 25% 时积分只是噪声量级，ki/integral_limit 两个键等于摆设。
    const double p_full = distance.kp * e_linear;
    const double i_full = distance.ki * distance.integral_limit;
    EXPECT_GE(i_full, 0.25 * p_full)
        << "积分项满幅 " << i_full << " m/s 过低（P 满幅 " << p_full
        << " m/s），积分无法消除稳态误差";

    // ③ 接近速度上限必须高于线性区内 P+I 满幅，否则限速在包络接管前就截断指令。
    EXPECT_GE(distance.approach_velocity_limit_mps, p_full + i_full)
        << "approach_velocity_limit_mps="
        << distance.approach_velocity_limit_mps
        << " 小于 P+I 满幅 " << p_full + i_full << " m/s，接近段会被错误截顶";

    // ④ 两层测距时效判据不得重叠：控制律先按 distance_stale_ms 判"这一帧不新鲜"
    //    并冻结距离通道，状态机再按 distance_lost_ms 判"彻底不可用、退出 S7 回
    //    S5"。若两者相等或倒挂，刚判超龄就立刻退 S7，层间没有缓冲，S7↔S5 会在
    //    量程边界抖动。要求至少 2 倍余量。
    const double stale_ms =
        static_cast<double>(config.visual_tracking.control.distance_stale_ms);
    EXPECT_GE(static_cast<double>(config.handover.distance_lost_ms.count()),
              stale_ms * 2.0)
        << "handover.distance_lost_ms=" << config.handover.distance_lost_ms.count()
        << "ms 与 visual_tracking.control.distance_stale_ms=" << stale_ms
        << "ms 之间没有足够层级余量";
}

TEST(ConfigTest, ConfigSourceSummaryTracksEffectiveContentOnly) {
    const auto source = ReadSourceConfig();
    const auto baseline =
        drone::config::LoadAppConfig(SourceConfigPath(), "/opt/drone");
    const auto again =
        drone::config::LoadAppConfig(SourceConfigPath(), "/opt/drone");
    EXPECT_EQ(baseline.source_summary.entry_path, SourceConfigPath());
    EXPECT_EQ(baseline.source_summary.source_files,
              (std::vector<std::string>{SourceConfigPath()}));
    EXPECT_EQ(baseline.source_summary.merged_fingerprint,
              again.source_summary.merged_fingerprint);
    EXPECT_EQ(baseline.source_summary.merged_leaf_key_count,
              EffectiveJsonLeaves(source));
    EXPECT_EQ(baseline.source_summary.merged_fingerprint.size(), 16u);

    // 只改注释：指纹与叶子计数都不变（注释不是有效配置内容）。
    json comment_only = source;
    comment_only["_comment"] = "只改说明文字不应改变配置指纹";
    auto path = WriteTemporaryConfig(
        comment_only, "drone_config_summary_comment.json");
    const auto commented =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_EQ(commented.source_summary.merged_fingerprint,
              baseline.source_summary.merged_fingerprint);
    EXPECT_EQ(commented.source_summary.merged_leaf_key_count,
              baseline.source_summary.merged_leaf_key_count);
    std::filesystem::remove(path);

    // 改一个有效调参值：指纹必须变化，叶子计数不变。
    json tuned = source;
    const std::string old_level = ConfigValueOr<std::string>(
        source, {"log", "level"}, "info");
    tuned["log"]["level"] = old_level == "debug" ? "info" : "debug";
    path = WriteTemporaryConfig(tuned, "drone_config_summary_tuned.json");
    const auto changed =
        drone::config::LoadAppConfig(path.string(), "/opt/drone");
    EXPECT_NE(changed.source_summary.merged_fingerprint,
              baseline.source_summary.merged_fingerprint);
    EXPECT_EQ(changed.source_summary.merged_leaf_key_count,
              baseline.source_summary.merged_leaf_key_count);
    std::filesystem::remove(path);
}

TEST(ConfigTest, ConfigSourceSummaryListsExtendsChainInReadOrder) {
    const auto dir = std::filesystem::temp_directory_path() /
                     ("drone_config_summary_extends_" +
                      std::to_string(static_cast<long>(getpid())));
    std::filesystem::create_directories(dir);
    const json parent = ReadSourceConfig();
    WriteJsonFile(dir, "parent.json", parent);
    json child = json::object();
    child["extends"] = "parent.json";
    child["log"] = {{"level", "debug"}};
    const auto child_path = WriteJsonFile(dir, "child.json", child);
    CopyRectifyMatricesBeside(child_path);

    const auto config =
        drone::config::LoadAppConfig(child_path.string(), "/opt/drone");
    // 入口文件在前、父文件在后；extends 键本身不算有效叶子。
    EXPECT_EQ(config.source_summary.source_files,
              (std::vector<std::string>{child_path.string(),
                                        (dir / "parent.json").string()}));
    json merged = parent;
    merged["log"]["level"] = "debug";
    EXPECT_EQ(config.source_summary.merged_leaf_key_count,
              EffectiveJsonLeaves(merged));
    EXPECT_EQ(config.log.level, "debug");
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, MissingFileIsSilentNullopt) {
    const auto path =
        std::filesystem::temp_directory_path() / "drone_zone_absent.json";
    std::filesystem::remove(path);
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
}

TEST(ZoneStoreTest, InvalidContentRejected) {
    const auto path =
        std::filesystem::temp_directory_path() / "drone_zone_invalid.json";
    {
        std::ofstream output(path);
        output << R"({"schema":1,"zone_id":0,"version":1,"vertices":[]})";
    }
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
    {
        std::ofstream output(path);
        output << "not json";
    }
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
    std::filesystem::remove(path);
}

TEST(ZoneStoreTest, LoadRejectsSelfIntersectingCache) {
    const auto dir = MakeZoneStoreTestDir("self_intersection");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto path = dir / "zone.json";
    auto zone = MakeValidZoneCache();
    std::swap(zone.vertices[1], zone.vertices[2]);  // 矩形对角交换 → 领结自交
    WriteZoneCacheJson(path, zone);
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, LoadRejectsDuplicateVertexCache) {
    const auto dir = MakeZoneStoreTestDir("duplicate_vertex");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto path = dir / "zone.json";
    auto zone = MakeValidZoneCache();
    zone.vertices[1] = zone.vertices[0];
    WriteZoneCacheJson(path, zone);
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, LoadRejectsInvertedAltitudeBandCache) {
    const auto dir = MakeZoneStoreTestDir("inverted_altitude");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto path = dir / "zone.json";
    auto zone = MakeValidZoneCache();
    zone.alt_min_m = 20.0;
    zone.alt_max_m = 10.0;
    WriteZoneCacheJson(path, zone);
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, LoadRejectsInvalidAltitudeReferenceCache) {
    const auto dir = MakeZoneStoreTestDir("invalid_altitude_reference");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto path = dir / "zone.json";
    auto zone = MakeValidZoneCache();
    zone.altitude_reference = 2;
    WriteZoneCacheJson(path, zone);
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, LoadRejectsAboveProtocolMaxVerticesWithDistinctPoints) {
    const auto dir = MakeZoneStoreTestDir("too_many_vertices");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto path = dir / "zone.json";
    // 协议上限 8 个顶点：互不重复的凸八边形合法可加载。
    auto allowed = MakeValidZoneCache();
    allowed.vertices =
        MakeConvexVertices(drone::communication::kFenceMaxVertices);
    WriteZoneCacheJson(path, allowed);
    const auto loaded = drone::config::ZoneStore::Load(path.string());
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(loaded->vertices.size(),
              static_cast<std::size_t>(drone::communication::kFenceMaxVertices));
    // 在一条边上插入中点得到 9 个互不重复且几何仍合法的顶点，仅因超过上限被拒。
    auto nine_vertices = allowed.vertices;
    drone::common::FenceVertex midpoint;
    midpoint.latitude_deg =
        0.5 * (nine_vertices[0].latitude_deg + nine_vertices[1].latitude_deg);
    midpoint.longitude_deg =
        0.5 * (nine_vertices[0].longitude_deg + nine_vertices[1].longitude_deg);
    nine_vertices.insert(nine_vertices.begin() + 1, midpoint);
    auto too_many = MakeValidZoneCache();
    too_many.vertices = nine_vertices;
    ASSERT_EQ(too_many.vertices.size(),
              static_cast<std::size_t>(drone::communication::kFenceMaxVertices) +
                  1U);
    WriteZoneCacheJson(path, too_many);
    EXPECT_FALSE(drone::config::ZoneStore::Load(path.string()).has_value());
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, SaveThenLoadPreservesReferencePointForQuantizedEcho) {
    const auto dir = MakeZoneStoreTestDir("reference_roundtrip");
    const auto path = dir / "zone.json";
    const auto reloaded_path = dir / "zone_reloaded.json";
    constexpr int32_t kRefLat1e7 = 231230000;
    constexpr int32_t kRefLon1e7 = 1131230000;
    constexpr double kMetersPerDegreeLat = 111320.0;
    constexpr double kDegToRad = 0.017453292519943295;
    constexpr double kCmPerMeter = 100.0;
    const double ref_lat = static_cast<double>(kRefLat1e7) * 1e-7;
    const double ref_lon = static_cast<double>(kRefLon1e7) * 1e-7;
    const double lon_scale =
        kMetersPerDegreeLat * std::cos(ref_lat * kDegToRad);
    // 相对参考点的 int32 厘米偏移（north_cm, east_cm），构成合法矩形。
    const std::vector<std::pair<int32_t, int32_t>> kOffsets = {
        {1200, -800}, {2400, -800}, {2400, 1400}, {1200, 1400}};
    auto zone = MakeValidZoneCache();
    zone.ref_lat_1e7 = kRefLat1e7;
    zone.ref_lon_1e7 = kRefLon1e7;
    zone.vertices.clear();
    for (const auto& offset : kOffsets) {
        drone::common::FenceVertex vertex;
        vertex.latitude_deg = ref_lat +
                              static_cast<double>(offset.first) * 1e-2 /
                                  kMetersPerDegreeLat;
        vertex.longitude_deg = ref_lon +
                               static_cast<double>(offset.second) * 1e-2 /
                                   lon_scale;
        zone.vertices.push_back(vertex);
    }
    // 参考点非零，且不等于首顶点量化值（避免与 65022 首顶点兜底路径混淆）。
    ASSERT_NE(kRefLat1e7, 0);
    ASSERT_NE(kRefLon1e7, 0);
    ASSERT_NE(static_cast<int32_t>(std::llround(
                  zone.vertices.front().latitude_deg * 1e7)),
              kRefLat1e7);
    ASSERT_NE(static_cast<int32_t>(std::llround(
                  zone.vertices.front().longitude_deg * 1e7)),
              kRefLon1e7);

    ASSERT_TRUE(drone::config::ZoneStore::Save(path.string(), zone));
    {
        std::ifstream input(path);
        ASSERT_TRUE(input.is_open());
        json cached;
        input >> cached;
        EXPECT_EQ(cached.value("schema", 0),
                  drone::config::ZoneStore::kSchemaVersion);
        EXPECT_EQ(cached.value("ref_lat_1e7", 0), kRefLat1e7);
        EXPECT_EQ(cached.value("ref_lon_1e7", 0), kRefLon1e7);
    }
    const auto loaded = drone::config::ZoneStore::Load(path.string());
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(loaded->ref_lat_1e7, kRefLat1e7);
    EXPECT_EQ(loaded->ref_lon_1e7, kRefLon1e7);

    // 模拟 65022 v2 编码：按保存的参考点把顶点量化回 int32 厘米偏移。
    const auto quantized_echo = [&](const drone::common::FenceZone& value) {
        std::vector<std::pair<int32_t, int32_t>> offsets;
        const double echo_ref_lat =
            static_cast<double>(value.ref_lat_1e7) * 1e-7;
        const double echo_ref_lon =
            static_cast<double>(value.ref_lon_1e7) * 1e-7;
        const double echo_lon_scale =
            kMetersPerDegreeLat * std::cos(echo_ref_lat * kDegToRad);
        for (const auto& vertex : value.vertices) {
            offsets.emplace_back(
                static_cast<int32_t>(std::llround(
                    (vertex.latitude_deg - echo_ref_lat) *
                    kMetersPerDegreeLat * kCmPerMeter)),
                static_cast<int32_t>(std::llround(
                    (vertex.longitude_deg - echo_ref_lon) * echo_lon_scale *
                    kCmPerMeter)));
        }
        return offsets;
    };
    EXPECT_EQ(quantized_echo(*loaded), kOffsets);
    for (std::size_t i = 0; i < zone.vertices.size(); ++i) {
        EXPECT_DOUBLE_EQ(loaded->vertices[i].latitude_deg,
                         zone.vertices[i].latitude_deg);
        EXPECT_DOUBLE_EQ(loaded->vertices[i].longitude_deg,
                         zone.vertices[i].longitude_deg);
    }

    // 再落盘/重载一次：参考点与 65022 量化偏移仍逐项一致（回读稳定）。
    ASSERT_TRUE(
        drone::config::ZoneStore::Save(reloaded_path.string(), *loaded));
    const auto reloaded =
        drone::config::ZoneStore::Load(reloaded_path.string());
    ASSERT_TRUE(reloaded.has_value());
    EXPECT_EQ(reloaded->ref_lat_1e7, kRefLat1e7);
    EXPECT_EQ(reloaded->ref_lon_1e7, kRefLon1e7);
    EXPECT_EQ(quantized_echo(*reloaded), kOffsets);
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, LoadLegacyCacheWithoutReferencePointDefaultsToZero) {
    const auto dir = MakeZoneStoreTestDir("legacy_without_reference");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto path = dir / "zone.json";
    auto zone = MakeValidZoneCache();
    zone.ref_lat_1e7 = 231230000;
    zone.ref_lon_1e7 = 1131230000;
    WriteZoneCacheJson(path, zone, /*include_reference=*/false);
    const auto loaded = drone::config::ZoneStore::Load(path.string());
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(loaded->ref_lat_1e7, 0);
    EXPECT_EQ(loaded->ref_lon_1e7, 0);
    EXPECT_EQ(loaded->zone_id, zone.zone_id);
    EXPECT_EQ(loaded->version, zone.version);
    ASSERT_EQ(loaded->vertices.size(), zone.vertices.size());
    for (std::size_t i = 0; i < zone.vertices.size(); ++i) {
        EXPECT_DOUBLE_EQ(loaded->vertices[i].latitude_deg,
                         zone.vertices[i].latitude_deg);
        EXPECT_DOUBLE_EQ(loaded->vertices[i].longitude_deg,
                         zone.vertices[i].longitude_deg);
    }
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, SaveCreatesMissingParentDirectoriesAndRoundTrips) {
    const auto dir = MakeZoneStoreTestDir("create_parents");
    const auto path = dir / "nested" / "deeper" / "zone.json";
    ASSERT_FALSE(std::filesystem::exists(dir));
    const auto zone = MakeValidZoneCache();
    ASSERT_TRUE(drone::config::ZoneStore::Save(path.string(), zone));
    ASSERT_TRUE(std::filesystem::is_regular_file(path));
    EXPECT_FALSE(std::filesystem::exists(path.string() + ".tmp"));
    const auto loaded = drone::config::ZoneStore::Load(path.string());
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(loaded->zone_id, zone.zone_id);
    EXPECT_EQ(loaded->version, zone.version);
    ASSERT_EQ(loaded->vertices.size(), zone.vertices.size());
    // 再次保存覆盖已有缓存并保留新版本。
    auto updated = zone;
    updated.version = 4;
    ASSERT_TRUE(drone::config::ZoneStore::Save(path.string(), updated));
    const auto reloaded = drone::config::ZoneStore::Load(path.string());
    ASSERT_TRUE(reloaded.has_value());
    EXPECT_EQ(reloaded->version, 4U);
    EXPECT_FALSE(std::filesystem::exists(path.string() + ".tmp"));
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, SaveFailsCleanlyWhenParentIsRegularFile) {
    const auto dir = MakeZoneStoreTestDir("parent_is_file");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto parent_file = dir / "occupied";
    {
        std::ofstream output(parent_file);
        output << "keep-existing-content";
    }
    const auto path = parent_file / "zone.json";
    const auto temporary = std::filesystem::path(path.string() + ".tmp");
    EXPECT_FALSE(
        drone::config::ZoneStore::Save(path.string(), MakeValidZoneCache()));
    EXPECT_TRUE(std::filesystem::is_regular_file(parent_file));
    std::error_code exists_error;
    EXPECT_FALSE(std::filesystem::exists(temporary, exists_error));
    {
        std::ifstream input(parent_file);
        std::string content;
        std::getline(input, content);
        EXPECT_EQ(content, "keep-existing-content");
    }
    std::filesystem::remove_all(dir);
}

TEST(ZoneStoreTest, SaveRenameFailureRemovesTemporaryFile) {
    const auto dir = MakeZoneStoreTestDir("rename_failure");
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const auto path = dir / "zone.json";
    // 目标位置是已存在目录，rename 必然失败；旧目标不得被破坏且须清掉临时文件。
    ASSERT_TRUE(std::filesystem::create_directories(path));
    EXPECT_FALSE(
        drone::config::ZoneStore::Save(path.string(), MakeValidZoneCache()));
    EXPECT_TRUE(std::filesystem::is_directory(path));
    EXPECT_FALSE(std::filesystem::exists(path.string() + ".tmp"));
    std::filesystem::remove_all(dir);
}

}  // namespace
