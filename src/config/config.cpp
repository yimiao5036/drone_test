#include "config/config.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "common/logger.h"

namespace drone::config {
namespace {

using json = nlohmann::json;

// ============================================================================
// config —— 正式主程序配置文件加载与校验。
//
// 职责：
//   - 从 JSON 读取日志、runtime 开关、视频、YOLO、PX4、地面站等配置节；
//   - 统一做类型/范围/一致性校验（身份、端口、超时、队列容量、开关约束）；
//   - 将资源相对路径按可执行文件目录解析为绝对路径（如模型、日志目录）；
//   - 对 video.output_rtsp 的身份占位符做展开（如 /drone_{component}_{system}）。
// 边界：只做解析与校验，不创建任何设备/线程，不读取业务运行期状态。
// ============================================================================

// 读取 JSON 文件并解析为 nlohmann::json 对象；失败时抛带上下文的运行时异常。
json LoadJson(const std::string& path) {
    std::ifstream input(path);
    if (!input.is_open()) {
        throw std::runtime_error("无法打开配置文件: " + path);
    }
    try {
        return json::parse(input);
    } catch (const std::exception& error) {
        throw std::runtime_error("配置文件解析失败: " + std::string(error.what()));
    }
}

// ============================================================================
// 配置继承（`extends`，2026-12-03 JSON 瘦身）
//
// 动机：`config/px4_sitl_*.json` 把主配置整段抄了一遍（`px4_sitl_assignment.json`
// 315 个叶子配置项里 **302 个与 config.json 完全相同**，只有 12 个值不同），
// 改一处生产参数要同步改 4 份文件，漏改就会「SITL 通过、实机不对」。
//
// 语义（只做最小必要规则，不引入 JSON Pointer/数组补丁这类复杂机制）：
//   - `"extends": "<路径>"` 声明父配置，路径**相对声明该键的文件所在目录**解析；
//   - 深度合并：两侧都是 JSON 对象时逐键递归，子优先；数组与标量**整体替换**；
//   - 父配置本身也可以带 `extends`（最多 4 层，防环）；
//   - 合并结果里不保留 `extends` 键；
//   - 父文件缺失/不是对象/类型非法一律 fail-fast，不做静默回退（配置错就启动失败）。
// ============================================================================

constexpr int kMaxExtendsDepth = 4;

// 深度合并：overlay 覆盖 base。任一侧不是对象时整体取 overlay。
json MergeJsonOverlay(json base, const json& overlay) {
    if (!base.is_object() || !overlay.is_object()) {
        return overlay;
    }
    for (auto it = overlay.begin(); it != overlay.end(); ++it) {
        const auto existing = base.find(it.key());
        if (existing != base.end()) {
            *existing = MergeJsonOverlay(std::move(*existing), it.value());
        } else {
            base[it.key()] = it.value();
        }
    }
    return base;
}

// 展开 extends 链，返回合并后的完整配置对象。
// source_files 可选：按“入口文件在前、逐级父文件在后”的顺序记录实际读取的文件。
json ExpandExtends(json value, const std::string& self_path, int depth,
                   std::vector<std::string>* source_files) {
    if (source_files != nullptr) {
        source_files->push_back(self_path);
    }
    if (!value.is_object()) {
        return value;
    }
    const auto extends_it = value.find("extends");
    if (extends_it == value.end()) {
        return value;
    }
    if (!extends_it->is_string() || extends_it->get<std::string>().empty()) {
        throw std::invalid_argument(
            "配置 " + self_path + " 的 extends 必须是非空字符串路径");
    }
    if (depth >= kMaxExtendsDepth) {
        throw std::invalid_argument(
            "配置 " + self_path + " 的 extends 嵌套超过 " +
            std::to_string(kMaxExtendsDepth) +
            " 层（疑似循环继承），请检查继承链");
    }
    const std::string parent_rel = extends_it->get<std::string>();
    const std::filesystem::path self_dir =
        std::filesystem::path(self_path).parent_path();
    const std::string parent_path = (self_dir / parent_rel).string();
    value.erase("extends");
    json parent = ExpandExtends(LoadJson(parent_path), parent_path, depth + 1,
                                source_files);
    if (!parent.is_object()) {
        throw std::invalid_argument(
            "配置 " + self_path + " 的 extends 目标根必须是 JSON 对象: " +
            parent_path);
    }
    return MergeJsonOverlay(std::move(parent), value);
}

// 读取配置文件并解析 extends 继承链。
json LoadJsonWithExtends(const std::string& path,
                         std::vector<std::string>* source_files = nullptr) {
    // 先确认原始文件存在/可解析，错误信息指向用户真正给的那个路径。
    return ExpandExtends(LoadJson(path), path, 0, source_files);
}

// 去掉仅用于说明的 _comment 键，得到参与指纹/叶子计数的有效配置视图。
// 只改注释不应改变配置指纹。
json StripCommentKeys(json value) {
    if (value.is_object()) {
        value.erase("_comment");
        for (auto it = value.begin(); it != value.end(); ++it) {
            *it = StripCommentKeys(std::move(*it));
        }
    }
    return value;
}

std::size_t CountEffectiveLeaves(const json& value) {
    if (!value.is_object()) {
        return 1;
    }
    std::size_t count = 0;
    for (auto it = value.begin(); it != value.end(); ++it) {
        if (it.key() == "_comment" || it.key() == "extends") {
            continue;
        }
        count += CountEffectiveLeaves(it.value());
    }
    return count;
}

// FNV-1a 64 位指纹，只用于启动日志/测试核对配置是否发生变化，不是安全校验。
std::string FingerprintConfig(const json& effective) {
    const std::string text = effective.dump();
    std::uint64_t hash = 14695981039346656037ULL;
    for (const unsigned char byte : text) {
        hash ^= static_cast<std::uint64_t>(byte);
        hash *= 1099511628211ULL;
    }
    static constexpr char kHex[] = "0123456789abcdef";
    std::string hex(16, '0');
    for (int i = 15; i >= 0; --i) {
        hex[static_cast<std::size_t>(i)] = kHex[hash & 0xFU];
        hash >>= 4U;
    }
    return hex;
}

// 读取 1~255 之间的整数（常用于 MAVLink system/component ID 与数据位）。
uint8_t ReadUint8(const json& object, const char* key) {
    const int value = object.at(key).get<int>();
    if (value <= 0 || value > 255) {
        throw std::invalid_argument(std::string(key) + " 必须在 1~255 之间");
    }
    return static_cast<uint8_t>(value);
}

uint8_t ReadOptionalUint8(const json& object, const char* key,
                          uint8_t default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    return ReadUint8(object, key);
}

// 读取合法 UDP/TCP 端口（1~65535）。
uint16_t ReadPort(const json& object, const char* key) {
    const int value = object.at(key).get<int>();
    if (value <= 0 || value > 65535) {
        throw std::invalid_argument(std::string(key) + " 必须在 1~65535 之间");
    }
    return static_cast<uint16_t>(value);
}

uint16_t ReadOptionalPort(const json& object, const char* key,
                          uint16_t default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    return ReadPort(object, key);
}

// 读取正数毫秒值，用于各类心跳/遥测/超时/发送间隔。
std::chrono::milliseconds ReadPositiveMilliseconds(const json& object,
                                                   const char* key) {
    const int64_t value = object.at(key).get<int64_t>();
    if (value <= 0) {
        throw std::invalid_argument(std::string(key) + " 必须为正数");
    }
    return std::chrono::milliseconds(value);
}

// 允许为零的毫秒时长（bootstrap_lead、低电防抖等），显式提供时不得为负。
std::chrono::milliseconds ReadOptionalNonNegativeMilliseconds(
    const json& object, const char* key, std::chrono::milliseconds default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const int64_t value = object.at(key).get<int64_t>();
    if (value < 0) {
        throw std::invalid_argument(std::string(key) + " 必须 >= 0");
    }
    return std::chrono::milliseconds(value);
}

// 健康阈值允许整个 health 配置节缺省，但只要显式提供字段就必须为正数。
std::chrono::milliseconds ReadOptionalPositiveMilliseconds(
    const json& object, const char* key, std::chrono::milliseconds default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    return ReadPositiveMilliseconds(object, key);
}

// 目标估计器噪声参数允许配置节缺省；显式提供时必须为有限正数。
double ReadOptionalPositiveDouble(const json& object, const char* key,
                                  double default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const double value = object.at(key).get<double>();
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string(key) + " 必须为有限正数");
    }
    return value;
}

// 视觉跟踪 PID 等增益允许为零（整定前占位）；显式提供时必须为有限非负数。
double ReadOptionalNonNegativeDouble(const json& object, const char* key,
                                     double default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const double value = object.at(key).get<double>();
    if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(std::string(key) + " 必须为有限非负数");
    }
    return value;
}

// 控制节拍单一来源（2026-12-30）：S7 视觉伺服频率是控制链路的主节拍。
// 省略 controller.period_ms、target_estimator.publish_interval_ms 或
// px4.setpoint_send_interval_ms 时，统一按该频率四舍五入到毫秒派生；
// 显式提供时仍按显式值（仅用于单测/试验覆盖）。生产 config.json 不再重复写
// 三份 33ms，避免只改其中一个导致状态机、控制器、估计器与下发节拍漂移。
std::chrono::milliseconds ControlPeriodFromRoot(const json& root) {
    const json visual_tracking = root.value("visual_tracking", json::object());
    const json control_group = visual_tracking.value("control", json::object());
    const control::TrackingConfig defaults;
    const double frequency_hz =
        control_group.value("frequency_hz", defaults.control.frequency_hz);
    if (!std::isfinite(frequency_hz) || frequency_hz <= 0.0) {
        throw std::invalid_argument(
            "visual_tracking.control.frequency_hz 必须为有限正数");
    }
    const double period_ms = 1000.0 / frequency_hz;
    if (!(period_ms >= 1.0) || period_ms > 3600000.0) {
        throw std::invalid_argument(
            "visual_tracking.control.frequency_hz 超出可派生的毫秒节拍范围");
    }
    return std::chrono::milliseconds(std::llround(period_ms));
}

// 读取无符号位掩码（estimator_guard 的 flags 掩码字段）。
// **0 是合法语义**（bad_estimator_flag_mask=0 关闭该判据），因此这里只挡负数与
// 超出目标类型宽度的值：超出宽度会被 static_cast 静默截断，把"另一组位"当成配置执行，
// 属于安全风险。
uint16_t ReadOptionalUint16(const json& object, const char* key,
                            uint16_t default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const int64_t value = object.at(key).get<int64_t>();
    if (value < 0 ||
        value > static_cast<int64_t>(std::numeric_limits<uint16_t>::max())) {
        throw std::invalid_argument(std::string(key) + " 必须在 [0, 65535]");
    }
    return static_cast<uint16_t>(value);
}

// 围栏 default_* 配置的质量兜底（2026-10-30 审查修复）：
// 这些字段决定"首次启动/无缓存"时自动生成的默认区域，非法值会让默认区域
// 退化——half_side=0 时默认区域面积 0（越界判定恒为界内，围栏失效）；
// alt_min > alt_max 时高度门禁恒判超限（每次越界都触发）。与其它必填配置
// 不同，这里回退安全默认并 WARN，不阻塞起飞流程。
void NormalizeFenceDefaults(FenceConfig& fence) {
    // 兜底值与结构体默认同源，避免字段默认改了而这里仍写旧值。
    const FenceConfig defaults;
    if (fence.default_zone_id == 0U) {
        SPDLOG_WARN("fence.default_zone_id 为 0，回退默认值 {}",
                    defaults.default_zone_id);
        fence.default_zone_id = defaults.default_zone_id;
    }
    if (fence.default_version == 0U) {
        SPDLOG_WARN("fence.default_version 为 0，回退默认值 {}",
                    defaults.default_version);
        fence.default_version = defaults.default_version;
    }
    if (!std::isfinite(fence.default_half_side_m) ||
        fence.default_half_side_m <= 0.0) {
        SPDLOG_WARN("fence.default_half_side_m={} 非法，回退默认值 {}m",
                    fence.default_half_side_m, defaults.default_half_side_m);
        fence.default_half_side_m = defaults.default_half_side_m;
    }
    if (!std::isfinite(fence.default_alt_min_m) ||
        !std::isfinite(fence.default_alt_max_m)) {
        SPDLOG_WARN("fence.default_alt_min_m/default_alt_max_m 非有限数，"
                    "回退默认高度带 [{},{}]m",
                    defaults.default_alt_min_m, defaults.default_alt_max_m);
        fence.default_alt_min_m = defaults.default_alt_min_m;
        fence.default_alt_max_m = defaults.default_alt_max_m;
    } else if (fence.default_alt_max_m > 0.0 &&
               fence.default_alt_min_m > fence.default_alt_max_m) {
        SPDLOG_WARN("fence.default_alt_min_m={} 大于 default_alt_max_m={}，"
                    "下限回退 {}",
                    fence.default_alt_min_m, fence.default_alt_max_m,
                    defaults.default_alt_min_m);
        fence.default_alt_min_m = defaults.default_alt_min_m;
    }
    if (static_cast<int>(fence.default_action) >
        static_cast<int>(common::FenceAction::kLand)) {
        SPDLOG_WARN("fence.default_action={} 越界，回退 return({})",
                    static_cast<int>(fence.default_action),
                    static_cast<int>(defaults.default_action));
        fence.default_action = defaults.default_action;
    }
}

std::size_t ReadOptionalPositiveSize(const json& object, const char* key,
                                     std::size_t default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const int64_t value = object.at(key).get<int64_t>();
    if (value <= 0) {
        throw std::invalid_argument(std::string(key) + " 必须为正数");
    }
    return static_cast<std::size_t>(value);
}

int ReadOptionalPositiveInt(const json& object, const char* key,
                            int default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const int64_t value = object.at(key).get<int64_t>();
    if (value <= 0 || value > std::numeric_limits<int>::max()) {
        throw std::invalid_argument(std::string(key) + " 必须为正整数");
    }
    return static_cast<int>(value);
}

// 读取可选非负整数；缺席回退默认值，负数抛异常。
int ReadOptionalNonNegativeInt(const json& object, const char* key,
                               int default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const int64_t value = object.at(key).get<int64_t>();
    if (value < 0 || value > std::numeric_limits<int>::max()) {
        throw std::invalid_argument(std::string(key) + " 必须为非负整数");
    }
    return static_cast<int>(value);
}

// relative_estimator 整数字段同时接受 JSON 整数与整值浮点（如 250 / 250.0）；
// 非有限、负数、非整值或非数值一律抛 std::invalid_argument，避免静默截断。
std::int64_t ReadOptionalNonNegativeInteger(const json& object, const char* key,
                                            std::int64_t default_value) {
    if (object.find(key) == object.end()) {
        return default_value;
    }
    const json& node = object.at(key);
    if (node.is_number_unsigned()) {
        const std::uint64_t value = node.get<std::uint64_t>();
        if (value >
            static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            throw std::invalid_argument(std::string(key) + " 超出整数范围");
        }
        return static_cast<std::int64_t>(value);
    }
    if (node.is_number_integer()) {
        const std::int64_t value = node.get<std::int64_t>();
        if (value < 0) {
            throw std::invalid_argument(std::string(key) + " 必须为非负整数");
        }
        return value;
    }
    if (node.is_number_float()) {
        const double value = node.get<double>();
        if (!std::isfinite(value) || value < 0.0 ||
            std::floor(value) != value ||
            value >= static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
            throw std::invalid_argument(std::string(key) + " 必须为非负整数");
        }
        return static_cast<std::int64_t>(value);
    }
    throw std::invalid_argument(std::string(key) + " 必须为非负整数");
}

// 读取 3×3 / 3×4 矩阵字段；形状不符抛异常。
void ReadMatrixField(const json& node, const char* field, double* out, int rows,
                     int cols) {
    if (!node.contains(field) || !node.at(field).is_array() ||
        node.at(field).size() != static_cast<std::size_t>(rows)) {
        throw std::invalid_argument(
            std::string("校正矩阵缺少字段或形状不符: ") + field);
    }
    for (int r = 0; r < rows; ++r) {
        const json& row = node.at(field).at(r);
        if (!row.is_array() || row.size() != static_cast<std::size_t>(cols)) {
            throw std::invalid_argument(
                std::string("校正矩阵字段形状不符: ") + field);
        }
        for (int c = 0; c < cols; ++c) {
            out[r * cols + c] = row.at(c).get<double>();
        }
    }
}

// 读取畸变系数向量；形状不符抛异常。
void ReadCoeffsField(const json& node, const char* field, double* out,
                     int count) {
    if (!node.contains(field) || !node.at(field).is_array() ||
        node.at(field).size() != static_cast<std::size_t>(count)) {
        throw std::invalid_argument(
            std::string("校正矩阵缺少字段或形状不符: ") + field);
    }
    for (int i = 0; i < count; ++i) {
        out[i] = node.at(field).at(i).get<double>();
    }
}

// 预置校正矩阵加载（stereo_ranger.rectify_matrices_path）。
// 基准 = SBS 右半 = 物理左目 = 主工程左目 Topic；由
// tools/camera_calibration/export_rectify.py 生成，重标定后必须重跑。
// 字段缺失/非法、view 尺寸或焦距/基线非法、fx_rect/fxb 与 P 不自洽时抛异常。
perception::StereoRectifyMatrices LoadStereoRectifyMatrices(
    const std::string& path) {
    json root;
    try {
        root = LoadJson(path);
    } catch (const std::exception& error) {
        throw std::invalid_argument("校正矩阵文件不可用: " + path + " (" +
                                    error.what() + ")");
    }
    perception::StereoRectifyMatrices m;
    try {
        m.view_width = root.at("view_width").get<int>();
        m.view_height = root.at("view_height").get<int>();
        m.baseline_m = root.at("baseline_m").get<double>();
        m.fx_rect_px = root.at("fx_rect_px").get<double>();
        m.fxb_m_px = root.at("fxb_m_px").get<double>();
        ReadMatrixField(root, "K_ref", m.k_ref, 3, 3);
        ReadCoeffsField(root, "D_ref", m.d_ref, 5);
        ReadMatrixField(root, "R_ref", m.r_ref, 3, 3);
        ReadMatrixField(root, "P_ref", m.p_ref, 3, 4);
        ReadMatrixField(root, "K_aux", m.k_aux, 3, 3);
        ReadCoeffsField(root, "D_aux", m.d_aux, 5);
        ReadMatrixField(root, "R_aux", m.r_aux, 3, 3);
        ReadMatrixField(root, "P_aux", m.p_aux, 3, 4);
    } catch (const std::exception& error) {
        throw std::invalid_argument("校正矩阵字段缺失/非法: " + path + " (" +
                                    error.what() + ")");
    }
    if (m.view_width <= 0 || m.view_height <= 0) {
        throw std::invalid_argument("校正矩阵 view 尺寸非法: " + path);
    }
    if (!(m.k_ref[0] > 0.0) || !(m.k_aux[0] > 0.0) || !(m.p_ref[0] > 0.0) ||
        !(m.baseline_m > 0.0)) {
        throw std::invalid_argument("校正矩阵焦距/基线非法: " + path);
    }
    // 自洽校验：fxb 必须等于 fx_rect × baseline（防导出脚本与字段不一致）
    const double expected = m.fx_rect_px * m.baseline_m;
    if (std::abs(m.p_ref[0] - m.fx_rect_px) > 1e-6 * std::abs(m.fx_rect_px) ||
        std::abs(m.fxb_m_px - expected) > 1e-6 * std::abs(expected)) {
        throw std::invalid_argument(
            "校正矩阵 fx_rect/fxb 与 P 不自洽（重跑 export_rectify.py）: " + path);
    }
    return m;
}

// 配置文件所在目录（用于解析与 config.json 同目录的伴随文件）。
std::string ConfigDirectoryOf(const std::string& config_path) {
    const std::size_t pos = config_path.find_last_of("/\\");
    if (pos == std::string::npos) {
        return ".";
    }
    return pos == 0 ? config_path.substr(0, 1) : config_path.substr(0, pos);
}

// 伴随文件路径解析：绝对路径（以 / 开头）或空串原样返回，否则相对
// config.json 所在目录拼接（生产部署中 config.json 在 <可执行文件>/config/）。
std::string ResolveAdjacentPath(const std::string& config_directory,
                                const std::string& value) {
    if (value.empty() || value.front() == '/') {
        return value;
    }
    return config_directory + "/" + value;
}

// 资源相对路径解析：绝对路径（以 / 开头）或空串原样返回，
// 否则拼接在可执行文件目录后，避免依赖启动时的当前工作目录。
std::string ResolveAssetPath(const std::string& value,
                             const std::string& executable_directory) {
    if (value.empty() || value.front() == '/') {
        return value;
    }
    return executable_directory + '/' + value;
}

// uint8_t 转十进制字符串，用于输出身份占位符替换。
std::string ToString(uint8_t value) {
    return std::to_string(static_cast<unsigned int>(value));
}

// 字符串原地替换所有出现位置（用于占位符展开）。
void ReplaceAll(std::string& value, const std::string& from,
                const std::string& to) {
    std::size_t position = 0;
    while ((position = value.find(from, position)) != std::string::npos) {
        value.replace(position, from.size(), to);
        position += to.size();
    }
}

// 判断图传输出地址是否包含任一身份占位符。
bool HasIdentityPlaceholder(const std::string& value) {
    return value.find("{aircraft_system_id}") != std::string::npos ||
           value.find("{aircraft_component_id}") != std::string::npos ||
           value.find("{aircraft_number}") != std::string::npos;
}

// 图传 RTSP 输出地址展开：把身份占位符替换为地面站配置中的二元身份/编号，
// 使不同飞机的推流路径彼此区分（如 /drone_25_1）。含占位符却无地面站配置则报错。
std::string ResolveVideoOutputRtsp(
    std::string value,
    const communication::GroundStationLinkConfig* ground_station) {
    if (!HasIdentityPlaceholder(value)) {
        return value;
    }
    if (ground_station == nullptr) {
        throw std::invalid_argument(
            "video.output_rtsp使用身份占位符时必须提供ground_station配置节");
    }
    ReplaceAll(value, "{aircraft_system_id}",
               ToString(ground_station->aircraft_system_id));
    ReplaceAll(value, "{aircraft_component_id}",
               ToString(ground_station->aircraft_component_id));
    ReplaceAll(value, "{aircraft_number}", ToString(ground_station->aircraft_number));
    return value;
}

// 解析地面站配置节：身份、心跳、时间同步、目标协议、遥测发送周期、
// 下行最小帧间隔、围栏回读分帧间隔与串口参数。
// 协议固定项（地面站 255/190、MAVLink v2、TIMESYNC/target_input/send_interval_ms、
// 串口 8N1 与读写超时）支持在 JSON 中省略并回退 GroundStationLinkConfig 的
// 结构体默认值（本函数不另写一套默认）；显式提供时仍严格校验。
communication::GroundStationLinkConfig ParseGroundStationConfig(
    const json& root) {
    const json& ground = root.at("ground_station");
    const json serial = ground.value("serial", json::object());
    const json rates = ground.value("send_interval_ms", json::object());
    const json time_sync = ground.value("time_sync", json::object());
    const json target_input = ground.value("target_input", json::object());

    // 所有默认值（gps=200ms/home=1000ms、串口 ttyS6@115200/20ms/100ms 等）
    // 只在 include/communication/ground_station_link.h 维护。
    communication::GroundStationLinkConfig config;

    // 飞机二元身份：system=同类型编号，component=功能类别（网捕25/火箭26/干扰27）。
    config.aircraft_system_id = ReadUint8(ground, "aircraft_system_id");
    config.aircraft_component_id = ReadUint8(ground, "aircraft_component_id");
    config.aircraft_type = ground.at("aircraft_type").get<std::string>();
    config.aircraft_number = ReadUint8(ground, "aircraft_number");
    config.callsign = ground.at("callsign").get<std::string>();
    // 地面站固定来源，生产为 255/190（MAV_TYPE_GCS 心跳）。
    config.ground_system_id =
        ReadOptionalUint8(ground, "ground_system_id", config.ground_system_id);
    config.ground_component_id = ReadOptionalUint8(ground, "ground_component_id",
                                                   config.ground_component_id);
    config.mavlink_version =
        ReadOptionalUint8(ground, "mavlink_version", config.mavlink_version);
    config.heartbeat_send_interval = ReadOptionalPositiveMilliseconds(
        ground, "heartbeat_send_interval_ms", config.heartbeat_send_interval);
    config.heartbeat_timeout = ReadOptionalPositiveMilliseconds(
        ground, "heartbeat_timeout_ms", config.heartbeat_timeout);
    // TIMESYNC 第一阶段参数：采样周期、同步窗口、超时、RTT/offset 门限与样本窗口。
    config.enable_time_sync =
        time_sync.value("enabled", config.enable_time_sync);
    config.time_sync_acquire_interval = ReadOptionalPositiveMilliseconds(
        time_sync, "acquire_interval_ms", config.time_sync_acquire_interval);
    config.time_sync_steady_interval = ReadOptionalPositiveMilliseconds(
        time_sync, "steady_interval_ms", config.time_sync_steady_interval);
    config.time_sync_timeout = ReadOptionalPositiveMilliseconds(
        time_sync, "sync_timeout_ms", config.time_sync_timeout);
    config.time_sync_max_rtt = ReadOptionalPositiveMilliseconds(
        time_sync, "max_rtt_ms", config.time_sync_max_rtt);
    config.time_sync_max_offset_jump = ReadOptionalPositiveMilliseconds(
        time_sync, "max_offset_jump_ms", config.time_sync_max_offset_jump);
    config.time_sync_minimum_samples = ReadOptionalPositiveSize(
        time_sync, "minimum_samples", config.time_sync_minimum_samples);
    config.time_sync_window_capacity = ReadOptionalPositiveSize(
        time_sync, "window_capacity", config.time_sync_window_capacity);
    // 目标 UPDATE/ACK 协议的有效期上下限、剩余有效/传输延迟/未来容忍门限。
    config.target_minimum_valid_for = ReadOptionalPositiveMilliseconds(
        target_input, "minimum_valid_for_ms", config.target_minimum_valid_for);
    config.target_maximum_valid_for = ReadOptionalPositiveMilliseconds(
        target_input, "maximum_valid_for_ms", config.target_maximum_valid_for);
    config.target_minimum_remaining_valid = ReadOptionalPositiveMilliseconds(
        target_input, "minimum_remaining_valid_ms",
        config.target_minimum_remaining_valid);
    config.target_maximum_transport_delay = ReadOptionalPositiveMilliseconds(
        target_input, "maximum_transport_delay_ms",
        config.target_maximum_transport_delay);
    config.target_future_tolerance = ReadOptionalPositiveMilliseconds(
        target_input, "future_tolerance_ms", config.target_future_tolerance);
    // 各类标准遥测的下行发送周期（毫秒），按 JSON 节流限频。
    config.attitude_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "attitude", config.attitude_send_interval);
    config.local_position_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "local_position", config.local_position_send_interval);
    config.global_position_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "global_position", config.global_position_send_interval);
    config.gps_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "gps", config.gps_send_interval);
    config.extended_state_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "extended_state", config.extended_state_send_interval);
    config.system_status_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "system_status", config.system_status_send_interval);
    config.battery_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "battery", config.battery_send_interval);
    config.home_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "home", config.home_send_interval);
    config.distance_sensor_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "distance_sensor", config.distance_sensor_send_interval);
    // 2026-12-03 P2-1：健康/任务状态周期与其它遥测周期同在 `send_interval_ms` 读取。
    config.health_status_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "health", config.health_status_send_interval);
    config.mission_status_send_interval = ReadOptionalPositiveMilliseconds(
        rates, "mission", config.mission_status_send_interval);
    // 下行节拍（tx_frame_min_gap_ms）与 65022 围栏回读分帧间隔
    // （fence_report_frame_gap_ms）：0 合法（关闭节拍/测试立即连发），负数非法。
    // 此前字段只在 GroundStationLinkConfig 中存在、解析器未读取，JSON 写了会被
    // 静默忽略；现补齐解析，避免“配置写了却不生效”的 shadow config。
    config.tx_frame_min_gap = ReadOptionalNonNegativeMilliseconds(
        ground, "tx_frame_min_gap_ms", config.tx_frame_min_gap);
    config.fence_report_frame_gap = ReadOptionalNonNegativeMilliseconds(
        ground, "fence_report_frame_gap_ms", config.fence_report_frame_gap);

    // 地面站订阅 PX4 FlightStateSnapshot 的队列容量。
    config.flight_state_queue_capacity = ReadOptionalPositiveSize(
        ground, "flight_state_queue_capacity",
        config.flight_state_queue_capacity);

    // 地面站串口参数（如 /dev/ttyS6 @115200 8N1），parity 必须是单个字符 N/E/O。
    config.serial.device = serial.value("device", config.serial.device);
    config.serial.baud_rate = serial.value("baud_rate", config.serial.baud_rate);
    config.serial.data_bits =
        ReadOptionalUint8(serial, "data_bits", config.serial.data_bits);
    config.serial.stop_bits =
        ReadOptionalUint8(serial, "stop_bits", config.serial.stop_bits);
    const std::string parity =
        serial.value("parity", std::string(1, config.serial.parity));
    if (parity.size() != 1) {
        throw std::invalid_argument(
            "ground_station.serial.parity必须是单个字符N/E/O");
    }
    config.serial.parity = parity.front();
    config.serial.read_timeout = ReadOptionalPositiveMilliseconds(
        serial, "read_timeout_ms", config.serial.read_timeout);
    config.serial.write_timeout = ReadOptionalPositiveMilliseconds(
        serial, "write_timeout_ms", config.serial.write_timeout);
    config.Validate();
    return config;
}

// 解析 PX4 配置节：传输方式、身份、心跳/遥测/命令/setpoint 参数与串口/UDP。
// 协议固定项（1/191 → 1/1、MAVLink v2、PX4 1.17.0 默认遥测流表、串口 8N1、默认
// SITL UDP 端口）支持在 JSON 中省略并回退 Px4LinkConfig 的结构体默认值；
// 显式提供时仍严格校验。
communication::Px4LinkConfig ParsePx4Config(const json& root) {
    const json& px4 = root.at("px4");
    const json serial = px4.value("serial", json::object());
    const json udp = px4.value("udp", json::object());

    // 默认值只在 include/communication/px4_link.h 维护（含串口与 SITL UDP）。
    communication::Px4LinkConfig config;

    config.transport = px4.value("transport", config.transport);
    config.firmware_version =
        px4.value("firmware_version", config.firmware_version);
    // 机载电脑身份（生产 1/191）与目标 PX4 身份（生产 1/1）。
    config.onboard_system_id =
        ReadOptionalUint8(px4, "onboard_system_id", config.onboard_system_id);
    config.onboard_component_id = ReadOptionalUint8(px4, "onboard_component_id",
                                                    config.onboard_component_id);
    config.target_system_id =
        ReadOptionalUint8(px4, "target_system_id", config.target_system_id);
    config.target_component_id = ReadOptionalUint8(px4, "target_component_id",
                                                   config.target_component_id);
    config.mavlink_version =
        ReadOptionalUint8(px4, "mavlink_version", config.mavlink_version);
    config.heartbeat_send_interval = ReadOptionalPositiveMilliseconds(
        px4, "heartbeat_send_interval_ms", config.heartbeat_send_interval);
    config.heartbeat_timeout = ReadOptionalPositiveMilliseconds(
        px4, "heartbeat_timeout_ms", config.heartbeat_timeout);
    config.telemetry_timeout = ReadOptionalPositiveMilliseconds(
        px4, "telemetry_timeout_ms", config.telemetry_timeout);
    config.state_publish_interval = ReadOptionalPositiveMilliseconds(
        px4, "state_publish_interval_ms", config.state_publish_interval);
    config.reconnect_interval = ReadOptionalPositiveMilliseconds(
        px4, "reconnect_interval_ms", config.reconnect_interval);
    config.command_ack_timeout = ReadOptionalPositiveMilliseconds(
        px4, "command_ack_timeout_ms", config.command_ack_timeout);
    // 省略时跟随 S7 控制频率派生（与状态机/控制器/估计器同源）。
    config.setpoint_send_interval = ControlPeriodFromRoot(root);
    config.setpoint_send_interval = ReadOptionalPositiveMilliseconds(
        px4, "setpoint_send_interval_ms", config.setpoint_send_interval);
    config.setpoint_timeout = ReadOptionalPositiveMilliseconds(
        px4, "setpoint_timeout_ms", config.setpoint_timeout);
    // 电池参数读取请求/超时此前只有结构体字段、JSON 写了也会被静默忽略；
    // 2026-12-30 补齐解析，缺省仍回退 px4_link.h 默认（1s/5s）。
    config.parameter_request_interval = ReadOptionalPositiveMilliseconds(
        px4, "parameter_request_interval_ms", config.parameter_request_interval);
    config.parameter_timeout = ReadOptionalPositiveMilliseconds(
        px4, "parameter_timeout_ms", config.parameter_timeout);

    // setpoint 丢旧留新，command 有序队列；两者容量都必须为正数。
    config.setpoint_queue_capacity = ReadOptionalPositiveSize(
        px4, "setpoint_queue_capacity", config.setpoint_queue_capacity);
    config.command_queue_capacity = ReadOptionalPositiveSize(
        px4, "command_queue_capacity", config.command_queue_capacity);

    // 一次性遥测请求：AUTOPILOT_VERSION(148) / HOME_POSITION(242) / GPS_GLOBAL_ORIGIN(49)。
    if (px4.contains("one_shot_message_requests")) {
        config.one_shot_message_requests.clear();
        for (const auto& item : px4.at("one_shot_message_requests")) {
            const int64_t message_id = item.get<int64_t>();
            if (message_id < 0 || message_id > 0xFFFFFF) {
                throw std::invalid_argument(
                    "one_shot_message_requests包含非法消息ID");
            }
            config.one_shot_message_requests.push_back(
                static_cast<uint32_t>(message_id));
        }
    } else {
        config.one_shot_message_requests =
            communication::DefaultPx4OneShotMessageRequests();
    }
    // 频率性遥测请求：2026-12-30 生产周期表（与 config/config.json 的
    // px4.message_interval_requests 保持一致；省略时作为旧配置兜底，显式提供则
    // 整体替换）。HEARTBEAT(0) 固定 1Hz 且不可设置，禁止加入本表。
    if (px4.contains("message_interval_requests")) {
        config.message_interval_requests.clear();
        for (const auto& item : px4.at("message_interval_requests")) {
            const int64_t message_id = item.at("message_id").get<int64_t>();
            const int64_t interval_us = item.at("interval_us").get<int64_t>();
            if (message_id < 0 || message_id > 0xFFFFFF || interval_us <= 0 ||
                interval_us > std::numeric_limits<int32_t>::max()) {
                throw std::invalid_argument(
                    "message_interval_requests包含非法ID或周期");
            }
            config.message_interval_requests.push_back(
                {static_cast<uint32_t>(message_id),
                 static_cast<int32_t>(interval_us)});
        }
    } else {
        config.message_interval_requests =
            communication::DefaultPx4MessageIntervalRequests();
    }

    // PX4 生产串口参数（/dev/ttyS1 @921600 8N1）。
    config.serial.device = serial.value("device", config.serial.device);
    config.serial.baud_rate = serial.value("baud_rate", config.serial.baud_rate);
    config.serial.data_bits =
        ReadOptionalUint8(serial, "data_bits", config.serial.data_bits);
    config.serial.stop_bits =
        ReadOptionalUint8(serial, "stop_bits", config.serial.stop_bits);
    const std::string parity =
        serial.value("parity", std::string(1, config.serial.parity));
    if (parity.size() != 1) {
        throw std::invalid_argument("px4.serial.parity必须是单个字符N/E/O");
    }
    config.serial.parity = parity.front();
    config.serial.read_timeout = ReadOptionalPositiveMilliseconds(
        serial, "read_timeout_ms", config.serial.read_timeout);
    config.serial.write_timeout = ReadOptionalPositiveMilliseconds(
        serial, "write_timeout_ms", config.serial.write_timeout);

    // SITL / 网络数传的 UDP 参数；生产默认 transport=serial 时允许省略。
    config.udp.bind_address =
        udp.value("bind_address", config.udp.bind_address);
    config.udp.bind_port =
        ReadOptionalPort(udp, "bind_port", config.udp.bind_port);
    config.udp.remote_address =
        udp.value("remote_address", config.udp.remote_address);
    config.udp.remote_port =
        ReadOptionalPort(udp, "remote_port", config.udp.remote_port);
    config.udp.read_timeout = ReadOptionalPositiveMilliseconds(
        udp, "read_timeout_ms", config.udp.read_timeout);
    config.udp.write_timeout = ReadOptionalPositiveMilliseconds(
        udp, "write_timeout_ms", config.udp.write_timeout);
    config.Validate();
    return config;
}

}  // namespace

void FlightControllerConfig::Validate() const {
    if (period.count() <= 0) throw std::invalid_argument("controller.period_ms 必须为正");
    if (max_speed_mps <= 0.0) throw std::invalid_argument("controller.max_speed_mps 必须为正");
    if (max_accel_mps2 <= 0.0) throw std::invalid_argument("controller.max_accel_mps2 必须为正");
    if (max_jerk_mps3 < 0.0) throw std::invalid_argument("controller.max_jerk_mps3 不得为负");
    if (!std::isfinite(max_feedforward_mps) || max_feedforward_mps <= 0.0)
        throw std::invalid_argument("controller.max_feedforward_mps 必须为有限正数");
    if (max_feedforward_mps > max_speed_mps)
        throw std::invalid_argument(
            "controller.max_feedforward_mps 不得大于 max_speed_mps"
            "（前馈是速度意图上限的一部分，超过只会被下游钳掉）");
    if (intent_timeout.count() <= 0)
        throw std::invalid_argument("controller.intent_timeout_ms 必须为正");
    if (coast_timeout.count() <= intent_timeout.count())
        throw std::invalid_argument("controller.coast_timeout_ms 必须大于 intent_timeout_ms");
    if (slew_transition.count() <= 0)
        throw std::invalid_argument("controller.slew_transition_ms 必须为正");
    if (bootstrap_timeout.count() <= 0)
        throw std::invalid_argument("controller.bootstrap_timeout_ms 必须为正");
    if (!std::isfinite(fence_margin_m) || fence_margin_m < 0.0)
        throw std::invalid_argument("controller.fence_margin_m 必须为有限非负数");
    if (!std::isfinite(position_guide_speed_mps) || position_guide_speed_mps <= 0.0)
        throw std::invalid_argument("controller.position_guide_speed_mps 必须为有限正数");
    if (!std::isfinite(position_guide_vz_mps) || position_guide_vz_mps <= 0.0)
        throw std::invalid_argument("controller.position_guide_vz_mps 必须为有限正数");
    if (!std::isfinite(velocity_altitude_max_above_takeoff_m) ||
        velocity_altitude_max_above_takeoff_m <= 0.0)
        throw std::invalid_argument(
            "controller.velocity_altitude_max_above_takeoff_m 必须为有限正数");
    if (!std::isfinite(velocity_altitude_min_above_takeoff_m) ||
        velocity_altitude_min_above_takeoff_m < 0.0)
        throw std::invalid_argument(
            "controller.velocity_altitude_min_above_takeoff_m 必须为有限非负数");
    if (velocity_altitude_max_above_takeoff_m <=
        velocity_altitude_min_above_takeoff_m)
        throw std::invalid_argument(
            "controller.velocity_altitude_max_above_takeoff_m 必须大于"
            " velocity_altitude_min_above_takeoff_m");
    if (!std::isfinite(velocity_altitude_margin_m) ||
        velocity_altitude_margin_m < 0.0)
        throw std::invalid_argument(
            "controller.velocity_altitude_margin_m 必须为有限非负数");
    if (velocity_altitude_max_above_takeoff_m -
            velocity_altitude_min_above_takeoff_m <=
        2.0 * velocity_altitude_margin_m)
        throw std::invalid_argument(
            "controller 速度模式高度带必须大于 2*velocity_altitude_margin_m");
    if (!std::isfinite(velocity_altitude_brake_fraction) ||
        velocity_altitude_brake_fraction <= 0.0 ||
        velocity_altitude_brake_fraction > 1.0)
        throw std::invalid_argument(
            "controller.velocity_altitude_brake_fraction 必须在 (0,1]");
    if (!std::isfinite(velocity_altitude_response_lag_s) ||
        velocity_altitude_response_lag_s < 0.0)
        throw std::invalid_argument(
            "controller.velocity_altitude_response_lag_s 必须为有限非负数");
}

void ApproachConfig::Validate() const {
    speed_law.Validate();
}

void HandoverConfig::Validate() const {
    if (enter_s6_lock_frames == 0)
        throw std::invalid_argument("handover.enter_s6_lock_frames 必须为正");
    if (enter_s6_range_window_frames == 0 ||
        enter_s6_range_min_valid_frames == 0)
        throw std::invalid_argument(
            "handover.enter_s6_range_window_frames/min_valid_frames 必须为正");
    if (enter_s6_range_min_valid_frames > enter_s6_range_window_frames)
        throw std::invalid_argument(
            "handover.enter_s6_range_min_valid_frames 不得大于窗口帧数");
    if (enter_s6_range_window_max_age.count() <= 0)
        throw std::invalid_argument(
            "handover.enter_s6_range_window_max_age_ms 必须为正");
    if (!std::isfinite(enter_s6_range_max_jump_m) ||
        enter_s6_range_max_jump_m <= 0.0)
        throw std::invalid_argument(
            "handover.enter_s6_range_max_jump_m 必须为有限正数");
    if (s6_revoke_grace.count() <= 0)
        throw std::invalid_argument("handover.s6_revoke_grace_ms 必须为正");
    if (exit_lost_frames <= enter_s6_lock_frames)
        throw std::invalid_argument(
            "handover.exit_lost_frames 必须大于 enter_s6_lock_frames（迟滞）");
    if (!std::isfinite(fow_margin_deg) || fow_margin_deg <= 0.0)
        throw std::invalid_argument("handover.fow_margin_deg 必须为有限正数");
    if (innovation_gate_m <= 0.0) throw std::invalid_argument("handover.innovation_gate_m 必须为正");
    if (timeout.count() <= 0) throw std::invalid_argument("handover.timeout_ms 必须为正");
    if (distance_lost_ms.count() <= 0)
        throw std::invalid_argument("handover.distance_lost_ms 必须为正");
    // 到点判定与"到点后视觉未识别"（2026-11-05）：半径必须为正；保持/告警
    // 时长必须为正；自动处置阈值允许为 0（= 只提示不返航），负值非法。
    if (!std::isfinite(arrival_radius_m) || arrival_radius_m <= 0.0)
        throw std::invalid_argument("handover.arrival_radius_m 必须为有限正数");
    if (!std::isfinite(arrival_vertical_m) || arrival_vertical_m <= 0.0)
        throw std::invalid_argument("handover.arrival_vertical_m 必须为有限正数");
    if (arrival_hold_ms.count() <= 0)
        throw std::invalid_argument("handover.arrival_hold_ms 必须为正");
    if (visual_wait_warn_ms.count() <= 0)
        throw std::invalid_argument("handover.visual_wait_warn_ms 必须为正");
    if (visual_wait_abort_ms.count() < 0)
        throw std::invalid_argument("handover.visual_wait_abort_ms 不得为负（0 = 不自动处置）");
}

void InterceptionConfig::Validate() const {
    if (enter_s9_lock_frames == 0) {
        throw std::invalid_argument("interception.enter_s9_lock_frames 必须为正");
    }
    if (!std::isfinite(min_range_m) || min_range_m <= 0.0) {
        throw std::invalid_argument("interception.min_range_m 必须为有限正数");
    }
    if (!std::isfinite(max_range_m) || max_range_m <= min_range_m) {
        throw std::invalid_argument(
            "interception.max_range_m 必须为有限正数且大于 min_range_m");
    }
    if (!std::isfinite(min_battery_percent) || min_battery_percent < 0.0 ||
        min_battery_percent > 100.0) {
        throw std::invalid_argument(
            "interception.min_battery_percent 必须在 [0,100]");
    }
    if (authorization_timeout.count() <= 0) {
        throw std::invalid_argument("interception.authorization_timeout_ms 必须为正");
    }
}

void ReturnHomeConfig::Validate() const {
    if (!std::isfinite(altitude_m) || altitude_m <= 0.0) {
        throw std::invalid_argument("return_home.altitude_m 必须为有限正数");
    }
    if (!std::isfinite(climb_rate_mps) || climb_rate_mps <= 0.0) {
        throw std::invalid_argument("return_home.climb_rate_mps 必须为有限正数");
    }
    if (!std::isfinite(cruise_speed_mps) || cruise_speed_mps <= 0.0) {
        throw std::invalid_argument("return_home.cruise_speed_mps 必须为有限正数");
    }
    // 返航速度剖面（2026-11-12）：加/减速允许为 0（=该段不做斜坡），但不得为负；
    // 有斜坡时末端低速档必须不高于巡航顶速，否则剖面自相矛盾。
    if (!std::isfinite(accel_plan_mps2) || accel_plan_mps2 < 0.0) {
        throw std::invalid_argument("return_home.accel_plan_mps2 必须为有限非负数");
    }
    if (!std::isfinite(decel_plan_mps2) || decel_plan_mps2 < 0.0) {
        throw std::invalid_argument("return_home.decel_plan_mps2 必须为有限非负数");
    }
    if (!std::isfinite(brake_safety) || brake_safety < 1.0) {
        throw std::invalid_argument("return_home.brake_safety 必须 >= 1");
    }
    if (!std::isfinite(final_speed_mps) || final_speed_mps <= 0.0) {
        throw std::invalid_argument("return_home.final_speed_mps 必须为有限正数");
    }
    if (final_speed_mps > cruise_speed_mps) {
        throw std::invalid_argument(
            "return_home.final_speed_mps 不得大于 cruise_speed_mps");
    }
    if (!std::isfinite(final_zone_m) || final_zone_m < 0.0) {
        throw std::invalid_argument("return_home.final_zone_m 必须为有限非负数");
    }
    if (!std::isfinite(arrival_radius_m) || arrival_radius_m <= 0.0) {
        throw std::invalid_argument("return_home.arrival_radius_m 必须为有限正数");
    }
    if (!std::isfinite(arrival_vertical_m) || arrival_vertical_m <= 0.0) {
        throw std::invalid_argument("return_home.arrival_vertical_m 必须为有限正数");
    }
    if (!std::isfinite(arrival_speed_mps) || arrival_speed_mps <= 0.0) {
        throw std::invalid_argument("return_home.arrival_speed_mps 必须为有限正数");
    }
    if (arrival_hold.count() <= 0) {
        throw std::invalid_argument("return_home.arrival_hold_ms 必须为正");
    }
    if (timeout.count() <= 0) {
        throw std::invalid_argument("return_home.timeout_ms 必须为正");
    }
    if (fire_timeout.count() <= 0) {
        throw std::invalid_argument("return_home.fire_timeout_ms 必须为正");
    }
    if (command_retry.count() <= 0) {
        throw std::invalid_argument("return_home.command_retry_ms 必须为正");
    }
    // 返航机头模式（2026-10-29）：0=保持原机头 1=朝飞行方向；其它值拒绝。
    if (heading_mode > 1) {
        throw std::invalid_argument("return_home.heading_mode 必须为 0 或 1");
    }
    if (!std::isfinite(heading_rate_limit_dps) || heading_rate_limit_dps <= 0.0) {
        throw std::invalid_argument("return_home.heading_rate_limit_dps 必须为有限正数");
    }
    if (!std::isfinite(heading_accel_limit_dps2) || heading_accel_limit_dps2 <= 0.0) {
        throw std::invalid_argument("return_home.heading_accel_limit_dps2 必须为有限正数");
    }
}

void LandingConfig::Validate() const {
    // 交段高度：0.5~5.0 m（设计 §4.7）。低于 0.5 m 没有余量给姿态收敛，
    // 高于 5 m 又把无人监督的触地段拉长——两端都偏离"留一点余量"的初衷。
    if (!std::isfinite(descend_target_ag_m) || descend_target_ag_m < 0.5 ||
        descend_target_ag_m > 5.0) {
        throw std::invalid_argument(
            "landing.descend_target_ag_m 必须在 [0.5, 5.0]");
    }
    if (!std::isfinite(descend_speed_mps) || descend_speed_mps < 0.2 ||
        descend_speed_mps > 2.0) {
        throw std::invalid_argument(
            "landing.descend_speed_mps 必须在 [0.2, 2.0]");
    }
    if (!std::isfinite(descend_slow_speed_mps) || descend_slow_speed_mps < 0.1 ||
        descend_slow_speed_mps > 1.0) {
        throw std::invalid_argument(
            "landing.descend_slow_speed_mps 必须在 [0.1, 1.0]");
    }
    // 低速档必须真的更慢：否则"进入低空降速"这一层保护名存实亡。
    if (descend_slow_speed_mps >= descend_speed_mps) {
        throw std::invalid_argument(
            "landing.descend_slow_speed_mps 必须小于 landing.descend_speed_mps");
    }
    if (!std::isfinite(descend_slow_zone_m) || descend_slow_zone_m < 1.0 ||
        descend_slow_zone_m > 10.0) {
        throw std::invalid_argument(
            "landing.descend_slow_zone_m 必须在 [1.0, 10.0]");
    }
    // 低速档切换高度必须高于交段高度：否则还在正常下降就已经"交段完成"，
    // 低速档永远用不上。
    if (descend_slow_zone_m <= descend_target_ag_m) {
        throw std::invalid_argument(
            "landing.descend_slow_zone_m 必须大于 landing.descend_target_ag_m");
    }
    if (!std::isfinite(handover_alt_tolerance_m) ||
        handover_alt_tolerance_m < 0.05 || handover_alt_tolerance_m > 0.5) {
        throw std::invalid_argument(
            "landing.handover_alt_tolerance_m 必须在 [0.05, 0.5]");
    }
    if (!std::isfinite(handover_vz_mps) || handover_vz_mps < 0.05 ||
        handover_vz_mps > 0.5) {
        throw std::invalid_argument("landing.handover_vz_mps 必须在 [0.05, 0.5]");
    }
    if (!std::isfinite(handover_horizontal_m) || handover_horizontal_m < 0.2 ||
        handover_horizontal_m > 2.0) {
        throw std::invalid_argument(
            "landing.handover_horizontal_m 必须在 [0.2, 2.0]");
    }
    // 0 表示不要求稳定保持（调试用），负值非法。
    if (handover_hold.count() < 0) {
        throw std::invalid_argument("landing.handover_hold_ms 必须 >= 0");
    }
    if (descent_timeout.count() < 10000 || descent_timeout.count() > 300000) {
        throw std::invalid_argument(
            "landing.descent_timeout_ms 必须在 [10000, 300000]");
    }
}

void EstimatorGuardConfig::Validate() const {
    // 阈值全部外置（P3，2026-11-17）：上下限只为挡住"明显错一个数量级"的填法
    // （例如把 0.5 m 写成 5 m 会漏报现场 9 m 之外的抖动，把 1000 ms 写成 10 ms
    // 会让新息比抖一下就切模式）。区间端点按设计 §3.3 初值取整后留一档余量。
    // 跳变门限不含 0：0 会让任何一次的噪声抖动都命中，等于永久降级。
    if (!std::isfinite(z_jump_m) || z_jump_m <= 0.1 || z_jump_m > 5.0) {
        throw std::invalid_argument(
            "estimator_guard.z_jump_m 必须在 (0.1, 5.0]");
    }
    // 余量允许 0（=不扣速度位移，纯门限判），但不得为负、也不得大到门限失效。
    if (!std::isfinite(z_jump_speed_margin_m) ||
        z_jump_speed_margin_m < 0.0 || z_jump_speed_margin_m > 2.0) {
        throw std::invalid_argument(
            "estimator_guard.z_jump_speed_margin_m 必须在 [0.0, 2.0]");
    }
    if (!std::isfinite(xy_jump_m) || xy_jump_m <= 0.2 || xy_jump_m > 10.0) {
        throw std::invalid_argument(
            "estimator_guard.xy_jump_m 必须在 (0.2, 10.0]");
    }
    if (!std::isfinite(xy_jump_speed_margin_m) ||
        xy_jump_speed_margin_m < 0.0 || xy_jump_speed_margin_m > 2.0) {
        throw std::invalid_argument(
            "estimator_guard.xy_jump_speed_margin_m 必须在 [0.0, 2.0]");
    }
    // 两路高度不一致的允许偏差：
    // - height_mismatch_m（真气压 vs EKF）：2026-12-11 起允许 0（关闭切 HOLD，仅做节流观测告警；
    //   适用于 EKF2_HGT_REF=0 气压主高飞控，避免高速前飞动压虚高误停任务）；非 0 时需在 [0.5, 10.0]。
    // - radar_height_mismatch_m（低空雷达 vs EKF）：保留 [0.5, 10.0]，持续守护起降区防压地/悬空。
    if (!std::isfinite(height_mismatch_m) ||
        (height_mismatch_m != 0.0 &&
         (height_mismatch_m < 0.5 || height_mismatch_m > 10.0))) {
        throw std::invalid_argument(
            "estimator_guard.height_mismatch_m 必须为 0（仅观测）或在 [0.5, 10.0]");
    }
    if (!std::isfinite(radar_height_mismatch_m) || radar_height_mismatch_m < 0.5 ||
        radar_height_mismatch_m > 10.0) {
        throw std::invalid_argument(
            "estimator_guard.radar_height_mismatch_m 必须在 [0.5, 10.0]");
    }
    if (!std::isfinite(radar_compare_near_home_m) ||
        radar_compare_near_home_m < 0.0 || radar_compare_near_home_m > 500.0) {
        throw std::invalid_argument(
            "estimator_guard.radar_compare_near_home_m 必须在 [0.0, 500.0]");
    }
    // 持续型判据的 hold：下限挡"单帧尖峰即切模式"，上限挡"迟迟不判"。
    if (height_mismatch_hold.count() < 200 ||
        height_mismatch_hold.count() > 15000) {
        throw std::invalid_argument(
            "estimator_guard.height_mismatch_hold_ms 必须在 [200, 15000]");
    }
    // 瞬时判据（断链/丢帧本身就要降级），不受 hold 保护，但下限仍是 100 ms：
    // 低于它会把 LOCAL_POSITION_NED 的正常帧间隔判成丢帧。
    if (local_position_stale.count() < 100 ||
        local_position_stale.count() > 5000) {
        throw std::invalid_argument(
            "estimator_guard.local_position_stale_ms 必须在 [100, 5000]");
    }
    // 掩码刻意不做范围校验：0 是合法语义（bad_estimator_flag_mask=0 关闭该判据），
    // 位值由调用方按 ESTIMATOR_STATUS_FLAGS 定义填写（bit10/bit11 已由 PX4 源码确认）。
    if (max_recover_attempts > 10U) {
        throw std::invalid_argument(
            "estimator_guard.max_recover_attempts 必须在 [0, 10]");
    }
    if (recover_verify_hold.count() < 100 ||
        recover_verify_hold.count() > 30000) {
        throw std::invalid_argument(
            "estimator_guard.recover_verify_hold_ms 必须在 [100, 30000]");
    }
    if (recover_verify_timeout.count() < recover_verify_hold.count() ||
        recover_verify_timeout.count() > 120000) {
        throw std::invalid_argument(
            "estimator_guard.recover_verify_timeout_ms 必须在 [recover_verify_hold_ms, 120000]");
    }
    if (!std::isfinite(recover_max_height_diff_m) ||
        recover_max_height_diff_m < 0.5 || recover_max_height_diff_m > 10.0) {
        throw std::invalid_argument(
            "estimator_guard.recover_max_height_diff_m 必须在 [0.5, 10.0]");
    }
    if (!std::isfinite(recover_max_horiz_speed_mps) ||
        recover_max_horiz_speed_mps < 0.1 || recover_max_horiz_speed_mps > 5.0) {
        throw std::invalid_argument(
            "estimator_guard.recover_max_horiz_speed_mps 必须在 [0.1, 5.0]");
    }
    if (!std::isfinite(recover_max_vert_speed_mps) ||
        recover_max_vert_speed_mps < 0.1 || recover_max_vert_speed_mps > 3.0) {
        throw std::invalid_argument(
            "estimator_guard.recover_max_vert_speed_mps 必须在 [0.1, 3.0]");
    }
    if (!std::isfinite(recover_max_tilt_deg) || recover_max_tilt_deg < 3.0 ||
        recover_max_tilt_deg > 45.0) {
        throw std::invalid_argument(
            "estimator_guard.recover_max_tilt_deg 必须在 [3.0, 45.0]");
    }
    if (recover_offboard_timeout.count() < 500 ||
        recover_offboard_timeout.count() > 15000) {
        throw std::invalid_argument(
            "estimator_guard.recover_offboard_timeout_ms 必须在 [500, 15000]");
    }
}

void MissionConfig::Validate() const {
    // 重置 = 清状态 + 重启 PX4（P4b，设计 §6.5）。上下限只挡"明显填错数量级"的
    // 值：默认 90 s 已覆盖 PX4 冷启动 15~30 s 的 3 倍。**超时只影响诊断**
    // （什么时候打 ERROR、什么时候置 65013 bit10），不改变"一直等飞控回来"的
    // 行为——所以下限放到 100 ms，让单测能用几百毫秒窗口覆盖超时分支；真按 100 ms
    // 配到现场只会立刻报超时，不会造成安全问题。
    if (reboot_timeout.count() < 100 || reboot_timeout.count() > 300000) {
        throw std::invalid_argument(
            "mission.reboot_timeout_ms 必须在 [100, 300000]");
    }
    // 重试次数含首次：0 等于一条 246 都不发（重置语义名存实亡），上限 10 挡住
    // "把正在重启的飞控又打一遍"；失败后按固定 1 s 间隔重发，用完即停。
    if (reboot_retry < 1 || reboot_retry > 10) {
        throw std::invalid_argument("mission.reboot_retry 必须在 [1, 10]");
    }
    // 两次重启最小间隔：下限 5 s 挡住"连续点两下按钮"把刚起来的飞控又重启；
    // 上限 300 s 只是兜底，超过该量级属于地面站自己该管的事。
    if (reboot_min_interval.count() < 5000 ||
        reboot_min_interval.count() > 300000) {
        throw std::invalid_argument(
            "mission.reboot_min_interval_ms 必须在 [5000, 300000]");
    }
    // reset_reboot_px4 不校验：bool 本身只有两个值，false 是合法回滚语义。
}

void PreflightGateConfig::Validate() const {
    // 起飞前门禁（H 项，2026-11-18）：这几个值都会直接决定"能不能起飞"，
    // 填错一个数量级要么恒拒绝（禁飞）、要么恒放行（等于没做），必须 fail-fast。
    if (sensor_health_hold.count() < 100 ||
        sensor_health_hold.count() > 10000) {
        throw std::invalid_argument(
            "preflight_gate.sensor_health_hold_ms 必须在 [100, 10000]");
    }
    // 振动阈值：0 是合法语义（告警关 / 阻断关），所以下限是 0；上限 100 m/s²
    // 只挡"明显填错"（PX4 里 vibration_z 是加速度计高频指标，几十就已很糟）。
    if (!std::isfinite(vibration_warn_mps2) || vibration_warn_mps2 < 0.0 ||
        vibration_warn_mps2 > 100.0) {
        throw std::invalid_argument(
            "preflight_gate.vibration_warn_mps2 必须在 [0, 100]");
    }
    if (!std::isfinite(vibration_block_mps2) || vibration_block_mps2 < 0.0 ||
        vibration_block_mps2 > 100.0) {
        throw std::invalid_argument(
            "preflight_gate.vibration_block_mps2 必须在 [0, 100]");
    }
    // 阻断阈值必须高于告警阈值，否则"告警线"永远被阻断线遮住；
    // 等于 0 表示不阻断，此时不做该比较。
    if (vibration_block_mps2 > 0.0 && vibration_warn_mps2 > 0.0 &&
        vibration_block_mps2 <= vibration_warn_mps2) {
        throw std::invalid_argument(
            "preflight_gate.vibration_block_mps2 必须大于 vibration_warn_mps2"
            "（阻断线要高于告警线）");
    }
    if (vibration_hold.count() < 100 || vibration_hold.count() > 10000) {
        throw std::invalid_argument(
            "preflight_gate.vibration_hold_ms 必须在 [100, 10000]");
    }
    // require_sensor_health 不校验：bool 本身只有两个值。
}

common::RadarGateParams RadarConfig::ToGateParams() const {
    common::RadarGateParams gate;
    gate.enabled = enabled;
    gate.min_signal_quality = min_signal_quality;
    gate.stale_ms = static_cast<uint64_t>(stale.count());
    return gate;
}

void RadarConfig::Validate() const {
    // 质量门槛：0 = 不做质量判据；1 是 MAVLink 的 invalid 专用值，写成门槛没有
    // 意义（>=1 等于不设门槛），单独拒绝更容易发现填错；上限 100 是百分比。
    if (min_signal_quality > 100) {
        throw std::invalid_argument(
            "radar.min_signal_quality 必须在 [0, 100]");
    }
    if (min_signal_quality == 1) {
        throw std::invalid_argument(
            "radar.min_signal_quality 不能用 1（1 是 MAVLink 的 invalid 专用值，"
            "要关闭质量判据请填 0）");
    }
    // 时效：下限 50 ms 挡住"填成 5 ms 等于永远过期"，上限 2000 ms 挡住
    // "填成 2000 ms 等于没有时效判据"——超量程时驱动干脆不发数据，
    // 时效是这条防线本身（见 config.h 的 RadarConfig 说明）。
    if (stale.count() < 50 || stale.count() > 2000) {
        throw std::invalid_argument("radar.stale_ms 必须在 [50, 2000]");
    }
    // "只装雷达不进高度链"是没意义的组合：门禁拿它卡起飞，就必须真的在用。
    if (preflight_required && !enabled) {
        throw std::invalid_argument(
            "radar.preflight_required=true 要求 radar.enabled=true"
            "（雷达不在高度链里就不该拿它卡起飞）");
    }
}

void FenceConfig::Validate() const {
    if (zone_cache_path.empty()) {
        throw std::invalid_argument("fence.zone_cache_path 不能为空");
    }
    if (violation_debounce.count() < 0) {
        throw std::invalid_argument("fence.violation_debounce_ms 必须 >= 0");
    }
    if (!std::isfinite(boundary_margin_m) || boundary_margin_m < 0.0) {
        throw std::invalid_argument("fence.boundary_margin_m 必须为有限非负数");
    }
    if (!std::isfinite(boundary_warn_m) || boundary_warn_m < 0.0) {
        throw std::invalid_argument("fence.boundary_warn_m 必须为有限非负数");
    }
    if (boundary_warn_m < boundary_margin_m) {
        throw std::invalid_argument(
            "fence.boundary_warn_m 必须 >= fence.boundary_margin_m");
    }
    // 越界深度容差与回界滞回（2026-11-12）：零容差是历史行为，允许；负值非法。
    if (!std::isfinite(violation_depth_m) || violation_depth_m < 0.0) {
        throw std::invalid_argument("fence.violation_depth_m 必须为有限非负数");
    }
    if (!std::isfinite(violation_hysteresis_m) || violation_hysteresis_m < 0.0) {
        throw std::invalid_argument("fence.violation_hysteresis_m 必须为有限非负数");
    }
    // 回界滞回必须落在深度容差带内（2026-11-12）：清除阈值是
    // −violation_depth_m + violation_hysteresis_m。若滞回大于深度，阈值会跑到
    // 边界内侧，飞机停在界外但仍在容差内时会被一直判越界、持续累计时长，
    // 防抖凑满后照样中止——容差形同虚设（见 EvaluateFenceGuard 的实现注释）。
    if (violation_hysteresis_m > violation_depth_m) {
        throw std::invalid_argument(
            "fence.violation_hysteresis_m 不得大于 fence.violation_depth_m"
            "（回界滞回必须落在容差带内）");
    }
    if (!std::isfinite(guide_hold_release_m) || guide_hold_release_m < 0.0) {
        throw std::invalid_argument("fence.guide_hold_release_m 必须为有限非负数");
    }
    // 停止点预测参数（2026-11-12 复审三轮）：0=关闭预测，负值非法。
    if (!std::isfinite(guard_decel_mps2) || guard_decel_mps2 < 0.0) {
        throw std::invalid_argument("fence.guard_decel_mps2 必须为有限非负数");
    }
    if (!std::isfinite(guard_reaction_s) || guard_reaction_s < 0.0) {
        throw std::invalid_argument("fence.guard_reaction_s 必须为有限非负数");
    }
    // 目标出区保持解除（2026-11-13）：距离非负、保持时长非负。
    if (!std::isfinite(target_outside_release_m) ||
        target_outside_release_m < 0.0) {
        throw std::invalid_argument(
            "fence.target_outside_release_m 必须为有限非负数");
    }
    if (target_outside_release_hold.count() < 0) {
        throw std::invalid_argument(
            "fence.target_outside_release_hold_ms 必须为非负数");
    }
    if (status_period.count() <= 0) {
        throw std::invalid_argument("fence.status_period_ms 必须为正");
    }
    const auto action = static_cast<uint8_t>(violation_action);
    if (action > static_cast<uint8_t>(common::FenceAction::kLand)) {
        throw std::invalid_argument("fence.violation_action 必须为 0/1/2");
    }
}

void TakeoffConfig::Validate() const {
    if (!std::isfinite(height_m) || height_m <= 0.0) {
        throw std::invalid_argument("takeoff.height_m 必须为有限正数");
    }
    if (!std::isfinite(climb_rate_mps) || climb_rate_mps <= 0.0) {
        throw std::invalid_argument("takeoff.climb_rate_mps 必须为有限正数");
    }
    // bootstrap_lead 允许为 0（起飞意图后立即发 176），其余超时必须为正。
    if (bootstrap_lead.count() < 0) {
        throw std::invalid_argument("takeoff.bootstrap_lead_ms 必须 >= 0");
    }
    if (mode_timeout.count() <= 0) {
        throw std::invalid_argument("takeoff.mode_timeout_ms 必须为正");
    }
    if (arm_timeout.count() <= 0) {
        throw std::invalid_argument("takeoff.arm_timeout_ms 必须为正");
    }
    if (bootstrap_timeout.count() <= 0) {
        throw std::invalid_argument("takeoff.bootstrap_timeout_ms 必须为正");
    }
    // Bootstrap 必须先于 Offboard/解锁命令超时结束，否则原点保持流会在
    // 模式/解锁流程尚未完成时失效。
    if (bootstrap_timeout.count() <= bootstrap_lead.count() +
                                        mode_timeout.count() +
                                        arm_timeout.count()) {
        throw std::invalid_argument(
            "takeoff.bootstrap_timeout_ms 必须大于 "
            "bootstrap_lead_ms+mode_timeout_ms+arm_timeout_ms");
    }
    if (height_timeout.count() <= 0) {
        throw std::invalid_argument("takeoff.height_timeout_ms 必须为正");
    }
    if (stable_time.count() <= 0) {
        throw std::invalid_argument("takeoff.stable_time_ms 必须为正");
    }
    if (!std::isfinite(z_tolerance_m) || z_tolerance_m < 0.0) {
        throw std::invalid_argument("takeoff.z_tolerance_m 必须为有限非负数");
    }
    if (!std::isfinite(xy_tolerance_m) || xy_tolerance_m < 0.0) {
        throw std::invalid_argument("takeoff.xy_tolerance_m 必须为有限非负数");
    }
    if (!std::isfinite(max_vz_mps) || max_vz_mps < 0.0) {
        throw std::invalid_argument("takeoff.max_vz_mps 必须为有限非负数");
    }
    if (target_wait_timeout.count() <= 0) {
        throw std::invalid_argument("takeoff.target_wait_timeout_ms 必须为正");
    }
    if (target_lost_timeout.count() <= 0) {
        throw std::invalid_argument("takeoff.target_lost_timeout_ms 必须为正");
    }
    if (target_hold_max.count() <= 0) {
        throw std::invalid_argument("takeoff.target_hold_max_ms 必须为正");
    }
    if (battery_low_debounce.count() < 0) {
        throw std::invalid_argument("takeoff.battery_low_debounce_ms 必须 >= 0");
    }
}

void ActuatorConfig::Validate() const {
    if (type != "single_pwm")
        throw std::invalid_argument(
            "actuator.type 目前仅支持 single_pwm（多发实现待接入）: " + type);
    if (net_channel < 1 || net_channel > 6)
        throw std::invalid_argument("actuator.net_channel 必须在 1~6（执行器组）之间");
    if (!std::isfinite(net_fire_norm) || net_fire_norm < -1.0 ||
        net_fire_norm > 1.0)
        throw std::invalid_argument("actuator.net_fire_norm 必须在 [-1, 1] 内");
    if (!std::isfinite(net_idle_norm) || net_idle_norm < -1.0 ||
        net_idle_norm > 1.0)
        throw std::invalid_argument("actuator.net_idle_norm 必须在 [-1, 1] 内");
    if (net_fire_norm == net_idle_norm)
        throw std::invalid_argument("actuator.net_fire_norm 与 net_idle_norm 不得相同");
    if (reset_delay.count() < 0)
        throw std::invalid_argument("actuator.reset_delay_ms 必须 >= 0");
    if (reset_settle.count() < 0)
        throw std::invalid_argument("actuator.reset_settle_ms 必须 >= 0");
    if (gcs_fire_cooldown.count() < 100 || gcs_fire_cooldown.count() > 60000)
        throw std::invalid_argument(
            "actuator.gcs_fire_cooldown_ms 必须在 100~60000 之间");
}

// 解析配置文件路径：优先取调用方显式指定的路径，其次找可执行文件旁的
// config/config.json，最后回退当前目录的 ./config/config.json；都失败则抛错。
// 这样从部署目录直接运行也能稳定加载配置，不依赖启动时的工作目录。
std::string ResolveConfigPath(const std::string& executable_directory,
                              const std::string& requested_path) {
    if (!requested_path.empty()) {
        std::ifstream requested(requested_path);
        if (!requested.is_open()) {
            throw std::runtime_error("无法打开配置文件: " + requested_path);
        }
        return requested_path;
    }

    const std::string beside_executable =
        executable_directory + "/config/config.json";
    std::ifstream first(beside_executable);
    if (first.is_open()) {
        return beside_executable;
    }

    const std::string current_directory = "./config/config.json";
    std::ifstream second(current_directory);
    if (second.is_open()) {
        return current_directory;
    }
    throw std::runtime_error("未找到config/config.json");
}

// 加载并校验正式主程序配置。整体流程：读 JSON → 逐节填充 → 交叉约束校验。
// 资源相对路径（模型、日志目录）按可执行文件目录解析。
AppConfig LoadAppConfig(const std::string& path,
                        const std::string& executable_directory) {
    // `extends` 继承在这里一次性展开：后续所有代码只看合并后的完整对象，
    // 因此各配置节的解析逻辑完全不需要知道继承的存在（2026-12-03 JSON 瘦身）。
    AppConfig config;
    const json root = LoadJsonWithExtends(
        path, &config.source_summary.source_files);
    // 加载可检查性：记录入口/继承文件、合并后有效叶子数与内容指纹。
    // 指纹忽略 _comment，只反映有效配置内容；仅用于人工核对与测试。
    config.source_summary.entry_path = path;
    const json effective = StripCommentKeys(root);
    config.source_summary.merged_leaf_key_count =
        CountEffectiveLeaves(effective);
    config.source_summary.merged_fingerprint = FingerprintConfig(effective);

    // 日志配置：输出目录与等级。
    const json log = root.value("log", json::object());
    config.log.directory = log.value("dir", config.log.directory);
    config.log.level = log.value("level", config.log.level);
    config.log.visual_csv_enabled =
        log.value("visual_csv_enabled", config.log.visual_csv_enabled);

    // runtime 开关与一致性校验：控制依赖 PX4 与地面站（状态机意图/目标来源）、
    // 地面站依赖 PX4。`enable_control` 是**运行模式开关**（控制运行 / 只读运行），
    // 定义见 docs/运行模式与模块状态定义.md；它只在这里与装配门禁被读取，
    // 功能代码不得据它分支。
    const json runtime = root.value("runtime", json::object());
    if (runtime.contains("enable_visual_tracking")) {
        throw std::invalid_argument(
            "runtime.enable_visual_tracking 已删除：S7 视觉伺服随视觉监控/控制链装配，"
            "不再由独立开关控制（关闭它不会关闭视觉跟踪）；双目测距依赖 "
            "enable_visual_monitor，请删除旧键");
    }
    config.runtime.enable_video =
        runtime.value("enable_video", config.runtime.enable_video);
    config.runtime.enable_px4 =
        runtime.value("enable_px4", config.runtime.enable_px4);
    config.runtime.enable_ground_station =
        runtime.value("enable_ground_station",
                      config.runtime.enable_ground_station);
    config.runtime.enable_target_estimator =
        runtime.value("enable_target_estimator",
                      config.runtime.enable_target_estimator);
    config.runtime.enable_visual_monitor =
        runtime.value("enable_visual_monitor",
                      config.runtime.enable_visual_monitor);
    config.runtime.enable_stereo_ranging =
        runtime.value("enable_stereo_ranging",
                      config.runtime.enable_stereo_ranging);
    config.runtime.enable_visual_position_fusion =
        runtime.value("enable_visual_position_fusion",
                      config.runtime.enable_visual_position_fusion);
    config.runtime.enable_control =
        runtime.value("enable_control", config.runtime.enable_control);
    if (!config.runtime.enable_video && !config.runtime.enable_px4 &&
        !config.runtime.enable_ground_station) {
        throw std::invalid_argument("runtime至少启用一个数据链路模块");
    }
    if (config.runtime.enable_control && !config.runtime.enable_px4) {
        throw std::invalid_argument("enable_control=true时必须启用PX4链路");
    }
    if (config.runtime.enable_ground_station && !config.runtime.enable_px4) {
        throw std::invalid_argument("当前地面站遥测链路启用时必须同时启用PX4链路");
    }
    if (config.runtime.enable_target_estimator &&
        (!config.runtime.enable_ground_station || !config.runtime.enable_px4)) {
        throw std::invalid_argument(
            "enable_target_estimator=true时必须同时启用地面站和PX4链路");
    }
    if (config.runtime.enable_visual_position_fusion &&
        (!config.runtime.enable_target_estimator ||
         !config.runtime.enable_stereo_ranging || !config.runtime.enable_px4)) {
        throw std::invalid_argument(
            "enable_visual_position_fusion=true时必须同时启用目标估计器、"
            "双目测距与PX4链路");
    }
    if (config.runtime.enable_visual_monitor && !config.runtime.enable_video) {
        throw std::invalid_argument(
            "enable_visual_monitor=true时必须启用视频链路（观测来源为YoloDetector）");
    }
    // 装配门禁：控制运行要求状态机依赖链齐备（PX4 + 地面站；PX4 上面已校验，
    // 此处补地面站）。controller 配置节在后段解析并无条件 Validate——非法即
    // 加载期 fail-fast，不静默降级。2026-10-30 起仓库生产 config.json 即为
    // enable_control=true（控制运行），只读运行由现场按需改回 false。
    if (config.runtime.enable_control && !config.runtime.enable_ground_station) {
        throw std::invalid_argument(
            "enable_control=true时必须同时启用地面站链路（状态机意图与目标来源）");
    }

    const json health = root.value("health", json::object());
    config.health.cpu_sample_period = ReadOptionalPositiveMilliseconds(
        health, "cpu_sample_period_ms", config.health.cpu_sample_period);
    config.health.startup_grace_period = ReadOptionalPositiveMilliseconds(
        health, "startup_grace_ms", config.health.startup_grace_period);
    config.health.camera_max_age = ReadOptionalPositiveMilliseconds(
        health, "camera_max_age_ms", config.health.camera_max_age);
    config.health.decoder_max_age = ReadOptionalPositiveMilliseconds(
        health, "decoder_max_age_ms", config.health.decoder_max_age);
    config.health.yolo_max_age = ReadOptionalPositiveMilliseconds(
        health, "yolo_max_age_ms", config.health.yolo_max_age);
    config.health.video_max_age = ReadOptionalPositiveMilliseconds(
        health, "video_max_age_ms", config.health.video_max_age);
    config.health.px4_max_age = ReadOptionalPositiveMilliseconds(
        health, "px4_max_age_ms", config.health.px4_max_age);
    config.health.ground_station_max_age = ReadOptionalPositiveMilliseconds(
        health, "ground_station_max_age_ms", config.health.ground_station_max_age);

    // 单目标线性卡尔曼估计参数。数值为第一阶段初值，必须由录制数据复核整定。
    const json target_estimator =
        root.value("target_estimator", json::object());
    config.target_estimator.ground_target_queue_capacity =
        ReadOptionalPositiveSize(target_estimator, "ground_target_queue_capacity",
                                 config.target_estimator.ground_target_queue_capacity);
    config.target_estimator.flight_state_queue_capacity =
        ReadOptionalPositiveSize(target_estimator, "flight_state_queue_capacity",
                                 config.target_estimator.flight_state_queue_capacity);
    // 省略时跟随 S7 控制频率派生（生产统一 30Hz→33ms）。
    config.target_estimator.publish_interval = ControlPeriodFromRoot(root);
    config.target_estimator.publish_interval =
        ReadOptionalPositiveMilliseconds(target_estimator, "publish_interval_ms",
                                         config.target_estimator.publish_interval);
    config.target_estimator.process_acceleration_std_mps2 =
        ReadOptionalPositiveDouble(target_estimator,
                                   "process_acceleration_std_mps2",
                                   config.target_estimator.process_acceleration_std_mps2);
    config.target_estimator.initial_velocity_std_mps =
        ReadOptionalPositiveDouble(target_estimator, "initial_velocity_std_mps",
                                   config.target_estimator.initial_velocity_std_mps);
    // 2026-12-03 P2-1 核实：本键**仍然被消费**（透传给 LinearTargetKalmanConfig）,
    // 不是死键；但因为 `TargetEstimator` 在交给滤波器前统一走
    // `WithoutExplicitVelocity()` 剥掉速度位（速度前馈另走地面站/雷达显式速度，
    // 见 include/perception/linear_target_kalman_filter.h 顶部说明），速度量测
    // 分支当前永不执行，所以**改它对估计结果没有可观测影响**，只影响接口完整性。
    // 保留解析以免删掉后旧配置被当成"未知键"误判；调参请改 initial_velocity_std_mps。
    config.target_estimator.velocity_measurement_std_mps =
        ReadOptionalPositiveDouble(target_estimator,
                                   "velocity_measurement_std_mps",
                                   config.target_estimator.velocity_measurement_std_mps);
    config.target_estimator.default_horizontal_accuracy_m =
        ReadOptionalPositiveDouble(target_estimator,
                                   "default_horizontal_accuracy_m",
                                   config.target_estimator.default_horizontal_accuracy_m);
    config.target_estimator.default_vertical_accuracy_m =
        ReadOptionalPositiveDouble(target_estimator,
                                   "default_vertical_accuracy_m",
                                   config.target_estimator.default_vertical_accuracy_m);
    config.target_estimator.minimum_measurement_std_m =
        ReadOptionalPositiveDouble(target_estimator,
                                   "minimum_measurement_std_m",
                                   config.target_estimator.minimum_measurement_std_m);
    config.target_estimator.min_velocity_position_updates = ReadOptionalPositiveSize(
        target_estimator, "min_velocity_position_updates",
        config.target_estimator.min_velocity_position_updates);
    // 视觉融合子组（runtime.enable_visual_position_fusion 开启后生效；
    // enabled 与 fxb_m_px 在校正矩阵加载后装配填充并复核 Validate）。
    // mount_* 默认全 0 = 准直安装假设（未标定），允许 0/负值故直接 value()。
    const json visual_fusion =
        target_estimator.value("visual", json::object());
    auto& visual_cfg = config.target_estimator.visual;
    visual_cfg.queue_capacity = ReadOptionalPositiveSize(
        visual_fusion, "queue_capacity", visual_cfg.queue_capacity);
    visual_cfg.max_observation_age_ms = ReadOptionalPositiveMilliseconds(
        visual_fusion, "max_observation_age_ms",
        visual_cfg.max_observation_age_ms);
    visual_cfg.flight_state_max_age_ms = ReadOptionalPositiveMilliseconds(
        visual_fusion, "flight_state_max_age_ms",
        visual_cfg.flight_state_max_age_ms);
    visual_cfg.disparity_std_px = ReadOptionalPositiveDouble(
        visual_fusion, "disparity_std_px", visual_cfg.disparity_std_px);
    visual_cfg.max_innovation_m = ReadOptionalNonNegativeDouble(
        visual_fusion, "max_innovation_m", visual_cfg.max_innovation_m);
    visual_cfg.innovation_max_age_ms = ReadOptionalPositiveMilliseconds(
        visual_fusion, "innovation_max_age_ms",
        visual_cfg.innovation_max_age_ms);
    visual_cfg.mount.roll_deg =
        visual_fusion.value("mount_roll_deg", visual_cfg.mount.roll_deg);
    visual_cfg.mount.pitch_deg =
        visual_fusion.value("mount_pitch_deg", visual_cfg.mount.pitch_deg);
    visual_cfg.mount.yaw_deg =
        visual_fusion.value("mount_yaw_deg", visual_cfg.mount.yaw_deg);
    visual_cfg.mount.x_m =
        visual_fusion.value("mount_x_m", visual_cfg.mount.x_m);
    visual_cfg.mount.y_m =
        visual_fusion.value("mount_y_m", visual_cfg.mount.y_m);
    visual_cfg.mount.z_m =
        visual_fusion.value("mount_z_m", visual_cfg.mount.z_m);
    config.target_estimator.Validate();

    // FlightController 参数（controller 节，阶段四控制接入）：全部字段可选，
    // 缺席回退默认值；Validate 做范围与跨字段校验（如 coast_timeout > intent_timeout）。
    // max_jerk_mps3 允许 0（不启用 jerk 限制，v1 预留），故直接 value() 后由
    // Validate 拦负值；slew_transition 语义统一为 >0（与加载路径
    // ReadOptionalPositiveMilliseconds 一致）。
    const json controller = root.value("controller", json::object());
    // 省略时跟随 S7 控制频率派生（生产统一 30Hz→33ms）。
    config.controller.period = ControlPeriodFromRoot(root);
    config.controller.period = ReadOptionalPositiveMilliseconds(
        controller, "period_ms", config.controller.period);
    config.controller.max_speed_mps = ReadOptionalPositiveDouble(
        controller, "max_speed_mps", config.controller.max_speed_mps);
    config.controller.max_accel_mps2 = ReadOptionalPositiveDouble(
        controller, "max_accel_mps2", config.controller.max_accel_mps2);
    config.controller.max_jerk_mps3 =
        controller.value("max_jerk_mps3", config.controller.max_jerk_mps3);
    config.controller.enable_position_velocity_feedforward =
        controller.value("enable_position_velocity_feedforward",
                         config.controller.enable_position_velocity_feedforward);
    config.controller.max_feedforward_mps = ReadOptionalPositiveDouble(
        controller, "max_feedforward_mps", config.controller.max_speed_mps);
    // 位置引导速率上限（2026-11-02，P0-2）：位置型意图按该速率推进引导点。
    // 2026-11-11：缺席时与 max_speed_mps 同源，避免三处速度上限各写一遍。
    config.controller.position_guide_speed_mps = ReadOptionalPositiveDouble(
        controller, "position_guide_speed_mps",
        config.controller.max_speed_mps);
    config.controller.position_guide_vz_mps = ReadOptionalPositiveDouble(
        controller, "position_guide_vz_mps",
        config.controller.position_guide_vz_mps);
    config.controller.velocity_altitude_guard_enabled =
        controller.value("velocity_altitude_guard_enabled",
                         config.controller.velocity_altitude_guard_enabled);
    config.controller.velocity_altitude_max_above_takeoff_m =
        ReadOptionalPositiveDouble(
            controller, "velocity_altitude_max_above_takeoff_m",
            config.controller.velocity_altitude_max_above_takeoff_m);
    config.controller.velocity_altitude_min_above_takeoff_m =
        ReadOptionalNonNegativeDouble(
            controller, "velocity_altitude_min_above_takeoff_m",
            config.controller.velocity_altitude_min_above_takeoff_m);
    config.controller.velocity_altitude_margin_m = ReadOptionalNonNegativeDouble(
        controller, "velocity_altitude_margin_m",
        config.controller.velocity_altitude_margin_m);
    config.controller.velocity_altitude_brake_fraction = ReadOptionalPositiveDouble(
        controller, "velocity_altitude_brake_fraction",
        config.controller.velocity_altitude_brake_fraction);
    config.controller.velocity_altitude_response_lag_s =
        ReadOptionalNonNegativeDouble(
            controller, "velocity_altitude_response_lag_s",
            config.controller.velocity_altitude_response_lag_s);
    config.controller.intent_timeout = ReadOptionalPositiveMilliseconds(
        controller, "intent_timeout_ms", config.controller.intent_timeout);
    config.controller.coast_timeout = ReadOptionalPositiveMilliseconds(
        controller, "coast_timeout_ms", config.controller.coast_timeout);
    config.controller.slew_transition = ReadOptionalPositiveMilliseconds(
        controller, "slew_transition_ms", config.controller.slew_transition);
    config.controller.Validate();

    // 交接缝迟滞参数（handover 节，阶段四控制接入）：exit_lost_frames 必须
    // 大于 enter_s6_lock_frames，避免 S6/S7 边界抖动。
    const json handover = root.value("handover", json::object());
    if (handover.contains("lock_frames")) {
        throw std::invalid_argument(
            "handover.lock_frames 已更名为 handover.enter_s6_lock_frames，请更新配置");
    }
    if (handover.contains("s7_range_dropout_bridge_ms")) {
        throw std::invalid_argument(
            "handover.s7_range_dropout_bridge_ms 已删除（S7 微桥接已移除），"
            "请删除旧键");
    }
    config.handover.enter_s6_lock_frames = static_cast<uint32_t>(
        ReadOptionalPositiveInt(
            handover, "enter_s6_lock_frames",
            static_cast<int>(config.handover.enter_s6_lock_frames)));
    config.handover.enter_s6_range_window_frames = static_cast<uint32_t>(
        ReadOptionalPositiveInt(
            handover, "enter_s6_range_window_frames",
            static_cast<int>(config.handover.enter_s6_range_window_frames)));
    config.handover.enter_s6_range_min_valid_frames = static_cast<uint32_t>(
        ReadOptionalPositiveInt(
            handover, "enter_s6_range_min_valid_frames",
            static_cast<int>(config.handover.enter_s6_range_min_valid_frames)));
    config.handover.enter_s6_range_window_max_age =
        ReadOptionalPositiveMilliseconds(
            handover, "enter_s6_range_window_max_age_ms",
            config.handover.enter_s6_range_window_max_age);
    config.handover.enter_s6_range_max_jump_m = ReadOptionalPositiveDouble(
        handover, "enter_s6_range_max_jump_m",
        config.handover.enter_s6_range_max_jump_m);
    config.handover.s6_revoke_grace = ReadOptionalPositiveMilliseconds(
        handover, "s6_revoke_grace_ms", config.handover.s6_revoke_grace);
    config.handover.fow_margin_deg = ReadOptionalPositiveDouble(
        handover, "fow_margin_deg", config.handover.fow_margin_deg);
    config.handover.innovation_gate_m = ReadOptionalPositiveDouble(
        handover, "innovation_gate_m", config.handover.innovation_gate_m);
    config.handover.timeout = ReadOptionalPositiveMilliseconds(
        handover, "timeout_ms", config.handover.timeout);
    config.handover.exit_lost_frames = static_cast<uint32_t>(
        ReadOptionalPositiveInt(
            handover, "exit_lost_frames",
            static_cast<int>(config.handover.exit_lost_frames)));
    config.handover.distance_lost_ms = ReadOptionalPositiveMilliseconds(
        handover, "distance_lost_ms", config.handover.distance_lost_ms);
    // 到点判定与"到点后视觉未识别"（2026-11-05）：半径用正数读取，保持/告警
    // 用正毫秒读取，自动处置阈值用非负毫秒读取（0 = 不自动处置）。
    config.handover.arrival_radius_m = ReadOptionalPositiveDouble(
        handover, "arrival_radius_m", config.handover.arrival_radius_m);
    config.handover.arrival_vertical_m = ReadOptionalPositiveDouble(
        handover, "arrival_vertical_m", config.handover.arrival_vertical_m);
    config.handover.arrival_hold_ms = ReadOptionalPositiveMilliseconds(
        handover, "arrival_hold_ms", config.handover.arrival_hold_ms);
    config.handover.visual_wait_warn_ms = ReadOptionalPositiveMilliseconds(
        handover, "visual_wait_warn_ms", config.handover.visual_wait_warn_ms);
    config.handover.visual_wait_abort_ms = ReadOptionalNonNegativeMilliseconds(
        handover, "visual_wait_abort_ms", config.handover.visual_wait_abort_ms);
    config.handover.Validate();

    // 拦截入口/授权（interception 节，2026-10-19）：默认关闭；射程上限已按
    // 双目测距极限冻结为 8m（2026-10-23），下限仍占位；现场本地副本开启前
    // 还须确认授权策略。
    const json interception = root.value("interception", json::object());
    config.interception.enabled =
        interception.value("enabled", config.interception.enabled);
    config.interception.auto_authorize = interception.value(
        "auto_authorize", config.interception.auto_authorize);
    if (interception.contains("lock_frames")) {
        throw std::invalid_argument(
            "interception.lock_frames 已更名为 interception.enter_s9_lock_frames，请更新配置");
    }
    // 先按 64 位整数读取并显式校验 1..UINT32_MAX：防止经 size_t 直接窄化到
    // uint32_t 时高位被截断（4294967297 → 1）绕过 Validate。
    if (interception.contains("enter_s9_lock_frames")) {
        const int64_t frames =
            interception.at("enter_s9_lock_frames").get<int64_t>();
        if (frames <= 0 ||
            static_cast<uint64_t>(frames) >
                static_cast<uint64_t>(std::numeric_limits<uint32_t>::max())) {
            throw std::invalid_argument(
                "interception.enter_s9_lock_frames 必须为 1..4294967295 之间的整数");
        }
        config.interception.enter_s9_lock_frames =
            static_cast<uint32_t>(frames);
    }
    config.interception.min_range_m = ReadOptionalPositiveDouble(
        interception, "min_range_m", config.interception.min_range_m);
    config.interception.max_range_m = ReadOptionalPositiveDouble(
        interception, "max_range_m", config.interception.max_range_m);
    config.interception.min_battery_percent = ReadOptionalNonNegativeDouble(
        interception, "min_battery_percent",
        config.interception.min_battery_percent);
    config.interception.authorization_timeout = ReadOptionalPositiveMilliseconds(
        interception, "authorization_timeout_ms",
        config.interception.authorization_timeout);
    config.interception.Validate();

    // 拦截后返航（return_home 节，S11~S14）：全部可选，缺席回退默认值。
    const json return_home = root.value("return_home", json::object());
    config.return_home.enabled =
        return_home.value("enabled", config.return_home.enabled);
    config.return_home.altitude_m = ReadOptionalPositiveDouble(
        return_home, "altitude_m", config.return_home.altitude_m);
    // 返航爬升率/水平巡航速度（2026-11-03）：位置目标阶跃时 PX4 会按自身
    // MPC_Z_VEL_MAX_UP 冲，这两个值把爬升与返航速度交给控制器位置引导限速。
    config.return_home.climb_rate_mps = ReadOptionalPositiveDouble(
        return_home, "climb_rate_mps", config.return_home.climb_rate_mps);
    config.return_home.cruise_speed_mps = ReadOptionalPositiveDouble(
        return_home, "cruise_speed_mps", config.return_home.cruise_speed_mps);
    // 返航速度剖面（2026-11-12）：起步加速 / 超速减速 / 末端低速档。
    config.return_home.accel_plan_mps2 = ReadOptionalNonNegativeDouble(
        return_home, "accel_plan_mps2", config.return_home.accel_plan_mps2);
    config.return_home.decel_plan_mps2 = ReadOptionalNonNegativeDouble(
        return_home, "decel_plan_mps2", config.return_home.decel_plan_mps2);
    config.return_home.brake_safety = ReadOptionalPositiveDouble(
        return_home, "brake_safety", config.return_home.brake_safety);
    config.return_home.final_speed_mps = ReadOptionalPositiveDouble(
        return_home, "final_speed_mps", config.return_home.final_speed_mps);
    config.return_home.final_zone_m = ReadOptionalNonNegativeDouble(
        return_home, "final_zone_m", config.return_home.final_zone_m);
    config.return_home.arrival_radius_m = ReadOptionalPositiveDouble(
        return_home, "arrival_radius_m", config.return_home.arrival_radius_m);
    config.return_home.arrival_vertical_m = ReadOptionalPositiveDouble(
        return_home, "arrival_vertical_m", config.return_home.arrival_vertical_m);
    config.return_home.arrival_speed_mps = ReadOptionalPositiveDouble(
        return_home, "arrival_speed_mps", config.return_home.arrival_speed_mps);
    config.return_home.arrival_hold = ReadOptionalPositiveMilliseconds(
        return_home, "arrival_hold_ms", config.return_home.arrival_hold);
    config.return_home.timeout = ReadOptionalPositiveMilliseconds(
        return_home, "timeout_ms", config.return_home.timeout);
    config.return_home.fire_timeout = ReadOptionalPositiveMilliseconds(
        return_home, "fire_timeout_ms", config.return_home.fire_timeout);
    config.return_home.command_retry = ReadOptionalPositiveMilliseconds(
        return_home, "command_retry_ms", config.return_home.command_retry);
    // 返航机头朝飞行方向（2026-10-29）：模式 0=保持 1=朝速度方向，
    // 并限制机头转速/角加速度（与视觉跟踪同量级，避免突转）。
    // 2026-12-03 P2-1：先按 int 取再校验宽度，避免 static_cast<uint8_t> 把
    // 257 静默截断成 1——正好落进合法区间，配置写错也不会被发现。
    {
        const int return_heading_mode = return_home.value(
            "heading_mode", static_cast<int>(config.return_home.heading_mode));
        if (return_heading_mode < 0 || return_heading_mode > 255) {
            throw std::invalid_argument(
                "return_home.heading_mode 必须在 [0, 255]");
        }
        config.return_home.heading_mode =
            static_cast<uint8_t>(return_heading_mode);
    }
    config.return_home.heading_rate_limit_dps = ReadOptionalPositiveDouble(
        return_home, "heading_rate_limit_dps",
        config.return_home.heading_rate_limit_dps);
    config.return_home.heading_accel_limit_dps2 = ReadOptionalPositiveDouble(
        return_home, "heading_accel_limit_dps2",
        config.return_home.heading_accel_limit_dps2);
    config.return_home.Validate();
    if (config.interception.enabled && !config.return_home.enabled) {
        throw std::invalid_argument(
            "interception.enabled=true 时 return_home.enabled 必须为 true"
            "（发射后必须有返航收口）");
    }

    // 降落两段（landing 节，2026-11-25 重构）：老配置残留的 baro_mismatch_* /
    // landed_max_agl_m / landed_agl_timeout_ms / abort_on_mismatch /
    // require_height_consistency_m 键静默忽略，保持向后兼容。
    const json landing = root.value("landing", json::object());
    config.landing.enabled = landing.value("enabled", config.landing.enabled);
    config.landing.descend_target_ag_m = ReadOptionalPositiveDouble(
        landing, "descend_target_ag_m", config.landing.descend_target_ag_m);
    config.landing.descend_speed_mps = ReadOptionalPositiveDouble(
        landing, "descend_speed_mps", config.landing.descend_speed_mps);
    config.landing.descend_slow_speed_mps = ReadOptionalPositiveDouble(
        landing, "descend_slow_speed_mps", config.landing.descend_slow_speed_mps);
    config.landing.descend_slow_zone_m = ReadOptionalPositiveDouble(
        landing, "descend_slow_zone_m", config.landing.descend_slow_zone_m);
    config.landing.handover_alt_tolerance_m = ReadOptionalPositiveDouble(
        landing, "handover_alt_tolerance_m",
        config.landing.handover_alt_tolerance_m);
    config.landing.handover_vz_mps = ReadOptionalPositiveDouble(
        landing, "handover_vz_mps", config.landing.handover_vz_mps);
    config.landing.handover_horizontal_m = ReadOptionalPositiveDouble(
        landing, "handover_horizontal_m", config.landing.handover_horizontal_m);
    config.landing.handover_hold = ReadOptionalNonNegativeMilliseconds(
        landing, "handover_hold_ms", config.landing.handover_hold);
    config.landing.descent_timeout = ReadOptionalPositiveMilliseconds(
        landing, "descent_timeout_ms", config.landing.descent_timeout);
    config.landing.Validate();

    // 估计器降级判据与处置（estimator_guard 节，2026-11-25 重构）：全部可选，
    // 缺席回退 EstimatorGuardThresholds 的默认值；老配置残留的 escape_* 键静默忽略。
    // enabled=false 是唯一回滚开关，判据完全不跑。
    const json estimator_guard = root.value("estimator_guard", json::object());
    config.estimator_guard.enabled =
        estimator_guard.value("enabled", config.estimator_guard.enabled);
    config.estimator_guard.z_jump_m = ReadOptionalPositiveDouble(
        estimator_guard, "z_jump_m", config.estimator_guard.z_jump_m);
    // 速度余量允许 0（=不扣速度位移），必须用允许 0 的 helper。
    config.estimator_guard.z_jump_speed_margin_m = ReadOptionalNonNegativeDouble(
        estimator_guard, "z_jump_speed_margin_m",
        config.estimator_guard.z_jump_speed_margin_m);
    config.estimator_guard.xy_jump_m = ReadOptionalPositiveDouble(
        estimator_guard, "xy_jump_m", config.estimator_guard.xy_jump_m);
    config.estimator_guard.xy_jump_speed_margin_m = ReadOptionalNonNegativeDouble(
        estimator_guard, "xy_jump_speed_margin_m",
        config.estimator_guard.xy_jump_speed_margin_m);
// 2026-12-11：height_mismatch_m 允许 0（仅节流观测日志、不锁存 L1 预警），用允许 0 的 helper。
    config.estimator_guard.height_mismatch_m = ReadOptionalNonNegativeDouble(
        estimator_guard, "height_mismatch_m",
        config.estimator_guard.height_mismatch_m);
    config.estimator_guard.radar_height_mismatch_m = ReadOptionalPositiveDouble(
        estimator_guard, "radar_height_mismatch_m",
        config.estimator_guard.radar_height_mismatch_m);
    config.estimator_guard.radar_compare_near_home_m = ReadOptionalNonNegativeDouble(
        estimator_guard, "radar_compare_near_home_m",
        config.estimator_guard.radar_compare_near_home_m);
    config.estimator_guard.height_mismatch_hold =
        ReadOptionalPositiveMilliseconds(
            estimator_guard, "height_mismatch_hold_ms",
            config.estimator_guard.height_mismatch_hold);
    config.estimator_guard.local_position_stale =
        ReadOptionalPositiveMilliseconds(
            estimator_guard, "local_position_stale_ms",
            config.estimator_guard.local_position_stale);
    // flags 掩码：0 是合法语义（关闭该判据），不做范围校验，只挡负值与溢出。
    config.estimator_guard.bad_estimator_flag_mask = ReadOptionalUint16(
        estimator_guard, "bad_estimator_flag_mask",
        config.estimator_guard.bad_estimator_flag_mask);
    config.estimator_guard.required_estimator_flag_mask = ReadOptionalUint16(
        estimator_guard, "required_estimator_flag_mask",
        config.estimator_guard.required_estimator_flag_mask);
    // 悬停自愈复核与返航（2026-12-10）：全部可选，缺席回退生产默认值。
    config.estimator_guard.auto_recover_return = estimator_guard.value(
        "auto_recover_return", config.estimator_guard.auto_recover_return);
    if (estimator_guard.contains("max_recover_attempts")) {
        const int attempts = estimator_guard.at("max_recover_attempts").get<int>();
        if (attempts < 0 || attempts > 10) {
            throw std::invalid_argument(
                "estimator_guard.max_recover_attempts 必须在 [0, 10]");
        }
        config.estimator_guard.max_recover_attempts =
            static_cast<uint32_t>(attempts);
    }
    config.estimator_guard.recover_verify_hold = ReadOptionalPositiveMilliseconds(
        estimator_guard, "recover_verify_hold_ms",
        config.estimator_guard.recover_verify_hold);
    config.estimator_guard.recover_verify_timeout =
        ReadOptionalPositiveMilliseconds(
            estimator_guard, "recover_verify_timeout_ms",
            config.estimator_guard.recover_verify_timeout);
    config.estimator_guard.recover_max_height_diff_m = ReadOptionalPositiveDouble(
        estimator_guard, "recover_max_height_diff_m",
        config.estimator_guard.recover_max_height_diff_m);
    config.estimator_guard.recover_max_horiz_speed_mps = ReadOptionalPositiveDouble(
        estimator_guard, "recover_max_horiz_speed_mps",
        config.estimator_guard.recover_max_horiz_speed_mps);
    config.estimator_guard.recover_max_vert_speed_mps = ReadOptionalPositiveDouble(
        estimator_guard, "recover_max_vert_speed_mps",
        config.estimator_guard.recover_max_vert_speed_mps);
    config.estimator_guard.recover_max_tilt_deg = ReadOptionalPositiveDouble(
        estimator_guard, "recover_max_tilt_deg",
        config.estimator_guard.recover_max_tilt_deg);
    config.estimator_guard.recover_offboard_timeout =
        ReadOptionalPositiveMilliseconds(
            estimator_guard, "recover_offboard_timeout_ms",
            config.estimator_guard.recover_offboard_timeout);
    config.estimator_guard.Validate();

    // 任务级重置动作（mission 节，2026-11-17 P4b）：全部可选，缺席回退默认值。
    // 65020 type=2 受理后发 MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN(246) param1=1 重启
    // PX4，迁移 S1 SELF_CHECK 等飞控回来再走常规 S1→S2。reset_reboot_px4=false
    // 是唯一回滚开关（旧语义：只清状态直接回 S2）。**重启治标不治本**：罗盘失效、
    // Z 轴振动、EKF 参数问题重启后仍会复发，只恢复到已知初始状态，不修复硬件
    // （设计 §6/§6.5）。
    const json mission = root.value("mission", json::object());
    config.mission.reset_reboot_px4 =
        mission.value("reset_reboot_px4", config.mission.reset_reboot_px4);
    config.mission.reboot_timeout = ReadOptionalPositiveMilliseconds(
        mission, "reboot_timeout_ms", config.mission.reboot_timeout);
    config.mission.reboot_retry = ReadOptionalPositiveInt(
        mission, "reboot_retry", config.mission.reboot_retry);
    config.mission.reboot_min_interval = ReadOptionalPositiveMilliseconds(
        mission, "reboot_min_interval_ms", config.mission.reboot_min_interval);
    config.mission.Validate();

    // 起飞前门禁（preflight_gate 节，2026-11-18 H 项）：全部可选，缺席回退默认值。
    // 语义见 config.h 的 PreflightGateConfig：传感器健康是硬门禁（受理 65014 时拒绝），
    // 振动默认只告警（vibration_block_mps2=0 表示不阻断）。
    const json preflight_gate =
        root.value("preflight_gate", json::object());
    config.preflight_gate.require_sensor_health = preflight_gate.value(
        "require_sensor_health", config.preflight_gate.require_sensor_health);
    config.preflight_gate.sensor_health_hold = ReadOptionalPositiveMilliseconds(
        preflight_gate, "sensor_health_hold_ms",
        config.preflight_gate.sensor_health_hold);
    // 振动阈值允许 0（=关闭该档），必须用允许 0 的 helper。
    config.preflight_gate.vibration_warn_mps2 = ReadOptionalNonNegativeDouble(
        preflight_gate, "vibration_warn_mps2",
        config.preflight_gate.vibration_warn_mps2);
    config.preflight_gate.vibration_block_mps2 = ReadOptionalNonNegativeDouble(
        preflight_gate, "vibration_block_mps2",
        config.preflight_gate.vibration_block_mps2);
    config.preflight_gate.vibration_hold = ReadOptionalPositiveMilliseconds(
        preflight_gate, "vibration_hold_ms",
        config.preflight_gate.vibration_hold);
    config.preflight_gate.Validate();

    // 测距雷达（radar 节，2026-11-18 P5 软件侧）：全部可选，缺席回退默认值
    // （enabled=false = 高度出口行为与 P5 之前逐位一致）。硬件到位后只改配置，
    // 不改代码；语义与两处对 PX4 源码的修正见 config.h 的 RadarConfig。
    const json radar = root.value("radar", json::object());
    config.radar.enabled = radar.value("enabled", config.radar.enabled);
    config.radar.preflight_required =
        radar.value("preflight_required", config.radar.preflight_required);
    if (radar.contains("min_signal_quality")) {
        // 先按 int 读再校验范围：直接往 uint8_t 里塞会静默截断，越界就查不出来了。
        const int quality = radar.value(
            "min_signal_quality", static_cast<int>(config.radar.min_signal_quality));
        if (quality < 0 || quality > 100) {
            throw std::invalid_argument(
                "radar.min_signal_quality 必须在 [0, 100]");
        }
        config.radar.min_signal_quality = static_cast<uint8_t>(quality);
    }
    config.radar.stale = ReadOptionalPositiveMilliseconds(
        radar, "stale_ms", config.radar.stale);
    config.radar.Validate();

    // 自动起飞（takeoff 节，2026-10-22）：S3/S4 时序、到达判据与目标收口；
    // 全部可选，缺席回退默认值。低电门限不使用本地电量百分比，唯一来源是
    // PX4 BAT_LOW_THR（后续任务接入），因此本节点没有 min_battery_percent。
    const json takeoff = root.value("takeoff", json::object());
    config.takeoff.height_m = ReadOptionalPositiveDouble(
        takeoff, "height_m", config.takeoff.height_m);
    config.takeoff.climb_rate_mps = ReadOptionalPositiveDouble(
        takeoff, "climb_rate_mps", config.takeoff.climb_rate_mps);
    config.takeoff.bootstrap_lead = ReadOptionalNonNegativeMilliseconds(
        takeoff, "bootstrap_lead_ms", config.takeoff.bootstrap_lead);
    config.takeoff.mode_timeout = ReadOptionalPositiveMilliseconds(
        takeoff, "mode_timeout_ms", config.takeoff.mode_timeout);
    config.takeoff.arm_timeout = ReadOptionalPositiveMilliseconds(
        takeoff, "arm_timeout_ms", config.takeoff.arm_timeout);
    config.takeoff.bootstrap_timeout = ReadOptionalPositiveMilliseconds(
        takeoff, "bootstrap_timeout_ms", config.takeoff.bootstrap_timeout);
    config.takeoff.height_timeout = ReadOptionalPositiveMilliseconds(
        takeoff, "height_timeout_ms", config.takeoff.height_timeout);
    config.takeoff.stable_time = ReadOptionalPositiveMilliseconds(
        takeoff, "stable_time_ms", config.takeoff.stable_time);
    config.takeoff.z_tolerance_m = ReadOptionalNonNegativeDouble(
        takeoff, "z_tolerance_m", config.takeoff.z_tolerance_m);
    config.takeoff.xy_tolerance_m = ReadOptionalNonNegativeDouble(
        takeoff, "xy_tolerance_m", config.takeoff.xy_tolerance_m);
    config.takeoff.max_vz_mps = ReadOptionalNonNegativeDouble(
        takeoff, "max_vz_mps", config.takeoff.max_vz_mps);
    config.takeoff.target_wait_timeout = ReadOptionalPositiveMilliseconds(
        takeoff, "target_wait_timeout_ms", config.takeoff.target_wait_timeout);
    config.takeoff.target_lost_timeout = ReadOptionalPositiveMilliseconds(
        takeoff, "target_lost_timeout_ms", config.takeoff.target_lost_timeout);
    config.takeoff.target_hold_max = ReadOptionalPositiveMilliseconds(
        takeoff, "target_hold_max_ms", config.takeoff.target_hold_max);
    config.takeoff.battery_low_debounce = ReadOptionalNonNegativeMilliseconds(
        takeoff, "battery_low_debounce_ms",
        config.takeoff.battery_low_debounce);
    config.takeoff.Validate();

    // 多边形围栏（fence 节，2026-10-29）：全部可选，缺省关闭并回退 Home 圆形围栏。
    const json fence = root.value("fence", json::object());
    config.fence.enabled = fence.value("enabled", config.fence.enabled);
    config.fence.zone_cache_path =
        fence.value("zone_cache_path", config.fence.zone_cache_path);
    config.fence.violation_debounce = ReadOptionalNonNegativeMilliseconds(
        fence, "violation_debounce_ms", config.fence.violation_debounce);
    config.fence.boundary_margin_m = ReadOptionalNonNegativeDouble(
        fence, "boundary_margin_m", config.fence.boundary_margin_m);
    config.fence.boundary_warn_m = ReadOptionalNonNegativeDouble(
        fence, "boundary_warn_m", config.fence.boundary_warn_m);
    // 越界深度容差 + 回界滞回 + 贴边保持（2026-11-12）。
    config.fence.violation_depth_m = ReadOptionalNonNegativeDouble(
        fence, "violation_depth_m", config.fence.violation_depth_m);
    config.fence.violation_hysteresis_m = ReadOptionalNonNegativeDouble(
        fence, "violation_hysteresis_m", config.fence.violation_hysteresis_m);
    config.fence.guide_hold_enabled =
        fence.value("guide_hold_enabled", config.fence.guide_hold_enabled);
    config.fence.guide_hold_release_m = ReadOptionalNonNegativeDouble(
        fence, "guide_hold_release_m", config.fence.guide_hold_release_m);
    config.fence.guard_decel_mps2 = ReadOptionalNonNegativeDouble(
        fence, "guard_decel_mps2", config.fence.guard_decel_mps2);
    config.fence.guard_reaction_s = ReadOptionalNonNegativeDouble(
        fence, "guard_reaction_s", config.fence.guard_reaction_s);
    // 目标出区保持解除（2026-11-13）。
    config.fence.target_outside_release_m = ReadOptionalNonNegativeDouble(
        fence, "target_outside_release_m",
        config.fence.target_outside_release_m);
    config.fence.target_outside_release_hold =
        ReadOptionalNonNegativeMilliseconds(
            fence, "target_outside_release_hold_ms",
            config.fence.target_outside_release_hold);
    config.fence.follow_zone_action =
        fence.value("follow_zone_action", config.fence.follow_zone_action);
    {
        const int violation_action = fence.value(
            "violation_action", static_cast<int>(config.fence.violation_action));
        if (violation_action < 0 ||
            violation_action > static_cast<int>(common::FenceAction::kLand)) {
            throw std::invalid_argument("fence.violation_action 必须为 0/1/2");
        }
        config.fence.violation_action =
            static_cast<common::FenceAction>(violation_action);
    }
    config.fence.status_period = ReadOptionalPositiveMilliseconds(
        fence, "status_period_ms", config.fence.status_period);
    config.fence.report_period = ReadOptionalPositiveMilliseconds(
        fence, "report_period_ms", config.fence.report_period);
    config.fence.default_half_side_m = ReadOptionalNonNegativeDouble(
        fence, "default_half_side_m", config.fence.default_half_side_m);
    config.fence.default_alt_min_m = ReadOptionalNonNegativeDouble(
        fence, "default_alt_min_m", config.fence.default_alt_min_m);
    config.fence.default_alt_max_m = ReadOptionalNonNegativeDouble(
        fence, "default_alt_max_m", config.fence.default_alt_max_m);
    // 2026-12-03 P2-1：zone_id / version 是 MAVLink 65018/65022 的 u16 字段，
    // 此前直接 static_cast<uint16_t>；越界值（如 65537）会被静默截断成 1，
    // 与地面站缓存的区域版本号撞车。改走带范围校验的读取。
    config.fence.default_zone_id = ReadOptionalUint16(
        fence, "default_zone_id", config.fence.default_zone_id);
    config.fence.default_version = ReadOptionalUint16(
        fence, "default_version", config.fence.default_version);
    {
        // 先按 int 校验再转 uint8_t 枚举，避免 256/257/负数截断回绕绕过越界检查。
        const int default_action = fence.value(
            "default_action", static_cast<int>(config.fence.default_action));
        if (default_action < 0 ||
            default_action > static_cast<int>(common::FenceAction::kLand)) {
            SPDLOG_WARN("fence.default_action={} 越界，回退 return(1)",
                        default_action);
            config.fence.default_action = common::FenceAction::kReturn;
        } else {
            config.fence.default_action =
                static_cast<common::FenceAction>(default_action);
        }
    }
    NormalizeFenceDefaults(config.fence);
    config.fence.Validate();
    // 控制器钳制余量与围栏配置保持单一真源：FlightController 不读 fence 节。
    config.controller.fence_margin_m = config.fence.boundary_margin_m;
    config.controller.Validate();

    // 接近段速度律（approach.speed_law 节，2026-11-11 起 S5 唯一引导方式）。
    // 全部可选，缺席回退默认值；由 DroneApplication 注入状态机。
    const json approach = root.value("approach", json::object());
    const json speed_law = approach.value("speed_law", json::object());
    // 2026-12-03 P2-1：`approach.speed_law.standoff_m` **不再从 JSON 读取**。
    // 唯一来源是装配期由 `handover.arrival_radius_m − 0.1` 推导（见
    // `DroneApplication::BuildComponents`）。此前两条路径同时存在：配置解析先把
    // JSON 值写进结构体，装配期又无条件覆盖——现场改了 standoff_m 一点效果都没有，
    // 属于典型"假配置键"。这里显式删除解析，保留头文件默认值仅作未注入时的兜底。
    auto& law = config.approach.speed_law;
    law.accel_plan_mps2 = ReadOptionalPositiveDouble(
        speed_law, "accel_plan_mps2", law.accel_plan_mps2);
    law.decel_plan_mps2 = ReadOptionalPositiveDouble(
        speed_law, "decel_plan_mps2", law.decel_plan_mps2);
    law.accel_phys_mps2 = ReadOptionalPositiveDouble(
        speed_law, "accel_phys_mps2", law.accel_phys_mps2);
    law.accel_term_mps2 = ReadOptionalPositiveDouble(
        speed_law, "accel_term_mps2", law.accel_term_mps2);
    law.slew_mps2 = ReadOptionalNonNegativeDouble(speed_law, "slew_mps2",
                                                  law.slew_mps2);
    law.brake_safety = ReadOptionalPositiveDouble(speed_law, "brake_safety",
                                                  law.brake_safety);
    law.terminal_gain = ReadOptionalPositiveDouble(speed_law, "terminal_gain",
                                                   law.terminal_gain);
    law.lead_scaled_k = ReadOptionalNonNegativeDouble(speed_law, "lead_scaled_k",
                                                      law.lead_scaled_k);
    law.lead_scaled_max_m = ReadOptionalNonNegativeDouble(
        speed_law, "lead_scaled_max_m", law.lead_scaled_max_m);
    law.lead_extra_m = ReadOptionalNonNegativeDouble(
        speed_law, "lead_extra_m", law.lead_extra_m);
    law.t_lead_max_s = ReadOptionalPositiveDouble(speed_law, "t_lead_max_s",
                                                 law.t_lead_max_s);
    law.target_brake_guard_mps2 = ReadOptionalNonNegativeDouble(
        speed_law, "target_brake_guard_mps2", law.target_brake_guard_mps2);
    law.speed_match = speed_law.value("speed_match", law.speed_match);
    law.auto_boost = speed_law.value("auto_boost", law.auto_boost);
    law.boost_delay_s = ReadOptionalNonNegativeDouble(
        speed_law, "boost_delay_s", law.boost_delay_s);
    law.boost_rate_mps2_per_s = ReadOptionalNonNegativeDouble(
        speed_law, "boost_rate_mps2_per_s", law.boost_rate_mps2_per_s);
    law.target_need_hold =
        speed_law.value("target_need_hold", law.target_need_hold);
    law.ref_lead_s = ReadOptionalNonNegativeDouble(speed_law, "ref_lead_s",
                                                   law.ref_lead_s);
    law.ref_lead_max_m = ReadOptionalNonNegativeDouble(
        speed_law, "ref_lead_max_m", law.ref_lead_max_m);
    law.vertical_speed_cap_mps = ReadOptionalPositiveDouble(
        speed_law, "vertical_speed_cap_mps", law.vertical_speed_cap_mps);
    law.vertical_accel_cap_mps2 = ReadOptionalPositiveDouble(
        speed_law, "vertical_accel_cap_mps2", law.vertical_accel_cap_mps2);
    law.vertical_margin_m = ReadOptionalNonNegativeDouble(
        speed_law, "vertical_margin_m", law.vertical_margin_m);
    config.approach.Validate();

    // 拦截设备（actuator 节，阶段四控制接入 Task 10）：机载只保存
    // Actuator Set N 与归一化控制量；PWM 输出功能/区间/舵机行程在 PX4 侧配置。
    const json actuator = root.value("actuator", json::object());
    config.actuator.type =
        actuator.value("type", config.actuator.type);
    config.actuator.net_channel =
        actuator.value("net_channel", config.actuator.net_channel);
    config.actuator.net_fire_norm =
        actuator.value("net_fire_norm", config.actuator.net_fire_norm);
    config.actuator.net_idle_norm =
        actuator.value("net_idle_norm", config.actuator.net_idle_norm);
    config.actuator.reset_delay = std::chrono::milliseconds(
        actuator.value("reset_delay_ms",
                       static_cast<int>(config.actuator.reset_delay.count())));
    config.actuator.reset_settle = std::chrono::milliseconds(
        actuator.value("reset_settle_ms",
                       static_cast<int>(config.actuator.reset_settle.count())));
    config.actuator.gcs_fire_enabled =
        actuator.value("gcs_fire_enabled", config.actuator.gcs_fire_enabled);
    config.actuator.gcs_fire_cooldown = std::chrono::milliseconds(
        actuator.value("gcs_fire_cooldown_ms",
                       static_cast<int>(config.actuator.gcs_fire_cooldown.count())));
    config.actuator.Validate();
    // 直控发射（65016）与自动拦截发射共用同一个执行器，两条路径不得同时开启：
    // 装配期 fail-fast，避免地面站直控与状态机 S10 各建一个实例重复点火。
    if (config.actuator.gcs_fire_enabled && config.interception.enabled) {
        throw std::invalid_argument(
            "actuator.gcs_fire_enabled 与 interception.enabled 不得同时为 true"
            "（地面站直控发射与自动拦截发射互斥）");
    }

    // 视觉目标追踪与稳定性判定（OC-SORT + 单目标锁定状态机）。
    const json visual_monitor = root.value("visual_monitor", json::object());
    config.visual_monitor.input_queue_capacity = ReadOptionalPositiveSize(
        visual_monitor, "input_queue_capacity",
        config.visual_monitor.input_queue_capacity);
    config.visual_monitor.publish_interval = ReadOptionalPositiveMilliseconds(
        visual_monitor, "publish_interval_ms",
        config.visual_monitor.publish_interval);
    config.visual_monitor.observation_timeout = ReadOptionalPositiveMilliseconds(
        visual_monitor, "observation_timeout_ms",
        config.visual_monitor.observation_timeout);
    if (visual_monitor.contains("lock_frames")) {
        throw std::invalid_argument(
            "visual_monitor.lock_frames 已废弃，请改用 visual_monitor.ocsort.min_hits");
    }
    if (visual_monitor.contains("acquire_lock_frames")) {
        throw std::invalid_argument(
            "visual_monitor.acquire_lock_frames 已替换为 visual_monitor.ocsort.min_hits，请更新配置");
    }
    if (visual_monitor.contains("lost_frames")) {
        throw std::invalid_argument(
            "visual_monitor.lost_frames 已替换为 visual_monitor.lock.max_lost_frames，请更新配置");
    }
    if (visual_monitor.contains("smoothing_alpha")) {
        throw std::invalid_argument(
            "visual_monitor.smoothing_alpha 已由 OC-SORT 7 维卡尔曼滤波取代，请移除该键");
    }

    const json ocsort = visual_monitor.value("ocsort", json::object());
    if (!ocsort.is_object()) {
        throw std::invalid_argument("visual_monitor.ocsort 必须是 JSON 对象");
    }
    config.visual_monitor.ocsort.det_thresh = ocsort.value(
        "det_thresh", config.visual_monitor.ocsort.det_thresh);
    config.visual_monitor.ocsort.max_age =
        ocsort.value("max_age", config.visual_monitor.ocsort.max_age);
    config.visual_monitor.ocsort.min_hits =
        ocsort.value("min_hits", config.visual_monitor.ocsort.min_hits);
    config.visual_monitor.ocsort.iou_threshold = ocsort.value(
        "iou_threshold", config.visual_monitor.ocsort.iou_threshold);
    config.visual_monitor.ocsort.delta_t =
        ocsort.value("delta_t", config.visual_monitor.ocsort.delta_t);
    if (ocsort.contains("asso_metric")) {
        config.visual_monitor.ocsort.asso_metric =
            perception::ParseAssociationMetric(
                ocsort.at("asso_metric").get<std::string>());
    }
    config.visual_monitor.ocsort.inertia =
        ocsort.value("inertia", config.visual_monitor.ocsort.inertia);
    config.visual_monitor.ocsort.use_byte =
        ocsort.value("use_byte", config.visual_monitor.ocsort.use_byte);
    config.visual_monitor.ocsort.low_det_thresh = ocsort.value(
        "low_det_thresh", config.visual_monitor.ocsort.low_det_thresh);
    // 2026-12-30：KF 更新前野值门控（可省略，默认值见 OcSortConfig/ocsort.h）。
    config.visual_monitor.ocsort.gate_max_center_mahalanobis_sq = ocsort.value(
        "gate_max_center_mahalanobis_sq",
        config.visual_monitor.ocsort.gate_max_center_mahalanobis_sq);
    config.visual_monitor.ocsort.gate_center_noise_ratio = ocsort.value(
        "gate_center_noise_ratio",
        config.visual_monitor.ocsort.gate_center_noise_ratio);
    config.visual_monitor.ocsort.gate_min_center_noise_px = ocsort.value(
        "gate_min_center_noise_px",
        config.visual_monitor.ocsort.gate_min_center_noise_px);
    config.visual_monitor.ocsort.gate_min_scale_ratio = ocsort.value(
        "gate_min_scale_ratio",
        config.visual_monitor.ocsort.gate_min_scale_ratio);
    config.visual_monitor.ocsort.gate_max_scale_ratio = ocsort.value(
        "gate_max_scale_ratio",
        config.visual_monitor.ocsort.gate_max_scale_ratio);

    const json lock = visual_monitor.value("lock", json::object());
    if (!lock.is_object()) {
        throw std::invalid_argument("visual_monitor.lock 必须是 JSON 对象");
    }
    config.visual_monitor.lock.max_lost_frames = lock.value(
        "max_lost_frames", config.visual_monitor.lock.max_lost_frames);
    config.visual_monitor.lock.trail_length =
        lock.value("trail_length", config.visual_monitor.lock.trail_length);
    if (lock.contains("selection")) {
        config.visual_monitor.lock.selection =
            perception::ParseLockSelection(
                lock.at("selection").get<std::string>());
    }

    const json adapter = visual_monitor.value("adapter", json::object());
    if (!adapter.is_object()) {
        throw std::invalid_argument("visual_monitor.adapter 必须是 JSON 对象");
    }
    config.visual_monitor.adapter.target_class_id = adapter.value(
        "target_class_id", config.visual_monitor.adapter.target_class_id);

    config.visual_monitor.transition_log_interval =
        ReadOptionalPositiveMilliseconds(visual_monitor,
                                         "transition_log_interval_ms",
                                         config.visual_monitor.transition_log_interval);
    config.visual_monitor.status_log_interval =
        ReadOptionalPositiveMilliseconds(visual_monitor, "status_log_interval_ms",
                                         config.visual_monitor.status_log_interval);
    config.visual_monitor.Validate();

    // 双目测距 v2（稀疏 Census，观测）：全部字段可选，默认值即参考实现实测配置。
    // rectify_matrices_path 按可执行文件目录解析（与模型路径同规则）；
    // 矩阵文件由 tools/camera_calibration/export_rectify.py 生成，构造期加载并校验。
    const json stereo_ranger = root.value("stereo_ranger", json::object());
    // 存原始值，待依赖链校验后再按 config.json 同目录解析（见文件后段）
    config.stereo_ranger.rectify_matrices_path = stereo_ranger.value(
        "rectify_matrices_path", config.stereo_ranger.rectify_matrices_path);
    config.stereo_ranger.disp_min_px = ReadOptionalPositiveDouble(
        stereo_ranger, "disp_min_px", config.stereo_ranger.disp_min_px);
    config.stereo_ranger.disp_max_px = ReadOptionalPositiveDouble(
        stereo_ranger, "disp_max_px", config.stereo_ranger.disp_max_px);
    config.stereo_ranger.coarse_stride = ReadOptionalPositiveInt(
        stereo_ranger, "coarse_stride", config.stereo_ranger.coarse_stride);
    config.stereo_ranger.fine_halfwidth = ReadOptionalPositiveInt(
        stereo_ranger, "fine_halfwidth", config.stereo_ranger.fine_halfwidth);
    config.stereo_ranger.uniqueness_ratio = ReadOptionalPositiveDouble(
        stereo_ranger, "uniqueness_ratio", config.stereo_ranger.uniqueness_ratio);
    config.stereo_ranger.lr_tol_px =
        stereo_ranger.value("lr_tol_px", config.stereo_ranger.lr_tol_px);
    config.stereo_ranger.census_win = ReadOptionalPositiveInt(
        stereo_ranger, "census_win", config.stereo_ranger.census_win);
    config.stereo_ranger.max_points_per_target = ReadOptionalPositiveInt(
        stereo_ranger, "max_points_per_target",
        config.stereo_ranger.max_points_per_target);
    config.stereo_ranger.grid_cells = ReadOptionalPositiveInt(
        stereo_ranger, "grid_cells", config.stereo_ranger.grid_cells);
    config.stereo_ranger.warmup_frames =
        stereo_ranger.value("warmup_frames", config.stereo_ranger.warmup_frames);
    config.stereo_ranger.black_frame_mean_threshold =
        stereo_ranger.value("black_frame_mean_threshold",
                            config.stereo_ranger.black_frame_mean_threshold);
    config.stereo_ranger.bbox_erode_px =
        stereo_ranger.value("bbox_erode_px", config.stereo_ranger.bbox_erode_px);
    config.stereo_ranger.max_roi_width =
        stereo_ranger.value("max_roi_width", config.stereo_ranger.max_roi_width);
    config.stereo_ranger.max_roi_height =
        stereo_ranger.value("max_roi_height", config.stereo_ranger.max_roi_height);
    config.stereo_ranger.min_roi_size =
        stereo_ranger.value("min_roi_size", config.stereo_ranger.min_roi_size);
    if (stereo_ranger.contains("max_boxes_per_frame")) {
        const int max_boxes = stereo_ranger.at("max_boxes_per_frame").get<int>();
        if (max_boxes < 0) {
            throw std::invalid_argument(
                "stereo_ranger.max_boxes_per_frame 不能为负（0=不限）");
        }
        config.stereo_ranger.max_boxes_per_frame =
            static_cast<std::size_t>(max_boxes);
    }
    config.stereo_ranger.size_geometry_gate_enabled =
        stereo_ranger.value("size_geometry_gate_enabled",
                            config.stereo_ranger.size_geometry_gate_enabled);
    config.stereo_ranger.size_gate_min_target_extent_m =
        ReadOptionalPositiveDouble(
            stereo_ranger, "size_gate_min_target_extent_m",
            config.stereo_ranger.size_gate_min_target_extent_m);
    config.stereo_ranger.size_gate_max_target_extent_m =
        ReadOptionalPositiveDouble(
            stereo_ranger, "size_gate_max_target_extent_m",
            config.stereo_ranger.size_gate_max_target_extent_m);
    config.stereo_ranger.low_texture_fallback_enabled = stereo_ranger.value(
        "low_texture_fallback_enabled",
        config.stereo_ranger.low_texture_fallback_enabled);
    config.stereo_ranger.fallback_uniqueness_ratio = stereo_ranger.value(
        "fallback_uniqueness_ratio",
        config.stereo_ranger.fallback_uniqueness_ratio);
    config.stereo_ranger.fallback_lr_tol_px = stereo_ranger.value(
        "fallback_lr_tol_px", config.stereo_ranger.fallback_lr_tol_px);
    config.stereo_ranger.fallback_max_iqr_px = stereo_ranger.value(
        "fallback_max_iqr_px", config.stereo_ranger.fallback_max_iqr_px);
    config.stereo_ranger.min_points = ReadOptionalPositiveInt(
        stereo_ranger, "min_points", config.stereo_ranger.min_points);
    config.stereo_ranger.near_pct =
        stereo_ranger.value("near_pct", config.stereo_ranger.near_pct);
    config.stereo_ranger.near_tol_px =
        stereo_ranger.value("near_tol_px", config.stereo_ranger.near_tol_px);
    // 诊断开关默认 false，不在生产热路径留诊断调用（同 yolo.collect_* 约定）
    config.stereo_ranger.collect_detailed_latency = stereo_ranger.value(
        "collect_detailed_latency", config.stereo_ranger.collect_detailed_latency);
    config.stereo_ranger.input_queue_capacity = ReadOptionalPositiveSize(
        stereo_ranger, "input_queue_capacity",
        config.stereo_ranger.input_queue_capacity);
    config.stereo_ranger.frame_buffer_depth = ReadOptionalPositiveSize(
        stereo_ranger, "frame_buffer_depth",
        config.stereo_ranger.frame_buffer_depth);
    config.stereo_ranger.pair_window = ReadOptionalPositiveMilliseconds(
        stereo_ranger, "pair_window_ms", config.stereo_ranger.pair_window);
    config.stereo_ranger.settle = ReadOptionalPositiveMilliseconds(
        stereo_ranger, "settle_ms", config.stereo_ranger.settle);
    config.stereo_ranger.summary_log_interval = ReadOptionalPositiveMilliseconds(
        stereo_ranger, "summary_log_interval_ms",
        config.stereo_ranger.summary_log_interval);
    config.stereo_ranger.Validate();

    // 视觉跟踪控制律：全部字段可选；开启双目测距且未显式提供 visual_tracking.camera 时，
    // 在校正矩阵加载后直接从 K_ref 自动派生（单一真源，避免手抄错眼）。
    const json visual_tracking = root.value("visual_tracking", json::object());
    const bool explicit_vt_camera =
        visual_tracking.contains("camera") &&
        visual_tracking.at("camera").is_object() &&
        !visual_tracking.at("camera").empty();
    {
        const json control = visual_tracking.value("control", json::object());
        config.visual_tracking.control.frequency_hz = ReadOptionalPositiveDouble(
            control, "frequency_hz", config.visual_tracking.control.frequency_hz);
        config.visual_tracking.control.visual_stale_ms = ReadOptionalPositiveInt(
            control, "visual_stale_ms",
            static_cast<int>(config.visual_tracking.control.visual_stale_ms));
        config.visual_tracking.control.distance_stale_ms = ReadOptionalPositiveInt(
            control, "distance_stale_ms",
            static_cast<int>(config.visual_tracking.control.distance_stale_ms));
        config.visual_tracking.control.attitude_stale_ms = ReadOptionalPositiveInt(
            control, "attitude_stale_ms",
            static_cast<int>(config.visual_tracking.control.attitude_stale_ms));
        // 2026-12-30 完整重构：旧 prediction/input_filter 组与 control 组像素预测/
        // 前馈三键已删除；相对状态估计与时间对齐统一下沉到 relative_estimator。
        // 旧键一律 fail-fast，避免“配置写了但解析器不再读取”的 shadow config。
        if (visual_tracking.contains("prediction")) {
            throw std::invalid_argument(
                "visual_tracking.prediction 已删除：时间对齐与目标状态估计已统一下沉到 "
                "visual_tracking.relative_estimator，请删除旧 prediction 配置");
        }
        if (visual_tracking.contains("input_filter")) {
            throw std::invalid_argument(
                "visual_tracking.input_filter 已删除：控制端不再做输入 EMA/"
                "变化率滤波，请删除旧 input_filter 配置");
        }
        if (visual_tracking.contains("shadow")) {
            throw std::invalid_argument(
                "visual_tracking.shadow 已删除：历史视觉跟踪观测模块已移除，"
                "正式视觉伺服由 S7 直接消费 RelativeTargetEstimator，请删除旧配置");
        }
        for (const char* legacy_key : {"prediction_lead_frames",
                                       "velocity_feedforward_gain",
                                       "visual_fps_hz"}) {
            if (control.is_object() && control.contains(legacy_key)) {
                throw std::invalid_argument(
                    std::string("visual_tracking.control.") + legacy_key +
                    " 已删除：像素预测/前馈已由 relative_estimator 与 feedforward "
                    "取代，请删除旧键");
            }
        }
        const json feedforward =
            visual_tracking.value("feedforward", json::object());
        if (feedforward.contains("enabled")) {
            if (!feedforward.at("enabled").is_boolean()) {
                throw std::invalid_argument(
                    "visual_tracking.feedforward.enabled 必须为布尔值");
            }
            config.visual_tracking.feedforward.enabled =
                feedforward.at("enabled").get<bool>();
        }
        config.visual_tracking.feedforward.heading_gain =
            ReadOptionalNonNegativeDouble(
                feedforward, "heading_gain",
                config.visual_tracking.feedforward.heading_gain);
        config.visual_tracking.feedforward.vertical_gain =
            ReadOptionalNonNegativeDouble(
                feedforward, "vertical_gain",
                config.visual_tracking.feedforward.vertical_gain);
        config.visual_tracking.feedforward.range_gain =
            ReadOptionalNonNegativeDouble(
                feedforward, "range_gain",
                config.visual_tracking.feedforward.range_gain);
        const json camera = visual_tracking.value("camera", json::object());
        config.visual_tracking.camera.image_width = ReadOptionalPositiveInt(
            camera, "image_width", config.visual_tracking.camera.image_width);
        config.visual_tracking.camera.image_height = ReadOptionalPositiveInt(
            camera, "image_height", config.visual_tracking.camera.image_height);
        config.visual_tracking.camera.fx_px =
            camera.value("fx_px", config.visual_tracking.camera.fx_px);
        config.visual_tracking.camera.fy_px =
            camera.value("fy_px", config.visual_tracking.camera.fy_px);
        config.visual_tracking.camera.cx_px =
            camera.value("cx_px", config.visual_tracking.camera.cx_px);
        config.visual_tracking.camera.cy_px =
            camera.value("cy_px", config.visual_tracking.camera.cy_px);
        const json heading = visual_tracking.value("heading", json::object());
        // 省略键回退 TrackingHeadingGroupConfig::mode 结构体默认，而非另写字符串。
        const std::string default_heading_mode =
            config.visual_tracking.heading.mode == control::HeadingMode::kPosition
                ? "position"
                : "rate";
        const std::string heading_mode =
            heading.value("mode", default_heading_mode);
        if (heading_mode == "rate") {
            config.visual_tracking.heading.mode = control::HeadingMode::kRate;
        } else if (heading_mode == "position") {
            config.visual_tracking.heading.mode = control::HeadingMode::kPosition;
        } else {
            throw std::invalid_argument(
                "visual_tracking.heading.mode 仅支持 rate/position");
        }
        config.visual_tracking.heading.gain = ReadOptionalNonNegativeDouble(
            heading, "gain", config.visual_tracking.heading.gain);
        // 2026-12-04：角度通道 P→PI（见 tracking_config.h 字段注释）。
        // 省略即 0 = 纯比例，保持既有整定行为。
        config.visual_tracking.heading.integral_gain = ReadOptionalNonNegativeDouble(
            heading, "integral_gain", config.visual_tracking.heading.integral_gain);
        config.visual_tracking.heading.integral_limit = ReadOptionalNonNegativeDouble(
            heading, "integral_limit", config.visual_tracking.heading.integral_limit);
        config.visual_tracking.heading.integral_separation_deg =
            ReadOptionalNonNegativeDouble(
                heading, "integral_separation_deg",
                config.visual_tracking.heading.integral_separation_deg);
        config.visual_tracking.heading.yaw_rate_limit_dps =
            ReadOptionalPositiveDouble(heading, "yaw_rate_limit_dps",
                                       config.visual_tracking.heading.yaw_rate_limit_dps);
        config.visual_tracking.heading.yaw_slew_limit_dps2 =
            ReadOptionalPositiveDouble(heading, "yaw_slew_limit_dps2",
                                       config.visual_tracking.heading.yaw_slew_limit_dps2);
        const json vertical = visual_tracking.value("vertical", json::object());
        config.visual_tracking.vertical.vz_gain_mps_per_deg =
            ReadOptionalNonNegativeDouble(
                vertical, "vz_gain_mps_per_deg",
                config.visual_tracking.vertical.vz_gain_mps_per_deg);
        config.visual_tracking.vertical.integral_gain = ReadOptionalNonNegativeDouble(
            vertical, "integral_gain", config.visual_tracking.vertical.integral_gain);
        config.visual_tracking.vertical.integral_limit = ReadOptionalNonNegativeDouble(
            vertical, "integral_limit", config.visual_tracking.vertical.integral_limit);
        config.visual_tracking.vertical.integral_separation_deg =
            ReadOptionalNonNegativeDouble(
                vertical, "integral_separation_deg",
                config.visual_tracking.vertical.integral_separation_deg);
        config.visual_tracking.vertical.vz_limit_mps = ReadOptionalPositiveDouble(
            vertical, "vz_limit_mps", config.visual_tracking.vertical.vz_limit_mps);
        const json distance = visual_tracking.value("distance", json::object());
        config.visual_tracking.distance.d_exp_m = ReadOptionalPositiveDouble(
            distance, "d_exp_m", config.visual_tracking.distance.d_exp_m);
        config.visual_tracking.distance.kp = ReadOptionalNonNegativeDouble(
            distance, "kp", config.visual_tracking.distance.kp);
        config.visual_tracking.distance.ki = ReadOptionalNonNegativeDouble(
            distance, "ki", config.visual_tracking.distance.ki);
        config.visual_tracking.distance.kd = ReadOptionalNonNegativeDouble(
            distance, "kd", config.visual_tracking.distance.kd);
        config.visual_tracking.distance.integral_limit = ReadOptionalNonNegativeDouble(
            distance, "integral_limit", config.visual_tracking.distance.integral_limit);
        config.visual_tracking.distance.derivative_filter_coef =
            distance.value("derivative_filter_coef",
                           config.visual_tracking.distance.derivative_filter_coef);
        config.visual_tracking.distance.approach_velocity_limit_mps =
            ReadOptionalPositiveDouble(
                distance, "approach_velocity_limit_mps",
                config.visual_tracking.distance.approach_velocity_limit_mps);
        // 2026-12-04：积分分离门限（米，0=关闭）。远距大误差时冻结积分累积，
        // 治条件积分在"输出未饱和"时完全不生效导致的积分风饱和。
        config.visual_tracking.distance.velocity_lag_s =
            ReadOptionalNonNegativeDouble(distance, "velocity_lag_s",
                                          config.visual_tracking.distance.velocity_lag_s);
        config.visual_tracking.distance.integral_separation_m =
            ReadOptionalNonNegativeDouble(
                distance, "integral_separation_m",
                config.visual_tracking.distance.integral_separation_m);
        config.visual_tracking.distance.retreat_velocity_limit_mps =
            ReadOptionalPositiveDouble(
                distance, "retreat_velocity_limit_mps",
                config.visual_tracking.distance.retreat_velocity_limit_mps);
        // 2026-12-30：无距降级档位已删除，无有效测距统一由控制律冻结距离与
        // 垂直通道；旧 no_distance_* 键一律 fail-fast。
        for (const char* legacy_key : {"no_distance_action",
                                       "no_distance_approach_limit_mps",
                                       "no_distance_exit_grace_ms"}) {
            if (distance.is_object() && distance.contains(legacy_key)) {
                throw std::invalid_argument(
                    std::string("visual_tracking.distance.") + legacy_key +
                    " 已删除：无有效测距时由控制律冻结距离/垂直通道，"
                    "请删除旧 no_distance_* 键");
            }
        }
        const json accel_limit = visual_tracking.value("accel_limit", json::object());
        config.visual_tracking.accel_limit.ax_mps2 = ReadOptionalPositiveDouble(
            accel_limit, "ax_mps2", config.visual_tracking.accel_limit.ax_mps2);
        config.visual_tracking.accel_limit.ay_mps2 = ReadOptionalPositiveDouble(
            accel_limit, "ay_mps2", config.visual_tracking.accel_limit.ay_mps2);
        config.visual_tracking.accel_limit.az_mps2 = ReadOptionalPositiveDouble(
            accel_limit, "az_mps2", config.visual_tracking.accel_limit.az_mps2);
        // relative_estimator：唯一相对状态估计器全部字段；省略回退结构体默认。
        if (visual_tracking.contains("relative_estimator") &&
            !visual_tracking.at("relative_estimator").is_object()) {
            throw std::invalid_argument(
                "visual_tracking.relative_estimator 必须为对象");
        }
        const json relative_estimator =
            visual_tracking.value("relative_estimator", json::object());
        auto& relative = config.visual_tracking.relative_estimator;
        relative.max_coast_ms = ReadOptionalNonNegativeInteger(
            relative_estimator, "max_coast_ms", relative.max_coast_ms);
        relative.max_range_coast_ms = ReadOptionalNonNegativeInteger(
            relative_estimator, "max_range_coast_ms", relative.max_range_coast_ms);
        relative.range_bind_wait_ms = ReadOptionalNonNegativeInteger(
            relative_estimator, "range_bind_wait_ms", relative.range_bind_wait_ms);
        relative.max_position_std_m = ReadOptionalPositiveDouble(
            relative_estimator, "max_position_std_m", relative.max_position_std_m);
        relative.max_forward_std_m = ReadOptionalPositiveDouble(
            relative_estimator, "max_forward_std_m", relative.max_forward_std_m);
        relative.max_velocity_std_mps = ReadOptionalPositiveDouble(
            relative_estimator, "max_velocity_std_mps",
            relative.max_velocity_std_mps);
        relative.process_accel_std_mps2 = ReadOptionalPositiveDouble(
            relative_estimator, "process_accel_std_mps2",
            relative.process_accel_std_mps2);
        relative.los_angle_std_rad = ReadOptionalPositiveDouble(
            relative_estimator, "los_angle_std_rad", relative.los_angle_std_rad);
        relative.range_sigma_floor_m = ReadOptionalPositiveDouble(
            relative_estimator, "range_sigma_floor_m",
            relative.range_sigma_floor_m);
        relative.range_sigma_ratio = ReadOptionalPositiveDouble(
            relative_estimator, "range_sigma_ratio", relative.range_sigma_ratio);
        relative.measurement_gate_chi2 = ReadOptionalPositiveDouble(
            relative_estimator, "measurement_gate_chi2",
            relative.measurement_gate_chi2);
        const auto read_frame_count =
            [&relative_estimator](const char* key, int fallback) {
                const std::int64_t value =
                    ReadOptionalNonNegativeInteger(relative_estimator, key,
                                                   fallback);
                if (value > std::numeric_limits<int>::max()) {
                    throw std::invalid_argument(std::string(key) +
                                                " 超出整数范围");
                }
                return static_cast<int>(value);
            };
        relative.init_confirm_frames = read_frame_count(
            "init_confirm_frames", relative.init_confirm_frames);
        relative.init_max_step_m = ReadOptionalPositiveDouble(
            relative_estimator, "init_max_step_m", relative.init_max_step_m);
        relative.reset_confirm_frames = read_frame_count(
            "reset_confirm_frames", relative.reset_confirm_frames);
        relative.reset_max_step_m = ReadOptionalPositiveDouble(
            relative_estimator, "reset_max_step_m", relative.reset_max_step_m);
        relative.min_range_m = ReadOptionalPositiveDouble(
            relative_estimator, "min_range_m", relative.min_range_m);
        relative.max_range_m = ReadOptionalPositiveDouble(
            relative_estimator, "max_range_m", relative.max_range_m);
        relative.min_forward_m = ReadOptionalPositiveDouble(
            relative_estimator, "min_forward_m", relative.min_forward_m);
        relative.max_target_speed_mps = ReadOptionalPositiveDouble(
            relative_estimator, "max_target_speed_mps",
            relative.max_target_speed_mps);
        config.visual_tracking.Validate();
        // S7 保持距离必须落在 S9 入口窗口内；否则 interception.enabled=true 时
        // S7 永远停在窗口外，S9 不可达（2026-11-11 审计发现的重复定义）。
        if (config.interception.enabled &&
            (config.visual_tracking.distance.d_exp_m < config.interception.min_range_m ||
             config.visual_tracking.distance.d_exp_m > config.interception.max_range_m)) {
            throw std::invalid_argument(
                "visual_tracking.distance.d_exp_m 必须落在 "
                "interception.min_range_m~max_range_m 内（S7 保持距离须在 S9 入口窗口）");
        }
    }

    if (root.find("ground_station") != root.end()) {
        config.ground_station = ParseGroundStationConfig(root);
    } else if (config.runtime.enable_ground_station) {
        throw std::invalid_argument(
            "enable_ground_station=true时必须提供ground_station配置节");
    }

    const json video = root.value("video", json::object());

    // 输入源二选一：rtsp（现有单目链路，默认）| uvc（USB 双目 SBS 链路）。
    config.video_source.camera_source =
        video.value("camera_source", config.video_source.camera_source);
    if (config.video_source.camera_source != "rtsp" &&
        config.video_source.camera_source != "uvc") {
        throw std::invalid_argument("video.camera_source仅支持rtsp/uvc");
    }
    config.video_source.stereo_split =
        video.value("stereo_split", config.video_source.stereo_split);
    if (config.video_source.stereo_split &&
        config.video_source.camera_source != "uvc") {
        throw std::invalid_argument(
            "stereo_split=true时camera_source必须为uvc（拆分依赖USB双目源）");
    }

    // UVC 双目采集参数；camera_source=uvc 时强制 SBS 偶数宽（左右拆分前提）。
    config.uvc_camera.device =
        video.value("uvc_device", config.uvc_camera.device);
    config.uvc_camera.width = static_cast<std::uint32_t>(
        ReadOptionalPositiveInt(video, "uvc_width",
                                static_cast<int>(config.uvc_camera.width)));
    config.uvc_camera.height = static_cast<std::uint32_t>(
        ReadOptionalPositiveInt(video, "uvc_height",
                                static_cast<int>(config.uvc_camera.height)));
    config.uvc_camera.fps = static_cast<std::uint32_t>(
        ReadOptionalPositiveInt(video, "uvc_fps",
                                static_cast<int>(config.uvc_camera.fps)));
    if (config.video_source.camera_source == "uvc" &&
        (config.uvc_camera.width % 2) != 0) {
        throw std::invalid_argument("camera_source=uvc时video.uvc_width必须为偶数");
    }
    config.stereo_splitter.width = config.uvc_camera.width;
    config.stereo_splitter.height = config.uvc_camera.height;
    config.stereo_splitter.prefer_rga =
        video.value("stereo_crop_prefer_rga",
                    config.stereo_splitter.prefer_rga);
    // UVC 链路解码器预知 SBS 全幅分辨率：ffmpeg-rockchip 8.1 的 mjpeg_rkmpp
    // 在送包路径按 avctx->width×height 预分配输出缓冲，宽高为 0 会首包即失败
    // 且永远触发不了 info_change（详见 video_decoder.cpp TryCreateCodec 注释）。
    // RTSP 链路保持 0，分辨率由码流参数集到达后再确定。
    if (config.video_source.camera_source == "uvc") {
        config.decoder.width = config.uvc_camera.width;
        config.decoder.height = config.uvc_camera.height;
    }

    // 双目测距依赖链：右目帧来自 uvc 拆分，主目标测距与 S7 距离通道依赖
    // 视觉稳定性判定（VisualTargetMonitor）。
    if (config.runtime.enable_stereo_ranging &&
        (!config.runtime.enable_video ||
         config.video_source.camera_source != "uvc" ||
         !config.video_source.stereo_split ||
         !config.runtime.enable_visual_monitor)) {
        throw std::invalid_argument(
            "enable_stereo_ranging=true时必须启用视频链路、camera_source=uvc、"
            "stereo_split=true且启用视觉稳定性判定（enable_visual_monitor）");
    }
    // 预置校正矩阵：仅启用双目测距时加载（禁用时不依赖该文件）；路径与
    // config.json 同目录解析（生产部署即 <可执行文件>/config/）。缺失/不自洽
    // 即启动失败，避免带病运行。
    if (config.runtime.enable_stereo_ranging) {
        config.stereo_ranger.rectify_matrices_path = ResolveAdjacentPath(
            ConfigDirectoryOf(path), config.stereo_ranger.rectify_matrices_path);
        config.stereo_rectify =
            LoadStereoRectifyMatrices(config.stereo_ranger.rectify_matrices_path);
        // 单目分辨率与物理左目内参（K_ref）加载期交叉校验（2026-12-07 审计修复）：
        // 1) UVC SBS 拆出的单目分辨率必须与校正矩阵 view 尺寸一致；
        // 2) visual_tracking.camera 必须与校正矩阵的基准目（K_ref = SBS 右半 = 物理左目）
        //    一致（容差 1.0px，兼容 JSON 两位小数四舍五入），杜绝手抄错眼（如 K_aux 偏 54px）
        //    或换档未重标定导致的系统性瞄准偏置。
        const int single_eye_width = static_cast<int>(config.uvc_camera.width / 2);
        const int single_eye_height = static_cast<int>(config.uvc_camera.height);
        if (config.stereo_rectify.view_width != single_eye_width ||
            config.stereo_rectify.view_height != single_eye_height) {
            throw std::invalid_argument(
                "双目校正矩阵尺寸(" +
                std::to_string(config.stereo_rectify.view_width) + "x" +
                std::to_string(config.stereo_rectify.view_height) +
                ")与 UVC 单目尺寸(" + std::to_string(single_eye_width) + "x" +
                std::to_string(single_eye_height) + ")不一致");
        }
        if (!explicit_vt_camera) {
            // 单一真源派生：未显式填写 visual_tracking.camera 时直接从校正矩阵基准目 K_ref
            // （物理左目 = 左目 Topic）填充，彻底消除双源手抄漂移。
            config.visual_tracking.camera.image_width =
                config.stereo_rectify.view_width;
            config.visual_tracking.camera.image_height =
                config.stereo_rectify.view_height;
            config.visual_tracking.camera.fx_px = config.stereo_rectify.k_ref[0];
            config.visual_tracking.camera.fy_px = config.stereo_rectify.k_ref[4];
            config.visual_tracking.camera.cx_px = config.stereo_rectify.k_ref[2];
            config.visual_tracking.camera.cy_px = config.stereo_rectify.k_ref[5];
            config.visual_tracking.Validate();
        } else {
            const auto& vt_cam = config.visual_tracking.camera;
            if (vt_cam.image_width != config.stereo_rectify.view_width ||
                vt_cam.image_height != config.stereo_rectify.view_height) {
                throw std::invalid_argument(
                    "visual_tracking.camera 分辨率(" +
                    std::to_string(vt_cam.image_width) + "x" +
                    std::to_string(vt_cam.image_height) +
                    ")与双目校正矩阵尺寸(" +
                    std::to_string(config.stereo_rectify.view_width) + "x" +
                    std::to_string(config.stereo_rectify.view_height) + ")不一致");
            }
            constexpr double kIntrinsicTolerancePx = 1.0;
            const double ref_fx = config.stereo_rectify.k_ref[0];
            const double ref_fy = config.stereo_rectify.k_ref[4];
            const double ref_cx = config.stereo_rectify.k_ref[2];
            const double ref_cy = config.stereo_rectify.k_ref[5];
            if (std::fabs(vt_cam.fx_px - ref_fx) > kIntrinsicTolerancePx ||
                std::fabs(vt_cam.fy_px - ref_fy) > kIntrinsicTolerancePx ||
                std::fabs(vt_cam.cx_px - ref_cx) > kIntrinsicTolerancePx ||
                std::fabs(vt_cam.cy_px - ref_cy) > kIntrinsicTolerancePx) {
                throw std::invalid_argument(
                    "visual_tracking.camera 内参与双目校正矩阵基准目 K_ref（物理左目）不一致"
                    "（误差超 1.0px，请核对是否误填了物理右目 K_aux 或换档未重标定）");
            }
        }
    }
    // 围栏区域缓存路径按可执行文件目录解析（与 config.h 注释及 models/ 口径一致，
    // 例如 "config/zone.json" → "<exe>/config/zone.json"，避免二次拼接成
    // config/config/zone.json；绝对路径原样保留）。enabled=false 时也解析以便 65019 回读。
    if (!config.fence.zone_cache_path.empty()) {
        config.fence.zone_cache_path =
            ResolveAssetPath(config.fence.zone_cache_path, executable_directory);
    }
    // 视觉融合装配：enabled 由 runtime 开关写入；fxb_m_px 从校正矩阵拷贝
    //（深度系数单一真源，不进 JSON）；填充后复核 Validate（enabled 时要求
    // fxb>0）。
    if (config.runtime.enable_visual_position_fusion) {
        config.target_estimator.visual.enabled = true;
        config.target_estimator.visual.fxb_m_px = config.stereo_rectify.fxb_m_px;
        config.target_estimator.Validate();
    }

    config.camera.rtsp_url = video.value(
        "input_rtsp", std::string("rtsp://192.168.1.100:8554/live"));
    config.camera.rtsp_transport =
        video.value("rtsp_transport", config.camera.rtsp_transport);
    config.camera.open_timeout = std::chrono::milliseconds(video.value(
        "open_timeout_ms", config.camera.open_timeout.count()));
    config.camera.reconnect_delay = std::chrono::milliseconds(video.value(
        "reconnect_delay_ms", config.camera.reconnect_delay.count()));

    // 注意：decoder 池容量旧解析器默认 16，与 VideoDecoderConfig 头默认 8 不同；
    // 为保持缺省键行为不变暂保留 16，待确认组件默认口径后再统一。
    config.decoder.pool_capacity =
        ReadOptionalPositiveSize(video, "decoder_pool_capacity", 16);
    config.decoder.stride_alignment = static_cast<uint32_t>(
        ReadOptionalPositiveInt(video, "stride_alignment",
                                static_cast<int>(config.decoder.stride_alignment)));
    // 2026-12-03 P2-1：`video.stride_alignment` / `video.reconnect_delay_ms` 是
    // 视频链路唯二的水平 stride 与重连间隔来源，此前只写进了 RTSP 侧
    // （decoder/compositor/camera），UVC 采集（`uvc_camera`）与双目拆分
    // （`stereo_splitter`）仍吃各自的头文件默认值——现场改这两项对 UVC
    // 生产链路完全不生效。统一按单源同步，避免两套 stride 造成下游读脏列。
    config.stereo_splitter.stride_alignment = config.decoder.stride_alignment;
    config.uvc_camera.reconnect_delay = config.camera.reconnect_delay;
    config.decoder.prefer_hardware =
        video.value("prefer_hardware_decode", config.decoder.prefer_hardware);
    config.decoder.prefer_rga_dma_transfer =
        video.value("prefer_rga_dma_transfer",
                    config.decoder.prefer_rga_dma_transfer);

    const json yolo = root.value("yolo", json::object());
    // model_path 解析器默认指向仓库随附模型，组件头默认为空（“必须注入后端”）；
    // 为保持旧配置缺省键可启动，此处保留解析器兜底路径。
    config.yolo.model_path = ResolveAssetPath(
        yolo.value("model_path",
                   std::string("models/yolo26n-drone-v13-rk3588.rknn")),
        executable_directory);
    config.yolo.conf_threshold =
        yolo.value("conf_threshold", config.yolo.conf_threshold);
    config.yolo.nms_threshold =
        yolo.value("nms_threshold", config.yolo.nms_threshold);
    config.yolo.input_queue_capacity =
        ReadOptionalPositiveSize(yolo, "input_queue_capacity",
                                 config.yolo.input_queue_capacity);
    config.yolo.npu_core_mode =
        yolo.value("npu_core_mode", config.yolo.npu_core_mode);
    config.yolo.collect_npu_internal_perf =
        yolo.value("collect_npu_internal_perf",
                   config.yolo.collect_npu_internal_perf);
    config.yolo.collect_npu_perf_detail =
        yolo.value("collect_npu_perf_detail",
                   config.yolo.collect_npu_perf_detail);
    if (config.yolo.npu_core_mode != "auto" &&
        config.yolo.npu_core_mode != "core0" &&
        config.yolo.npu_core_mode != "core01" &&
        config.yolo.npu_core_mode != "core012" &&
        config.yolo.npu_core_mode != "all") {
        throw std::invalid_argument(
            "yolo.npu_core_mode仅支持auto/core0/core01/core012/all");
    }
    // YOLO 输出下限若高于 BYTE 低分下限，低分区间在检测端已被截掉，
    // visual_monitor.ocsort.low_det_thresh 实际失效；启用视觉监视器且开启
    // BYTE 时拒绝这种静默错配。
    if (config.runtime.enable_visual_monitor &&
        config.visual_monitor.ocsort.use_byte &&
        config.yolo.conf_threshold >
            static_cast<float>(config.visual_monitor.ocsort.low_det_thresh)) {
        throw std::invalid_argument(
            "yolo.conf_threshold 不得高于 "
            "visual_monitor.ocsort.low_det_thresh（否则 BYTE 低分续命区间不可用）");
    }

    config.compositor.pool_capacity =
        ReadOptionalPositiveSize(video, "compositor_pool_capacity",
                                 config.compositor.pool_capacity);
    config.compositor.stride_alignment = config.decoder.stride_alignment;
    // compositor.draw_text 旧解析路径不读取 JSON，沿用结构体默认（true）。
    config.compositor.max_detection_frame_lag = static_cast<std::uint64_t>(
        ReadOptionalNonNegativeInt(
            yolo, "max_detection_frame_lag",
            static_cast<int>(config.compositor.max_detection_frame_lag)));
    const json compositor = root.value("compositor", json::object());
    if (!compositor.is_object()) {
        throw std::invalid_argument("compositor 必须是 JSON 对象");
    }
    const auto class_names = yolo.find("class_names");
    if (class_names != yolo.end()) {
        if (!class_names->is_array() || class_names->empty()) {
            throw std::invalid_argument("yolo.class_names必须是非空字符串数组");
        }
        config.compositor.class_names.clear();
        for (const auto& item : *class_names) {
            if (!item.is_string() || item.get<std::string>().empty()) {
                throw std::invalid_argument("yolo.class_names必须是非空字符串数组");
            }
            config.compositor.class_names.push_back(item.get<std::string>());
        }
    }

    const std::string default_output_rtsp =
        root.find("ground_station") != root.end()
            ? "rtsp://127.0.0.1:8554/drone_{aircraft_component_id}_{aircraft_system_id}"
            : "rtsp://127.0.0.1:8554/drone_out";
    config.video_sender.encode.url = ResolveVideoOutputRtsp(
        video.value("output_rtsp", default_output_rtsp),
        root.find("ground_station") != root.end() ? &config.ground_station : nullptr);
    config.video_sender.encode.codec =
        video.value("output_codec", config.video_sender.encode.codec);
    config.video_sender.encode.prefer_hardware =
        video.value("prefer_hardware_encode",
                    config.video_sender.encode.prefer_hardware);
    // UVC+双目拆分时图传输出分辨率与帧率默认继承单目采集尺寸与 uvc_fps（单一真源，
    // 消除缺省 1920x1080 丢帧及 uvc_fps=30 vs fps=25 导致的 PTS 漂移）。
    const int default_encode_width =
        (config.video_source.camera_source == "uvc" &&
         config.video_source.stereo_split)
            ? static_cast<int>(config.uvc_camera.width / 2)
            : 1920;
    const int default_encode_height =
        (config.video_source.camera_source == "uvc" &&
         config.video_source.stereo_split)
            ? static_cast<int>(config.uvc_camera.height)
            : 1080;
    const int default_encode_fps =
        config.video_source.camera_source == "uvc"
            ? static_cast<int>(config.uvc_camera.fps)
            : config.video_sender.encode.fps;
    config.video_sender.encode.width = static_cast<uint32_t>(
        ReadOptionalPositiveInt(video, "width", default_encode_width));
    config.video_sender.encode.height = static_cast<uint32_t>(
        ReadOptionalPositiveInt(video, "height", default_encode_height));
    config.video_sender.encode.fps =
        ReadOptionalPositiveInt(video, "fps", default_encode_fps);
    if (config.runtime.enable_video &&
        config.video_source.camera_source == "uvc" &&
        static_cast<std::uint32_t>(config.video_sender.encode.fps) !=
            config.uvc_camera.fps) {
        SPDLOG_WARN(
            "配置提示: video.fps={} 与 video.uvc_fps={} 不一致，编码器按帧序号打 PTS 时"
            "可能导致 RTSP 时间流速漂移与缓冲堆积",
            config.video_sender.encode.fps, config.uvc_camera.fps);
    }
    {
        // 注意：旧解析器缺省码率 6MiB/s 与 EncoderBackendConfig 头默认 8MiB/s
        // 不同；为保持旧配置缺省键行为不变暂保留 6MiB/s。
        const int64_t bitrate = video.value("bitrate", 6LL * 1024 * 1024);
        if (bitrate <= 0) {
            throw std::invalid_argument("video.bitrate 必须为正数");
        }
        config.video_sender.encode.bitrate = bitrate;
    }
    config.video_sender.encode.gop = ReadOptionalPositiveInt(
        video, "gop", config.video_sender.encode.fps * 2);
    config.video_sender.input_queue =
        ReadOptionalPositiveSize(video, "sender_input_queue",
                                 config.video_sender.input_queue);

    // 2026-12-03 P2-1：`px4` 节此前无条件解析（`root.at("px4")`），即使
    // `runtime.enable_px4=false`（只跑视频/视觉/图传）也强制整节存在且自洽，
    // 纯视觉配置无法裁剪。现在只在启用 PX4 时才要求该节；禁用且未提供时
    // 保留 `Px4LinkConfig` 头文件默认值（该链路根本不会被装配）。
    if (config.runtime.enable_px4) {
        if (!root.contains("px4")) {
            throw std::invalid_argument(
                "runtime.enable_px4=true 时必须提供 px4 配置节");
        }
        config.px4 = ParsePx4Config(root);
    } else if (root.contains("px4")) {
        // 保留旧行为：禁用链路但配置节存在时仍解析，便于回读/文档一致。
        config.px4 = ParsePx4Config(root);
    }

    // 2026-12-03 P2-3：健康阈值与链路自身超时的层级关系显式告警。
    // `health.*_max_age_ms` 是**端到端**门限（从最后一条真实数据算起），与链路自己的
    // 超时是两层独立判据：
    //   - 健康阈值配得比链路超时还小 → 链路每次短暂抖动都会先被健康监控判成
    //     "数据源超时"，65012 新鲜度位反复置/清（现场表现为"健康位乱跳"）；
    //   - 健康阈值远大于链路超时 → 链路已经断了很久，健康面板还要再等几秒才变色
    //     （现场表现为"信息滞后"，容易误判成程序卡住）。
    // 两者都不致命，属于配置取舍，因此只 WARN 不拒绝加载（维护者裁决：不阻断起飞）。
    if (config.runtime.enable_px4 &&
        config.health.px4_max_age < config.px4.telemetry_timeout) {
        SPDLOG_WARN("配置提示: health.px4_max_age_ms={} 小于 px4.telemetry_timeout_ms={}，"
                    "链路抖动会先触发健康超时位（建议 health 侧留 ≥2 倍余量）",
                    config.health.px4_max_age.count(),
                    config.px4.telemetry_timeout.count());
    }
    if (config.runtime.enable_ground_station &&
        config.health.ground_station_max_age <
            config.ground_station.heartbeat_timeout) {
        SPDLOG_WARN("配置提示: health.ground_station_max_age_ms={} 小于 "
                    "ground_station.heartbeat_timeout_ms={}，心跳抖动会先触发健康"
                    "超时位（建议 health 侧留 ≥2 倍余量）",
                    config.health.ground_station_max_age.count(),
                    config.ground_station.heartbeat_timeout.count());
    }
    return config;
}

communication::Px4LinkConfig LoadPx4LinkConfig(const std::string& path) {
    const json root = LoadJsonWithExtends(path);
    return ParsePx4Config(root);
}

}  // namespace drone::config
