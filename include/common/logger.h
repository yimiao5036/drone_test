/**
 * @file logger.h
 * @brief 全局异步文件日志初始化
 *
 * 属于 drone/common 模块，封装 spdlog 异步日志。
 * 初始化后业务代码直接使用 SPDLOG_DEBUG / SPDLOG_INFO / SPDLOG_WARN /
 * SPDLOG_ERROR 等全局宏即可，无需传递 logger 对象。
 *
 * 日志文件命名规则（每次运行生成新文件，不覆盖历史）：
 *   logs/0001_20260805_103025.log   系统时间可信（yyyyMMdd_HHmmss）
 *   logs/0002_9f3a2c71d4e6.log      系统时间不可信（随机 hex 字符）
 * 其中 0001/0002 为本次运行的日志编号，启动时自动取已有最大编号 + 1。
 */
#ifndef DRONE_COMMON_LOGGER_H_
#define DRONE_COMMON_LOGGER_H_

#include <memory>
#include <string>

#include <spdlog/spdlog.h>

namespace drone::common {

/// 初始化全局异步文件日志。
///
/// 使用 spdlog 异步机制：独立工作线程从有界队列取日志并写入文件，
/// 业务线程只做入队，不阻塞在磁盘 I/O 上，适合高频日志场景。
///
/// @param log_dir 日志输出目录，不存在时自动创建，默认 "logs/"
/// @param level 日志等级（info / debug / warn / error 等），由 main 从
///              JSON 配置文件读取后传入，默认 debug（兜底值）
/// @return 全局异步 logger；重复调用返回同一个实例（幂等）
std::shared_ptr<spdlog::logger> InitializeAsyncLogger(
    const std::string& log_dir = "logs/",
    spdlog::level::level_enum level = spdlog::level::debug);

/// 当前运行会话的四位日志编号（如 "0077"）；日志初始化前返回 "0000"。
/// 与系统墙钟无关：离线或 RTC 未校时时，用运行编号与首/尾“运行会话开始/结束”
/// 标记区分每次进程运行，避免把日志时间戳的跳变误认为两次运行合并到同一文件。
std::string CurrentRunIdentifier();

/// 视觉遥测异步 CSV logger 名称（由 InitializeVisualTelemetryCsv 注册；
/// 业务模块可直接通过 spdlog::get(kVisualTelemetryCsvLoggerName) 按需写入，未初始化时返回空）。
inline constexpr char kVisualTelemetryCsvLoggerName[] = "drone_visual_csv";

/// 视觉遥测 CSV 表头（43 列，供初始化写入与单测校验列对齐）。
inline constexpr char kVisualTelemetryCsvHeader[] =
    "t_ms,source,frame_seq,state,track_id,is_predicted,conf,cx,cy,vx_px,vy_px,"
    "bbox_w,bbox_h,consec_det,consec_miss,age_ms,dist_valid,dist_m,ctrl_mode,"
    "degraded_reason,vx_mps,vy_mps,vz_mps,yaw_rate_dps,candidate_count,luma_mean,"
    "overexposed_pct,e2e_latency_ms,beta_rel_deg,alpha_deg,roll_deg,pitch_deg,"
    "yaw_deg,self_vx,self_vy,self_vz,estimate_position_valid,measurement_age_ms,"
    "range_age_ms,forward_range_m,"
    "heading_ff_dps,vz_ff_mps,vx_ff_mps";

/// 视觉-测距关联诊断 CSV logger 名称。与主视觉遥测同编号/同时间戳，
/// 文件后缀 `_vision_debug.csv`；记录全部原始候选测距、主目标状态与绑定结果。
inline constexpr char kVisualDebugCsvLoggerName[] = "drone_visual_debug_csv";

/// 视觉-测距关联诊断 CSV 表头（28 列，2026-12-28 追加 10 列测距诊断）。
/// t_ms：原始样本用接收时刻，主目标状态用状态新鲜度时间，绑定结果用决策时刻。
/// source：raw_range=双目对原始候选框的测距；primary_status=视觉主目标状态
/// （raw_valid=1 时 bbox 为主目标实测原始框，否则为平滑/预测框）；
/// bound_select=绑定器发布的主目标距离选择（match 给出 matched_valid/
/// matched_invalid/wait_timeout/predicted_reuse/predicted_expired/no_primary）。
/// 追加列（raw_range 行填写，其余行留空）：range_reason=
/// none/box_invalid/box_too_small/insufficient_points/invalid_disparity/
/// size_distance_inconsistent；range_z_raw_m=平滑前原始 Z；range_disp_px=近端簇
/// 视差；range_iqr_px=视差 IQR；range_points=近端簇点数；range_roi_w/h=校正域
/// ROI 宽高；range_kp_total=ROI 内关键点总数；range_kp_valid=通过匹配门限点数；
/// range_geom_ok=1 通过几何一致性门 / 0 被几何门拒绝 / 空=无原始 Z 可判定。
inline constexpr char kVisualDebugCsvHeader[] =
    "t_ms,source,frame_seq,obs_frame_seq,state,track_id,is_predicted,conf,"
    "bbox_x,bbox_y,bbox_w,bbox_h,raw_valid,dist_frame_seq,dist_valid,dist_m,"
    "dist_age_ms,match,range_reason,range_z_raw_m,range_disp_px,range_iqr_px,"
    "range_points,range_roi_w,range_roi_h,range_kp_total,range_kp_valid,"
    "range_geom_ok";

/// 初始化与主日志同编号/同前缀的视觉遥测异步 CSV 文件（<编号>_<时间>_visual.csv）。
/// 复用 spdlog 全局异步线程池，仅写入纯 CSV 行（无时间/级别前缀），热路径零阻塞。
/// @param log_dir 日志输出目录（与 InitializeAsyncLogger 一致）
/// @param enabled false 时不创建文件并返回 nullptr
std::shared_ptr<spdlog::logger> InitializeVisualTelemetryCsv(
    const std::string& log_dir = "logs/",
    bool enabled = true);

/// 初始化视觉-测距关联诊断 CSV（<编号>_<时间>_vision_debug.csv）。
/// 与主视觉遥测共用 log.visual_csv_enabled 开关；未初始化时绑定器跳过诊断写盘。
std::shared_ptr<spdlog::logger> InitializeVisualDebugCsv(
    const std::string& log_dir = "logs/", bool enabled = true);

}  // namespace drone::common

#endif  // DRONE_COMMON_LOGGER_H_
