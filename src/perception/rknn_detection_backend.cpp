/**
 * @file rknn_detection_backend.cpp
 * @brief RKNN 推理后端实现（香橙派 RK3588，仅 DRONE_HAVE_RKNN 编译）
 *
 * 整合原型 videoPart/yolo26-rknn 的 rknn_model.cpp / rga_utils.cpp /
 * yolo26_detector.cpp 三部分：
 * - RGA 预处理：完整 NV12 解码帧 → 等比例缩放 → RGB letterbox 写入模型输入内存
 * - RKNN：单上下文 + 可配置core mask，输入输出零拷贝内存
 *   （rknn_create_mem / rknn_set_io_mem）
 * - 后处理：NC1HWC2→NCHW 转换（预分配缓冲）→ `[1,5,N]` 归一化
 *   xywh 解码 + NMS + letterbox 逆变换，直接得到原图坐标
 *
 * 与正式工程的解耦点：
 * - 输入不再使用 cv::Mat（原型依赖 OpenCV），直接读 NV12 FrameHandle；
 *   因此本文件不依赖 OpenCV。
 * - 后处理复用 yolo_postprocess 纯函数模块，不再重复实现。
 */
#include "perception/rknn_detection_backend.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include <rknn_api.h>
#include <rga/im2d.hpp>
#include <rga/rga.h>

#include "perception/yolo_postprocess.h"

#include <spdlog/spdlog.h>

namespace drone::perception {

namespace {

// RKNN 后端的核心数据流：NV12 原图经 RGA 完整画面 letterbox 后送入 NPU，
// 输出张量再转换为后处理需要的布局，最终返回源图像坐标系检测框。

/// 异常日志节流：第 1 次与每满 100 次才打印，避免高频异常刷屏。
bool ShouldLogThrottled(std::uint64_t count) {
    return count == 1 || count % 100 == 0;
}

std::int64_t MonotonicUs() {
    return static_cast<std::int64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

/// 读取整个模型文件到内存。
bool ReadModelFile(const std::string& path, std::vector<uint8_t>* data) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        return false;
    }
    const std::streamsize size = file.tellg();
    if (size <= 0) {
        return false;
    }
    data->resize(static_cast<std::size_t>(size));
    file.seekg(0, std::ios::beg);
    file.read(reinterpret_cast<char*>(data->data()), size);
    return file.good() || file.eof();
}

/// 数值夹取。
inline float ClampF(float value, float min, float max) {
    return value < min ? min : (value > max ? max : value);
}

/// NC1HWC2 → NCHW 格式转换（RKNN 硬件最优输出布局 → 后处理期望布局）。
/// src/dst 布局见原型 NC1HWC2_i8_to_NCHW_i8，channel 为 NCHW 的 C。
// RKNN 原生输出可能采用 NC1HWC2 布局，其中 C 被拆成 C1×C2；
// 这里恢复为后处理使用的连续 NCHW，并按逻辑通道数裁掉对齐通道。
void ConvertNc1hwc2ToNchw(const int8_t* src, int8_t* dst,
                          const rknn_tensor_attr& native_attr, int channel,
                          int h, int w) {
    const int batch = static_cast<int>(native_attr.dims[0]);
    const int C1 = static_cast<int>(native_attr.dims[1]);
    const int C2 = static_cast<int>(native_attr.dims[4]);
    const int hw_src = static_cast<int>(native_attr.dims[2]) *
                       static_cast<int>(native_attr.dims[3]);
    const int hw_dst = h * w;

    for (int i = 0; i < batch; ++i) {
        const int8_t* src_b = src + i * C1 * hw_src * C2;
        int8_t* dst_b = dst + i * channel * hw_dst;
        for (int c = 0; c < channel; ++c) {
            const int plane = c / C2;
            const int8_t* src_bc = src_b + plane * hw_src * C2;
            const int offset = c % C2;
            for (int cur_hw = 0; cur_hw < hw_dst; ++cur_hw) {
                dst_b[c * hw_dst + cur_hw] = src_bc[C2 * cur_hw + offset];
            }
        }
    }
}

/// 将 RKNN 张量属性转换为后处理 QuantTensor（数据指针由调用方指定）。
rknn_core_mask ParseCoreMask(const std::string& mode) {
    if (mode == "auto") {
        return RKNN_NPU_CORE_AUTO;
    }
    if (mode == "core0") {
        return RKNN_NPU_CORE_0;
    }
    if (mode == "core01") {
        return RKNN_NPU_CORE_0_1;
    }
    if (mode == "core012") {
        return RKNN_NPU_CORE_0_1_2;
    }
    return RKNN_NPU_CORE_ALL;
}

QuantTensor MakeTensor(const int8_t* data, const rknn_tensor_attr& attr) {
    QuantTensor tensor;
    tensor.data = data;
    tensor.zp = attr.zp;
    tensor.scale = attr.scale;
    tensor.channels = static_cast<int>(attr.dims[1]);
    tensor.grid_h = attr.n_dims > 2 ? static_cast<int>(attr.dims[2]) : 1;
    tensor.grid_w = attr.n_dims > 3 ? static_cast<int>(attr.dims[3]) : 1;
    return tensor;
}

/// 预处理子阶段耗时（毫秒），由调用方在预处理总耗时封口后再写入统计，
/// 避免子阶段统计写入被计入 Y1 总耗时。
struct PreprocessStageTiming {
    double rga_resize_color_ms = 0.0;
    double letterbox_copy_ms = 0.0;
};

}  // namespace

/// RknnDetectionBackend 实现细节（PIMPL）：RKNN 上下文、RGA 缓冲与推理流程。
struct RknnDetectionBackend::Impl {
    explicit Impl(std::string model_path, float conf_threshold, float nms_threshold,
                  std::string npu_core_mode, bool collect_npu_internal_perf,
                  bool collect_npu_perf_detail, bool collect_detailed_latency)
        : model_path(std::move(model_path)),
          conf_threshold(conf_threshold),
          nms_threshold(nms_threshold),
          npu_core_mode(std::move(npu_core_mode)),
          npu_core_mask(ParseCoreMask(this->npu_core_mode)),
          collect_npu_internal_perf(collect_npu_internal_perf),
          collect_npu_perf_detail(collect_npu_perf_detail),
          collect_detailed_latency(collect_detailed_latency) {
        if (conf_threshold < 0.f || conf_threshold > 1.f ||
            nms_threshold < 0.f || nms_threshold > 1.f) {
            throw std::invalid_argument("RKNN 后端阈值必须在 [0,1]");
        }
    }

    ~Impl() {
        ReleaseAll();
    }

    std::string model_path;
    float conf_threshold = 0.25f;
    float nms_threshold = 0.45f;
    bool loaded = false;
    std::atomic<uint64_t> error_count{0};
    std::string npu_core_mode;
    rknn_core_mask npu_core_mask = RKNN_NPU_CORE_ALL;
    bool collect_npu_internal_perf = false;
    bool collect_npu_perf_detail = false;
    bool collect_detailed_latency = true;  ///< false=探针首尾模式：不采集Y1-Y4子阶段细分
    bool npu_perf_query_available = true;
    bool npu_perf_detail_reported = false;
    std::uint64_t successful_run_count = 0;

    // 当前逐帧同步推理只需要一个上下文；多核组合由该上下文的core mask决定。
    static constexpr int kContextCount = 1;
    rknn_context ctxs_[kContextCount] = {};
    bool ctx_created_[kContextCount] = {};

    // 模型张量属性
    std::vector<rknn_tensor_attr> input_attrs_;
    std::vector<rknn_tensor_attr> input_native_attrs_;
    std::vector<rknn_tensor_attr> output_attrs_;
    std::vector<rknn_tensor_attr> output_native_attrs_;
    rknn_input_output_num io_num_{};
    int model_width_ = 0;    ///< 模型输入宽（像素）
    int model_height_ = 0;   ///< 模型输入高（像素）
    int model_channel_ = 0;  ///< 模型输入通道数
    enum class OutputMode {
        kMultiBranch,
        kNormalizedXywh,
    };
    OutputMode output_mode_ = OutputMode::kMultiBranch;
    int num_classes_ = 0;    ///< 多分支模型类别数；单输出模型固定为 1
    int outputs_per_branch_ = 0;  ///< 每分支输出数（2 或 3，含 score_sum）
    int single_output_candidates_ = 0;  ///< `[1,5,N]` 的 N

    // 输入输出内存（零拷贝）
    std::vector<std::vector<rknn_tensor_mem*>> input_mems_;
    std::vector<std::vector<rknn_tensor_mem*>> output_mems_;
    std::vector<std::vector<int8_t>> output_buffers_;  ///< 后处理输出缓冲（预分配）

    // letterbox 缩放临时 RGB 缓冲（懒分配复用，避免每帧 malloc/free）
    std::vector<uint8_t> resized_rgb_buffer_;
    std::string last_preprocess_error_;  ///< 最近一次 RGA 错误，仅检测线程访问

    // 最近约10秒（256帧）的后端子阶段统计；Snapshot可由探针线程并发读取。
    common::LatencyStatistics preprocess_total_latency{256};
    common::LatencyStatistics rga_resize_color_latency{256};
    common::LatencyStatistics letterbox_copy_latency{256};
    common::LatencyStatistics npu_run_latency{256};
    common::LatencyStatistics npu_internal_run_latency{256};
    common::LatencyStatistics npu_wall_overhead_latency{256};
    common::LatencyStatistics npu_perf_query_latency{256};
    common::LatencyStatistics output_layout_latency{256};
    common::LatencyStatistics postprocess_latency{256};

    /// 查询模型信息并识别单输出 `[1,5,N]` 或旧版多分支结构。
    // 同时保存逻辑属性和 RKNN 原生属性：前者用于解码，后者用于零拷贝内存绑定。
    bool QueryModelInfo() {
        rknn_sdk_version sdk_version{};
        int ret = rknn_query(ctxs_[0], RKNN_QUERY_SDK_VERSION, &sdk_version,
                             sizeof(sdk_version));
        if (ret < 0) {
            SPDLOG_ERROR("RKNN 查询 SDK 版本失败: ret={}", ret);
            return false;
        }
        SPDLOG_INFO("RKNN SDK API={} 驱动={}", sdk_version.api_version,
                    sdk_version.drv_version);

        rknn_mem_size mem_size{};
        ret = rknn_query(ctxs_[0], RKNN_QUERY_MEM_SIZE, &mem_size,
                         sizeof(mem_size));
        if (ret == RKNN_SUCC) {
            const std::uint32_t used_sram =
                mem_size.total_sram_size >= mem_size.free_sram_size
                    ? mem_size.total_sram_size - mem_size.free_sram_size
                    : 0;
            SPDLOG_INFO("RKNN内存: 权重={}B 中间张量={}B DMA={}B SRAM已用={}/{}B",
                        mem_size.total_weight_size, mem_size.total_internal_size,
                        mem_size.total_dma_allocated_size, used_sram,
                        mem_size.total_sram_size);
        } else {
            SPDLOG_WARN("RKNN查询模型内存信息失败: ret={}", ret);
        }

        ret = rknn_query(ctxs_[0], RKNN_QUERY_IN_OUT_NUM, &io_num_, sizeof(io_num_));
        if (ret < 0) {
            SPDLOG_ERROR("RKNN 查询输入输出数量失败: ret={}", ret);
            return false;
        }

        input_attrs_.resize(io_num_.n_input);
        for (uint32_t i = 0; i < io_num_.n_input; ++i) {
            input_attrs_[i].index = i;
            ret = rknn_query(ctxs_[0], RKNN_QUERY_INPUT_ATTR, &input_attrs_[i],
                             sizeof(rknn_tensor_attr));
            if (ret != RKNN_SUCC) {
                SPDLOG_ERROR("RKNN 查询输入属性失败: ret={}", ret);
                return false;
            }
        }
        input_native_attrs_.resize(io_num_.n_input);
        for (uint32_t i = 0; i < io_num_.n_input; ++i) {
            input_native_attrs_[i].index = i;
            ret = rknn_query(ctxs_[0], RKNN_QUERY_NATIVE_INPUT_ATTR,
                             &input_native_attrs_[i], sizeof(rknn_tensor_attr));
            if (ret != RKNN_SUCC) {
                SPDLOG_ERROR("RKNN 查询硬件最优输入属性失败: ret={}", ret);
                return false;
            }
        }

        for (uint32_t i = 0; i < io_num_.n_input; ++i) {
            SPDLOG_INFO("RKNN输入[{}]: 逻辑fmt/type={}/{} size={}；原生fmt/type={}/{} size/stride={} / {} w/h_stride={}/{} pass_through={}",
                        i, static_cast<int>(input_attrs_[i].fmt),
                        static_cast<int>(input_attrs_[i].type), input_attrs_[i].size,
                        static_cast<int>(input_native_attrs_[i].fmt),
                        static_cast<int>(input_native_attrs_[i].type),
                        input_native_attrs_[i].size,
                        input_native_attrs_[i].size_with_stride,
                        input_native_attrs_[i].w_stride,
                        input_native_attrs_[i].h_stride,
                        input_native_attrs_[i].pass_through);
        }

        output_attrs_.resize(io_num_.n_output);
        output_native_attrs_.resize(io_num_.n_output);
        for (uint32_t i = 0; i < io_num_.n_output; ++i) {
            output_attrs_[i].index = i;
            ret = rknn_query(ctxs_[0], RKNN_QUERY_OUTPUT_ATTR, &output_attrs_[i],
                             sizeof(rknn_tensor_attr));
            if (ret != RKNN_SUCC) {
                SPDLOG_ERROR("RKNN 查询输出属性失败: ret={}", ret);
                return false;
            }
            output_native_attrs_[i].index = i;
            ret = rknn_query(ctxs_[0], RKNN_QUERY_NATIVE_OUTPUT_ATTR,
                             &output_native_attrs_[i], sizeof(rknn_tensor_attr));
            if (ret != RKNN_SUCC) {
                SPDLOG_ERROR("RKNN 查询硬件最优输出属性失败: ret={}", ret);
                return false;
            }
        }

        // 打印全部输出张量形状（一次性，用于核对模型导出格式：
        // 非 end2end 应为 6 个 [1,4,H,W]/[1,C,H,W]；end2end 通常为 [1,N,6/7]）。
        for (uint32_t i = 0; i < io_num_.n_output; ++i) {
            std::string dims_str;
            for (uint32_t d = 0; d < output_attrs_[i].n_dims; ++d) {
                if (d > 0) {
                    dims_str += "x";
                }
                dims_str += std::to_string(output_attrs_[i].dims[d]);
            }
            SPDLOG_INFO("RKNN输出[{}]: 形状={} 逻辑fmt/type={}/{} 原生fmt/type={}/{} size/stride={} / {}",
                        i, dims_str, static_cast<int>(output_attrs_[i].fmt),
                        static_cast<int>(output_attrs_[i].type),
                        static_cast<int>(output_native_attrs_[i].fmt),
                        static_cast<int>(output_native_attrs_[i].type),
                        output_native_attrs_[i].size,
                        output_native_attrs_[i].size_with_stride);
        }

        // 解析模型输入尺寸（NCHW 或 NHWC）
        if (input_attrs_[0].fmt == RKNN_TENSOR_NCHW) {
            model_channel_ = static_cast<int>(input_attrs_[0].dims[1]);
            model_height_ = static_cast<int>(input_attrs_[0].dims[2]);
            model_width_ = static_cast<int>(input_attrs_[0].dims[3]);
        } else {
            model_height_ = static_cast<int>(input_attrs_[0].dims[1]);
            model_width_ = static_cast<int>(input_attrs_[0].dims[2]);
            model_channel_ = static_cast<int>(input_attrs_[0].dims[3]);
        }

        // 新模型：单输出 `[1,5,N]`，通道依次为归一化 xywh + confidence。
        if (io_num_.n_output == 1 && output_attrs_[0].n_dims == 3 &&
            output_attrs_[0].dims[1] == 5) {
            output_mode_ = OutputMode::kNormalizedXywh;
            num_classes_ = 1;
            single_output_candidates_ = static_cast<int>(output_attrs_[0].dims[2]);
            if (output_attrs_[0].type != RKNN_TENSOR_INT8) {
                SPDLOG_ERROR("RKNN 单输出张量类型不支持: type={}，当前仅支持 INT8 零拷贝输出",
                             static_cast<int>(output_attrs_[0].type));
                return false;
            }
            SPDLOG_INFO("RKNN 模型: 输入={}x{}x{}，单输出=[1,5,{}]，坐标=归一化xywh",
                        model_width_, model_height_, model_channel_,
                        single_output_candidates_);
            return model_width_ > 0 && model_height_ > 0 &&
                   single_output_candidates_ > 0;
        }

        // 兼容旧模型：3 分支 × (box + score [+ score_sum])。
        output_mode_ = OutputMode::kMultiBranch;
        if (io_num_.n_output >= 2) {
            num_classes_ = static_cast<int>(output_attrs_[1].dims[1]);
        }
        outputs_per_branch_ = io_num_.n_output / 3;
        const int dfl_len = static_cast<int>(output_attrs_[0].dims[1]) / 4;

        SPDLOG_INFO("RKNN 模型: 输入={}x{}x{} 输出={} 类别数={} 每分支输出={} dfl_len={}",
                    model_width_, model_height_, model_channel_, io_num_.n_output,
                    num_classes_, outputs_per_branch_, dfl_len);
        return model_width_ > 0 && model_height_ > 0 && num_classes_ > 0 &&
               (outputs_per_branch_ == 2 || outputs_per_branch_ == 3);
    }

    /// 分配输入输出内存并绑定。
    // 每个 NPU 上下文各持有一套输入/输出内存，输出缓冲预先分配，避免逐帧申请释放。
    bool InitializeMems() {
        const int ctx_count = kContextCount;
        input_mems_.assign(ctx_count, {});
        output_mems_.assign(ctx_count, {});

        for (int i = 0; i < ctx_count; ++i) {
            input_mems_[i].resize(io_num_.n_input);
            output_mems_[i].resize(io_num_.n_output);

            for (uint32_t j = 0; j < io_num_.n_input; ++j) {
                // 输入设为 UINT8，NPU 内部完成 normalize + quantize
                input_native_attrs_[j].type = RKNN_TENSOR_UINT8;
                input_mems_[i][j] =
                    rknn_create_mem(ctxs_[i], input_native_attrs_[j].size_with_stride);
                if (input_mems_[i][j] == nullptr) {
                    SPDLOG_ERROR("RKNN 分配输入内存失败: ctx={} input={}", i, j);
                    return false;
                }
                const int ret = rknn_set_io_mem(ctxs_[i], input_mems_[i][j],
                                                &input_native_attrs_[j]);
                if (ret < 0) {
                    SPDLOG_ERROR("RKNN 绑定输入内存失败: ret={}", ret);
                    return false;
                }
            }

            for (uint32_t j = 0; j < io_num_.n_output; ++j) {
                output_mems_[i][j] =
                    rknn_create_mem(ctxs_[i], output_native_attrs_[j].size_with_stride);
                if (output_mems_[i][j] == nullptr) {
                    SPDLOG_ERROR("RKNN 分配输出内存失败: ctx={} output={}", i, j);
                    return false;
                }
                const int ret = rknn_set_io_mem(ctxs_[i], output_mems_[i][j],
                                                &output_native_attrs_[j]);
                if (ret < 0) {
                    SPDLOG_ERROR("RKNN 绑定输出内存失败: ret={}", ret);
                    return false;
                }
            }
        }

        // 预分配后处理输出缓冲（避免每帧 malloc/free）
        output_buffers_.resize(io_num_.n_output);
        for (uint32_t i = 0; i < io_num_.n_output; ++i) {
            output_buffers_[i].resize(output_native_attrs_[i].n_elems);
        }
        return true;
    }

    /// 释放全部 RKNN 资源（幂等）。
    void ReleaseAll() noexcept {
        const int ctx_count = kContextCount;
        for (int i = 0; i < ctx_count; ++i) {
            if (static_cast<std::size_t>(i) < input_mems_.size()) {
                for (auto* mem : input_mems_[i]) {
                    if (mem != nullptr) {
                        rknn_destroy_mem(ctxs_[i], mem);
                    }
                }
            }
            if (static_cast<std::size_t>(i) < output_mems_.size()) {
                for (auto* mem : output_mems_[i]) {
                    if (mem != nullptr) {
                        rknn_destroy_mem(ctxs_[i], mem);
                    }
                }
            }
            if (ctx_created_[i]) {
                rknn_destroy(ctxs_[i]);
                ctx_created_[i] = false;
            }
        }
        input_mems_.clear();
        output_mems_.clear();
        output_buffers_.clear();
        loaded = false;
    }

    /// NV12 → RGB letterbox 写入模型输入内存（RGA 硬件加速）。
    /// @return 0 成功；-1 参数非法或 RGA 失败
    // 先对完整原图等比缩放，再把缩放结果复制到填充值为 114 的模型输入画布
    // （支持矩形输入），letterbox 参数同时保存给后处理做坐标逆变换。
    // 子阶段耗时通过 timing 返回，由 DetectFrame 统一记录（仅成功预处理才记录）。
    int Nv12LetterboxToRgb(const uint8_t* src, int src_w, int src_h, int src_wstride,
                           int target_w, int target_h, uint8_t* dst_rgb,
                           LetterBox* letterbox, PreprocessStageTiming* timing,
                           uint8_t fill_color = 114) {
        last_preprocess_error_.clear();
        if (src == nullptr || dst_rgb == nullptr || target_w <= 0 ||
            target_h <= 0 || letterbox == nullptr || timing == nullptr) {
            last_preprocess_error_ = "输入指针或尺寸非法";
            return -1;
        }
        *timing = PreprocessStageTiming{};
        const int wstride = src_wstride > 0 ? src_wstride : src_w;
        // im2d.hpp 六参数重载顺序是 width/height/format/wstride/hstride。
        // 旧代码把 format 放在最后，导致 RGA 将 height 当成 wstride，报
        // "wstride=720 < width=1280"。
        rga_buffer_t src_buf = wrapbuffer_virtualaddr(
            const_cast<uint8_t*>(src), src_w, src_h, RK_FORMAT_YCbCr_420_SP,
            wstride, src_h);

        // 源已是目标尺寸：RGA 完成 NV12→RGB 色彩转换
        if (src_w == target_w && src_h == target_h) {
            rga_buffer_t dst_buf = wrapbuffer_virtualaddr(
                dst_rgb, target_w, target_h, RK_FORMAT_RGB_888);
            const std::int64_t rga_start_us = MonotonicUs();
            const IM_STATUS status =
                imcvtcolor(src_buf, dst_buf, RK_FORMAT_YCbCr_420_SP, RK_FORMAT_RGB_888);
            if (status != IM_STATUS_SUCCESS) {
                last_preprocess_error_ = imStrError(status);
                return -1;
            }
            timing->rga_resize_color_ms =
                static_cast<double>(MonotonicUs() - rga_start_us) / 1000.0;
            letterbox->scale = 1.f;
            letterbox->x_pad = 0;
            letterbox->y_pad = 0;
            return 0;
        }

        // 与通过验证的 Python 参考实现一致：round 后等比缩放，再居中填充 114。
        const float scale = std::min(static_cast<float>(target_w) / src_w,
                                     static_cast<float>(target_h) / src_h);
        const int new_width = static_cast<int>(std::lround(src_w * scale));
        const int new_height = static_cast<int>(std::lround(src_h * scale));
        const int pad_left = (target_w - new_width) / 2;
        const int pad_top = (target_h - new_height) / 2;

        // RGA 输出先写入连续的缩放 RGB 缓冲，再逐行放入带目标 stride 的
        // letterbox 画布；不能把画布内部地址包装成紧凑 new_width stride，
        // 否则第二行起会写错位置。
        resized_rgb_buffer_.resize(static_cast<std::size_t>(new_width) *
                                   new_height * 3);
        rga_buffer_t resized_buf = wrapbuffer_virtualaddr(
            resized_rgb_buffer_.data(), new_width, new_height, RK_FORMAT_RGB_888);
        const std::int64_t rga_start_us = MonotonicUs();
        const IM_STATUS status = imresize(src_buf, resized_buf, scale, scale,
                                          INTER_LINEAR);
        if (status != IM_STATUS_SUCCESS) {
            last_preprocess_error_ = imStrError(status);
            return -1;
        }
        timing->rga_resize_color_ms =
            static_cast<double>(MonotonicUs() - rga_start_us) / 1000.0;

        const std::int64_t letterbox_start_us = MonotonicUs();
        const std::size_t src_row_bytes = static_cast<std::size_t>(new_width) * 3;
        const std::size_t dst_row_bytes = static_cast<std::size_t>(target_w) * 3;
        const int pad_right = target_w - new_width - pad_left;
        const int pad_bottom = target_h - new_height - pad_top;
        // 只填充 letterbox 边框，不再每帧 memset 整个模型输入画布；
        // 内容区域随后由缩放结果完整覆盖（边框为 114）。
        if (pad_top > 0) {
            std::memset(dst_rgb, fill_color,
                        static_cast<std::size_t>(pad_top) * dst_row_bytes);
        }
        if (pad_bottom > 0) {
            std::memset(dst_rgb +
                            static_cast<std::size_t>(pad_top + new_height) *
                                dst_row_bytes,
                        fill_color,
                        static_cast<std::size_t>(pad_bottom) * dst_row_bytes);
        }
        if (pad_left > 0 || pad_right > 0) {
            for (int row = 0; row < new_height; ++row) {
                std::uint8_t* row_dst =
                    dst_rgb +
                    static_cast<std::size_t>(pad_top + row) * dst_row_bytes;
                if (pad_left > 0) {
                    std::memset(row_dst, fill_color,
                                static_cast<std::size_t>(pad_left) * 3);
                }
                if (pad_right > 0) {
                    std::memset(row_dst +
                                    static_cast<std::size_t>(pad_left + new_width) * 3,
                                fill_color,
                                static_cast<std::size_t>(pad_right) * 3);
                }
            }
        }
        if (pad_left == 0 && pad_right == 0) {
            // 典型 16:9 源（如 1280x720→640x384）：缩放行宽与画布一致，
            // 内容区连续，整块 memcpy 代替逐行复制。
            std::memcpy(dst_rgb +
                            static_cast<std::size_t>(pad_top) * dst_row_bytes,
                        resized_rgb_buffer_.data(),
                        static_cast<std::size_t>(new_height) * dst_row_bytes);
        } else {
            for (int row = 0; row < new_height; ++row) {
                std::memcpy(
                    dst_rgb +
                        (static_cast<std::size_t>(pad_top + row) * dst_row_bytes +
                         static_cast<std::size_t>(pad_left) * 3),
                    resized_rgb_buffer_.data() +
                        static_cast<std::size_t>(row) * src_row_bytes,
                    src_row_bytes);
            }
        }
        timing->letterbox_copy_ms =
            static_cast<double>(MonotonicUs() - letterbox_start_us) / 1000.0;
        letterbox->scale = scale;
        letterbox->x_pad = pad_left;
        letterbox->y_pad = pad_top;
        last_preprocess_error_.clear();
        return 0;
    }

    /// 对一帧执行完整推理流程。
    // 检测线程调用本函数；不在这里打印逐帧成功日志，错误按累计次数节流。
    DetectionBackendResult DetectFrame(const video::FrameHandle& frame) {
        DetectionBackendResult result;
        if (!loaded) {
            return result;
        }
        const auto& info = frame.Info();
        if (info.format != video::PixelFormat::kYuv420SpNv12 ||
            frame.Data() == nullptr) {
            const uint64_t errors = error_count.fetch_add(1) + 1;
            if (ShouldLogThrottled(errors)) {
                SPDLOG_WARN("RKNN 后端收到非 NV12 或空帧，跳过，累计 {}", errors);
            }
            return result;
        }
        const int width = static_cast<int>(info.width);
        const int height = static_cast<int>(info.height);
        const int hor_stride = static_cast<int>(info.hor_stride);

        // 对完整原图做 letterbox，与已通过验证的 Python 参考代码一致；不再先
        // 居中裁成正方形，避免丢失 16:9 画面左右区域。模型输入支持矩形
        // （画布/缩放/pad 按宽高分别计算，后处理步长按轴分离）。
        LetterBox letterbox;
        PreprocessStageTiming preprocess_timing;
        const std::int64_t preprocess_start_us = MonotonicUs();
        const int ret = Nv12LetterboxToRgb(
            reinterpret_cast<const uint8_t*>(frame.Data()), width, height, hor_stride,
            model_width_, model_height_,
            static_cast<uint8_t*>(input_mems_[0][0]->virt_addr), &letterbox,
            &preprocess_timing);
        if (ret != 0) {
            const uint64_t errors = error_count.fetch_add(1) + 1;
            if (ShouldLogThrottled(errors)) {
                SPDLOG_ERROR("RKNN 预处理失败: {}，累计 {}",
                             last_preprocess_error_.empty() ? "未知 RGA 错误"
                                                            : last_preprocess_error_,
                             errors);
            }
            return result;
        }
        if (collect_detailed_latency) {
            // 先封口 Y1 总耗时，再写入 Y1/Y1R/Y1C，统计写入不计入 Y1。
            const double preprocess_total_ms =
                static_cast<double>(MonotonicUs() - preprocess_start_us) / 1000.0;
            preprocess_total_latency.Add(preprocess_total_ms);
            rga_resize_color_latency.Add(preprocess_timing.rga_resize_color_ms);
            letterbox_copy_latency.Add(preprocess_timing.letterbox_copy_ms);
        }

        // NPU同步推理；组合核心模式由当前单上下文的core mask控制。
        const std::int64_t npu_start_us = MonotonicUs();
        const int run_ret = rknn_run(ctxs_[0], nullptr);
        if (run_ret != RKNN_SUCC) {
            const uint64_t errors = error_count.fetch_add(1) + 1;
            if (ShouldLogThrottled(errors)) {
                SPDLOG_ERROR("RKNN 推理失败: ret={}，累计 {}", run_ret, errors);
            }
            return result;
        }
        const double npu_wall_ms =
            static_cast<double>(MonotonicUs() - npu_start_us) / 1000.0;
        if (collect_detailed_latency) {
            npu_run_latency.Add(npu_wall_ms);
        }

        // 官方RKNNRT 2.3.2允许在rknn_run后查询模型内部执行时间。
        // 该查询仅由探针显式启用，正式程序默认关闭，避免热路径增加诊断调用。
        ++successful_run_count;
        if (collect_npu_internal_perf && npu_perf_query_available) {
            rknn_perf_run perf_run{};
            const std::int64_t query_start_us = MonotonicUs();
            const int query_ret = rknn_query(ctxs_[0], RKNN_QUERY_PERF_RUN,
                                             &perf_run, sizeof(perf_run));
            const double query_ms =
                static_cast<double>(MonotonicUs() - query_start_us) / 1000.0;
            if (query_ret == RKNN_SUCC && perf_run.run_duration >= 0) {
                const double internal_ms =
                    static_cast<double>(perf_run.run_duration) / 1000.0;
                npu_internal_run_latency.Add(internal_ms);
                // 内部耗时由 RKNN 驱动的时钟统计，墙钟与它存在微小测量差；
                // 负值钳到 0 再记录，避免被 LatencyStatistics 静默丢弃导致样本数不一致。
                npu_wall_overhead_latency.Add(std::max(0.0, npu_wall_ms - internal_ms));
                npu_perf_query_latency.Add(query_ms);
            } else {
                npu_perf_query_available = false;
                SPDLOG_WARN("RKNN内部性能查询不可用: ret={} duration_us={}，本次运行后不再查询",
                            query_ret, perf_run.run_duration);
            }
        }

        if (collect_npu_perf_detail && !npu_perf_detail_reported &&
            successful_run_count >= 100) {
            npu_perf_detail_reported = true;
            rknn_perf_detail perf_detail{};
            const int detail_ret = rknn_query(ctxs_[0], RKNN_QUERY_PERF_DETAIL,
                                              &perf_detail, sizeof(perf_detail));
            if (detail_ret == RKNN_SUCC && perf_detail.perf_data != nullptr &&
                perf_detail.data_len > 0) {
                SPDLOG_INFO("RKNN逐层性能报告（第{}次推理后，单位见报告）:\n{}",
                            successful_run_count,
                            std::string(perf_detail.perf_data,
                                        static_cast<std::size_t>(perf_detail.data_len)));
            } else {
                SPDLOG_WARN("RKNN逐层性能报告查询失败: ret={} data_len={}",
                            detail_ret, perf_detail.data_len);
            }
        }

        // 输出张量搬运（NC1HWC2 → NCHW，写入预分配缓冲）
        const std::int64_t output_layout_start_us = MonotonicUs();
        for (uint32_t i = 0; i < io_num_.n_output; ++i) {
            const int8_t* src = static_cast<int8_t*>(output_mems_[0][i]->virt_addr);
            int8_t* dst = output_buffers_[i].data();
            if (output_native_attrs_[i].fmt == RKNN_TENSOR_NC1HWC2) {
                const int logical_h = output_attrs_[i].n_dims == 3
                                          ? 1
                                          : static_cast<int>(output_attrs_[i].dims[2]);
                const int logical_w = output_attrs_[i].n_dims == 3
                                          ? static_cast<int>(output_attrs_[i].dims[2])
                                          : static_cast<int>(output_attrs_[i].dims[3]);
                ConvertNc1hwc2ToNchw(
                    src, dst, output_native_attrs_[i],
                    static_cast<int>(output_attrs_[i].dims[1]), logical_h, logical_w);
            } else {
                std::memcpy(dst, src, output_native_attrs_[i].n_elems);
            }
        }
        if (collect_detailed_latency) {
            output_layout_latency.Add(
                static_cast<double>(MonotonicUs() - output_layout_start_us) / 1000.0);
        }

        const std::int64_t postprocess_start_us = MonotonicUs();
        std::vector<YoloDetection> detections;
        if (output_mode_ == OutputMode::kNormalizedXywh) {
            NormalizedXywhTensor tensor;
            tensor.data = output_buffers_[0].data();
            tensor.zp = output_attrs_[0].zp;
            tensor.scale = output_attrs_[0].scale;
            tensor.channels = 5;
            tensor.candidate_count = single_output_candidates_;
            (void)PostProcessNormalizedXywh(
                tensor, model_width_, model_height_, conf_threshold, nms_threshold,
                0, letterbox, &detections);
        } else {
            std::vector<BranchOutput> branches;
            branches.reserve(3);
            for (int i = 0; i < 3; ++i) {
                const int box_idx = i * outputs_per_branch_;
                const int score_idx = box_idx + 1;
                if (score_idx >= static_cast<int>(io_num_.n_output)) {
                    break;
                }
                BranchOutput branch;
                branch.box = MakeTensor(output_buffers_[box_idx].data(),
                                        output_attrs_[box_idx]);
                branch.score = MakeTensor(output_buffers_[score_idx].data(),
                                          output_attrs_[score_idx]);
                if (outputs_per_branch_ == 3 &&
                    box_idx + 2 < static_cast<int>(io_num_.n_output)) {
                    branch.score_sum = MakeTensor(output_buffers_[box_idx + 2].data(),
                                                  output_attrs_[box_idx + 2]);
                }
                branches.push_back(std::move(branch));
            }
            (void)PostProcess(branches, model_width_, model_height_, conf_threshold,
                              nms_threshold, num_classes_, letterbox, &detections);
        }
        // Y4 只统计后处理解码/NMS 本身；下方结果转换（YoloDetection→BackendDetection）
        // 仍包含在总耗时内，但不计入 Y4，避免“阈值过滤+NMS”口径被放大。
        if (collect_detailed_latency) {
            postprocess_latency.Add(
                static_cast<double>(MonotonicUs() - postprocess_start_us) / 1000.0);
        }

        // 后处理已撤销完整原图的 letterbox，直接限制到原图范围并过滤退化框。
        result.detections.reserve(detections.size());
        for (const auto& d : detections) {
            BackendDetection bd;
            bd.class_id = d.class_id;
            bd.confidence = d.confidence;
            bd.x1 = ClampF(d.x1, 0.f, static_cast<float>(width));
            bd.y1 = ClampF(d.y1, 0.f, static_cast<float>(height));
            bd.x2 = ClampF(d.x2, 0.f, static_cast<float>(width));
            bd.y2 = ClampF(d.y2, 0.f, static_cast<float>(height));
            if (bd.x2 > bd.x1 && bd.y2 > bd.y1) {
                result.detections.push_back(bd);
            }
        }
        result.success = true;
        return result;
    }
};

// 对外接口只管理 PIMPL 生命周期，RKNN 头文件和设备资源不泄漏到公共接口。
RknnDetectionBackend::RknnDetectionBackend(std::string model_path,
                                           float conf_threshold,
                                           float nms_threshold,
                                           std::string npu_core_mode,
                                           bool collect_npu_internal_perf,
                                           bool collect_npu_perf_detail,
                                           bool collect_detailed_latency)
    : impl_(std::make_unique<Impl>(std::move(model_path), conf_threshold,
                                   nms_threshold, std::move(npu_core_mode),
                                   collect_npu_internal_perf,
                                   collect_npu_perf_detail,
                                   collect_detailed_latency)) {}

RknnDetectionBackend::~RknnDetectionBackend() = default;

// 加载顺序：模型文件 → 单RKNN上下文/core mask → 张量属性 → 零拷贝内存。
// 中间任一步失败都调用 ReleaseAll，保证部分初始化不会泄漏设备资源。
bool RknnDetectionBackend::Load() {
    if (impl_->loaded) {
        return true;
    }

    std::vector<uint8_t> model_data;
    if (!ReadModelFile(impl_->model_path, &model_data)) {
        SPDLOG_ERROR("RKNN 模型文件不可读: {}", impl_->model_path);
        return false;
    }

    // 初始化RKNN上下文：生产使用SRAM；逐层报告仅由探针显式开启，
    // 官方说明COLLECT_PERF会降低帧率，不得常驻正式链路。
    std::uint32_t init_flags = RKNN_FLAG_ENABLE_SRAM;
    if (impl_->collect_npu_perf_detail) {
        init_flags |= RKNN_FLAG_COLLECT_PERF_MASK;
    }
    int ret = rknn_init(&impl_->ctxs_[0], model_data.data(), model_data.size(),
                        init_flags, nullptr);
    if (ret < 0) {
        SPDLOG_ERROR("RKNN 初始化失败: ret={}，模型={}", ret, impl_->model_path);
        return false;
    }
    impl_->ctx_created_[0] = true;

    ret = rknn_set_core_mask(impl_->ctxs_[0], impl_->npu_core_mask);
    if (ret != RKNN_SUCC) {
        SPDLOG_ERROR("RKNN设置NPU核心模式失败: mode={} ret={}",
                     impl_->npu_core_mode, ret);
        impl_->ReleaseAll();
        return false;
    }

    if (!impl_->QueryModelInfo()) {
        impl_->ReleaseAll();
        return false;
    }
    if (!impl_->InitializeMems()) {
        impl_->ReleaseAll();
        return false;
    }

    impl_->loaded = true;
    SPDLOG_INFO("RKNN 后端加载成功: 模型={} 输入={}x{} NPU核心={} 上下文数=1 输出模式={}",
                impl_->model_path, impl_->model_width_, impl_->model_height_,
                impl_->npu_core_mode,
                impl_->output_mode_ == Impl::OutputMode::kNormalizedXywh
                    ? "单输出归一化xywh"
                    : "多分支");
    return true;
}

void RknnDetectionBackend::Unload() noexcept {
    if (impl_ != nullptr) {
        impl_->ReleaseAll();
    }
}

bool RknnDetectionBackend::IsLoaded() const {
    return impl_->loaded;
}

DetectionBackendResult RknnDetectionBackend::Detect(
    const video::FrameHandle& frame) {
    return impl_->DetectFrame(frame);
}

DetectionBackendLatencySnapshot RknnDetectionBackend::LatencySnapshot() const {
    DetectionBackendLatencySnapshot snapshot;
    snapshot.preprocess_total = impl_->preprocess_total_latency.Snapshot();
    snapshot.rga_resize_color = impl_->rga_resize_color_latency.Snapshot();
    snapshot.letterbox_copy = impl_->letterbox_copy_latency.Snapshot();
    snapshot.npu_run = impl_->npu_run_latency.Snapshot();
    snapshot.npu_internal_run = impl_->npu_internal_run_latency.Snapshot();
    snapshot.npu_wall_overhead = impl_->npu_wall_overhead_latency.Snapshot();
    snapshot.npu_perf_query = impl_->npu_perf_query_latency.Snapshot();
    snapshot.output_layout = impl_->output_layout_latency.Snapshot();
    snapshot.postprocess = impl_->postprocess_latency.Snapshot();
    return snapshot;
}

}  // namespace drone::perception
