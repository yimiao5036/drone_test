# NPU 性能分析探针使用方法

> 适用对象：在香橙派（RK3588）上分析 YOLO/RKNN 推理耗时、定位"单次推理慢"原因的维护者。
> 本文只描述 NPU 相关的探针用法与判读；视频链路其他阶段（解码、叠加、编码）的完整指标定义见
> [视频链路延迟探针文档](video_latency_probe.md)。

## 1. 功能职责

`video_latency_probe` 内置四级 NPU 计时与一次逐层性能报告，用于回答两个问题：

1. 单次推理的时间到底花在哪里（RGA 预处理、NPU 执行、输出搬运、后处理）；
2. `rknn_run` 墙钟时间里有多少是 NPU 模型内部执行，有多少是提交/调度开销。

**边界**：探针测量的是时间，不是 OS 级利用率。代码中没有读取
`/sys/kernel/debug/rknpu/load` 等驱动利用率接口的功能；板端工具显示的每核百分比
需要按本文第 5 节的方法与探针计时对照判读，不能直接等同推理速度。

## 2. 使用前提

- 香橙派 ARM64 原生构建（`DRONE_HAVE_RKNN=ON`，默认开），需已安装 RKNN runtime
  与 librga；
- **先停止正式 `drone_control`**，探针独占摄像头、NPU 和 RTSP 推流地址，两者不可同时运行；
- 建议运行时长 ≥120 秒：前 10～20 秒为解码器/NPU/编码器预热，不应用于结论；
- NPU 细分（Y 系列）使用最近最多 256 个样本的滑动窗口，约等于 25 FPS 下 10 秒，
  不能把结束窗口当作全程平均。

## 3. 使用方法

### 3.1 基线：YOLO 阶段细分（默认输出，无需额外参数）

```bash
cmake -S . -B build && cmake --build build -j$(nproc)
./build/video_latency_probe --duration 120 --interval 10
```

每次报告包含 YOLO 后端细分：

| 编号 | 含义 |
|---|---|
| Y1 | 预处理总耗时（含 Y1R/Y1C 及缓冲准备） |
| Y1R | RGA 缩放+颜色转换 |
| Y1C | CPU letterbox 填充+复制（只填充边框，内容区逐行或连续复制） |
| Y2W | `rknn_run` 墙钟 |
| Y3 | 输出布局转换（NC1HWC2→NCHW） |
| Y4 | 阈值过滤+NMS（不含结果转换） |

### 3.2 NPU 内部执行时间：`--rknn-perf-run`

```bash
./build/video_latency_probe --duration 120 --interval 10 \
    --yolo-queue 1 --npu-core auto --rknn-perf-run
```

启用后新增三项（对应配置字段 `yolo.collect_npu_internal_perf`，正式程序保持 `false`）：

| 编号 | 含义 |
|---|---|
| Y2N | `RKNN_QUERY_PERF_RUN` 报告的模型内部执行时间 |
| Y2O | Y2W − Y2N，即提交/调度/runtime 开销 |
| Y2Q | 查询调用本身的开销 |

板端 runtime 不支持当前零拷贝模式下查询时，只打印一次 WARN 并停止后续查询，
不影响推理。

Y 系列只记录成功推理帧（RGA 预处理或 `rknn_run` 失败不进入耗时分布，错误计数
仍由后端累计）；`Y1` 在预处理总耗时封口后才写 `Y1R/Y1C`；`Y2O` 为墙钟减内部，
两个时钟的微小负差按 0 钳制后记录，避免样本数少于 `Y2W/Y2N`。

### 3.3 逐层 OP 报告：`--rknn-perf-detail`

```bash
./build/video_latency_probe --duration 20 --interval 10 \
    --yolo-queue 1 --npu-core auto --rknn-perf-detail
```

以 `RKNN_FLAG_COLLECT_PERF_MASK` 初始化，第 100 次成功推理后在日志中打印一次
`RKNN_QUERY_PERF_DETAIL` 原始报告（每个 OP 的耗时、次数、核心分配 WorkLoad）。
**官方明确说明逐层采集会降低帧率**：报告中的绝对时间不能当生产基线，
只看各 OP 占比和落在哪个核心。对应配置字段 `yolo.collect_npu_perf_detail`，
正式程序保持 `false`。

### 3.4 NPU 核心掩码 A/B：`--npu-core`

```bash
./build/video_latency_probe --duration 120 --interval 10 --yolo-queue 1 --npu-core auto
./build/video_latency_probe --duration 120 --interval 10 --yolo-queue 1 --npu-core all
./build/video_latency_probe --duration 120 --interval 10 --yolo-queue 1 --npu-core core012
```

支持 `auto/core0/core01/core012/all`（对应配置字段 `yolo.npu_core_mode`，生产为
`auto`）。每次运行仍是单上下文同步 `rknn_run`；`core012` 表示该次模型运行使用组合
核心，不是三个请求并行。

**当前模型板端实测（2026-12-31，`yolo26n-drone-v13` 384×640，30 FPS 输入，两轮各45s 交替 A/B）**：

| 模式 | 05 平均 | 05 P95 | 05 P99 | 05 最大 |
|---|---|---|---|---|
| `auto` | 16.19 / 15.92 ms | 19.97 / 18.96 ms | 22.45 / 20.08 ms | 24.87 / 24.84 ms |
| `all` | 18.57 / 18.41 ms | 27.15 / 26.97 ms | 29.99 / 30.19 ms | 40.07 / 35.28 ms |

同轮 `core01/core012` 各 60s 的 `05` 平均约 18.7~18.9ms、P95 约 27.5ms；`Y2W` 与
`Y2N` 几乎相同，差值说明差异发生在 NPU 执行本身，而非 host 调度。当前小模型下
`auto` 的平均延迟和长尾均优于多核组合，因此生产默认改为 `auto`；换模型后需重新
A/B（同轮关注输入 FPS 是否一致，摄像头会因光照掉帧）。

### 3.5 候选模型对比：`--yolo-model`

```bash
./build/video_latency_probe --duration 120 --interval 10 \
    --yolo-model ./models/candidates/model.rknn --yolo-queue 1 --npu-core auto
```

相对路径按探针启动时的当前目录解析；模型不存在时启动前直接拒绝，不修改生产 JSON。

## 4. 判读指南

### 4.1 "每核利用率只有 30~50%，但单次推理很慢"不矛盾

OS 工具显示的 NPU 利用率是**采样窗口内忙碌时间占比**，不是单次推理速度。
低利用率与长延迟同时成立，机制如下：

1. 当前模型（2026-12-31，`yolo26n-drone-v13` 384×640，`auto` +
   `--rknn-perf-detail`）：185 个 OP 中 176 个 NPU OP **全部为
   `WorkLoad=100%/0%/0%`**，即全部落在 Core0；单帧 OP 合计 16.16ms。
   `ConvClip` 占 46.9%、`Concat` 10.4%、`Transpose` 8.6%、`exSoftmax13` 8.0%、
   `exSDPAttention` 6.3%、`Add` 5.0%、`Split` 4.3%、`Conv` 4.0%、`Reshape` 2.0%；
   Conv 系（ConvClip+Conv+ConvAdd）约 51.9%，Attention 相关（Transpose/Softmax/
   SDPAttention/Reshape 等）约 26.9%。单次推理内部只有一个核心工作，其余核心空闲。
2. 该次逐层采集运行时 NPU 频率稳定 1GHz、npu 温度 29.6→33.3°C、系统 load
   0.00→0.56，没有降频；逐层采集本身会把 `Y2W` 抬到约 22.9ms，符合官方
   "采集降帧率"的说明，不能拿这个绝对值当生产基线。
3. YOLO 输入队列容量为 1，推理慢于采集时多余帧被丢弃，帧间隙 NPU 还有空闲，
   利用率不会到 100%。
4. 当前计算图全部在 Core0 串行执行，多核组合只能增加切分/同步开销：2026-12-31
   板端 A/B 中 `auto` 的 `05` 平均比 `all` 低约 2.5ms、P95 低约 8ms。**提高利用率
   和降低单次延迟是两件事**：前者靠喂更多帧（吞吐），后者要么靠减少串行 OP
   （改模型结构），要么选对核心调度（当前用 `auto`）。

### 4.2 "单次推理时间不断变长"的定位顺序

用 `--rknn-perf-run` 跑 120 秒以上，比较首尾几次报告：

| 现象 | 结论方向 | 下一步 |
|---|---|---|
| Y2N（内部）随时间涨 | NPU 执行本身变慢 | 查温度与 DDR 频率/带宽争抢（每帧约 41MB DDR 读写）；NPU 频率已验证不是主因（`rknpu_ondemand` 可保持 1GHz，锁 `performance` 无收益） |
| Y2N 平稳、Y2O 变大 | 变慢在提交/调度侧 | 查 CPU 线程争抢（解码、RGA、编码线程抢核） |
| 05（YOLO 总耗时）涨、Y2W 不涨 | 瓶颈不在 NPU | 看 Y1 预处理（RGA）与 Y3/Y4 CPU 后处理；历史实测 Y3+Y4 合计不足 0.3ms，优先怀疑 Y1 |
| 04（YOLO 输入队列）涨、05 不变 | 生产快于消费，排队变长 | 队列积压问题，不是单次推理变慢 |

想看哪个 OP 吃时间、落在哪个核，再补一次 `--rknn-perf-detail`（注意第 3.3 节
的降帧率警告）。

### 4.3 已有基线结论（不要重复消耗时间验证）

- 正常模式 Y2W 与 Y2N 各百分位仅差约 0.01ms，查询开销接近 0：约 24ms 几乎
  全部属于模型内部 NPU 执行，不是 CPU 调度或 runtime 阻塞；
- `rknn_run` 当前生产模型实测：`auto` 约 12.1~12.4ms（30 FPS 输入），`all` 约
  14.9~15.5ms；旧版 640×640 INT8 模型、25 FPS 下约 23~25ms，不能跨模型套用；
- governor 固定 1GHz 无收益，生产保持 `rknpu_ondemand`；
- 当前生产默认 `npu_core_mode=auto`（更换模型后用 `--npu-core auto/all` 重新 A/B）。
- 正常 30 FPS、`auto`、CPU 双目裁剪链路实测：`Y1R` 平均约 2.9ms（P95 约 3.7ms、
  P99 约 5.3ms），`Y1C` 平均约 0.18ms；同期 MJPEG 硬件解码 `D2` 平均约 4.7ms、
  RGA DMA-BUF 转存 `D4R` 平均约 3.4ms，`02` 解码+转存合计约 8ms（30 FPS 预算
  33ms 内）。`Y1R` 与 `D4R` 并发共享 RGA 硬件/DDR，约 3ms 属于当前链路正常量级，
  不是 RGA 独立峰值。

## 5. 板端系统级观察（代码外手段）

以下内容代码不做采集，需要在香橙派上手动观察，与探针报告同时间段记录：

- NPU 频率与 governor：板端支持 300MHz~1GHz，
  `rknpu_ondemand/userspace/powersave/performance/simple_ondemand`；
- NPU 温度与 SoC 整体温度（判断是否热降频）；
- DDR 频率与带宽争抢（解码、RGA 转存、编码与 NPU 共享内存带宽）；
- 驱动每核负载读数（仅作忙碌占比参考，判读方法见 4.1）。

## 6. 注意事项

- 探针强制 `prefer_rga_dma_transfer=true`、`slow_frame_threshold_ms=10ms`，
  并跳过前 100 帧预热；
- `--rknn-perf-run` / `--rknn-perf-detail` 只用于探针；正式程序两个配置字段
  必须保持 `false`，不在热路径增加诊断调用；
- 启动阶段约 50 个 H.265 访问单元无法解码并伴随 `invalid pps id 0`，
  属于进程在 GOP 中途接入码流、等待随机访问帧的已知现象，不影响稳态统计；
- 退出阶段 `mpp_mem_pool_put invalid mem pool ptr` 告警为独立 MPP 释放问题，
  与 NPU 无关。

## 7. 相关文档

- [视频链路延迟探针文档](video_latency_probe.md)：探针全部指标定义与通用用法；
- [模型导出与转换说明](../../yolo_pt/模型导出与转换说明.md)：候选模型来源。
