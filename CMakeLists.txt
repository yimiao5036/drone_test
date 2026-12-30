cmake_minimum_required(VERSION 3.16)

project(drone_control_system VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---- 可选验证构建开关（全部默认 OFF，不影响常规/板端构建） ----
option(DRONE_ENABLE_ASAN_UBSAN
       "启用 AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
option(DRONE_ENABLE_TSAN
       "启用 ThreadSanitizer（与 DRONE_ENABLE_ASAN_UBSAN 互斥）" OFF)
option(DRONE_ENABLE_COVERAGE
       "为项目自身静态库启用 gcov/lcov 覆盖率插桩" OFF)
if(DRONE_ENABLE_ASAN_UBSAN AND DRONE_ENABLE_TSAN)
    message(FATAL_ERROR "DRONE_ENABLE_ASAN_UBSAN 与 DRONE_ENABLE_TSAN 不能同时开启")
endif()
if(NOT MSVC)
    if(DRONE_ENABLE_ASAN_UBSAN)
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
        add_link_options(-fsanitize=address,undefined)
        message(STATUS "验证开关: ASan + UBSan 已启用")
    elseif(DRONE_ENABLE_TSAN)
        add_compile_options(-fsanitize=thread -fno-omit-frame-pointer -g)
        add_link_options(-fsanitize=thread)
        message(STATUS "验证开关: TSan 已启用")
    endif()
endif()

add_library(drone_common INTERFACE)
target_include_directories(drone_common INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/nlohmann>)
target_compile_features(drone_common INTERFACE cxx_std_17)

# ---- 第三方库：spdlog（异步日志） ----
set(SPDLOG_BUILD_EXAMPLE OFF CACHE BOOL "" FORCE)
set(SPDLOG_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SPDLOG_BUILD_SHARED OFF CACHE BOOL "" FORCE)
set(SPDLOG_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/spdlog)

# FFmpeg（RTSP 拉流与 H.264/H.265 解码；香橙派需安装 ffmpeg-rockchip 开发包）
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFMPEG REQUIRED IMPORTED_TARGET libavformat libavcodec libavutil libswscale)

# RGA DMA-BUF转存（香橙派默认开启，开发机默认关闭）。视频解码和RKNN预处理共用librga。
set(DRONE_HAVE_RGA_DMA_DEFAULT OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    set(DRONE_HAVE_RGA_DMA_DEFAULT ON)
endif()
option(DRONE_HAVE_RGA_DMA "启用RGA DMA-BUF到NV12内存池硬件复制"
       ${DRONE_HAVE_RGA_DMA_DEFAULT})
set(DRONE_RGA_DIR "/usr/include" CACHE PATH "RGA头文件父目录（其下包含rga/im2d.hpp）")
if(DRONE_HAVE_RGA_DMA)
    find_library(DRONE_RGA_LIBRARY NAMES rga)
    if(NOT DRONE_RGA_LIBRARY)
        message(FATAL_ERROR "DRONE_HAVE_RGA_DMA=ON但未找到librga.so")
    endif()
endif()
message(STATUS "RGA DMA-BUF转存: ${DRONE_HAVE_RGA_DMA}")

# ---- video 模块（帧句柄、内存池、摄像头接收、解码、叠加） ----
add_library(drone_video STATIC
    src/video/video_frame_pool.cpp
    src/video/drm_nv12_transfer.cpp
    src/video/camera_receiver.cpp
    src/video/camera_receiver_stub.cpp
    src/video/uvc_camera_receiver.cpp
    src/video/video_decoder.cpp
    src/video/video_decoder_stub.cpp
    src/video/stereo_frame_splitter.cpp
    src/video/frame_compositor.cpp)
target_include_directories(drone_video PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_video PUBLIC cxx_std_17)
# 关键路径日志使用 spdlog；FFmpeg 依赖仅实现内部使用（PIMPL 不泄漏到头文件）
target_link_libraries(drone_video PRIVATE spdlog::spdlog PkgConfig::FFMPEG)
if(DRONE_HAVE_RGA_DMA)
    target_compile_definitions(drone_video PRIVATE DRONE_HAVE_RGA_DMA=1)
    target_include_directories(drone_video PRIVATE ${DRONE_RGA_DIR})
    target_link_libraries(drone_video PRIVATE ${DRONE_RGA_LIBRARY})
endif()

# ---- video_transmission 模块（图传发送接口 + 编码后端） ----
add_library(drone_video_transmission STATIC
    src/video_transmission/video_sender.cpp
    src/video_transmission/video_encoder.cpp)
target_include_directories(drone_video_transmission PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_video_transmission PUBLIC cxx_std_17)
# 编码后端内部使用 FFmpeg（PIMPL 不泄漏到头文件），故链接到 drone_perception 同级
# 此处链接 FFMPEG 到 transmission（编码器内部用），头文件不依赖 FFmpeg。
target_link_libraries(drone_video_transmission PRIVATE spdlog::spdlog)
# 编码后端内部使用 FFmpeg（PIMPL 不泄漏到头文件）。静态库符号需在最终链接传播，
# 故 FFMPEG 设为 PUBLIC，使下游可执行文件（测试/主程序）能解析编码器符号。
target_link_libraries(drone_video_transmission PUBLIC PkgConfig::FFMPEG)

# ---- perception 模块（YOLO、光流、激光雷达、融合、目标估计接口） ----
# RKNN 推理后端（香橙派专用）：ARM64 原生构建默认开启，x86_64 开发机构建默认关闭。
# 已有 build/CMakeCache.txt 会保留旧值；需重新选择时使用
# cmake -S . -B build -U DRONE_HAVE_RKNN，或显式传入 -DDRONE_HAVE_RKNN=ON/OFF。
set(DRONE_HAVE_RKNN_DEFAULT OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    set(DRONE_HAVE_RKNN_DEFAULT ON)
endif()
option(DRONE_HAVE_RKNN "启用 RKNN 推理后端（需香橙派 RKNN runtime 与 RGA）"
       ${DRONE_HAVE_RKNN_DEFAULT})
message(STATUS "RKNN 推理后端: ${DRONE_HAVE_RKNN}（目标架构=${CMAKE_SYSTEM_PROCESSOR}）")
set(DRONE_RKNN_API_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/rknn/include" CACHE PATH "RKNN API 头文件目录（含 rknn_api.h）")

set(PERCEPTION_SOURCES
    src/perception/yolo_detector.cpp
    src/perception/yolo_detector_stub.cpp
    src/perception/yolo_postprocess.cpp
    src/perception/optical_flow_estimator.cpp
    src/perception/laser_range_finder.cpp
    src/perception/perception_fusion.cpp
    src/perception/geodetic_converter.cpp
    src/perception/visual_ned_converter.cpp
    src/perception/linear_target_kalman_filter.cpp
    src/perception/target_estimator.cpp
    src/perception/stereo_ranger_core.cpp
    src/perception/stereo_ranger.cpp
    src/perception/hungarian.cpp
    src/perception/kalman_filter7.cpp
    src/perception/ocsort.cpp
    src/perception/lock_state_machine.cpp
    src/perception/yolo_observation_adapter.cpp
    src/perception/ocsort_session.cpp
    src/perception/visual_target_monitor.cpp
    src/perception/primary_target_range_binder.cpp)
if(DRONE_HAVE_RKNN)
    find_library(DRONE_RKNN_LIBRARY NAMES rknnrt)
    if(NOT DRONE_RKNN_LIBRARY)
        message(FATAL_ERROR "DRONE_HAVE_RKNN=ON 但未找到 librknnrt.so（香橙派需安装 RKNN runtime）")
    endif()
    if(NOT DRONE_RGA_LIBRARY)
        find_library(DRONE_RGA_LIBRARY NAMES rga)
        if(NOT DRONE_RGA_LIBRARY)
            message(FATAL_ERROR "DRONE_HAVE_RKNN=ON 但未找到 librga.so（香橙派需安装 librga）")
        endif()
    endif()
    list(APPEND PERCEPTION_SOURCES src/perception/rknn_detection_backend.cpp)
endif()

add_library(drone_perception STATIC ${PERCEPTION_SOURCES})
target_include_directories(drone_perception PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_perception PUBLIC cxx_std_17)
target_link_libraries(drone_perception PRIVATE spdlog::spdlog)
if(DRONE_HAVE_RKNN)
    target_compile_definitions(drone_perception PRIVATE DRONE_HAVE_RKNN=1)
    target_include_directories(drone_perception PRIVATE
        ${DRONE_RKNN_API_DIR} ${DRONE_RGA_DIR})
    target_link_libraries(drone_perception PRIVATE
        ${DRONE_RKNN_LIBRARY} ${DRONE_RGA_LIBRARY})
endif()

# ---- communication 模块（串口封装、PX4/地面站链路接口） ----
add_library(drone_communication STATIC
    src/communication/serial_port.cpp
    src/communication/communication_transport.cpp
    src/communication/mavlink_handler.cpp
    src/communication/px4_link.cpp
    src/communication/ground_station_link.cpp)
target_include_directories(drone_communication PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
# MAVLink 为生成的第三方 C 头文件，按 SYSTEM 传播以屏蔽其 packed/匿名结构体警告；
# 项目自身代码仍保持 -Wall -Wextra -Wpedantic。
target_include_directories(drone_communication SYSTEM PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/c_library_v2-master>)
target_compile_features(drone_communication PUBLIC cxx_std_17)
target_link_libraries(drone_communication PRIVATE spdlog::spdlog)

# ---- state_machine 模块（任务状态机接口） ----
add_library(drone_state_machine STATIC
    src/state_machine/approach_guidance_coordinator.cpp
    src/state_machine/battery_guard.cpp
    src/state_machine/estimator_guard.cpp
    src/state_machine/estimator_recovery.cpp
    src/state_machine/fence_guard.cpp
    src/state_machine/gcs_net_fire.cpp
    src/state_machine/interception_device.cpp
    src/state_machine/landing_supervisor.cpp
    src/state_machine/manual_command_router.cpp
    src/state_machine/mission_assignment.cpp
    src/state_machine/mission_state_machine.cpp
    src/state_machine/preflight_gate.cpp
    src/state_machine/return_home_guidance.cpp
    src/state_machine/takeoff_supervisor.cpp
    src/state_machine/visual_handover_coordinator.cpp)
target_include_directories(drone_state_machine PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_state_machine PUBLIC cxx_std_17)
# control 模块：交接判据复用 PixelToAngle 视线角换算（Task 9 起还复用
# TrackingControlLaw）。config 模块：捕网执行器配置（Task 10 起复用
# ActuatorConfig；归一化量直接下发，PX4 负责 PWM 映射）。perception：返航
# Home 局部 NED 换算（GeodeticToLocalNed，S11~S14）。静态库依赖经 LINK_ONLY
# 传播给最终可执行文件。
target_link_libraries(drone_state_machine PRIVATE spdlog::spdlog drone_control_core
    drone_config drone_perception)

# ---- control 模块（飞行控制接口+视觉跟踪控制律；库名加 _core 避免与可执行 drone_control 冲突） ----
add_library(drone_control_core STATIC
    src/control/approach_speed_law.cpp
    src/control/fence_geometry.cpp
    src/control/flight_controller.cpp
    src/control/line_of_sight.cpp
    src/control/pid_controller.cpp
    src/control/relative_target_estimator.cpp
    src/control/return_speed_law.cpp
    src/control/tracking_config.cpp
    src/control/tracking_control_law.cpp
    src/control/visual_control_law.cpp)
target_include_directories(drone_control_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_control_core PUBLIC cxx_std_17)
target_link_libraries(drone_control_core PUBLIC drone_common PRIVATE spdlog::spdlog)

# ---- health 模块（健康管理接口） ----
add_library(drone_health STATIC
    src/health/health_manager.cpp)
target_include_directories(drone_health PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_health PUBLIC cxx_std_17)
target_link_libraries(drone_health PRIVATE spdlog::spdlog)

# ---- config 模块（正式主程序强类型配置） ----
add_library(drone_config STATIC
    src/config/config.cpp
    src/config/zone_store.cpp)
target_include_directories(drone_config PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_config PUBLIC cxx_std_17)
target_link_libraries(drone_config PUBLIC
    drone_common
    drone_communication
    drone_control_core
    drone_video
    drone_perception
    drone_video_transmission)
# 区域缓存（zone.json）读写需要日志（WARN/ERROR 定位缓存损坏）；config 主流程
# 仍然只抛异常不打印，日志仅来自 ZoneStore。
target_link_libraries(drone_config PRIVATE spdlog::spdlog)

# ---- application 模块（正式主程序组件所有权、Topic 接线与生命周期） ----
add_library(drone_application STATIC
    src/application/drone_application.cpp)
target_include_directories(drone_application PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(drone_application PUBLIC cxx_std_17)
target_link_libraries(drone_application PUBLIC
    drone_config
    drone_communication
    drone_control_core
    drone_video
    drone_perception
    drone_video_transmission
    drone_state_machine
    drone_health
    spdlog::spdlog)

if(DRONE_ENABLE_COVERAGE AND NOT MSVC)
    foreach(_cov_lib IN ITEMS
            drone_video
            drone_video_transmission
            drone_perception
            drone_communication
            drone_state_machine
            drone_control_core
            drone_health
            drone_config
            drone_application)
        target_compile_options(${_cov_lib} PRIVATE --coverage -O0 -g)
        target_link_options(${_cov_lib} PUBLIC --coverage)
    endforeach()
    message(STATUS "验证开关: gcov/lcov 覆盖率插桩已启用（仅项目源码）")
endif()

add_executable(drone_control
    main.cpp
    src/common/logger.cpp)

# 每次构建都同步模型和配置到可执行文件旁，匹配 /proc/self/exe 路径解析约定。
# 不能只使用 drone_control 的 POST_BUILD：当只修改 JSON/模型而可执行文件无需重链时，
# POST_BUILD 不会触发，容易继续读取 build/config 下的旧配置。
add_custom_target(drone_runtime_assets
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/models"
            "${CMAKE_BINARY_DIR}/models"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/config"
            "${CMAKE_BINARY_DIR}/config"
    COMMENT "同步 models/ 和 config/ 到构建目录"
    VERBATIM)
add_dependencies(drone_control drone_runtime_assets)

# 香橙派视频链路延迟探针：复用正式装配，仅启用视频并输出阶段P50/P95/P99。
add_executable(video_latency_probe
    tools/probes/video_latency_probe.cpp
    src/common/logger.cpp)
target_link_libraries(video_latency_probe PRIVATE
    drone_common
    drone_application
    spdlog::spdlog
    PkgConfig::FFMPEG)
if(MSVC)
    target_compile_options(video_latency_probe PRIVATE /W4 /permissive-)
else()
    target_compile_options(video_latency_probe PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_dependencies(video_latency_probe drone_runtime_assets)

# 双目测距开发机性能基准（手动运行，不注册 ctest；见文件头说明）。
# 合成图 + 预置校正矩阵，输出核心各阶段 avg/p95 耗时，用于定位热点与验证优化。
add_executable(stereo_ranger_bench
    tools/probes/stereo_ranger_bench.cpp)
target_link_libraries(stereo_ranger_bench PRIVATE
    drone_common
    drone_perception
    spdlog::spdlog)
if(MSVC)
    target_compile_options(stereo_ranger_bench PRIVATE /W4 /permissive-)
else()
    target_compile_options(stereo_ranger_bench PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_dependencies(stereo_ranger_bench drone_runtime_assets)

# 视频链路装配：拉流/解码(video)、识别(perception)、叠加(video)、编码推流(video_transmission)。
# drone_video 的 FFmpeg 依赖为 PRIVATE，需在此补链 FFmpeg 以解析解码/接收符号。
target_link_libraries(drone_control PRIVATE
    drone_common
    drone_application
    spdlog::spdlog
    PkgConfig::FFMPEG)

if(MSVC)
    target_compile_options(drone_control PRIVATE /W4 /permissive-)
else()
    target_compile_options(drone_control PRIVATE -Wall -Wextra -Wpedantic)
endif()

# PX4 串口冒烟与强制UDP的SITL分级测试：独立于正式主程序。
add_executable(px4_link_smoke
    tools/probes/px4_link_smoke.cpp
    src/common/logger.cpp)
# drone_control_core：stage4 装配真实 FlightController（G2 执行层门禁）；
# drone_state_machine/drone_perception：stage4-mission 装配状态机全链（G3，
# 含真实 TargetEstimator 视觉融合与 GeodeticToLocalNed 装配回验）。
target_link_libraries(px4_link_smoke PRIVATE
    drone_common
    drone_communication
    drone_control_core
    drone_state_machine
    drone_perception
    spdlog::spdlog)
if(MSVC)
    target_compile_options(px4_link_smoke PRIVATE /W4 /permissive-)
else()
    target_compile_options(px4_link_smoke PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_custom_command(TARGET px4_link_smoke POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/config"
            "${CMAKE_BINARY_DIR}/config"
    COMMENT "复制 config/ 到 PX4 冒烟测试构建目录"
    VERBATIM)

include(CTest)
if(BUILD_TESTING)
    # 工具离线自检（G3 意图分类等纯逻辑；不依赖 SITL/配置/硬件）：px4_link_smoke
    # 自身不在 GoogleTest 覆盖内，而这类断言曾连漏两次（2026-10-14 终审 Critical
    # = S7 伺服/刹车意图被原因码过滤误丢），故抽成纯函数并纳入 ctest 回归。
    add_test(NAME px4_link_smoke_selftest COMMAND px4_link_smoke --selftest)
    set_tests_properties(px4_link_smoke_selftest PROPERTIES LABELS "tools;fast")

    # SITL/实飞日志时序安全不变量验收器自检（纯 stdlib，无外部依赖）
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_FOUND)
        add_test(NAME safety_trace_checker_selftest
                 COMMAND ${Python3_EXECUTABLE}
                         "${CMAKE_CURRENT_SOURCE_DIR}/tools/analysis/safety_trace_checker.py"
                         --selftest)
        set_tests_properties(safety_trace_checker_selftest
                             PROPERTIES LABELS "tools;fast")

        add_test(NAME tla_visual_safety_model_check
                 COMMAND ${Python3_EXECUTABLE}
                         "${CMAKE_CURRENT_SOURCE_DIR}/tools/verification/verify_tla_model.py"
                         --selftest)
        set_tests_properties(tla_visual_safety_model_check
                             PROPERTIES LABELS "tools;fast")

        # 仓库硬规则自动检查：默认配置安全红线、命令禁用、模块边界与文档一致性。
        add_test(NAME repo_rules_check
                 COMMAND ${Python3_EXECUTABLE}
                         "${CMAKE_CURRENT_SOURCE_DIR}/tools/check_rules.py"
                 WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
        set_tests_properties(repo_rules_check
                             PROPERTIES LABELS "tools;slow" TIMEOUT 180)
    endif()

    find_package(GTest QUIET)
    if(GTest_FOUND)
        include(GoogleTest)
        # 统一注册 GTest 并打上 CTest 分层标签（模块标签 + fast/slow/pbt），
        # 支持 `ctest -L fast -j$(nproc)` / `ctest -L state_machine -j$(nproc)`。
        # 通过 TEST_LIST + TEST_INCLUDE_FILES 注入多标签，避免 gtest_discover_tests
        # 内部两轮分号展开破坏 LABELS 列表。
        function(drone_discover_gtest target)
            set(_labels "${ARGN}")
            gtest_discover_tests(${target} TEST_LIST "${target}_TESTS")
            set(_label_file "${CMAKE_CURRENT_BINARY_DIR}/${target}_labels.cmake")
            file(WRITE "${_label_file}"
                "if(DEFINED ${target}_TESTS)\n"
                "  set_tests_properties(\${${target}_TESTS} PROPERTIES LABELS \"${_labels}\")\n"
                "endif()\n")
            set_property(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" APPEND
                PROPERTY TEST_INCLUDE_FILES "${_label_file}")
        endfunction()

        add_executable(topic_test tests/common/topic_test.cpp)
        target_link_libraries(topic_test PRIVATE drone_common GTest::gtest_main)
        if(MSVC)
            target_compile_options(topic_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(topic_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(topic_test common fast)

        add_executable(latency_statistics_test tests/common/latency_statistics_test.cpp)
        target_link_libraries(latency_statistics_test PRIVATE drone_common GTest::gtest_main)
        if(MSVC)
            target_compile_options(latency_statistics_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(latency_statistics_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(latency_statistics_test common fast)

        add_executable(video_frame_test tests/video/video_frame_test.cpp)
        target_link_libraries(video_frame_test PRIVATE drone_common GTest::gtest_main)
        if(MSVC)
            target_compile_options(video_frame_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(video_frame_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(video_frame_test video fast)

        add_executable(video_frame_pool_test tests/video/video_frame_pool_test.cpp)
        target_link_libraries(video_frame_pool_test PRIVATE drone_common drone_video GTest::gtest_main)
        if(MSVC)
            target_compile_options(video_frame_pool_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(video_frame_pool_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(video_frame_pool_test video fast)

        add_executable(drm_nv12_transfer_test tests/video/drm_nv12_transfer_test.cpp)
        target_link_libraries(drm_nv12_transfer_test PRIVATE
            drone_common drone_video GTest::gtest_main)
        if(MSVC)
            target_compile_options(drm_nv12_transfer_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(drm_nv12_transfer_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(drm_nv12_transfer_test video fast)

        # 解码器软解测试：用 libx264 编码测试码流，验证 VideoDecoder 输出 NV12 帧
        add_executable(video_decoder_test tests/video/video_decoder_test.cpp)
        target_link_libraries(video_decoder_test PRIVATE
            drone_common drone_video GTest::gtest_main PkgConfig::FFMPEG)
        if(MSVC)
            target_compile_options(video_decoder_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(video_decoder_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(video_decoder_test video slow)

        # 双目拆分测试：SBS 全幅→左右目 NV12 裁剪、元数据语义、丢帧与错误计数
        add_executable(stereo_frame_splitter_test tests/video/stereo_frame_splitter_test.cpp)
        target_link_libraries(stereo_frame_splitter_test PRIVATE
            drone_common drone_video GTest::gtest_main)
        if(MSVC)
            target_compile_options(stereo_frame_splitter_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(stereo_frame_splitter_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(stereo_frame_splitter_test video fast)

        # UVC 接收器测试：配置校验、设备不存在错误路径与生命周期（采集正确性板上验收）
        add_executable(uvc_camera_receiver_test tests/video/uvc_camera_receiver_test.cpp)
        target_link_libraries(uvc_camera_receiver_test PRIVATE
            drone_common drone_video GTest::gtest_main)
        if(MSVC)
            target_compile_options(uvc_camera_receiver_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(uvc_camera_receiver_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(uvc_camera_receiver_test video fast)

        # 视觉跟踪控制律测试（自 visual_track_control 移植 + 内参/影子新增用例）
        foreach(control_test IN ITEMS
                line_of_sight_test
                pid_controller_test
                rate_limiter_test
                staleness_checker_test
                frame_transform_test
                tracking_config_test
                tracking_control_law_test
                relative_target_estimator_test
                visual_response_simulation_test
                approach_speed_law_test
                return_speed_law_test
                visual_control_law_test
                flight_controller_test
                flight_controller_link_contract_test
                fence_geometry_test)
            add_executable(${control_test} tests/control/${control_test}.cpp)
            target_link_libraries(${control_test} PRIVATE
                drone_common drone_control_core spdlog::spdlog GTest::gtest_main)
            if(MSVC)
                target_compile_options(${control_test} PRIVATE /W4 /permissive-)
            else()
                target_compile_options(${control_test} PRIVATE -Wall -Wextra -Wpedantic)
            endif()
            if(control_test STREQUAL "flight_controller_link_contract_test")
                drone_discover_gtest(${control_test} control slow)
            else()
                drone_discover_gtest(${control_test} control fast)
            endif()
        endforeach()
        # 跨模块契约用例需要真实 Px4Link（PTY 伪终端对端），额外链接通信模块。
        target_link_libraries(flight_controller_link_contract_test PRIVATE
            drone_communication)

        # 控制律与围栏几何安全不变量随机测试（PBT）
        add_executable(control_safety_pbt_test
            tests/control/control_safety_pbt_test.cpp)
        target_link_libraries(control_safety_pbt_test PRIVATE
            drone_common drone_control_core spdlog::spdlog GTest::gtest_main)
        if(MSVC)
            target_compile_options(control_safety_pbt_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(control_safety_pbt_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(control_safety_pbt_test control pbt fast)

        # 骨架冒烟测试：验证各部件接口抽象与占位实现可构造、可启停
        add_executable(stub_smoke_test tests/skeleton/stub_smoke_test.cpp)
        target_link_libraries(stub_smoke_test PRIVATE
            drone_common
            drone_video
            drone_video_transmission
            drone_perception
            drone_communication
            drone_state_machine
            drone_control_core
            drone_health
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(stub_smoke_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(stub_smoke_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(stub_smoke_test skeleton fast)

        # 健康管理测试：数据源注册、新鲜度超时/恢复、位汇总和生命周期
        add_executable(health_manager_test tests/health/health_manager_test.cpp)
        target_link_libraries(health_manager_test PRIVATE
            drone_common
            drone_health
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(health_manager_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(health_manager_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(health_manager_test health slow)

        # 任务状态机测试：验证地面站目标进入GPS_APPROACH影子状态且不输出控制意图
        add_executable(mission_state_machine_test
            tests/state_machine/mission_state_machine_test.cpp)
        target_link_libraries(mission_state_machine_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(mission_state_machine_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(mission_state_machine_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(mission_state_machine_test state_machine slow)

        # 估计器健康判据（P1）：跳变/交叉校验/传感器健康位/锁存与未上锁不判
        add_executable(estimator_guard_test
            tests/state_machine/estimator_guard_test.cpp)
        target_link_libraries(estimator_guard_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(estimator_guard_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(estimator_guard_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(estimator_guard_test state_machine fast)

        # 通用拦截设备内部时序测试：触发 ACK 保持、复位 ACK/稳定、故障与重试
        add_executable(interception_device_test
            tests/state_machine/interception_device_test.cpp)
        target_link_libraries(interception_device_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(interception_device_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(interception_device_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(interception_device_test state_machine fast)

        # 地面站直控发射服务：门禁拒绝、受理→完成回执、command_id 幂等与冷却
        add_executable(gcs_net_fire_test
            tests/state_machine/gcs_net_fire_test.cpp)
        target_link_libraries(gcs_net_fire_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(gcs_net_fire_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(gcs_net_fire_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(gcs_net_fire_test state_machine slow)

        # 任务分配助手测试：接受/阶段迁移/一次上电/中止/目标过滤/result 重发
        add_executable(mission_assignment_test
            tests/state_machine/mission_assignment_test.cpp)
        target_link_libraries(mission_assignment_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(mission_assignment_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(mission_assignment_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(mission_assignment_test state_machine fast)

        # 到点/到点后视觉未识别等待计时测试：迟滞、保持门槛、
        # 告警与中止阈值、视觉锁定清零（2026-11-05，S5 到点不告警）
        add_executable(handover_wait_test
            tests/state_machine/handover_wait_test.cpp)
        target_link_libraries(handover_wait_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(handover_wait_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(handover_wait_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(handover_wait_test state_machine fast)

        # 基于安全不变量的随机状态测试（Stateful PBT）：覆盖 EstimatorGuard、
        # SinglePwmInterceptionDevice、MissionAssignmentTracker 与 HandoverWaitTracker
        add_executable(state_machine_pbt_test
            tests/state_machine/state_machine_pbt_test.cpp)
        target_link_libraries(state_machine_pbt_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(state_machine_pbt_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(state_machine_pbt_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(state_machine_pbt_test state_machine pbt fast)

        # 起飞前门禁与电池守卫独立单元测试 + Stateful PBT（0ms 无线程）
        add_executable(preflight_battery_guard_test
            tests/state_machine/preflight_battery_guard_test.cpp)
        target_link_libraries(preflight_battery_guard_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(preflight_battery_guard_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(preflight_battery_guard_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(preflight_battery_guard_test state_machine pbt fast)

        # 多边形围栏守护与目标出区保持独立单元测试 + Stateful PBT（0ms 无线程）
        add_executable(fence_guard_test
            tests/state_machine/fence_guard_test.cpp)
        target_link_libraries(fence_guard_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(fence_guard_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(fence_guard_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(fence_guard_test state_machine pbt fast)

        # S13 两段降落协调器独立单元测试 + Stateful PBT（0ms 无线程）
        add_executable(landing_supervisor_test
            tests/state_machine/landing_supervisor_test.cpp)
        target_link_libraries(landing_supervisor_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(landing_supervisor_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(landing_supervisor_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(landing_supervisor_test state_machine pbt fast)

        # 估计器保护处置与悬停自愈协调器独立单元测试 + Stateful PBT（0ms 无线程）
        add_executable(estimator_recovery_test
            tests/state_machine/estimator_recovery_test.cpp)
        target_link_libraries(estimator_recovery_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(estimator_recovery_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(estimator_recovery_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(estimator_recovery_test state_machine pbt fast)

        # S3/S4 自动起飞与爬升时序协调器独立单元测试 + Stateful PBT（0ms 无线程）
        add_executable(takeoff_supervisor_test
            tests/state_machine/takeoff_supervisor_test.cpp)
        target_link_libraries(takeoff_supervisor_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(takeoff_supervisor_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(takeoff_supervisor_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(takeoff_supervisor_test state_machine pbt fast)

        # S12 返航制导独立模块单元测试 + Stateful PBT（0ms 无线程）
        add_executable(return_home_guidance_test
            tests/state_machine/return_home_guidance_test.cpp)
        target_link_libraries(return_home_guidance_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(return_home_guidance_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(return_home_guidance_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(return_home_guidance_test state_machine pbt fast)

        # 65020 人工指令路由与 PX4 246 重启等待独立模块单测 + Stateful PBT（0ms 无线程）
        add_executable(manual_command_router_test
            tests/state_machine/manual_command_router_test.cpp)
        target_link_libraries(manual_command_router_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(manual_command_router_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(manual_command_router_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(manual_command_router_test state_machine pbt fast)

        # S5~S7 视觉交接与视觉伺服制导协调器单测 + Stateful PBT（0ms 无线程）
        add_executable(visual_handover_coordinator_test
            tests/state_machine/visual_handover_coordinator_test.cpp)
        target_link_libraries(visual_handover_coordinator_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(visual_handover_coordinator_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(visual_handover_coordinator_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(visual_handover_coordinator_test state_machine pbt fast)

        # 视觉测距门控 + S5~S7 交接 + ControlLaw + FlightController 端到端闭环故障注入 + TLA+ 轨迹对拍
        add_executable(visual_safety_closed_loop_test
            tests/control/visual_safety_closed_loop_test.cpp)
        target_link_libraries(visual_safety_closed_loop_test PRIVATE
            drone_common
            drone_perception
            drone_control_core
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(visual_safety_closed_loop_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(visual_safety_closed_loop_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(visual_safety_closed_loop_test control state_machine fast)

        # 整机 S0~S16 状态机跨模块联动 0ms Stateful PBT（基于 StepOnceForTest）
        add_executable(state_machine_full_pbt_test
            tests/state_machine/state_machine_full_pbt_test.cpp)
        target_link_libraries(state_machine_full_pbt_test PRIVATE
            drone_common
            drone_state_machine
            drone_control_core
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(state_machine_full_pbt_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(state_machine_full_pbt_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(state_machine_full_pbt_test state_machine pbt fast)

        # S5 接近制导、贴边保持、目标保持与看门狗独立单测 + Stateful PBT（0ms 无线程）
        add_executable(approach_guidance_coordinator_test
            tests/state_machine/approach_guidance_coordinator_test.cpp)
        target_link_libraries(approach_guidance_coordinator_test PRIVATE
            drone_common
            drone_state_machine
            spdlog::spdlog
            GTest::gtest_main)
        if(MSVC)
            target_compile_options(approach_guidance_coordinator_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(approach_guidance_coordinator_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(approach_guidance_coordinator_test state_machine pbt fast)

        # 串口测试：使用 Linux 伪终端验证 poll 超时、双向收发与重启，不依赖真实硬件
        add_executable(serial_port_test tests/communication/serial_port_test.cpp)
        target_link_libraries(serial_port_test PRIVATE
            drone_communication spdlog::spdlog GTest::gtest_main)
        if(MSVC)
            target_compile_options(serial_port_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(serial_port_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(serial_port_test communication fast)

        # 通信传输测试：UDP 双向数据报、动态学习对端和配置校验（供 PX4 SITL）
        add_executable(communication_transport_test
            tests/communication/communication_transport_test.cpp)
        target_link_libraries(communication_transport_test PRIVATE
            drone_communication GTest::gtest_main)
        if(MSVC)
            target_compile_options(communication_transport_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(communication_transport_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(communication_transport_test communication fast)

        # MAVLink 字节流测试：验证 v1/v2、半包、粘包、坏 CRC 恢复和实例隔离
        add_executable(mavlink_handler_test tests/communication/mavlink_handler_test.cpp)
        target_link_libraries(mavlink_handler_test PRIVATE
            drone_communication GTest::gtest_main)
        if(MSVC)
            target_compile_options(mavlink_handler_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(mavlink_handler_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(mavlink_handler_test communication fast)

        # PX4 链路基础测试：PTY 串口、本机/PX4 心跳、连接超时、快照发布与重启
        add_executable(px4_link_test tests/communication/px4_link_test.cpp)
        target_link_libraries(px4_link_test PRIVATE
            drone_communication GTest::gtest_main)
        if(MSVC)
            target_compile_options(px4_link_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(px4_link_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(px4_link_test communication slow)

        # 地面站链路测试：PTY串口、MAVLink 2遥测、GCS心跳、TIMESYNC与重启
        add_executable(ground_station_link_test
            tests/communication/ground_station_link_test.cpp)
        target_link_libraries(ground_station_link_test PRIVATE
            drone_communication GTest::gtest_main)
        if(MSVC)
            target_compile_options(ground_station_link_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(ground_station_link_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(ground_station_link_test communication slow)

        # 正式主程序配置测试：生产配置解析和控制安全门禁
        add_executable(config_test tests/config/config_test.cpp)
        target_link_libraries(config_test PRIVATE drone_config GTest::gtest_main)
        target_compile_definitions(config_test PRIVATE
            TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
        if(MSVC)
            target_compile_options(config_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(config_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(config_test config fast)

        # 单一高度出口纯类型测试（2026-11-18 P5）：AboveTakeoffM() 的退化链
        # （雷达 AGL → 气压 AGL → EKF 差分）、RadarAglM() 的各类拒绝原因与
        # RadarAlive()（起飞前门禁判据）的时效边界。
        add_executable(height_source_test tests/common/height_source_test.cpp)
        target_link_libraries(height_source_test PRIVATE
            drone_common GTest::gtest_main)
        if(MSVC)
            target_compile_options(height_source_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(height_source_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(height_source_test common fast)

        # YOLO 后处理纯函数测试：量化解码、NMS、letterbox 逆变换（开发机可跑）
        add_executable(yolo_postprocess_test tests/perception/yolo_postprocess_test.cpp)
        target_link_libraries(yolo_postprocess_test PRIVATE
            drone_common drone_perception GTest::gtest_main)
        if(MSVC)
            target_compile_options(yolo_postprocess_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(yolo_postprocess_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(yolo_postprocess_test perception fast)

        # YOLO 检测器测试：注入 Mock 后端验证线程/发布/统计（不依赖硬件）
        add_executable(yolo_detector_test tests/perception/yolo_detector_test.cpp)
        target_link_libraries(yolo_detector_test PRIVATE
            drone_common drone_video drone_perception GTest::gtest_main)
        if(MSVC)
            target_compile_options(yolo_detector_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(yolo_detector_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(yolo_detector_test perception fast)

        # 单目标估计第一阶段：WGS84→NED、线性卡尔曼和地面站/PX4影子接线。
        add_executable(target_estimator_test
            tests/perception/target_estimator_test.cpp)
        target_link_libraries(target_estimator_test PRIVATE
            drone_common drone_perception spdlog::spdlog GTest::gtest_main)
        if(MSVC)
            target_compile_options(target_estimator_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(target_estimator_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(target_estimator_test perception slow)

        # OC-SORT 多目标视觉追踪核心（自 oc_sort_pc/ 移植并长时加固，2026-12-24）
        add_executable(ocsort_test
            tests/perception/ocsort_test.cpp)
        target_link_libraries(ocsort_test PRIVATE
            drone_common drone_perception GTest::gtest_main)
        if(MSVC)
            target_compile_options(ocsort_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(ocsort_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(ocsort_test perception fast)

        # 7 维卡尔曼位置新息门控单测（OC-SORT 更新前野值/误关联门控基础）
        add_executable(kalman_filter7_test
            tests/perception/kalman_filter7_test.cpp)
        target_link_libraries(kalman_filter7_test PRIVATE
            drone_common drone_perception GTest::gtest_main)
        if(MSVC)
            target_compile_options(kalman_filter7_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(kalman_filter7_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        drone_discover_gtest(kalman_filter7_test perception fast)

        # 单目标视觉稳定性判定：帧级观测驱动的锁定/丢失影子状态机
        add_executable(visual_target_monitor_test
            tests/perception/visual_target_monitor_test.cpp)
        target_link_libraries(visual_target_monitor_test PRIVATE
            drone_common drone_perception spdlog::spdlog GTest::gtest_main)
        if(MSVC)
            target_compile_options(visual_target_monitor_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(visual_target_monitor_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(visual_target_monitor_test perception fast)

        # 主目标视觉轨迹与双目测距同帧同框绑定：多候选/换轨/预测复用/时效
        add_executable(primary_target_range_binder_test
            tests/perception/primary_target_range_binder_test.cpp)
        target_link_libraries(primary_target_range_binder_test PRIVATE
            drone_common drone_perception spdlog::spdlog GTest::gtest_main)
        if(MSVC)
            target_compile_options(primary_target_range_binder_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(primary_target_range_binder_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(primary_target_range_binder_test perception fast)

        # 双目测距纯算法核心：StereoRangerConfig 校验 + 贪心匹配器
        add_executable(stereo_ranger_core_test
            tests/perception/stereo_ranger_core_test.cpp)
        target_link_libraries(stereo_ranger_core_test PRIVATE
            drone_common drone_perception spdlog::spdlog GTest::gtest_main)
        target_compile_definitions(stereo_ranger_core_test PRIVATE
            TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
        if(MSVC)
            target_compile_options(stereo_ranger_core_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(stereo_ranger_core_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(stereo_ranger_core_test perception fast)

        # 双目测距组件壳：帧/检测批次配对 + 发布语义 + 摘要日志
        add_executable(stereo_ranger_test
            tests/perception/stereo_ranger_test.cpp)
        target_link_libraries(stereo_ranger_test PRIVATE
            drone_common drone_video drone_perception spdlog::spdlog GTest::gtest_main)
        target_compile_definitions(stereo_ranger_test PRIVATE
            TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
        if(MSVC)
            target_compile_options(stereo_ranger_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(stereo_ranger_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(stereo_ranger_test perception fast)

        # 视觉观测 → 局部 NED 纯函数转换（轴置换/姿态 RPY/mount 外参）
        add_executable(visual_ned_converter_test
            tests/perception/visual_ned_converter_test.cpp)
        target_link_libraries(visual_ned_converter_test PRIVATE
            drone_common drone_perception spdlog::spdlog GTest::gtest_main)
        if(MSVC)
            target_compile_options(visual_ned_converter_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(visual_ned_converter_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(visual_ned_converter_test perception fast)

        # 叠加器测试：验证 NV12 帧 + 检测 → 标注帧（不依赖硬件）
        add_executable(frame_compositor_test tests/video/frame_compositor_test.cpp)
        target_link_libraries(frame_compositor_test PRIVATE
            drone_common drone_video GTest::gtest_main)
        if(MSVC)
            target_compile_options(frame_compositor_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(frame_compositor_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(frame_compositor_test video slow)

        # 图传发送器测试：注入 Mock 编码后端验证线程/计数（不依赖真实 RTSP）
        add_executable(video_sender_test tests/video_transmission/video_sender_test.cpp)
        target_link_libraries(video_sender_test PRIVATE
            drone_common drone_video drone_video_transmission GTest::gtest_main)
        if(MSVC)
            target_compile_options(video_sender_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(video_sender_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(video_sender_test video_transmission fast)

        # 编码后端开发机集成验证：软件编码 NV12→本地 MPEG-TS 文件
        add_executable(video_encoder_integration_test
            tests/video_transmission/video_encoder_integration_test.cpp)
        target_link_libraries(video_encoder_integration_test PRIVATE
            drone_common drone_video drone_video_transmission GTest::gtest_main)
        if(MSVC)
            target_compile_options(video_encoder_integration_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(video_encoder_integration_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(video_encoder_integration_test video_transmission slow)

        # 主程序集成装配回归：裁剪配置（探针场景）下构造不得段错误
        add_executable(drone_application_test
            tests/application/drone_application_test.cpp)
        target_link_libraries(drone_application_test PRIVATE
            drone_application GTest::gtest_main)
        if(MSVC)
            target_compile_options(drone_application_test PRIVATE /W4 /permissive-)
        else()
            target_compile_options(drone_application_test PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        drone_discover_gtest(drone_application_test application fast)
    else()
        message(STATUS "GoogleTest not found; topic tests will not be built")
    endif()
endif()
