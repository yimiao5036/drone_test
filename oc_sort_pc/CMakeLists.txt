cmake_minimum_required(VERSION 3.16)

project(oc_sort_pc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

function(ocsort_pc_set_warnings target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

add_library(ocsort_pc_core STATIC
    src/hungarian.cpp
    src/kalman_filter7.cpp
    src/ocsort.cpp
    src/lock_state_machine.cpp
    src/yolo_observation_adapter.cpp
    src/detection_csv.cpp
    src/tracking_session.cpp
    src/run_config.cpp
    src/run_metrics.cpp
    src/report.cpp
)
target_include_directories(ocsort_pc_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/../include"
)
ocsort_pc_set_warnings(ocsort_pc_core)

include(CTest)
if(BUILD_TESTING)
    find_package(GTest QUIET)
    if(GTest_FOUND)
        add_executable(ocsort_pc_tests
            tests/ocsort_test.cpp
            tests/lock_state_machine_test.cpp
            tests/yolo_observation_adapter_test.cpp
            tests/detection_csv_test.cpp
            tests/tracking_session_test.cpp
            tests/run_metrics_test.cpp
        )
        target_link_libraries(ocsort_pc_tests
            PRIVATE ocsort_pc_core GTest::gtest_main)
        ocsort_pc_set_warnings(ocsort_pc_tests)
        include(GoogleTest)
        gtest_discover_tests(ocsort_pc_tests)
    else()
        message(WARNING
            "未找到 GTest，跳过 ocsort_pc 单元测试；可安装 libgtest-dev。")
    endif()
endif()

option(OCSORT_PC_BUILD_APP "构建 OpenCV 离线视频演示程序 ocsort_pc" ON)
if(OCSORT_PC_BUILD_APP)
    find_package(OpenCV QUIET COMPONENTS core imgproc videoio highgui)
    if(OpenCV_FOUND)
        add_executable(ocsort_pc
            src/main.cpp
            src/visualizer.cpp
        )
        target_link_libraries(ocsort_pc PRIVATE ocsort_pc_core ${OpenCV_LIBS})
        target_include_directories(ocsort_pc PRIVATE ${OpenCV_INCLUDE_DIRS})
        ocsort_pc_set_warnings(ocsort_pc)
    else()
        message(WARNING
            "未找到 OpenCV（core/imgproc/videoio/highgui），跳过 ocsort_pc 演示程序；"
            "核心库与单元测试仍可构建。")
    endif()
endif()
