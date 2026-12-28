#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "ocsort_pc/detection_csv.h"

namespace ocsort_pc {
namespace {

TEST(DetectionCsvTest, LoadsRowsByFrameAndBuildsEmptyObservations) {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        "ocsort_pc_test_detections.csv";
    std::filesystem::remove(path);
    {
        std::ofstream output(path);
        output << "frame,x1,y1,x2,y2,conf,cls_id\n"
               << "0,10,20,30,40,0.80,0\n"
               << "0,50,50,60,60,0.30,1\n"
               << "2,70,70,90,90,0.50,0\n";
    }

    DetectionCsvSource source(path.string());
    EXPECT_EQ(source.RowCount(), 3);
    EXPECT_EQ(source.MaxFrameIndex(), 2);
    EXPECT_TRUE(source.HasFrame(0));
    EXPECT_FALSE(source.HasFrame(1));
    EXPECT_TRUE(source.HasFrame(2));

    const auto frame0 = source.ObservationForFrame(0, 100, 80);
    EXPECT_EQ(frame0.frame_sequence, 0u);
    EXPECT_EQ(frame0.frame_width, 100u);
    EXPECT_EQ(frame0.frame_height, 80u);
    EXPECT_TRUE(frame0.detected);
    EXPECT_EQ(frame0.candidate_count, 2u);
    ASSERT_EQ(frame0.detections.size(), 2u);
    EXPECT_EQ(frame0.class_id, 0u);
    EXPECT_FLOAT_EQ(frame0.confidence, 0.8f);
    EXPECT_FLOAT_EQ(frame0.bbox_x, 10.0f);
    EXPECT_FLOAT_EQ(frame0.bbox_y, 20.0f);
    EXPECT_FLOAT_EQ(frame0.center_pixel_x, 20.0f);
    EXPECT_FLOAT_EQ(frame0.center_pixel_y, 30.0f);
    EXPECT_FLOAT_EQ(frame0.inference_time_ms, 0.0f);

    const auto frame1 = source.ObservationForFrame(1, 100, 80);
    EXPECT_FALSE(frame1.detected);
    EXPECT_TRUE(frame1.detections.empty());
    EXPECT_EQ(frame1.frame_width, 100u);
    EXPECT_EQ(frame1.frame_height, 80u);

    const auto frame2 = source.ObservationForFrame(2, 100, 80);
    ASSERT_EQ(frame2.detections.size(), 1u);
    EXPECT_FLOAT_EQ(frame2.detections[0].confidence, 0.5f);

    std::filesystem::remove(path);
}

TEST(DetectionCsvTest, RejectsInsufficientFields) {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        "ocsort_pc_test_bad_detections.csv";
    std::filesystem::remove(path);
    {
        std::ofstream output(path);
        output << "frame,x1,y1,x2,y2,conf,cls_id\n"
               << "0,1,2,3,4\n";
    }
    EXPECT_THROW(DetectionCsvSource source(path.string()),
                 std::runtime_error);
    std::filesystem::remove(path);
}

}  // namespace
}  // namespace ocsort_pc
