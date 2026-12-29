#include <gtest/gtest.h>
#include "../src/capture_stamp.hpp"

namespace {
using ov13855_cam::mapCaptureStamp;
using ov13855_cam::StampSource;

TEST(CaptureStamp, PreservesFrameAgeInBothModes) {
  GstSegment segment;
  gst_segment_init(&segment, GST_FORMAT_TIME);
  segment.start = 12 * GST_SECOND;
  // PTS 在本段起点之后 3 秒。管线已经运行 3 秒 17 纳秒。
  for (bool strict : {false, true}) {
    ros::Time stamp(100, 9);
    EXPECT_EQ(StampSource::Pts, mapCaptureStamp(&segment, 15 * GST_SECOND, 8 * GST_SECOND + 17,
                                               5 * GST_SECOND, strict, stamp));
    EXPECT_EQ(ros::Time(99, 999999992), stamp);
  }
}

TEST(CaptureStamp, DropsOnlyInStrictModeWhenAgeCannotBeEstablished) {
  GstSegment segment;
  gst_segment_init(&segment, GST_FORMAT_TIME);
  segment.start = 100;
  const auto check = [](const GstSegment* seg, GstClockTime pts, GstClockTime now, GstClockTime base) {
    for (bool strict : {false, true}) {
      ros::Time stamp(1, 0);
      EXPECT_EQ(strict ? StampSource::Drop : StampSource::Receipt,
                mapCaptureStamp(seg, pts, now, base, strict, stamp));
      EXPECT_EQ(ros::Time(1, 0), stamp);
    }
  };
  check(nullptr, 120, 40, 10);
  check(&segment, GST_CLOCK_TIME_NONE, 40, 10);
  check(&segment, 120, GST_CLOCK_TIME_NONE, 10);
  check(&segment, 120, 40, GST_CLOCK_TIME_NONE);
  check(&segment, 99, 40, 10);  // 早于本段
  check(&segment, 120, 9, 10);  // 早于管线启动
  check(&segment, 131, 40, 10);  // 未来帧
  check(&segment, 120, GST_SECOND + 30, 10);  // 回推时间为零
  check(&segment, 120, GST_SECOND + 31, 10);  // 回推时间为负
  gst_segment_init(&segment, GST_FORMAT_BYTES);
  check(&segment, 120, 40, 10);
}
}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  gst_init(&argc, &argv);
  return RUN_ALL_TESTS();
}
