#pragma once

#include <gst/gst.h>
#include <ros/time.h>

namespace ov13855_cam {

enum class StampSource { Pts, Receipt, Drop };

// stamp 初值为 ROS 接收时间。由 GStreamer 的运行时间差回推帧时间，不能推断曝光时刻。
inline StampSource mapCaptureStamp(const GstSegment* segment, GstClockTime pts,
                                   GstClockTime current, GstClockTime base,
                                   bool strict_pts, ros::Time& stamp) {
  if (segment && segment->format == GST_FORMAT_TIME && GST_CLOCK_TIME_IS_VALID(pts) &&
      GST_CLOCK_TIME_IS_VALID(current) && GST_CLOCK_TIME_IS_VALID(base) && current >= base) {
    const auto running = gst_segment_to_running_time(segment, GST_FORMAT_TIME, pts);
    if (GST_CLOCK_TIME_IS_VALID(running) && current - base >= running) {
      const auto age = current - base - running;
      if (age < stamp.toNSec()) {
        stamp.fromNSec(stamp.toNSec() - age);
        return StampSource::Pts;
      }
    }
  }
  return strict_pts ? StampSource::Drop : StampSource::Receipt;
}

}  // namespace ov13855_cam
