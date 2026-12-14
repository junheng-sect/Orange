#pragma once
#include "lower_depth.hpp"
#include <boost/lockfree/spsc_queue.hpp>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <atomic>
#include <chrono>
#include <cstring>

namespace pnc {
// Dedicated ROS queue: no deserialization, transform lookup, projection or
// waiting on a worker mutex in the controller's spinOnce/update thread.
class LowerCamera {
    using Cloud=sensor_msgs::PointCloud2;
    tf2_ros::Buffer& tf;
    ros::CallbackQueue callbacks;
    ros::NodeHandle nh;
    ros::Subscriber sub;
    boost::lockfree::spsc_queue<LowerProof,boost::lockfree::capacity<LowerDepth::capacity>> results;
    std::atomic<unsigned> dropped{0};
    ros::AsyncSpinner worker{1,&callbacks};
    static bool layout(const Cloud& m) {
        // The HP60C publishes packed little-endian XYZ float32 with row padding
        // permitted. Validate offsets, lengths and multiplication before reading.
        if (!m.width || !m.height || m.is_bigendian || m.point_step<12 ||
            uint64_t(m.width)*m.height>640u*480u ||
            uint64_t(m.width)*m.point_step>m.row_step ||
            uint64_t(m.height)*m.row_step!=m.data.size()) return false;
        unsigned mask=0;
        for (const auto& field:m.fields) {
            if (field.name!="x" && field.name!="y" && field.name!="z") continue;
            unsigned i=field.name[0]-'x';
            if (field.datatype!=sensor_msgs::PointField::FLOAT32 || field.count!=1 ||
                field.offset!=4*i || (mask&(1u<<i))) return false;
            mask|=1u<<i;
        }
        return mask==7;
    }
    const char* project(const Cloud& m, LowerProof& p) {
        if (!LowerDepth::timely(p.ns,ros::Time::now().toNSec())) return "cloud_time";
        if (!layout(m)) return "cloud_layout";
        if (m.header.frame_id!="ascamera_hp60c_color_0") return "cloud_frame";
        tf2::Transform tr;
        const auto ext=tf.lookupTransform("base_footprint",m.header.frame_id,m.header.stamp,ros::Duration(0));
        tf2::fromMsg(ext.transform,tr);
        LowerProjection projection;
        for (uint32_t row=0;row<m.height;++row) {
            auto data=m.data.data()+size_t(row)*m.row_step;
            for (uint32_t col=0;col<m.width;++col) {
                float xyz[3];
                std::memcpy(xyz,data+size_t(col)*m.point_step,sizeof(xyz));
                auto q=tr*tf2::Vector3(xyz[0],xyz[1],xyz[2]);
                projection.add(q.x(),q.y(),q.z());
            }
        }
        p.minimum=projection.minimum();
        return projection.failure();
    }
    void process(const Cloud::ConstPtr& m) {
        using Clock=std::chrono::steady_clock;
        auto begin=Clock::now();
        LowerProof p;
        p.ns=m->header.stamp.toNSec();
        try { p.failure=project(*m,p); }
        catch (const tf2::TransformException&) { p.failure="cloud_tf"; }
        catch (const std::exception&) { p.failure="bad_cloud"; }
        p.ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
        if (!results.push(p)) ++dropped;
    }
public:
    explicit LowerCamera(tf2_ros::Buffer& buffer):tf(buffer) {
        nh.setCallbackQueue(&callbacks);
        sub=nh.subscribe("/ascamera_hp60c/depth0/points",1,&LowerCamera::process,this);
        worker.start();
    }
    ~LowerCamera() { worker.stop(); }
    unsigned drops() const { return dropped.load(); }
    void collect(LowerDepth& lower) {
        LowerProof proof;
        for (size_t i=0;i<LowerDepth::capacity && results.pop(proof);++i) lower.proof(proof);
    }
};
} // namespace pnc
