// Isolated Noetic test only. The simulated cloud uses a private topic.
#include "lower_camera.hpp"
#include <cassert>
#include <iostream>
#include <thread>

using namespace pnc;
using Clock=std::chrono::steady_clock;
using Cloud=sensor_msgs::PointCloud2;
using namespace std::chrono_literals;
struct Buffer:tf2_ros::Buffer {
    mutable std::atomic<bool> stall{false}, working{false}, fail{false};
    geometry_msgs::TransformStamped lookupTransform(const std::string& target,
            const std::string& source,const ros::Time& stamp,ros::Duration wait) const override {
        assert(target=="base_footprint" && source=="ascamera_hp60c_color_0");
        assert(!stamp.isZero() && wait.isZero());
        if (fail) throw tf2::LookupException("fixture");
        working=true;
        while (stall) std::this_thread::sleep_for(1ms);
        working=false;
        geometry_msgs::TransformStamped tr;
        tr.header.frame_id=target; tr.child_frame_id=source; tr.header.stamp=stamp;
        tr.transform.rotation.w=1.;
        tr.transform.translation.x=.26;
        return tr;
    }
};

Cloud sample() {
    Cloud m;
    m.header.frame_id="ascamera_hp60c_color_0";
    m.height=1; m.point_step=16;
    for (int i=0;i<3;++i) {
        sensor_msgs::PointField field;
        field.name=std::string(1,'x'+i);
        field.count=1; field.offset=i*4; field.datatype=sensor_msgs::PointField::FLOAT32;
        m.fields.push_back(field);
    }
    for (unsigned i=0;i<LowerProjection::bins;i++) {
        double a=LowerProjection::start+(i+.5)*LowerProjection::step;
        if (!LowerProjection::central(a)) continue;
        for (int j=0;j<120;++j) {
            float xyz[]={float(2*std::cos(a)-.26),float(2*std::sin(a)),float(.2+j*.002),0};
            auto b=reinterpret_cast<const unsigned char*>(xyz);
            m.data.insert(m.data.end(),b,b+sizeof(xyz));
            ++m.width;
        }
    }
    m.row_step=m.data.size();
    return m;
}
int main() {
    const char* master=std::getenv("ROS_MASTER_URI");
    if (!master || std::string(master).find("http://127.0.0.1:")!=0 ||
            std::string(master).find(":11311")!=std::string::npos) return 2;
    ros::M_string remap{{"/ascamera_hp60c/depth0/points","/lower_depth_fixture/points"}};
    ros::init(remap,"lower_depth_fixture");
    ros::NodeHandle nh;
    Buffer tf;
    LowerCamera camera(tf);
    auto pub=nh.advertise<Cloud>("/lower_depth_fixture/points",1);
    for (int i=0;i<200 && !pub.getNumSubscribers();++i) std::this_thread::sleep_for(10ms);
    assert(pub.getNumSubscribers()==1);
    LowerDepth lower;
    Stamp stamp;
    auto tick=[] {return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();};
    auto send=[&](Cloud m) {
        m.header.stamp=ros::Time::now();
        auto ns=m.header.stamp.toNSec();
        assert(lower.scan(stamp,ns,ns,tick(),false)==LowerResult::pending);
        pub.publish(m);
    };
    auto poll=[&] {
        ros::spinOnce();
        camera.collect(lower);
        return lower.poll(stamp,ros::Time::now().toNSec(),tick());
    };
    auto verify=[&](Cloud m,LowerResult outcome,const std::string& detail) {
        send(m);
        for (int i=0;i<200;++i) {
            auto result=poll();
            if (result!=LowerResult::pending) {
                assert(result==outcome && lower.detail==detail);
                return;
            }
            std::this_thread::sleep_for(1ms);
        }
        assert(false);
    };
    Cloud valid=sample(), bad=valid;
    verify(valid,LowerResult::empty,"verified_empty");
    assert(lower.minimum==120);
    bad.data.pop_back();
    verify(bad,LowerResult::invalid,"cloud_layout");
    bad=valid; bad.fields[0].offset=9;
    verify(bad,LowerResult::invalid,"cloud_layout");
    bad=valid; bad.header.frame_id="other";
    verify(bad,LowerResult::invalid,"cloud_frame");
    bad=valid;
    float xyz[]={1.f,.2f,.5f};
    std::memcpy(bad.data.data(),xyz,sizeof(xyz));
    verify(bad,LowerResult::invalid,"near_point");
    tf.fail=true;
    verify(valid,LowerResult::invalid,"cloud_tf");
    tf.fail=false;
    verify(valid,LowerResult::empty,"verified_empty");
    auto previous=stamp.rx;
    tf.stall=true;
    send(valid);
    for (int i=0;i<200 && !tf.working;++i) std::this_thread::sleep_for(1ms);
    assert(tf.working);
    auto begin=Clock::now();
    // Hold the cloud worker inside TF longer than the freshness limit. Flood
    // its queue while the same spinOnce + collect + poll path keeps running.
    for (int i=1;i<=18;++i) {
        send(valid);
        assert(poll()==LowerResult::pending && stamp.rx==previous);
        std::this_thread::sleep_until(begin+i*20ms);
    }
    assert(tf.working && !stamp.fresh(tick()) && lower.missed>0);
    tf.stall=false;
    for (int i=0;i<100 && !stamp.fresh(tick());++i) {
        std::this_thread::sleep_for(1ms);
        poll();
    }
    assert(stamp.fresh(tick()) && lower.peak_ms>250 && lower.verified==3);
    std::cout<<"TF stall "<<lower.peak_ms<<" ms, 18 nonblocking ticks, stale and recovered\n";
}
