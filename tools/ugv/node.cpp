#include "control.hpp"
#include <csignal>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/String.h>

namespace {
using namespace ugv;
using Stamped = geometry_msgs::PoseStamped;
using Odom = nav_msgs::Odometry;
using Scan = sensor_msgs::LaserScan;
volatile std::sig_atomic_t quitting=0;
void quit(int) { quitting=1; }

Pose planar(const Stamped& msg) {
    const auto& p=msg.pose.position;
    const auto& q=msg.pose.orientation;
    return {p.x,p.y,std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))};
}
bool finite(Pose p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}

class Node {
    ros::NodeHandle nh;
    ros::Publisher pose_pub=nh.advertise<Stamped>("/ugv/pose",1);
    ros::Publisher odom_pub=nh.advertise<Odom>("/ugv/odom",1);
    ros::Publisher state_pub=nh.advertise<std_msgs::String>("/ugv/state",5);
    ros::Publisher score_pub=nh.advertise<std_msgs::Float32>("/ugv/loc_score",1,true);
    ros::Publisher cmd_pub=nh.advertise<geometry_msgs::Twist>("/cmd_vel",1);
    ros::Subscriber pose_sub=nh.subscribe("/tracked_pose",1,&Node::pose,this);
    ros::Subscriber odom_sub=nh.subscribe("/raw_odom",1,&Node::odom,this);
    ros::Subscriber scan_sub=nh.subscribe("/scan",1,&Node::scan,this);
    ros::Subscriber score_sub=nh.subscribe("/local_global_score",1,&Node::score,this);
    ros::Subscriber goal_sub=nh.subscribe("/ugv/goal",1,&Node::goal,this);
    ros::Subscriber path_sub=nh.subscribe("/ugv/path",1,&Node::path,this);
    ros::Subscriber roof_sub=nh.subscribe("/ugv/roof_path",1,&Node::roofPath,this);
    ros::Publisher roof_pub=nh.advertise<std_msgs::String>("/ugv/roof_state",1);
    RoofTrip roof;
    ros::Subscriber stop_sub=nh.subscribe("/ugv/stop",1,&Node::stop,this);
    Controller control;
    Pose ugv;
    Twist measured;
    Path hits, pending;
    bool have_pose=false, have_score=false, score_sent=false;
    float loc_score=-1;
    double scan_time=-1, odom_time=-1, zero_until=0;

    void publishState() {
        std_msgs::String msg;
        msg.data=control.state;
        state_pub.publish(msg);
        msg.data="v1 "+std::to_string(roof.id)+" "+roof.result;
        roof_pub.publish(msg);
    }
    void command(Twist u) {
        geometry_msgs::Twist msg;
        msg.linear.x=u.v;
        msg.angular.z=u.w;
        cmd_pub.publish(msg);
    }
    void pose(const Stamped& msg) {
        pose_pub.publish(msg);
        ugv=planar(msg);
        have_pose=finite(ugv);
    }
    void odom(const Odom& msg) {
        odom_pub.publish(msg);
        measured={msg.twist.twist.linear.x,msg.twist.twist.angular.z};
        odom_time=std::isfinite(measured.v+measured.w) ? ros::SteadyTime::now().toSec() : -1;
    }
    void scan(const Scan& msg) {
        // M65 的 scan 与 base_footprint 仅差 z=0.2 m，平面投影直接使用车姿。
        if (!have_pose || !(msg.range_max>msg.range_min) || !std::isfinite(msg.angle_min)
            || !std::isfinite(msg.angle_increment) || msg.angle_increment==0) return;
        Path points;
        bool valid=false;
        for (size_t i=0; i<msg.ranges.size(); ++i) {
            double r=msg.ranges[i];
            if (!(r>=msg.range_min)) continue;
            valid=true;  // +inf 表示该方向没有回波
            if (r>6. || r>msg.range_max) continue;
            double a=ugv.yaw+msg.angle_min+i*msg.angle_increment;
            points.push_back({ugv.x+r*std::cos(a),ugv.y+r*std::sin(a)});
        }
        if (valid) {
            hits.swap(points);
            scan_time=ros::SteadyTime::now().toSec();
        }
    }
    void score(const std_msgs::Float64MultiArray& msg) {
        if (msg.data.size()<2 || !std::isfinite(msg.data[1])) return;
        loc_score=static_cast<float>(msg.data[1]);
        have_score=true;
    }
    void accept(Path points) {
        if (roof.active()) return;
        acceptPath(std::move(points));
    }
    void acceptPath(Path points) {
        if (points.empty() || !std::all_of(points.begin(),points.end(),finite)) return;
        pending=std::move(points);
        control.state="MOVING";
        publishState();
    }
    void goal(const Stamped& msg) { accept({planar(msg)}); }
    void path(const nav_msgs::Path& msg) {
        Path points;
        for (const auto& p : msg.poses) points.push_back(planar(p));
        accept(std::move(points));
    }
    void roofPath(const nav_msgs::Path& msg) {
        if (msg.poses.size()!=2 || msg.header.frame_id!="map") return;
        const Pose start=planar(msg.poses.front()), end=planar(msg.poses.back());
        const bool ready=control.state!="MOVING" && have_pose && scan_time>=0 && odom_time>=0
            && finite(start) && finite(end) && dist(ugv,start)<=control.cfg.goal_xy_tol
            && std::abs(wrap(ugv.yaw-start.yaw))<=control.cfg.goal_yaw_tol_deg*std::acos(-1.)/180
            && std::abs(measured.v)<=control.cfg.rest_speed && std::abs(measured.w)<=control.cfg.rest_yaw_rate;
        if (roof.begin(msg.header.stamp.toNSec(),ready)) acceptPath({start,end});
        else publishState();
    }
    void stop(const std_msgs::Empty&) {
        pending.clear();
        command(roof.cancel(control,"CANCELLED"));
        zero_until=ros::SteadyTime::now().toSec()+control.cfg.zero_hold_s;
        publishState();
    }
public:
    Node() {
        ros::NodeHandle priv("~");
        auto& c=control.cfg;
        priv.getParam("max_v",c.max_v);
        priv.getParam("max_w",c.max_w);
        priv.getParam("min_turn_w",c.min_turn_w);
        priv.getParam("accel_v",c.accel_v);
        priv.getParam("resample_ds",c.resample_ds);
        priv.getParam("goal_xy_tol",c.goal_xy_tol);
        priv.getParam("goal_yaw_tol_deg",c.goal_yaw_tol_deg);
        priv.getParam("body_radius",c.body_radius);
        priv.getParam("obstacle_margin",c.obstacle_margin);
        priv.getParam("lookahead_obs_m",c.lookahead_obs_m);
        priv.getParam("obstacle_hold_s",c.obstacle_hold_s);
        priv.getParam("rest_speed",c.rest_speed);
        priv.getParam("rest_yaw_rate",c.rest_yaw_rate);
        priv.getParam("rest_hold_s",c.rest_hold_s);
        priv.getParam("zero_hold_s",c.zero_hold_s);
    }
    void run() {
        ros::WallRate rate(50);
        unsigned tick=0;
        while (ros::ok() && !quitting) {
            ros::spinOnce();
            auto before=control.state;
            Twist u;
            if (roof.active() && (!have_pose || scan_time<0 || odom_time<0 || !roof_sub.getNumPublishers())) {
                pending.clear();
                u=roof.cancel(control,"CANCELLED");
            } else if (before=="MOVING" && have_pose && scan_time>=0 && odom_time>=0) {
                if (!pending.empty()) {
                    control.start(ugv,std::move(pending));
                    pending.clear();
                }
                u=roof.observe(control,control.step(ugv,measured,odom_time,hits,scan_time));
            }
            double now=ros::SteadyTime::now().toSec();
            if (before!=control.state) zero_until=now+control.cfg.zero_hold_s;
            if (before=="MOVING" || now<zero_until) command(u);
            if (tick%5==0 || before!=control.state) publishState();
            if (have_score && (!score_sent || tick%50==0)) {
                std_msgs::Float32 msg;
                msg.data=loc_score;
                score_pub.publish(msg);
                score_sent=true;
            }
            ++tick;
            rate.sleep();
        }
        if (control.state=="MOVING") {
            command(control.stop());
            ros::WallDuration(.04).sleep();
        }
    }
};
} // namespace

int main(int argc, char** argv) {
    ros::init(argc,argv,"ugv",ros::init_options::NoSigintHandler);
    std::signal(SIGINT,quit);
    std::signal(SIGTERM,quit);
    Node node;
    node.run();
    return 0;
}
