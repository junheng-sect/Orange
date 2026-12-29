#include "control.hpp"
#include <clocale>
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
    ros::Subscriber mn_sub=nh.subscribe("/ugv/mn_roof_path",1,&Node::mnPath,this);
    ros::Publisher mn_pub=nh.advertise<std_msgs::String>("/ugv/mn_roof_state",1);
    ros::Subscriber transfer_sub=nh.subscribe("/ugv/mn_transfer_path",1,&Node::transferPath,this);
    ros::Publisher pace_pub=nh.advertise<std_msgs::String>("/ugv/mn_pace_state",5);
    Stamp pace_seq=0;
    std::string profile;
    Params ordinary, selected;
    bool transfer=false;
    int mn_frames=0;
    std::string mn_digest;
    Stamp scan_seen=0;
    bool have_mn_scan=false;
    RoofTrip roof;
    ros::Subscriber stop_sub=nh.subscribe("/ugv/stop",1,&Node::stop,this);
    Controller control;
    Pose ugv;
    Twist measured;
    Path hits, pending;
    bool have_pose=false, have_score=false, score_sent=false;
    float loc_score=-1;
    double scan_time=-1, odom_time=-1, zero_until=0;

    void publishMN() {
        if (!mn_frames || !have_mn_scan) return;
        const auto& gate=roof.gate;
        // 旧通道的回执不能作为右排发车、到站或启用 AUTO 的证据。
        std_msgs::String msg;
        msg.data="mn1 "+(gate.enabled() ? std::to_string(roof.id)+" "+roof.result : "0 READY")
            +" "+std::to_string(mn_frames)+" "+mn_digest+" "+std::to_string(gate.count)
            +" "+std::to_string(gate.first)+" "+std::to_string(gate.last);
        mn_pub.publish(msg);
    }
    void publishState() {
        if (profile=="d06" && !roof.active()) control.cfg=ordinary;
        std_msgs::String msg;
        msg.data=control.state;
        state_pub.publish(msg);
        msg.data=roof.gate.enabled() ? "v1 0 READY" : "v1 "+std::to_string(roof.id)+" "+roof.result;
        roof_pub.publish(msg);
        publishMN();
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
    // 独立于 mn1 的原始轮速时序。桥端时间戳是接收时间，不能证明源帧有更新。
    void publishPace(const Odom& msg) {
        if (!mn_frames || !pace_pub.getNumSubscribers()) return;
        const bool low=odom_time>=0 && std::abs(measured.v)<=control.cfg.rest_speed &&
            std::abs(measured.w)<=control.cfg.rest_yaw_rate;
        // T 版正式到站后只对轮速重新运动撤销停稳证明，车姿和航向漂移由站位监护逐帧判定。
        const bool rest=roof.gate.enabled() && control.aligning && control.rest>=0 &&
            have_pose && !control.path.empty() && low &&
            ((profile=="d05c3t" && roof.result=="ARRIVED") ||
             std::abs(wrap(control.path.back().yaw-ugv.yaw))<=control.yawTolerance());
        const std::string phase=rest && roof.result=="ARRIVED" ? "ARRIVED" :
            rest && roof.active() ? "REST" : "MOVING";
        std_msgs::String status;
        // D05 专用进程在首令前和各段中均核对实际控制参数，不用启动参数代替回读。
        const bool mismatch=d05Profile(profile) && !control.d05C3Active(profile=="d05c3t");
        const auto tag=mismatch ? "pace-invalid" : (profile.empty() ? "pace1" : "pace2-"+profile);
        status.data=tag+" "+mn_digest+" "+std::to_string(roof.gate.enabled() ? roof.id : 0)+" "+
            std::to_string(msg.header.stamp.toNSec())+" "+std::to_string(++pace_seq)+" "+phase;
        pace_pub.publish(status);
    }
    void odom(const Odom& msg) {
        odom_pub.publish(msg);
        measured={msg.twist.twist.linear.x,msg.twist.twist.angular.z};
        odom_time=std::isfinite(measured.v+measured.w) ? ros::SteadyTime::now().toSec() : -1;
        publishPace(msg);
    }
    void scan(const Scan& msg) {
        const Stamp stamp=msg.header.stamp.toNSec();
        const bool fresh=stamp>scan_seen;
        if (fresh) scan_seen=stamp;
        // M65 的 scan 与 base_footprint 仅差 z=0.2 m，平面投影直接使用车姿。
        if (!have_pose || !(msg.range_max>msg.range_min) || !std::isfinite(msg.angle_min)
            || !std::isfinite(msg.angle_increment) || msg.angle_increment==0) return;
        Path points;
        bool valid=false, usable=false;
        for (size_t i=0; i<msg.ranges.size(); ++i) {
            double r=msg.ranges[i];
            if (!(r>=msg.range_min)) continue;
            valid=true;  // +inf 表示该方向没有回波
            if (r<=msg.range_max || std::isinf(r)) usable=true;
            if (r>6. || r>msg.range_max) continue;
            double a=ugv.yaw+msg.angle_min+i*msg.angle_increment;
            points.push_back({ugv.x+r*std::cos(a),ugv.y+r*std::sin(a)});
        }
        if (valid) {
            hits.swap(points);
            scan_time=ros::SteadyTime::now().toSec();
        }
        if (!fresh || !usable || !(msg.range_min>=0) || !std::isfinite(msg.range_max)) return;
        have_mn_scan=true;
        if (!roof.scan(control,ugv,hits,stamp)) return;
        if (roof.gate.confirmed()) {
            halt("OBSTACLE");
            ROS_ERROR_STREAM("右排行车 " << roof.id << " 激光连续命中 " << roof.gate.count
                << "/" << mn_frames << " 帧，首末时间 " << roof.gate.first << " 至 "
                << roof.gate.last << " ns，已下发零速并取消路线");
        } else publishMN();
    }
    void score(const std_msgs::Float64MultiArray& msg) {
        if (msg.data.size()<2 || !std::isfinite(msg.data[1])) return;
        loc_score=static_cast<float>(msg.data[1]);
        have_score=true;
    }
    void accept(Path points) {
        if (roof.active() || profile=="d06" || d05Profile(profile)) return;
        acceptPath(std::move(points));
    }
    void acceptPath(Path points) {
        if (points.empty() || !std::all_of(points.begin(),points.end(),finite)) return;
        control.cfg=ordinary;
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
    void roofPath(const nav_msgs::Path& msg) { beginRoof(msg,0); }
    void mnPath(const nav_msgs::Path& msg) {
        if (mn_frames) beginRoof(msg,mn_frames);
    }
    void transferPath(const nav_msgs::Path& msg) {
        if (mn_frames) beginRoof(msg,mn_frames,true);
    }
    void beginRoof(const nav_msgs::Path& msg, int frames, bool improved=false) {
        const bool home=frames && !improved && msg.poses.size()==3;
        if ((!home && msg.poses.size()!=2) || msg.header.frame_id!="map") return;
        if (!allowRoofCommand(profile,frames!=0,home,improved,roof.id==0)) return;
        const Pose start=planar(msg.poses.front()), end=planar(msg.poses.back());
        const bool ready=(!home || (finite(planar(msg.poses[1])) &&
                control.validApproach(start,planar(msg.poses[1]),end)))
            && control.state!="MOVING" && have_pose && scan_time>=0 && odom_time>=0
            && (!frames || (have_mn_scan && scan_sub.getNumPublishers()))
            && finite(start) && finite(end) && dist(ugv,start)<=control.cfg.goal_xy_tol
            && std::abs(wrap(ugv.yaw-start.yaw))<=control.cfg.goal_yaw_tol_deg*std::acos(-1.)/180
            && std::abs(measured.v)<=control.cfg.rest_speed && std::abs(measured.w)<=control.cfg.rest_yaw_rate;
        if (roof.begin(msg.header.stamp.toNSec(),ready,frames)) {
            if (!frames) return acceptPath({start,end});
            // 同一轮 spinOnce 中紧随发车指令到达的扫描也要检查。
            transfer=improved;
            control.cfg=(home || improved || d05Profile(profile)) ? selected : ordinary;
            control.start(ugv,home ? Path{end} : Path{start,end},home || improved);
            if (home) control.departure=start;  // 绑定预检时的起点，不能连续平移两次容差
        }
        publishState();
    }
    void stop(const std_msgs::Empty&) { halt("CANCELLED"); }
    void halt(const std::string& reason) {
        pending.clear();
        command(roof.cancel(control,reason));
        zero_until=ros::SteadyTime::now().toSec()+control.cfg.zero_hold_s;
        publishState();
    }
public:
    explicit Node(const std::string& code) : profile(code) {
        ros::NodeHandle priv("~");
        int frames;
        if (priv.getParam("mn_obstacle_frames",frames) && frames>0
            && priv.getParam("mn_thresholds_sha256",mn_digest) && mn_digest.size()==64
            && mn_digest.find_first_not_of("0123456789abcdef")==std::string::npos) {
            mn_frames=frames;
            ROS_INFO_STREAM("右排载机激光连续 " << mn_frames << " 帧命中停车取消，门限 " << mn_digest);
        } else ROS_WARN("缺少右排激光策略，禁止右排载机发车");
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
        ordinary=c;
        selected=mnProfile(c,profile);
        if (d05Profile(profile)) {
            if (!mn_frames) throw std::invalid_argument("D05 C3 requires MN obstacle monitoring");
            c=selected;
        }
        if (!profile.empty()) ROS_INFO_STREAM("MN 车速档 " << profile << "，直线速度上限 "
            << selected.max_v << " m/s，加速度上限 " << selected.accel_v << " m/s²，转向前视 "
            << selected.steering_preview_s << " s");
    }
    void run() {
        ros::WallRate rate(50);
        unsigned tick=0;
        while (ros::ok() && !quitting) {
            ros::spinOnce();
            auto before=control.state;
            Twist u;
            const bool connected=roof.gate.enabled()
                ? (transfer ? transfer_sub : mn_sub).getNumPublishers() && scan_sub.getNumPublishers() : roof_sub.getNumPublishers()>0;
            if (roof.active() && (!have_pose || scan_time<0 || odom_time<0 || !connected ||
                                  (d05Profile(profile) && !control.d05C3Active(profile=="d05c3t")))) {
                pending.clear();
                u=roof.cancel(control,"CANCELLED");
            } else if (before=="MOVING" && have_pose && scan_time>=0 && odom_time>=0) {
                if (!pending.empty()) {
                    control.start(ugv,std::move(pending));
                    pending.clear();
                }
                u=roof.step(control,ugv,measured,odom_time,hits,scan_time);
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
    std::setlocale(LC_CTYPE,"C.UTF-8");  // 保留中文车端日志，不改数值格式。
    ros::init(argc,argv,"ugv",ros::init_options::NoSigintHandler);
    std::signal(SIGINT,quit);
    std::signal(SIGTERM,quit);
    std::string profile;
    if (argc==2 && std::string(argv[1]).find("--mn-")==0) {
        profile=std::string(argv[1]).substr(5);
        if (profile.empty()) return 2;
    } else if (argc!=1) return 2;
    Node node(profile);
    node.run();
    return 0;
}
