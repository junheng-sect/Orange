// ROS Melodic adapter. Only the watchdog thread can write a velocity to the chassis.
#include "safety.hpp"
#include "lower_camera.hpp"
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <map_msgs/DriverEntry.h>
#include <map_msgs/RobotFloorMap.h>
#include <map_msgs/NavigationStatusResult.h>
#include <map_msgs/PoseEntryList.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <jsoncpp/json/json.h>
#include <openssl/sha.h>
#include <atomic>
#include <chrono>
#include <fstream>
#include <deque>
#include <iomanip>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>
#include <sys/file.h>
#include <fcntl.h>

namespace {
using namespace pnc;
using Clock=std::chrono::steady_clock;
using String=std_msgs::String;
using I16=std_msgs::Int16;
using List=map_msgs::PoseEntryList;
using Velocity=geometry_msgs::Twist;
using Laser=sensor_msgs::LaserScan;
double now() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
std::string frame(std::string s) { return !s.empty() && s[0]=='/' ? s.substr(1) : s; }
Pose pose(const geometry_msgs::Point& p,const geometry_msgs::Quaternion& q) {
    if (!(std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.01 && std::hypot(q.x,q.y)<.10))
        throw std::invalid_argument("bad_quaternion");
    return {p.x,p.y,2*std::atan2(q.z,q.w)};
}
std::string digest(const std::vector<int8_t>& data) {
    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256(reinterpret_cast<const unsigned char*>(data.data()),data.size(),hash);
    std::ostringstream s;
    for (auto c:hash) s<<std::hex<<std::setw(2)<<std::setfill('0')<<int(c);
    return s.str();
}
struct Output {
    std::atomic<bool> exit{false},timed_out{false};
    std::mutex mutex;
    ros::Publisher publisher;
    CommandLease lease;
    double idle_at=-1;
    Twist value;
    std::thread worker;
    std::deque<std::pair<double,Twist>> writes;
    double last_return=-1;
    Twist returned{};
    bool reflected(const Velocity& incoming) {
        std::lock_guard<std::mutex> l(mutex);
        if (incoming.linear.y || incoming.linear.z || incoming.angular.x || incoming.angular.y) return false;
        const double t=now();
        const bool zeroing=!writes.empty() && writes.back().second.v==0 && writes.back().second.w==0;
        const Twist u{incoming.linear.x,incoming.angular.z};
        bool matched=zeroing && t-last_return<.12 && reflectedTwist(u,returned,true) &&
            std::abs(u.v)+std::abs(u.w)<std::abs(returned.v)+std::abs(returned.w);
        DriverEnvelope envelope;
        for (auto it=writes.rbegin(); !matched && it!=writes.rend() && t-it->first<.12; ++it) {
            envelope.include(it->second);
            matched=reflectedTwist(u,it->second,zeroing);
        }
        if (t-last_return<.12) envelope.decelerating(returned,u);
        if (!zeroing && !writes.empty()) matched=matched || envelope.permits(u);
        if (matched) { returned=u; last_return=t; }
        return matched;
    }
    void start(ros::NodeHandle& nh) {
        publisher=nh.advertise<Velocity>("/cmd_vel",1,false);
        worker=std::thread([this] {
            while (!exit.load()) {
                {
                    std::lock_guard<std::mutex> l(mutex);
                    double t=now();
                    if (lease.expired(t)) {
                        timed_out=true;
                        lease.until=-1; idle_at=t+1.;
                    }
                    if (lease.until>0 || t<idle_at) {
                        Velocity cmd;
                        if (lease.until>0 && ros::ok() && !timed_out) {
                            cmd.linear.x=value.v; cmd.angular.z=value.w;
                        }
                        writes.emplace_back(t,Twist{cmd.linear.x,cmd.angular.z});
                        if (writes.size()>8) writes.pop_front();
                        publisher.publish(cmd);
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
    }
    void update(Twist u, double tick, double heartbeat) {
        std::lock_guard<std::mutex> l(mutex);
        if (timed_out || !lease.renew(tick,heartbeat,now())) {
            timed_out=true; lease.until=-1; idle_at=now()+1.; value={}; return;
        }
        value=u;
    }
    void zero() {
        std::lock_guard<std::mutex> l(mutex);
        lease.until=-1; idle_at=now()+1.; value={};
    }
    ~Output() {
        if (!worker.joinable()) return;
        zero();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        exit=true;
        worker.join();
    }
};
struct Vehicle {
    ros::NodeHandle nh;
    tf2_ros::Buffer tf;
    tf2_ros::TransformListener listener{tf};
    LowerDepth lower;
    LowerCamera camera{tf};
    std::vector<ros::Subscriber> subs;
    ros::Publisher status=nh.advertise<String>("/orange_pnc/status",1);
    ros::Publisher cancel;
    Output out;
    const bool drive, laser_only;
    const std::string key;
    Json::Value cfg;
    Pose pos{},rest_pose{};
    Twist velocity{},cmd{};
    Grid grid;
    Stamp poses,odoms,scans[2];
    std::vector<Pose> clouds[2];
    double driver_at=-10, manager_at=-10, rest_at=-1, sent=-1, busy=-10, last_tick=-1;
    double min_gap=100, max_loop=0, last_status=-1, terminal_at=-10;
    int location=-1, task=-1, emergency=-1, charge=-1, mapping=-1, loc_change=-1;
    double last_catalog=-10;
    bool map_ok=false,floor_ok=false,driver_ok=false,walls_ok=false,resume=false,nav=false;
    std::string state="IDLE",id,reason;
    std::set<std::string> used;
    std::unique_ptr<Controller> ctl;
    Interlock lock;
    LoopStats loops;
    double settle_elapsed=0;
    bool settle_overdue=false;
    bool path_grid_observed=false;
    uint64_t hold_count=0, auto_resume_count=0;
    std::map<std::string, uint64_t> scan_warns;
    Json::Value trigger;
    long seq=0,ack=-1,reflections=0;
    std::string conflict_node;
    bool running() const { return state=="TRACKING" || state=="HELD" || state=="PENDING"; }
    void noteScanWarn(const char* why) {
        if (running()) ++scan_warns[why];
    }
    void recordTrigger(const std::string& why, const char* metric=nullptr, double actual=0, double limit=0) {
        trigger=Json::Value();
        trigger["stamp"]=ros::Time::now().toSec();
        trigger["reason"]=why;
        if (metric) {
            trigger["metric"]=metric;
            trigger["actual"]=actual;
            trigger["limit"]=limit;
        }
        if (why=="camera_scan") trigger["lower_state"]=lower.detail;
    }
    template<class T,class F> void sub(const std::string& topic,F fn) {
        subs.push_back(nh.subscribe<T>(topic,3,boost::function<void(const typename T::ConstPtr&)>(
            [this,fn](const typename T::ConstPtr& m) {
                try { fn(*m); } catch(const std::exception& e) { abort(e.what()); }
            })));
    }
    void finish(std::string result,std::string why) {
        if (running() && drive) out.zero();
        if ((result=="FAULT" || result=="REJECTED") && trigger.isNull()) recordTrigger(why);
        state=result; reason=why; cmd={}; terminal_at=now(); last_status=-1;
    }
    void holdForReview(const std::string& why, const char* metric=nullptr, double actual=0, double limit=0) {
        if (state!="TRACKING" && state!="HELD") { abort(why); return; }
        if (now()-lock.heartbeat>command_timeout) { abort("heartbeat"); return; }
        if (drive && (out.timed_out || out.publisher.getNumSubscribers()==0)) {
            abort("output_unavailable"); return;
        }
        if (state!="HELD") {
            ++hold_count;
            recordTrigger(why,metric,actual,limit);
        }
        state="HELD"; reason=why; resume=false; lock.hold(); ctl->pause(); cmd={};
        if (drive) out.zero();
    }
    void abort(const std::string& why) {
        if (!running()) return;
        finish("FAULT",why);
        if (drive) { I16 m; m.data=5; cancel.publish(m); }
    }
    void other() { busy=now(); abort("other_command"); }
    void manual(const ros::MessageEvent<Velocity const>& e) { conflict(e,false); }
    void navigation(const ros::MessageEvent<Velocity const>& e) { conflict(e,true); }
    void conflict(const ros::MessageEvent<Velocity const>& e,bool is_navigation) {
        if (e.getPublisherName()==ros::this_node::getName()) return;
        const auto& u=*e.getMessage();
        if (!running()) {
            if (u.linear.x!=0 || u.angular.z!=0) busy=now();
            return;
        }
        // The driver republishes the manual input on its own navigation topic.
        // Do not whitelist the navigation topic itself or a vendor planner.
        if (is_navigation && e.getPublisherName()=="/robot_driver" && out.reflected(u)) {
            ++reflections;
            return;
        }
        conflict_node=e.getPublisherName();
        other();
    }
    bool noWalls() {
        std_srvs::Trigger srv;
        Json::Reader rd;
        Json::Value catalog;
        if (!ros::service::call("/get_maps",srv) || !srv.response.success ||
            !rd.parse(srv.response.message,catalog)) return false;
        for (const auto& f:catalog["floors"])
            for (const auto& m:f["maps"])
                if (m["mapId"].asString()==cfg["map_id"].asString() &&
                    f["floorId"].asString()==cfg["floor_id"].asString())
                    return m["shapeAreas"].isArray() && m["shapeAreas"].empty();
        return false;
    }
    void readGrid(const nav_msgs::OccupancyGrid& m) {
        auto& g=cfg["grid"];
        Pose p=pose(m.info.origin.position,m.info.origin.orientation);
        map_ok=(frame(m.header.frame_id).empty() || frame(m.header.frame_id)=="map") &&
            m.info.width==g["width"].asUInt() && m.info.height==g["height"].asUInt() &&
            std::abs(m.info.resolution-g["resolution"].asDouble())<1e-7 &&
            std::abs(p.x-g["origin"][0].asDouble())<1e-6 && std::abs(p.y-g["origin"][1].asDouble())<1e-6 &&
            std::abs(wrap(p.yaw))<1e-5 && digest(m.data)==g["sha256"].asString();
        if (!map_ok) { abort("grid_change"); return; }
        grid={int(m.info.width),int(m.info.height),p.x,p.y,m.info.resolution,m.data};
    }
    void scan(const Laser& m,int i) {
        auto source=frame(m.header.frame_id);
        if (i==0 && (source!="scan" || m.ranges.size()<360 ||
            std::abs(m.angle_increment)*m.ranges.size()<6.1)) {noteScanWarn("scan_geometry"); return;}
        auto dropFrame=[&](const char* why) {
            if (i==1) { ++lower.rejected; lower.last_failure=why; }
            noteScanWarn(why);
        };
        tf2::Transform tr;
        if (i==1) {
            if (source!="base_footprint" || !LowerProjection::geometry(m.ranges.size(),m.angle_min,
                        m.angle_max,m.angle_increment)) { dropFrame("scan_geometry"); return; }
            tr.setIdentity();
        } else {
            try { tf2::fromMsg(tf.lookupTransform("base_footprint",source,ros::Time(0)).transform,tr); }
            catch(const tf2::TransformException&) { dropFrame("scan_tf"); return; }
        }
        if (!poses.fresh(now(),pose_timeout) || !(m.range_min>=0 && m.range_max>m.range_min)) {
            dropFrame("scan_pose"); return;
        }
        if (i==1 && !LowerProjection::validRanges(m.ranges,m.range_min,m.range_max)) {
            dropFrame("bad_ranges"); return;
        }
        std::vector<Pose> hit;
        const double c=std::cos(pos.yaw),s=std::sin(pos.yaw);
        size_t count=0;
        for (size_t j=0;j<m.ranges.size();j++) {
            double r=m.ranges[j], a=m.angle_min+j*m.angle_increment;
            if (!std::isfinite(a) || !std::isfinite(r) || r<=m.range_min || r>=m.range_max) continue;
            ++count;
            if (r>6.) continue;
            auto q=tr*tf2::Vector3(r*std::cos(a),r*std::sin(a),0);
            hit.push_back({pos.x+c*q.x()-s*q.y(),pos.y+s*q.x()+c*q.y(),0});
        }
        if (i==1) {
            const auto result=lower.scan(scans[1],m.header.stamp.toNSec(),
                                         ros::Time::now().toNSec(),now(),count!=0);
            if (result==LowerResult::invalid) { lower.invalid=false; noteScanWarn("bad_ranges"); }
            else if (result==LowerResult::hit) clouds[1].swap(hit);
            return;
        }
        if (count<size_t(scan_min_points)) { noteScanWarn("bad_ranges"); return; }
        if (scans[i].update(m.header.stamp.toSec(),ros::Time::now().toSec(),now())) clouds[i].swap(hit);
    }
    std::string ready() const {
        double t=now();
        if (!driver_ok || t-driver_at>.25) return "driver";
        if (emergency!=32 || charge!=41 || mapping!=0) return "emergency_charge_map";
        if (location!=10 || (loc_change!=-1 && loc_change!=3 && loc_change!=13)) return "localization";
        if ((task!=2 && task!=83) || nav || t-manager_at>2.5 || t-busy<2) return "other_activity";
        if (!map_ok) return "map_hash";
        if (!floor_ok) return "floor_id";
        if (!walls_ok) return "walls_unverified";
        if (!poses.fresh(t,pose_timeout) || !odoms.fresh(t,pose_timeout)) return "pose_timeout";
        if (!scans[0].fresh(t)) return "stale_sensor";
        if (!lower.ready(laser_only,scans[1],t,state=="TRACKING")) return "camera_scan";
        if (!valid(pos) || !std::isfinite(velocity.v+velocity.w) || std::abs(velocity.v)>.20 ||
            std::abs(velocity.w)>.55 || velocity.v<-.035) return "unexpected_velocity";
        if (drive && (out.timed_out || out.publisher.getNumSubscribers()==0)) return "output_unavailable";
        return "";
    }
    void path(const List& msg) {
        if (running()) { abort("second_path"); return; }
        if (msg.poseEntrys.empty()) return;
        auto sid=msg.poseEntrys[0].session_id;
        if (sid.size()>96 || sid.find(key+"-")!=0 || used.count(sid)) return;
        id=sid; used.insert(id); ctl.reset(); state="PENDING"; reason=""; sent=now();
        lock={}; loops={}; last_tick=sent; resume=false; ack=-1; min_gap=100;
        settle_elapsed=0; settle_overdue=false; hold_count=0; auto_resume_count=0;
        scan_warns.clear(); trigger=Json::Value(); path_grid_observed=false;
        lower.sparse_count=0; lower.sparse_min=0; lower.sparse_at=-1;
        std::string why=ready();
        if (!why.empty()) {finish("REJECTED",why); return;}
        if (rest_at<0 || sent-rest_at<stopped_s || sent-terminal_at<1.1) {finish("REJECTED","not_at_rest");return;}
        const auto& scan=cfg["scan_transfer"];
        const auto& points=scan["points"];
        const auto& tag=msg.poseEntrys.front().point_name;
        const bool transfer=!tag.empty();
        if (transfer && (tag!=scan["track_id"].asString() || !points.isArray() ||
                         points.size()!=msg.poseEntrys.size())) {
            finish("REJECTED","scan_route"); return;
        }
        std::vector<Point> pts;
        for (const auto& e:msg.poseEntrys) {
            if (e.session_id!=id) { finish("REJECTED","different_session");return; }
            Pose p=pose(e.position,e.orientation);
            if (e.point_name!=tag) {finish("REJECTED","scan_route");return;}
            if (transfer) {
                const auto& row=points[Json::ArrayIndex(pts.size())];
                if (!row.isArray() || row.size()!=3 ||
                    !matchesScanPoint(p,{row[0].asDouble(),row[1].asDouble(),row[2].asDouble()})) {
                    finish("REJECTED","scan_route");return;
                }
            }
            pts.emplace_back(p,e.point_line_speed,e.point_angular_speed);
        }
        ctl.reset(new Controller(Path(pts),transfer));
        if (!ctl->startAllowed(pos) || !pathInBounds(grid,ctl->path)) { finish("REJECTED","start_or_map");return; }
        // Full-route occupancy is telemetry. brakeClearance still checks the stopping corridor.
        path_grid_observed=!gridClear(grid,ctl->path);
        last_status=-1;
    }
    void heartbeat(const String& msg) {
        std::istringstream in(msg.data);
        std::string sid; long challenge;
        if (running() && in>>sid>>challenge && sid==id && challenge>ack && challenge<=seq &&
            seq-challenge<=2) {
            const double t=now();
            if (lock.heartbeat>=0 && t-lock.heartbeat>command_timeout) {abort("heartbeat");return;}
            if (lock.heartbeat<0 && t-sent>first_ack) {finish("REJECTED","no_heartbeat");return;}
            ack=challenge; lock.heartbeat=t;
        }
    }
    void update() {
        double tick=now();
        if (last_tick>0 && (running() || !drive) && loops.observe(tick-last_tick)) abort("control_overrun");
        last_tick=tick;
        camera.collect(lower);
        const auto result=lower.poll(scans[1],ros::Time::now().toNSec(),tick,state=="TRACKING");
        if (result==LowerResult::empty) clouds[1].clear();
        else if (result==LowerResult::invalid) {
            lower.invalid=false;
            noteScanWarn(std::string(lower.detail)=="cloud_tf" ? "scan_tf" : "bad_ranges");
        }
        if (std::abs(velocity.v)>rest_speed || std::abs(velocity.w)>rest_rate || !odoms.fresh(tick,pose_timeout) ||
            !poses.fresh(tick,pose_timeout) || dist(pos,rest_pose)>rest_pose_m || std::abs(wrap(pos.yaw-rest_pose.yaw))>rest_yaw_deg*pi/180.)
            rest_at=-1;
        else if (rest_at<0) rest_at=tick;
        if (rest_at<0) rest_pose=pos;
        // A latched wall_update is normal on subscription. Re-read the actual
        // catalog only while idle. Never block an active controller on a service.
        if (!running() && floor_ok && map_ok && !walls_ok && tick-last_catalog>=2 && rest_at>=0) {
            last_catalog=tick; walls_ok=noWalls();
            return;
        }
        if (running()) {
            std::string why=ready();
            if ((why=="stale_sensor" || why=="camera_scan") && state!="PENDING") {
                if (why=="stale_sensor" && scans[0].rx>=0)
                    holdForReview(why,"scan_0_gap",tick-scans[0].rx,scan_timeout);
                else if (why=="camera_scan" && scans[1].rx>=0)
                    holdForReview(why,"scan_1_gap",tick-scans[1].rx,
                                  lower.sparse_at>=0 ? lower_sparse_timeout : scan_timeout);
                else
                    holdForReview(why);
            }
            else if (!why.empty()) abort(why);
            else if (state=="PENDING" && lock.heartbeat<0) {
                if (tick-sent>first_ack) finish("REJECTED","no_heartbeat");
            } else if (state=="PENDING" && (!ctl || !ctl->startAllowed(pos) || rest_at<0 || tick-rest_at<stopped_s)) {
                abort("moved_before_start");
            } else run(tick);
        }
        max_loop=std::max(max_loop,now()-tick);
        if (tick-last_status>=.049) {
            Json::Value j;
            j["thresholds_sha256"]=thresholds_sha256;
            j["path_grid_observed"]=path_grid_observed;
            if (!trigger.isNull()) j["trigger"]=trigger;
            j["hold_count"]=Json::UInt64(hold_count);
            j["auto_resume_count"]=Json::UInt64(auto_resume_count);
            if (!scan_warns.empty()) {
                auto& sw=j["scan_warns"];
                for (const auto& kv : scan_warns) sw[kv.first]=Json::UInt64(kv.second);
            }
            if (settle_overdue) {
                j["settle_overdue"]=true;
                j["settle_elapsed_s"]=settle_elapsed;
            }
            j["loop_warn_count"]=loops.count; j["loop_peak_s"]=loops.peak;
            j["loop_duration_s"]=loops.duration;
            if (poses.rx>=0) j["pose_gap_s"]=tick-poses.rx;
            if (sent>=0) j["leg_elapsed_s"]=tick-sent;
            if (running() && tick-sent>motion_timeout) j["motion_overdue"]=true;
            for (int i=0;i<2;i++) {
                if (scans[i].rx>=0) j["scan_gap_s"][i]=tick-scans[i].rx;
            }
            auto& d=j["lower_depth"];
            d["state"]=lower.detail; d["last_failure"]=lower.last_failure;
            d["verified_empty"]=Json::UInt64(lower.verified);
            d["rejected"]=Json::UInt64(lower.rejected); d["missed"]=Json::UInt64(lower.missed);
            d["pending"]=unsigned(lower.waiting.size()); d["drops"]=camera.drops();
            d["min_bin_points"]=lower.minimum;
            d["sparse_count"]=Json::UInt64(lower.sparse_count);
            if (lower.sparse_count) d["sparse_min_bin_points"]=lower.sparse_min;
            d["sparse_grace"]=state=="TRACKING" && lower.grace(scans[1],tick);
            d["cloud_ms"]=lower.cloud_ms; d["peak_ms"]=lower.peak_ms;
            d["fresh"]=!lower.invalid && scans[1].fresh(tick);
            j["id"]=id; j["state"]=state; j["reason"]=reason; j["ready"]=ready();
            j["reflections"]=Json::Int64(reflections); j["conflict_node"]=conflict_node;
            j["floor_ok"]=floor_ok; j["map_ok"]=map_ok; j["walls_ok"]=walls_ok;
            j["sensor_mode"]=laser_only ? "laser" : "lower";
            j["seq"]=Json::Int64(++seq); j["drive"]=drive; j["laser_only"]=laser_only;
            j["stopped"]=rest_at>=0 && tick-rest_at>=stopped_s;
            j["v"]=cmd.v; j["w"]=cmd.w; j["min_gap_m"]=min_gap;
            j["max_ms"]=max_loop*1000; j["stamp"]=ros::Time::now().toSec();
            if (ctl) { j["s"]=ctl->s; j["cross"]=ctl->error.lateral; j["phase"]=int(ctl->phase); }
            String report; report.data=Json::FastWriter().write(j); status.publish(report); last_status=tick;
        }
    }
    void run(double tick) {
        if (tick-lock.heartbeat>command_timeout) { abort("heartbeat"); return; }
        std::vector<Pose> obs;
        for (const auto& cloud:clouds) obs.insert(obs.end(),cloud.begin(),cloud.end());
        double path_gap=pathClearance(ctl->path,ctl->s,pos,obs);
        double gap=brakeClearance(grid,obs,pos,velocity,cmd);
        min_gap=std::min(min_gap,gap);
        if (gap<0) {
            if (gap!=-1.) recordTrigger("brake_map","brake_gap",gap,0.);
            abort("brake_map"); return;
        }
        if (state=="TRACKING" && ctl->since>=0 && tick-ctl->since>settle_timeout) {
            settle_overdue=true;
            settle_elapsed=tick-ctl->since;
        }
        bool obstacle=path_gap<=obstacle_gap || gap<=obstacle_gap;
        bool release=rest_at>=0 && tick-rest_at>=stopped_s;
        resume=false;
        if (lock.stop(tick,false,obstacle,release)) {
            if (state!="HELD") {
                ++hold_count;
                if (gap<=path_gap) recordTrigger("obstacle","brake_gap",gap,obstacle_gap);
                else recordTrigger("obstacle","path_gap",path_gap,obstacle_gap);
            }
            state="HELD"; if (reason.empty()) reason="obstacle"; ctl->pause(); cmd={};
        } else {
            if (state=="HELD") {
                ++auto_resume_count;
                trigger=Json::Value();
            }
            state="TRACKING"; reason="";
            cmd=ctl->step(tick,pos,velocity);
            if (ctl->phase==Phase::fault) {abort(ctl->fault);return;}
            if (ctl->phase==Phase::arrived && rest_at>=0 && tick-rest_at>=stopped_s) {
                finish("ARRIVED",""); return;
            }
            double next_gap=brakeClearance(grid,obs,pos,velocity,cmd);
            if (next_gap<=obstacle_gap) {
                if (state!="HELD") {
                    ++hold_count;
                    recordTrigger("obstacle","brake_gap",next_gap,obstacle_gap);
                }
                lock.hold(); ctl->pause(); state="HELD"; reason="obstacle"; cmd={};
            }
        }
        if (drive) out.update(cmd,tick,lock.heartbeat);
    }
    Vehicle(const char* file,std::string k,bool enable,bool laser) : drive(enable),laser_only(laser),key(k) {
        std::ifstream f(file);
        if (key.size()<12 || !(f>>cfg) || !cfg["grid"].isObject() || cfg["thresholds_sha256"].asString()!=thresholds_sha256) throw std::runtime_error("config");

        sub<map_msgs::RobotFloorMap>("/current_floormap",[this](const auto&m){
            floor_ok=std::to_string(m.mapId)==cfg["map_id"].asString() &&
                     std::to_string(m.floorId)==cfg["floor_id"].asString();
            if (!floor_ok) {walls_ok=false;abort("map_change");}
        });
        sub<nav_msgs::OccupancyGrid>("/map",[this](const auto&m){readGrid(m);});
        sub<geometry_msgs::PoseStamped>("/tracked_pose",[this](const auto&m){
            if (frame(m.header.frame_id)!="map") {abort("frame");return;}
            if (poses.update(m.header.stamp.toSec(),ros::Time::now().toSec(),now(),pose_timeout))
                pos=pose(m.pose.position,m.pose.orientation);
        });
        sub<nav_msgs::Odometry>("/raw_odom",[this](const auto&m){
            if (frame(m.child_frame_id)!="base_footprint") {abort("odom_frame");return;}
            if (odoms.update(m.header.stamp.toSec(),ros::Time::now().toSec(),now(),pose_timeout))
                velocity={m.twist.twist.linear.x,m.twist.twist.angular.z};
        });
        sub<map_msgs::DriverEntry>("/driver_info",[this](const auto&m){
            driver_at=now();
            driver_ok=m.MotorInitStatus==1 && !m.MotorEnabled && !m.EmergencyStatus && !m.Shutdown &&
                !m.LeftAlarm && !m.RightAlarm && !m.MoveAlarm && !m.StopAlarm && !m.ChargeStatus && m.Power>=20;
            if (!driver_ok) abort("driver");
        });
        sub<I16>("/androidmsg_emergencystatus",[this](const auto&m){emergency=m.data;if(emergency!=32)abort("estop");});
        sub<I16>("/androidmsg_chargestatus",[this](const auto&m){charge=m.data;if(charge!=41)abort("charging");});
        sub<I16>("/androidmsg_locationstatus",[this](const auto&m){location=m.data;if(location!=10)abort("lost");});
        sub<I16>("/location_status",[this](const auto&m){loc_change=m.data;if(m.data!=3&&m.data!=13)abort("lost");});
        sub<I16>("/map_status",[this](const auto&m){mapping=m.data;if(mapping!=0)abort("mapping");});
        sub<I16>("/androidmsg_navigationstatus",[this](const auto&m){task=m.data;manager_at=now();if(task!=2&&task!=83)other();});
        sub<map_msgs::NavigationStatusResult>("/navigation_status",[this](const auto&m){nav=m.status==1;if(nav)other();});
        sub<geometry_msgs::PoseStamped>("/move_base_simple/goal",[this](const auto&){other();});
        sub<List>("/custom_path",[this](const auto&){other();});
        sub<I16>("/navi_stop",[this](const auto&){abort("external_stop");});
        sub<I16>("/task_op",[this](const auto&){other();});
        sub<std_msgs::Int32>("/wall_update",[this](const auto&){walls_ok=false;abort("wall_change");});
        sub<Laser>("/scan",[this](const auto&m){scan(m,0);});
        sub<Laser>("/camera01_scan",[this](const auto&m){scan(m,1);});
        subs.push_back(nh.subscribe("/cmd_vel",5,&Vehicle::manual,this));
        subs.push_back(nh.subscribe("/navi_cmd_vel",5,&Vehicle::navigation,this));
        sub<List>("/orange_pnc/path",[this](const auto&m){path(m);});
        sub<String>("/orange_pnc/heartbeat",[this](const auto&m){heartbeat(m);});
        sub<String>("/orange_pnc/resume",[this](const auto&m){if(state=="HELD" && m.data==id)resume=true;});
        sub<String>("/orange_pnc/stop",[this](const auto&){abort("cancel");});
        if (drive) {cancel=nh.advertise<I16>("/navi_stop",1); out.start(nh);}
    }
};
}
int main(int argc,char**argv) {
    if (argc<3 || argc>5) return 2;
    bool enable=false,laser=false;
    for(int i=3;i<argc;i++) {
        if (std::string(argv[i])=="--enable-output") enable=true;
        else if (std::string(argv[i])=="--supervised-laser-only") laser=true;
        else return 2;
    }
    int fd=open("vehicle.lock",O_CREAT|O_RDWR|O_NOFOLLOW,0600);
    if (fd<0 || flock(fd,LOCK_EX|LOCK_NB)!=0) return 3;
    ros::init(argc,argv,"orange_pnc",ros::init_options::AnonymousName);
    try {
        Vehicle node(argv[1],argv[2],enable,laser);
        auto next=Clock::now();
        while (ros::ok()) {
            ros::spinOnce(); node.update();
            next+=std::chrono::milliseconds(20);
            std::this_thread::sleep_until(next);
            if (Clock::now()>next+std::chrono::milliseconds(20)) next=Clock::now();
        }
    } catch(const std::exception& e) { ROS_ERROR("%s",e.what()); return 1; }
}
