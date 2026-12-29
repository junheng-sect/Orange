#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <stdexcept>
#include <utility>
#include <vector>

namespace ugv {
struct Params {
    double max_v=.30, max_w=.60, min_turn_w=.06, accel_v=.30, resample_ds=.05;
    double goal_xy_tol=.05, goal_yaw_tol_deg=3.;
    double body_radius=.436, obstacle_margin=.10, lookahead_obs_m=1.50, obstacle_hold_s=2.;
    double rest_speed=.01, rest_yaw_rate=.05, rest_hold_s=1., zero_hold_s=.6;
    double steering_preview_s=.30;
};
inline bool d05Profile(const std::string& profile) {
    return profile=="d05c3" || profile=="d05c3t";
}
inline bool standardArrival(const Params& cfg) {
    const Params standard;
    return cfg.rest_speed==standard.rest_speed && cfg.rest_yaw_rate==standard.rest_yaw_rate
        && cfg.rest_hold_s==standard.rest_hold_s && cfg.goal_yaw_tol_deg==standard.goal_yaw_tol_deg
        && cfg.goal_xy_tol==standard.goal_xy_tol;
}
// 非默认速度只在独立进程中使用。D05 的双姿态车令保留原转向、末端制动和停稳曲线。
inline Params mnProfile(Params base, const std::string& profile) {
    if (profile.empty()) return base;
    if (d05Profile(profile)) {
        if (base.max_v!=Params{}.max_v || base.accel_v!=Params{}.accel_v || base.max_w!=Params{}.max_w)
            throw std::invalid_argument("D05 C3 requires standard PNC limits");
        if (profile=="d05c3t" && !standardArrival(base))
            throw std::invalid_argument("D05 C3T requires standard arrival settings");
        return mnProfile(base,"c3");
    }
    if (profile=="d06") {
        // 只给首站三姿态车令选用。普通段及避障前视仍从安装配置读取。
        if (base.max_v!=Params{}.max_v || base.accel_v!=Params{}.accel_v)
            throw std::invalid_argument("D06 requires standard PNC limits");
        base.max_v=.60;
        base.steering_preview_s=.50;
        return base;
    }
    const double speeds[]={.35,.40,.45,.60};
    if (profile.size()!=2 || (profile[0]!='c' && profile[0]!='v') ||
        profile[1]<'1' || profile[1]>'4') throw std::invalid_argument("invalid MN profile");
    base.max_v=speeds[profile[1]-'1'];
    if (profile[0]=='c') base.accel_v=base.max_v;
    return base;
}

inline bool allowRoofCommand(const std::string& profile, bool mn, bool home, bool improved, bool first) {
    // D05 只用两姿态普通 MN 车令。D06 首条必须三姿态连续进站，随后恢复普通换列。
    if (d05Profile(profile)) return mn && !improved && !home;
    if (profile=="d06") return mn && !improved && home==first;
    return true;
}
struct Pose { double x=0, y=0, yaw=0; };
struct Twist { double v=0, w=0; };
using Path = std::vector<Pose>;
using Stamp = unsigned long long;

// 每条行车指令单独计数。只在收到有效扫描时调用，控制循环不能替代激光帧。
struct ObstacleGate {
    int limit=0, count=0;
    Stamp first=0, last=0;

    bool enabled() const { return limit>0; }
    bool confirmed() const { return enabled() && count>=limit; }
    bool observe(Stamp stamp, bool hit) {
        if (!enabled() || confirmed() || stamp<=last) return false;
        last=stamp;
        if (!hit) {
            count=0;
            first=0;
        } else if (++count==1) first=stamp;
        return true;
    }
};
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double dist(Pose a, Pose b) { return std::hypot(b.x-a.x, b.y-a.y); }
inline double bearing(Pose a, Pose b) { return std::atan2(b.y-a.y, b.x-a.x); }
inline Pose mix(Pose a, Pose b, double t) { return {a.x+t*(b.x-a.x), a.y+t*(b.y-a.y)}; }
inline double project(Pose p, Pose a, Pose b) {
    double x=b.x-a.x, y=b.y-a.y;
    return std::min(1., std::max(0., ((p.x-a.x)*x+(p.y-a.y)*y)/std::max(1e-16,x*x+y*y)));
}

// 在原折线上按累计弧长取样。重复点不计长度，终点 yaw 单独用于停车转正。
inline Path resamplePath(const Path& raw, double ds) {
    if (raw.empty()) return {};
    if (!(ds>0)) ds=Params{}.resample_ds;
    Path out{raw.front()};
    double s=0, next=ds;
    for (size_t i=1; i<raw.size(); ++i) {
        double d=dist(raw[i-1],raw[i]);
        while (next < s+d) {
            out.push_back(mix(raw[i-1], raw[i], (next-s)/d));
            next+=ds;
        }
        s+=d;
    }
    if (dist(out.back(),raw.back())>1e-8) out.push_back(raw.back());
    out.back()=raw.back();
    for (size_t i=0; i+1<out.size(); ++i) out[i].yaw=bearing(out[i],out[i+1]);
    return out;
}
inline Path makeLinePath(Pose from, Pose goal, double ds) {
    return resamplePath({from,goal},ds);
}

struct Controller {
    Params cfg;
    std::string state="IDLE";
    Path path;
    std::vector<double> arc, speed;
    size_t edge=0;
    double s=0, previous=0, rest=-1, clear=-1;
    bool turning=false, aligning=false, blocked=false;
    // 仅 MN 的显式连续进站和优化换列使用。普通 start 每次都恢复旧曲线。
    bool paced=false, line_pending_scan=false;
    Pose departure;
    bool d05C3Active(bool timed=false) const {
        const auto c3=mnProfile(Params{},"c3");
        return !paced && cfg.max_v==c3.max_v && cfg.accel_v==c3.accel_v && cfg.max_w==c3.max_w
            && (!timed || standardArrival(cfg));
    }
    double yawTolerance() const { return cfg.goal_yaw_tol_deg*std::acos(-1.)/180.; }
    bool validApproach(Pose start, Pose turn_pose, Pose goal) const {
        // 三个姿态表达原地转向和前进，不接收可任意绕行的多点路线。
        const double angle=dist(start,goal)<=cfg.goal_xy_tol ? goal.yaw : bearing(start,goal);
        return dist(start,turn_pose)==0. && std::abs(wrap(angle-turn_pose.yaw))<=yawTolerance();
    }

    Twist stop() {
        path.clear();
        blocked=false;
        state="IDLE";
        return {};
    }
    void start(Pose ugv, Path raw, bool use_pace=false) {
        if (raw.empty()) return;
        turning=raw.size()==1;
        paced=use_pace;
        line_pending_scan=false;
        departure=ugv;
        if (!turning && dist(ugv,raw.front())>cfg.goal_xy_tol) raw.insert(raw.begin(),ugv);
        // 转向时先检查车到目标的线段，转完再从实际位置生成跟踪路径。
        prepare(turning ? Path{ugv,raw.back()} : resamplePath(raw,cfg.resample_ds));
        rest=-1;
        aligning=false;
        state="MOVING";
    }
    void prepare(Path points) {
        path=std::move(points);
        edge=0;
        s=previous=0;
        arc.assign(path.size(),0);
        speed.assign(path.size(),0);
        for (size_t i=1; i<path.size(); ++i) arc[i]=arc[i-1]+dist(path[i-1],path[i]);
        // 从终点回推弯道限速与制动距离，末点朝向不参与曲率。
        for (size_t i=path.size()-1; i-- > 0;) {
            double ds=arc[i+1]-arc[i];
            double k=ds>0 && i+2<path.size() ? wrap(path[i+1].yaw-path[i].yaw)/ds : 0.;
            speed[i]=std::min({cfg.max_v, .75*cfg.max_w/std::max(.001,std::abs(k)),
                               std::sqrt(speed[i+1]*speed[i+1]+.26*ds)});
        }
    }
    Pose at(double u) const {
        if (u>=arc.back()) return path.back();
        size_t i=std::upper_bound(arc.begin(),arc.end(),u)-arc.begin()-1;
        return mix(path[i],path[i+1],(u-arc[i])/(arc[i+1]-arc[i]));
    }
    void advance(Pose ugv) {
        // 只在当前弧长附近向前投影，闭环起点不能跳到终点。
        double best=dist(ugv,at(s)), end=s+.22;
        for (size_t i=edge; i+1<path.size() && arc[i]<end; ++i) {
            double t=project(ugv,path[i],path[i+1]);
            double u=arc[i]+t*(arc[i+1]-arc[i]), d=dist(ugv,mix(path[i],path[i+1],t));
            if (u>=s && d<best) { best=d; s=u; edge=i; }
        }
        while (edge+1<arc.size() && arc[edge+1]<=s) ++edge;
    }
    bool obstacle(Pose ugv, const Path& hits) const {
        double radius=cfg.body_radius+cfg.obstacle_margin;
        double end=std::min(arc.back(),s+cfg.lookahead_obs_m);
        Pose first=at(s), last=at(end);
        for (Pose p : hits) {
            if (dist(p,ugv)<=radius) return true;
            if (dist(p,first)>radius+(end-s)) continue;
            Pose a=first;
            for (size_t i=edge+1; i<path.size() && arc[i-1]<end; ++i) {
                Pose b=arc[i]<end ? path[i] : last;
                if (dist(p,mix(a,b,project(p,a,b)))<=radius) return true;
                a=b;
            }
        }
        return false;
    }
    Twist turn(double yaw) {
        previous=0;
        double rate=std::max(cfg.min_turn_w,1.6*std::abs(yaw));
        return {0,std::copysign(std::min(cfg.max_w,rate),yaw)};
    }
    Twist step(Pose ugv, Twist measured, double odom_time, const Path& hits, double scan_time) {
        if (state!="MOVING") return {};
        advance(ugv);
        if (obstacle(ugv,hits)) { blocked=true; clear=-1; }
        else if (blocked) {
            if (clear<0) clear=scan_time;
            blocked=scan_time-clear<cfg.obstacle_hold_s;
        }
        if (blocked) { previous=0; rest=-1; return {}; }
        return track(ugv,measured,odom_time);
    }

    Twist track(Pose ugv, Twist measured, double odom_time) {
        Pose goal=path.back();
        double left=arc.back()-s, gap=dist(ugv,goal);
        double tol=yawTolerance();
        if (paced && turning) {
            // 车图已按起点位置容差扩大胶囊。偏出该范围不能从新位置直接发车。
            if (dist(ugv,departure)>cfg.goal_xy_tol) return stop();
            if (gap<=cfg.goal_xy_tol) aligning=true;
        }
        double v0=std::max(previous,std::abs(measured.v));
        double roll=.115*v0+.48*v0*v0;  // M65 实测零指令滑行距离
        // 轮速反馈有窗口延迟。末端同时看上一指令的滑行量和实测制动距离，
        // 避免把旧轮速重复计入延迟项。超过站位容差仍保留完整滑行量。
        if (paced && roll<=cfg.goal_xy_tol)
            roll=std::max(.115*previous+.48*previous*previous,.48*v0*v0);
        // 到达刹车点后只转正，滑过终点也不再掉头回追。
        aligning=aligning || left<=roll+.004 || (arc.back()<=cfg.goal_xy_tol && gap<=cfg.goal_xy_tol);
        if (aligning) {
            previous=0;
            bool still=std::abs(measured.v)<=cfg.rest_speed && std::abs(measured.w)<=cfg.rest_yaw_rate;
            double yaw=wrap(goal.yaw-ugv.yaw);
            if (!still || std::abs(yaw)>tol) rest=-1;
            else if (rest<0) rest=odom_time;
            else if (odom_time-rest>=cfg.rest_hold_s) state="ARRIVED";
            if (std::abs(measured.v)>cfg.rest_speed || std::abs(yaw)<=tol) return {};
            return turn(yaw);
        }

        rest=-1;
        if (turning) {
            double yaw=wrap(bearing(ugv,goal)-ugv.yaw);
            if (std::abs(yaw)>tol) return turn(yaw);
            // 仅等待低速反馈，不把中间转向当作一次完整到站。
            if (paced && (std::abs(measured.w)>cfg.rest_yaw_rate ||
                          std::abs(measured.v)>cfg.rest_speed)) return {};
            prepare(makeLinePath(ugv,goal,cfg.resample_ds));
            left=arc.back();
            turning=false;
            if (paced) {
                line_pending_scan=true;
                return {};
            }
        }
        const double lookahead=.15+cfg.steering_preview_s*previous;
        Pose target=at(s+lookahead);
        // 只延伸转向前视点。末段切向来自倒数第二点，避障、刹车和转正仍用真实路径。
        if (lookahead>left && path.size()>=2) {
            const double extra=lookahead-left;
            double tangent=path[path.size()-2].yaw;
            // 同方向小角度纠偏只改跟踪前视，不将 S29 末端掉头写入直线路径。
            if (paced && std::abs(wrap(goal.yaw-tangent))<=tol) tangent=goal.yaw;
            target.x+=extra*std::cos(tangent);
            target.y+=extra*std::sin(tangent);
        }
        double alpha=wrap(bearing(ugv,target)-ugv.yaw);
        if (std::abs(alpha)>std::acos(-1.)/2) {
            if (paced && std::abs(measured.v)>cfg.rest_speed) return {};
            return turn(alpha);
        }
        double k=2*std::sin(alpha)/std::max(.001,dist(ugv,target));  // Pure Pursuit
        double remaining=std::max(left,gap);
        // 优化段末端沿已有制动包络减速，零速滑行模型决定实际刹车点。
        // 保持前进、弯道限速、原地对正前的实测停车许可与最终停稳检查。
        double v=std::min({edge+1<path.size() ? speed[edge] : cfg.max_v,
                           previous+cfg.accel_v*.02, std::sqrt(.26*remaining),
                           cfg.max_w/std::max(.001,std::abs(k))});
        if (!paced) v=std::min(v,std::max(.035,1.65*remaining));
        previous=v;
        return {v,v*k};
    }
};
// 专用短程命令只接受一次。普通导航保留原来的清障续走策略。
struct RoofTrip {
    Stamp id=0;
    ObstacleGate gate;
    std::string result="READY";
    bool active() const { return result=="MOVING"; }
    bool begin(Stamp stamp, bool ready, int obstacle_frames=0) {
        if (!stamp || stamp<=id || active()) return false;
        id=stamp;
        gate=ObstacleGate{obstacle_frames};
        result=ready ? "MOVING" : "REJECTED";
        return ready;
    }
    Twist cancel(Controller& control, const std::string& reason) {
        if (active()) result=reason;
        return control.stop();
    }
    Twist observe(Controller& control, Twist u) {
        if (!active()) return u;
        if (control.blocked) return cancel(control,"OBSTACLE");
        if (control.state=="IDLE") return cancel(control,"CANCELLED");
        if (control.state=="ARRIVED") result="ARRIVED";
        return u;
    }
    bool scan(Controller& control, Pose ugv, const Path& hits, Stamp stamp) {
        if (!active() || !gate.enabled() || stamp<=gate.last || gate.confirmed()) return false;
        control.advance(ugv);
        bool accepted=gate.observe(stamp,control.obstacle(ugv,hits));
        // 不重置连续命中计数，仅要求转后新直线有一帧有效扫描。
        if (accepted) control.line_pending_scan=false;
        return accepted;
    }
    Twist step(Controller& control, Pose ugv, Twist measured, double odom_time,
               const Path& hits, double scan_time) {
        if (!active() || !gate.enabled())
            return observe(control,control.step(ugv,measured,odom_time,hits,scan_time));
        if (gate.confirmed()) return cancel(control,"OBSTACLE");
        if (!gate.last || control.line_pending_scan) return {};  // 新车段须先收到一帧有效激光，不复用上一段
        control.advance(ugv);
        return observe(control,control.track(ugv,measured,odom_time));
    }
};
} // namespace ugv
