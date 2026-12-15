#pragma once
#include "control.hpp"
#include <cstdint>
#include <string>
namespace pnc {
struct Grid {
    int width=0, height=0;
    double x=0,y=0,r=0;
    std::vector<int8_t> cells;
    bool contains(Pose p) const {
        double limit=radius+margin+r/std::sqrt(2.);
        return valid(p) && r>0 && r<=.10 && width>0 && height>0 &&
               cells.size()==size_t(width)*size_t(height) &&
               p.x>=x+limit && p.y>=y+limit && p.x<=x+r*width-limit && p.y<=y+r*height-limit;
    }
    bool free(Pose p) const {
        if (!contains(p)) return false;
        double limit=radius+margin+r/std::sqrt(2.);
        for (int j=int((p.y-y-limit)/r); j<=std::min(height-1,int((p.y-y+limit)/r)); ++j) {
            for (int i=int((p.x-x-limit)/r); i<=std::min(width-1,int((p.x-x+limit)/r)); ++i) {
                int z=cells.at(j*width+i);
                if ((z<0 || z>=50) && std::hypot(x+(i+.5)*r-p.x,y+(j+.5)*r-p.y)<=limit) return false;
            }
        }
        return true;
    }
};
// The inset grid rectangle is convex, so checking all vertices covers all edges.
inline bool pathInBounds(const Grid& grid, const Path& path) {
    for (const auto& p : path.p) if (!grid.contains(p)) return false;
    return !path.p.empty();
}
inline bool gridClear(const Grid& grid, const Path& path, double from=0) {
    for (double s=from; s<path.arc.back(); s+=.01) if (!grid.free(path.at(s))) return false;
    return grid.free(path.p.back());
}
inline double clearance(const std::vector<Pose>& obstacles, Pose a, Pose b) {
    double nearest=100.;
    for (const Pose& p:obstacles) {
        double t=segment(p,a,b);
        nearest=std::min(nearest,std::hypot(a.x+t*(b.x-a.x)-p.x,a.y+t*(b.y-a.y)-p.y));
    }
    return nearest-radius;
}
inline double stoppingDistance(double speed) {
    // Includes telemetry, servo delay and the loss-of-command watchdog observed on M65.
    return 1.05*speed+speed*speed/(2*.45);
}
inline double brakeClearance(const Grid& grid, const std::vector<Pose>& obs, Pose pose,
                             Twist measured, Twist command) {
    // Check both the current and the requested turn through a conservative braking distance.
    double speed=std::max(std::abs(measured.v),std::abs(command.v));
    double min_gap=clearance(obs,pose,pose);
    if (!grid.free(pose)) return -1;
    if (speed<.001) return min_gap;
    for (double rate : {measured.w,command.w,0.}) {
        Pose p=pose;
        double sign=measured.v<-.01 ? -1. : 1.;
        for (double d=0;d<stoppingDistance(speed);d+=.01) {
            Pose q=predict(p,{sign*speed,rate},.01/speed);
            if (!grid.free(q)) return -1;
            min_gap=std::min(min_gap,clearance(obs,p,q));
            p=q;
        }
    }
    return min_gap;
}
inline double pathClearance(const Path& path, double s, Pose pose, const std::vector<Pose>& obs) {
    Pose a=pose;
    double gap=100.;
    for (size_t i=path.edge(s)+1;i<path.p.size();++i) {
        Pose b=path.p[i];
        gap=std::min(gap,clearance(obs,a,b));
        a=b;
    }
    return gap;
}
inline bool blocked(const Path& path, double s, Pose pose, const std::vector<Pose>& obs) {
    return pathClearance(path,s,pose,obs)<=obstacle_gap;
}
// Driver feedback on /navi_cmd_vel can decay by halves after a zero command.
// Match both components to the same recent command, never just a speed range.
inline bool reflectedTwist(Twist u, Twist sent, bool zeroing) {
    const auto match=[&](double k) {
        return std::abs(sent.v*k-u.v)<1e-6 && std::abs(sent.w*k-u.w)<1e-6;
    };
    if (match(1)) return true;
    if (!zeroing) return false;
    return match(.5) || match(.25);
}
// The chassis independently smooths yaw (even while ramping up linear speed).
// Only used for frames from /robot_driver, never for planner or joystick messages.
struct DriverEnvelope {
    double min_w=0.,max_w=0.,max_linear=0.;
    void include(Twist u) {
        max_linear=std::max(max_linear,u.v);
        min_w=std::min(min_w,u.w);
        max_w=std::max(max_w,u.w);
    }
    void decelerating(Twist previous, Twist current) {
        // Observed driver slew is ~1.2 rad/s^2 at a curvature discontinuity.
        // Only allow an out-of-window component if it is strictly returning to zero.
        if (std::abs(current.w)+1e-5<std::abs(previous.w)) include({0,previous.w});
        if (current.v+1e-5<previous.v) include({previous.v,0});
    }
    bool permits(Twist u) const {
        return u.v>=0 && u.v<=max_linear+1e-6 && u.w>=min_w-1e-6 && u.w<=max_w+1e-6 &&
            u.v<=max_v+1e-6 && std::abs(u.w)<=pnc::max_w+1e-6;
    }
};
struct Stamp {
    double source=-1, rx=-1;
    bool update(double stamp, double wall, double now, double timeout=scan_timeout) {
        if (!(stamp>source && stamp>0 && wall-stamp>=-.05 && wall-stamp<=timeout)) return false;
        source=stamp; rx=now;
        return true;
    }
    bool fresh(double now, double timeout=scan_timeout) const { return rx>=0 && now>=rx && now-rx<=timeout; }
};
// A supervised laser session may begin without depth. Once seen, it is monitored.
inline bool lowerReady(bool laser_only, bool seen, bool invalid, const Stamp& scan, double now) {
    return !invalid && ((laser_only && !seen) || scan.fresh(now));
}
// Called under Output's mutex by both the producer and the independent zero-output loop.
// A delayed update must never refresh an already expired command.
struct CommandLease {
    double until=-1;
    bool expired(double t) const { return until>=0 && t>until; }
    bool renew(double tick, double heartbeat, double t) {
        if (expired(t) || t<tick || heartbeat<0) return false;
        until=std::min(tick,heartbeat)+command_timeout;
        return !expired(t);
    }
};
struct LoopStats {
    unsigned count=0;
    double peak=0, duration=0;
    bool observe(double gap) {
        if (gap>loop_warn) {
            ++count;
            peak=std::max(peak,gap);
            duration+=gap-loop_warn;
        }
        return gap>command_timeout;
    }
};
struct Interlock {
    double heartbeat=-1,clear=-1;
    bool held=false,latched=false;
    void hold() { held=true; clear=-1; }
    bool stop(double now, bool fault, bool obstacle, bool resume) {
        latched=latched || fault || heartbeat<0 || now<heartbeat || now-heartbeat>command_timeout;
        if (obstacle) hold();
        else if (held && clear<0) clear=now;
        if (held && !latched && resume && !obstacle && now-clear>=obstacle_hold) held=false;
        return held || latched;
    }
};
} // namespace pnc
