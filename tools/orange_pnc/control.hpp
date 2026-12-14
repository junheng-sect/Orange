#pragma once
#include "thresholds.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace pnc {
constexpr double track = .455, diameter = .170, max_v = .15, max_w = .40;
constexpr double radius = .43589;  // encloses 0.675 x 0.55 m, including the bumper
constexpr double pi = 3.141592653589793;
inline double clamp(double x, double a, double b) { return std::max(a, std::min(b, x)); }
inline double wrap(double x) { return std::atan2(std::sin(x), std::cos(x)); }
struct Pose { double x, y, yaw; };
struct Point : Pose {
    double v, w;
    Point(Pose p, double speed, double rate) : Pose(p), v(speed), w(rate) {}
};
struct Twist { double v = 0, w = 0; };
inline bool valid(Pose p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw); }
inline double dist(Pose a, Pose b) { return std::hypot(a.x-b.x, a.y-b.y); }
inline bool matchesScanPoint(Pose a, Pose b) {
    // Same numeric round-trip tolerance as the board's path echo.
    return dist(a,b)<=1e-7 && std::abs(wrap(a.yaw-b.yaw))<=1e-7;
}
inline Pose predict(Pose p, Twist u, double dt) {
    double mid = p.yaw + u.w*dt/2;
    return {p.x + u.v*dt*std::cos(mid), p.y + u.v*dt*std::sin(mid), p.yaw + u.w*dt};
}
inline double segment(Pose p, Pose a, Pose b, double lo=0, double hi=1) {
    double x=b.x-a.x, y=b.y-a.y;
    return clamp(((p.x-a.x)*x+(p.y-a.y)*y)/std::max(1e-12,x*x+y*y),lo,hi);
}
inline Pose interpolate(Pose a, Pose b, double t) {
    return {a.x+t*(b.x-a.x), a.y+t*(b.y-a.y), a.yaw+t*wrap(b.yaw-a.yaw)};
}
struct Projection {
    double s=0, distance=1e9, lateral=0, heading=0;
    size_t edge=0;
};
class Path {
public:
    std::vector<Point> p;
    std::vector<double> arc{0.}, k, speed;
    explicit Path(std::vector<Point> points) : p(std::move(points)) {
        if (p.size()<2 || p.size()>1000) throw std::invalid_argument("path_size");
        for (size_t i=0; i<p.size(); ++i) {
            const auto &b=p[i];
            if (!valid(b) || !(b.v>0 && b.v<=max_v+1e-6 && b.w>0 && b.w<=max_w+1e-6))
                throw std::invalid_argument("point_or_limit");
            if (!i) continue;
            const auto &a=p[i-1];
            double ds=dist(a,b), curvature=wrap(b.yaw-a.yaw)/ds;
            if (!(ds>=.005 && ds<=.10) || std::abs(curvature)>4.0 ||
                std::abs(wrap(std::atan2(b.y-a.y,b.x-a.x)-a.yaw))>.50)
                throw std::invalid_argument("spacing_heading_or_curvature");
            arc.push_back(arc.back()+ds);
            k.push_back(curvature);
            speed.push_back(std::min({max_v,a.v,b.v,.75*std::min(a.w,b.w)/std::max(.001,std::abs(curvature))}));
        }
        // Back-propagate speed limits. Keep the last sample slow enough to brake using measured roll.
        double next=0;
        for (size_t j=k.size(); j--;) {
            speed[j]=next=std::min(speed[j],std::sqrt(next*next+2*.13*(arc[j+1]-arc[j])));
        }
    }
    size_t edge(double s) const {
        return std::min(k.size()-1,size_t(std::upper_bound(arc.begin(),arc.end(),std::max(s,0.))-arc.begin()-1));
    }
    Pose at(double s) const {
        size_t j=edge(s);
        return interpolate(p[j],p[j+1],clamp((s-arc[j])/(arc[j+1]-arc[j]),0,1));
    }
    Projection project(Pose pose, double progress) const {
        Projection best;
        double lo=std::max(0.,progress-.10), hi=std::min(arc.back(),progress+.22);
        for (size_t j=edge(lo);j<k.size() && arc[j]<=hi;++j) {
            double ds=arc[j+1]-arc[j];
            double t=segment(pose,p[j],p[j+1],std::max(0.,(lo-arc[j])/ds),std::min(1.,(hi-arc[j])/ds));
            Pose foot=interpolate(p[j],p[j+1],t);
            double d=dist(pose,foot);
            if (d<best.distance)
                best={arc[j]+t*ds,d,(pose.y-foot.y)*std::cos(foot.yaw)-(pose.x-foot.x)*std::sin(foot.yaw),
                      wrap(pose.yaw-foot.yaw),j};
        }
        return best;
    }
};
enum class Phase { tracking, brake, align, settle, arrived, fault };
struct Controller {
    Path path;
    Phase phase=Phase::tracking;
    double s=0, since=-1, rest=-1, last=-1;
    Projection error;
    Twist previous;
    const char* fault="";
    // Set only for a verified, site-bound scan transfer.
    const bool scan_transfer;
    explicit Controller(Path route, bool scan=false) : path(std::move(route)), scan_transfer(scan) {}
    static bool insideCorridor(const Projection& e) {
        return e.distance<=corridor_m && std::abs(e.heading)<=pi*corridor_deg/180.;
    }
    bool startAllowed(Pose pose) const {
        if (!valid(pose)) return false;
        if (scan_transfer) return insideCorridor(path.project(pose,0.));
        const auto &start=path.p.front();
        return dist(pose,start)<=station_xy && std::abs(wrap(pose.yaw-start.yaw))<=pi*station_yaw_deg/180.;
    }
    Twist fail(const char* reason) { phase=Phase::fault; fault=reason; return {}; }
    void pause() { previous={}; last=rest=since=-1; }
    Twist step(double now, Pose pose, Twist feedback) {
        if (phase==Phase::fault || phase==Phase::arrived) return {};
        if (!valid(pose) || !std::isfinite(feedback.v+feedback.w+now)) return fail("invalid_feedback");
        if (last>=0 && (now<last || now-last>command_timeout)) return fail("control_gap");
        double dt=last<0?.02:std::min(.04,now-last);
        last=now;
        error=path.project(pose,s);
        if (!insideCorridor(error)) return fail("corridor");
        s=std::max(s,error.s);
        const Point &goal=path.p.back();
        double left=path.arc.back()-s, yaw=wrap(goal.yaw-pose.yaw);
        double v0=std::max(std::abs(feedback.v),previous.v);
        // Measured zero-command roll is about 7/14/41 mm at 0.05/0.10/0.20 m/s.
        double roll=.115*v0+.48*v0*v0;
        if (phase==Phase::tracking && left<=roll+.004) { phase=Phase::brake; since=now; rest=-1; }
        if (phase!=Phase::tracking) {
            if (since<0) since=now;
            if (std::abs(feedback.v)>rest_speed || std::abs(feedback.w)>rest_rate) rest=-1;
            else if (rest<0) rest=now;
            if (scan_transfer) {
                // Entered only at the normal braking point, never during tracking or HELD.
                if (rest>=0 && now-rest>=stopped_s) phase=Phase::arrived;
                return previous=Twist{};
            }
            if (phase==Phase::brake && rest>=0 && now-rest>=.45) {
                if (dist(pose,goal)>station_xy || left>station_xy) return fail("missed_goal");
                phase=std::abs(yaw)>.035 ? Phase::align : Phase::settle;
                rest=-1;
            }
            if (phase==Phase::align) {
                if (dist(pose,goal)>station_xy) return fail("alignment_drift");
                if (std::abs(yaw)>.018) {
                    rest=-1;
                    double amount=std::min({.16,goal.w,std::max(.055,1.6*std::abs(yaw))});
                    return previous=Twist{0,std::copysign(amount,yaw)};
                }
                phase=Phase::settle;
            }
            if (phase==Phase::settle && rest>=0 && now-rest>=stopped_s) {
                if (dist(pose,goal)>station_xy || left>station_xy || std::abs(yaw)>pi*station_yaw_deg/180.) return fail("not_parked");
                phase=Phase::arrived;
            }
            return previous=Twist{};
        }
        size_t j=path.edge(s);
        double v=std::min({path.speed[j],previous.v+.24*dt,std::sqrt(.26*left),
                           std::max(.035,1.65*left)});
        // Preview the reference rate through the measured angular servo lag.
        size_t preview=path.edge(s+.26*v);
        double wmax=std::min({max_w,path.p[j].w,path.p[j+1].w});
        double curvature=path.k[preview];
        double gain=curvature*std::cos(error.heading)/(1-curvature*error.lateral)-26*error.lateral;
        double correction=-2.45*error.heading;
        if (std::abs(v*gain+correction)>wmax && std::abs(gain)>1e-8)
            v=std::min(v,std::max(.0,(wmax-std::copysign(1.,gain)*correction)/std::abs(gain)));
        double w=clamp(v*gain+correction,-wmax,wmax);
        return previous=Twist{v,w};
    }
};
} // namespace pnc
