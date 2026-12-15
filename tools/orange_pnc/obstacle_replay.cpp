// Offline harness, no ROS. Use the same C++ path, braking and interlock code as the vehicle.
#include "safety.hpp"
#include <iostream>

int main() {
    using namespace pnc;
    Grid grid{100, 80, -2, -2, .05, std::vector<int8_t>(8000)};
    std::vector<Point> points;
    for (int i=0;i<=50;++i) points.emplace_back(Pose{i*.04,0,0},.15,.40);
    Controller ctl{Path(points)};
    Interlock guard;
    Stamp stamp;
    double now,x,v,obs;
    bool scan,heartbeat;
    Twist cmd;
    while (std::cin>>now>>x>>v>>obs>>scan>>heartbeat) {
        Pose p{x,0,0};
        if (scan) stamp.update(10+now,10+now,now);
        if (heartbeat) guard.heartbeat=now;
        std::vector<Pose> cloud;
        if (obs>0) cloud.push_back({obs,0,0});
        double gap=brakeClearance(grid,cloud,p,{v,0},cmd);
        // Hold on obstacle or missing scans, auto-resume after obstacle_hold clear; latch lost heartbeat.
        bool obstacle=!stamp.fresh(now) || blocked(ctl.path,ctl.s,p,cloud) || gap<=obstacle_gap;
        bool stationary=std::abs(v)<=rest_speed;
        if (guard.stop(now,gap<0,obstacle,stationary)) {
            cmd={};
            ctl.pause();
        } else {
            cmd=ctl.step(now,p,{v,0});
            if (brakeClearance(grid,cloud,p,{v,0},cmd)<=obstacle_gap) {
                guard.hold();
                ctl.pause();
                cmd={};
            }
        }
        if (ctl.phase==Phase::fault) return 2;
        std::cout<<cmd.v<<" "<<guard.held<<" "<<guard.latched<<" "<<ctl.s<<" "
                 <<(ctl.phase==Phase::arrived)<<std::endl;
    }
}
