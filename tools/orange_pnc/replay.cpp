#include "control.hpp"
#include <iostream>
#include <iomanip>
using namespace pnc;
int main(int argc, char** argv) {
    bool scan=argc==2 && std::string(argv[1])=="--scan-transfer";
    if (argc!=1 && !scan) return 2;
    size_t n;
    std::cout<<std::setprecision(12);
    while (std::cin>>n) {
        std::vector<Point> points;
        for (size_t i=0;i<n;++i) {
            Pose p; double v,w;
            if (!(std::cin>>p.x>>p.y>>p.yaw>>v>>w)) return 2;
            points.emplace_back(p,v,w);
        }
        Controller c{Path(points),scan};
        Pose p; Twist u; double t;
        while (std::cin>>t && t>=0) {
            if (!(std::cin>>p.x>>p.y>>p.yaw>>u.v>>u.w)) return 3;
            auto cmd=c.step(t,p,u);
            std::cout<<cmd.v<<" "<<cmd.w<<" "<<c.s<<" "<<c.error.distance<<" "<<int(c.phase)<<" "<<c.fault<<std::endl;
        }
    }
}
