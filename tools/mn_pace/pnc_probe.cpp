// 仅供离线模型通过 ctypes 驱动原控制器。每次试验独立初始化，不连接 ROS。
#include "control.hpp"

static ugv::Controller car;
static ugv::RoofTrip trip;

// limits 传入普通档速度和加速度，并回传控制器实际选用的两项参数。
extern "C" bool reset_car(const double *a, const double *b, double *limits,
                          const char *profile, int frames, bool continuous, bool paced) {
    car = {};
    trip = {};
    car.cfg.max_v = limits[0];
    car.cfg.accel_v = limits[1];
    try {
        if (paced) car.cfg = ugv::mnProfile(car.cfg, profile);
    } catch (const std::invalid_argument&) {
        return false;
    }
    limits[0] = car.cfg.max_v;
    limits[1] = car.cfg.accel_v;
    ugv::Pose x{a[0],a[1],a[2]}, y{b[0],b[1],b[2]};
    car.start(x, continuous ? ugv::Path{y} : ugv::Path{x,y}, paced);
    return trip.begin(1, true, frames);
}

extern "C" int step_car(double *p, double *wheel, double stamp, int scan, double *command) {
    ugv::Pose pose{p[0],p[1],p[2]};
    if (scan) trip.scan(car, pose, {}, scan);
    auto u = trip.step(car, pose, {wheel[0],wheel[1]}, stamp, {}, stamp);
    command[0] = u.v;
    command[1] = u.w;
    if (trip.result == "ARRIVED") return 2;
    if (trip.result != "MOVING") return -1;
    return car.rest >= 0 ? 1 : 0;
}
