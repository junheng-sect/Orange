#include "control.hpp"
#include <cassert>
using namespace ugv;

static bool zero(Twist u) { return u.v==0 && u.w==0; }

static void scanConfirmation() {
    // 转向、发车、前方路径及后方车体。控制周期重复读取不构成第二帧。
    for (bool turn : {true,false}) {
        Controller c;
        RoofTrip trip;
        assert(trip.begin(11,true,3));
        c.start({},{{},turn ? Pose{0,0,1} : Pose{2,0}});
        const Path hits=turn ? Path{{-.50,0}} : Path{{1.,0},{1.1,0}};
        auto tick=[&] { return trip.step(c,{}, {},0,hits,0); };
        auto moving=[&] {
            Twist u=tick();
            return turn ? u.w>0 && u.v==0 : u.v>0;
        };
        assert(zero(tick()) && !trip.scan(c,{},hits,0));
        assert(trip.scan(c,{},hits,20) && moving());
        for (int i=0; i<10; ++i) assert(moving());
        assert(!trip.scan(c,{},hits,20) && !trip.scan(c,{},{},19));
        assert(trip.gate.count==1 && trip.scan(c,{},hits,21) && moving());
        assert(trip.gate.count==2 && trip.scan(c,{},{},22) && moving());
        assert(!trip.gate.count && !trip.gate.first);
        for (Stamp n=23; n<=25; ++n) {
            assert(trip.scan(c,{},hits,n));
            if (n<25) assert(moving());
        }
        assert(!trip.scan(c,{},{},26) && trip.gate.confirmed());
        assert(zero(tick()) && trip.result=="OBSTACLE" && c.path.empty());
        assert(trip.gate.first==23 && trip.gate.last==25);
        assert(!trip.begin(11,true,3) && zero(tick()));
        trip.cancel(c,"CANCELLED");
        assert(trip.result=="OBSTACLE" && trip.begin(12,true,3));
        c.start({},{{},{2,0}});
        assert(!trip.gate.count && zero(tick()));
        assert(trip.scan(c,{},hits,27) && tick().v>0);
        assert(zero(trip.cancel(c,"CANCELLED")) && trip.result=="CANCELLED");
        assert(!trip.scan(c,{},hits,28) && zero(tick()));
        // 同一进程的下一条非巡检路线恢复原有首帧停车。
        assert(trip.begin(13,true));
        c.start({},{{},{2,0}});
        assert(zero(tick()) && trip.result=="OBSTACLE");
    }
    for (int n=1; n<=10; ++n) {
        for (int bits=0; bits<(1<<n); ++bits) {
            ObstacleGate gate{3};
            int expected=0;
            for (int i=0; i<n; ++i) {
                bool hit=bits&(1<<i);
                if (expected<3) expected=hit ? expected+1 : 0;
                gate.observe(i+1,hit);
                assert(gate.count==expected && gate.confirmed()==(expected==3));
            }
        }
    }
}

static void terminalPreview() {
    Controller c;
    // 沿 +Y 入站，停车朝向 +X。剩 3 cm、横偏 4 mm 时仍按 18 cm 前视纠偏。
    Pose ugv{.004,.17,std::acos(-1.)/2}, goal{0,.20,0};
    c.start({},{{},goal});
    c.previous=.10;
    double radius=c.cfg.body_radius+c.cfg.obstacle_margin;
    Twist u=c.step(ugv,{.10,0},0,{{0,goal.y+radius+.001}},0);
    assert(u.v>0 && std::abs(u.w/u.v-2*.004/(.18*.18+.004*.004))<1e-9);
    assert(dist(c.path.back(),goal)==0 && c.path.back().yaw==goal.yaw);
    assert(std::abs(c.arc.back()-.20)<1e-9);
    assert(c.obstacle(ugv,{{0,goal.y+radius-.001}}));
    assert(!c.obstacle(ugv,{{0,goal.y+radius+.001}}));

    // 在真实终点前刹车，停下后按目标 yaw 转正。
    ugv.y=.19;
    assert(zero(c.step(ugv,{.10,0},.2,{},.2)) && c.aligning);
    u=c.step(ugv,{},.4,{},.4);
    assert(u.v==0 && u.w<0);
}

// 用差速底盘运动学闭环跑到停车，包含初始朝向偏差与终点转正。
static void drive(Pose ugv, Path raw) {
    Controller c;
    c.start(ugv,raw);
    Twist u;
    double stopped=0;
    for (int i=0; i<4000 && c.state=="MOVING"; ++i) {
        Twist next=c.step(ugv,u,i*.02,{},i*.02);
        assert(next.v>=0 && next.v<=c.cfg.max_v && std::abs(next.w)<=c.cfg.max_w+1e-9);
        assert(next.v-u.v<=c.cfg.accel_v*.02+1e-9);
        u=next;
        stopped=zero(u) ? stopped+.02 : 0;
        ugv.x+=u.v*.02*std::cos(ugv.yaw+u.w*.01);
        ugv.y+=u.v*.02*std::sin(ugv.yaw+u.w*.01);
        ugv.yaw+=u.w*.02;
    }
    assert(c.state=="ARRIVED" && stopped>=1.);
    assert(dist(ugv,raw.back())<=.05 && std::abs(wrap(ugv.yaw-raw.back().yaw))<=3*std::acos(-1.)/180.);
    assert(zero(c.step(ugv,{},100,{},100)));
}

static void continuousEntry() {
    const double pi=std::acos(-1.);
    const Pose start{0,0,-pi/2}, turn{0,0,0}, end{.87,0,pi*.85};
    Controller c;
    assert(c.validApproach(start,turn,end));
    assert(!c.validApproach(start,start,end));
    assert(!c.validApproach(start,{.01,0,0},end));
    RoofTrip r;
    assert(r.begin(1,true,3));
    c.start(start,{end},true);
    auto tick=[&](Pose pose,Twist speed,double t) {
        return r.step(c,pose,speed,t,{},t);
    };
    assert(zero(tick(start,{},0)));
    assert(r.scan(c,start,{},1));
    assert(tick(start,{},0).w>0);
    assert(zero(tick(turn,{0,.2},.1)) && c.turning);
    Pose ready{.003,0,0};
    assert(zero(tick(ready,{},.2)) && !c.turning);
    assert(c.path.front().x==ready.x && r.active() && c.line_pending_scan);
    assert(zero(tick(ready,{},.22)));
    assert(!r.scan(c,ready,{},1) && zero(tick(ready,{},.24)));
    assert(r.scan(c,ready,{},2) && tick(ready,{},.26).v>0);
    // 进站过程中不执行终点掉头，刹车后等线速度回落才转正。
    for (int i=1;i<=8;++i) {
        Twist u=tick({i*.1,0,0},{.2,0},.26+i*.5);
        assert(u.v>0 && std::abs(u.w)<1e-9);
    }
    assert(zero(tick({.86,0,0},{.15,0},4.6)) && c.aligning);
    assert(zero(tick({.87,0,0},{.02,0},4.7)));
    assert(tick({.87,0,0},{},4.8).w>0);
    assert(zero(tick(end,{},10)) && r.active());
    assert(zero(tick(end,{},10.95)) && r.active());
    assert(zero(tick(end,{},11)) && r.result=="ARRIVED");

    // 车位移出预检胶囊、转向后连续遇障，都不能开始直行。
    assert(r.begin(2,true,3));
    c.start(start,{end},true);
    assert(r.scan(c,start,{},3) && zero(tick({.06,0,0},{},12)));
    assert(r.result=="CANCELLED" && c.state=="IDLE");
    assert(r.begin(3,true,3));
    c.start(start,{end},true);
    assert(r.scan(c,start,{{.1,0}},4));
    assert(zero(tick(turn,{},13)));
    assert(r.scan(c,turn,{{.1,0}},5) && r.scan(c,turn,{{.1,0}},6));
    assert(zero(tick(turn,{},13.1)) && r.result=="OBSTACLE");

    // 相同速度下比较末端减速曲线，启动普通路径必须彻底恢复旧策略。
    auto approach=[&](bool enhanced){
        c.start({},{{},{.2,0}},enhanced);
        c.previous=.1;
        return c.step({.15,0,0},{.1,0},14,{},14).v;
    };
    double legacy=approach(false), optimized=approach(true);
    assert(optimized>legacy && optimized<=c.cfg.max_v);
    assert(legacy==approach(false) && !c.paced && !c.line_pending_scan);
}

static void d05C3() {
    const Params ordinary;
    const auto selected=mnProfile(ordinary,"d05c3");
    const auto timed=mnProfile(ordinary,"d05c3t");
    assert(timed.max_v==selected.max_v && timed.accel_v==selected.accel_v);
    assert(timed.rest_hold_s==1. && timed.rest_speed==.01 && timed.rest_yaw_rate==.05);
    assert(timed.goal_xy_tol==.05 && timed.goal_yaw_tol_deg==3.);
    for (auto field : {&Params::rest_hold_s,&Params::rest_speed,&Params::rest_yaw_rate,
                       &Params::goal_xy_tol,&Params::goal_yaw_tol_deg}) {
        Params changed;
        changed.*field+=.01;
        try { mnProfile(changed,"d05c3t"); assert(false); } catch (const std::invalid_argument&) {}
        Controller probe;
        probe.cfg=timed;
        assert(probe.d05C3Active(true));
        probe.cfg.*field+=.01;
        assert(!probe.d05C3Active(true));
        assert(probe.d05C3Active());
    }
    assert(selected.max_v==.45 && selected.accel_v==.45 && selected.max_w==.60);
    assert(selected.rest_hold_s==ordinary.rest_hold_s && selected.steering_preview_s==ordinary.steering_preview_s);
    assert(selected.lookahead_obs_m==ordinary.lookahead_obs_m && selected.obstacle_margin==ordinary.obstacle_margin);
    for (auto field : {&Params::max_v,&Params::accel_v,&Params::max_w}) {
        Params changed;
        changed.*field+=.01;
        try { mnProfile(changed,"d05c3"); assert(false); } catch (const std::invalid_argument&) {}
    }
    for (bool first : {true,false}) {
        assert(allowRoofCommand("d05c3",true,false,false,first));
        assert(!allowRoofCommand("d05c3",false,false,false,first));
        assert(!allowRoofCommand("d05c3",true,true,false,first));
        assert(!allowRoofCommand("d05c3",true,false,true,first));
        assert(allowRoofCommand("d05c3t",true,false,false,first));
        assert(!allowRoofCommand("d05c3t",false,false,false,first));
        assert(!allowRoofCommand("d05c3t",true,true,false,first));
        assert(!allowRoofCommand("d05c3t",true,false,true,first));
        assert(allowRoofCommand("d06",true,first,false,first));
        assert(!allowRoofCommand("d06",true,!first,false,first));
    }
    Controller c;
    assert(!c.d05C3Active());
    c.cfg=selected;
    assert(c.d05C3Active());
    c.start({},{{},{1.,0}},true);
    assert(!c.d05C3Active());
    // 普通两姿态进站，直线升至 C3，末段仍使用标准制动曲线。
    c.start({},{{},{1.76,0}});
    assert(c.d05C3Active());
    double last=0.;
    for (int i=0;i<55;++i) {
        double v=c.step({},{last,0},i*.02,{},i*.02).v;
        assert(std::abs(v-std::min(.45,last+.009))<1e-9);
        last=v;
    }
    c.start({},{{},{.20,0}});
    c.previous=.1;
    assert(std::abs(c.step({.15,0},{.1,0},2,{},2).v-1.65*.05)<1e-9);
    for (double yaw : {1.57,-1.57,-1.57}) {
        c.start({},{{},{0,0,yaw}});
        Twist u=c.step({}, {},3,{},3);
        assert(u.v==0 && u.w==std::copysign(.60,yaw));
        assert(zero(c.step({0,0,yaw},{},4,{},4)));
        assert(zero(c.step({0,0,yaw},{},4.99,{},4.99)) && c.state=="MOVING");
        assert(zero(c.step({0,0,yaw},{},5,{},5)) && c.state=="ARRIVED");
    }
    RoofTrip trip;
    assert(trip.begin(1,true,3));
    c.start({},{{},{1.76,0}});
    for (Stamp n=1;n<=3;++n) {
        assert(trip.scan(c,{},{{.9,0}},n));
        const auto u=trip.step(c,{}, {},n,{},n);
        if (n<3) assert(u.v>0 && trip.active());
        else assert(zero(u) && trip.result=="OBSTACLE");
    }
    assert(c.path.empty() && !trip.begin(1,true,3));
}

int main() {
    const Params old;
    assert(mnProfile(old,"").max_v==old.max_v);
    Controller home;
    home.cfg=mnProfile(old,"d06");
    assert(home.cfg.max_v==.60 && home.cfg.accel_v==.30 && home.cfg.steering_preview_s==.50);
    assert(home.cfg.lookahead_obs_m==old.lookahead_obs_m && old.steering_preview_s==.30);
    assert(mnProfile(old,"v4").steering_preview_s==.30);
    home.start({},{{25,0}},true);
    assert(zero(home.track({}, {},0)) && home.line_pending_scan);
    home.previous=.60;
    auto cruise=home.track({0,.01,0},{.60,0},.02);
    assert(cruise.v==.60 && std::abs(cruise.w+.60*.02/(.45*.45+.01*.01))<1e-8);
    assert(home.obstacle({},{{1.5,0}}));
    assert(!home.obstacle({},{{2.1,0}}));
    home.cfg=old;
    home.start({},{{},{2,0}});
    home.previous=.30;
    assert(home.track({}, {},.04).v==.30 && home.cfg.steering_preview_s==.30);
    assert(mnProfile(old,"v4").max_v==.60 && mnProfile(old,"v4").accel_v==old.accel_v);
    assert(mnProfile(old,"c4").max_v==.60 && mnProfile(old,"c4").accel_v==.60);
    assert(mnProfile(old,"c2").max_v==.40 && mnProfile(old,"c3").max_w==old.max_w);
    assert(mnProfile(old,"c1").rest_hold_s==old.rest_hold_s);
    try { mnProfile(old,"c5"); assert(false); } catch (const std::invalid_argument&) {}
    Controller fast;
    fast.cfg=mnProfile(old,"c4");
    fast.start({},{{0,0},{4,0}},true);
    double last=0;
    for (int i=0; i<60; ++i) {
        auto u=fast.track({},{last,0},i*.02);
        assert(u.v>=0 && u.v<=.60 && u.v-last<=.01200001);
        last=u.v;
    }
    assert(last>.59);
    assert(zero(fast.stop()));
    d05C3();
    continuousEntry();
    scanConfirmation();
    for (bool first : {true,false}) {
        Controller car;
        RoofTrip roof;
        assert(!roof.begin(1,false) && roof.result=="REJECTED");
        assert(roof.begin(2,true) && !roof.begin(3,true));
        car.start({},{{},{2,0}});
        if (!first) assert(roof.observe(car,car.step({}, {},0,{},0)).v>0);
        assert(zero(roof.observe(car,car.step({}, {},1,{{1,0}},1))));
        assert(roof.result=="OBSTACLE" && car.path.empty() && car.state=="IDLE");
        assert(!roof.begin(2,true) && zero(car.step({}, {},6,{},6)));
        roof.cancel(car,"CANCELLED");
        assert(roof.result=="OBSTACLE");
        assert(roof.begin(4,true));
        car.state="ARRIVED";
        assert(zero(roof.observe(car,{})) && roof.result=="ARRIVED");
    }
    terminalPreview();
    Controller c;
    assert(c.state=="IDLE" && zero(c.step({}, {},0,{},0)));
    c.start({0,0,1},{{1,0,-1}});
    Twist u=c.step({0,0,1},{},0,{},0);
    assert(u.v==0 && u.w<0);
    Pose turned{.01,.01,-.01};
    assert(c.step(turned,{},.02,{},.02).v>0 && dist(c.path.front(),turned)==0);
    drive({0,0,2},{{1,0,-1}});
    drive({},{{0,0,1}});
    drive({},{{0,0,0},{0,0,-2}});
    Path curve{{},{},{.001,0},{.5,0},{.55,.01},{.7,.1},{.8,.25},{.8,1,-1}};
    Path samples=resamplePath(curve,.05);
    assert(std::abs(samples[1].x-.05)<1e-9 && samples[0].yaw==0);
    for (size_t i=1; i<samples.size(); ++i) assert(dist(samples[i-1],samples[i])<=.050001);
    drive({0,-.12,.4},curve);
    drive({},{{0,0},{1,0},{1,1},{0,1},{0,0,1}});

    c.start({},{{3,0}});
    assert(c.step({}, {},0,{{2.04,0}},0).v>0);  // 前方 1.5 m 加膨胀半径之外
    assert(c.obstacle({},{{2.035,0}}));
    assert(c.obstacle({},{{-.536,0}}));
    assert(!c.obstacle({},{{-.54,0}}));
    assert(zero(c.step({},u,.02,{{.725,.536}},.02)) && c.state=="MOVING");
    assert(zero(c.step({},{},1,{},1)));
    c.start({},{{4,0}});
    assert(zero(c.step({},{},3,{},2.99)));  // 控制时钟不能代替新的清障帧
    assert(zero(c.step({},{},3,{{1,0}},3)));
    assert(zero(c.step({},{},4,{},4)));
    assert(c.step({},{},6,{},6).v>0 && c.state=="MOVING");
    assert(zero(c.stop()) && c.state=="IDLE" && c.path.empty());
    assert(zero(c.step({},{},7,{},7)));

    c.start({},{{0,0}});
    for (int i=0; i<100; ++i) c.step({}, {},8,{},8+i*.02);
    assert(c.state=="MOVING");  // 同一帧里程计不能累计停稳时间
    c.step({}, {.02,0},9,{},9);
    c.step({}, {},10,{},10);
    assert(c.state=="MOVING");
    c.step({}, {},11,{},11);
    assert(c.state=="ARRIVED");
    c.start({},curve);
    assert(c.step({}, {},12,{},12).v>0);
    c.start({},{{0,1}});
    u=c.step({}, {},13,{},13);
    assert(u.v==0 && u.w>0);

    // 刹车后滑过终点 52 mm，不能掉头，仍需停稳满 1 s。
    c.start({},{{.2,0}});
    assert(c.step({}, {},14,{},14).v>0);
    assert(zero(c.step({.19,0},{.1,0},14.1,{},14.1)) && c.aligning);
    assert(zero(c.step({.252,0},{},15,{},15)) && c.state=="MOVING");
    assert(zero(c.step({.252,0},{},16,{},16)) && c.state=="ARRIVED");
    // 一帧直接越过刹车点，按目标 yaw 转正，不能按目标位置掉头。
    c.start({},{{0,0},{.2,0,-.1}});
    u=c.step({.252,0},{},17,{},17);
    assert(c.aligning && u.v==0 && std::abs(u.w+.16)<1e-9);

    // 默认 3° 容差下比例项已超过下限，缩小测试容差覆盖最小角速度分支。
    c.cfg.goal_yaw_tol_deg=1.;
    c.start({},{{0,0,-.025}});
    assert(c.step({},{},18,{},18).w==-.06);
    c.cfg.max_w=.04;
    assert(c.step({},{},19,{},19).w==-.04);
}
