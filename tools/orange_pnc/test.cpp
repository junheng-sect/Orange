#include "safety.hpp"
#include <cassert>
#include <iostream>
using namespace pnc;
int main() {
    std::vector<Point> points;
    for (int i=0;i<=20;++i) points.emplace_back(Pose{i*.05,0,0},max_v,max_w);
    Path path(points);
    Controller scan(path,true), strict(path);
    const Pose offset{0,.06283,pi/30};
    assert(scan.startAllowed(offset) && !strict.startAllowed(offset));
    assert(!scan.startAllowed({0,.101,0}) && !scan.startAllowed({0,0,.53}));
    assert(!scan.startAllowed({1.,0,0}));
    assert(matchesScanPoint(offset,{0,.06283,pi/30+2*pi}));
    assert(!matchesScanPoint(offset,{0,.063,pi/30}));
    for (int i=0;i<=20;++i) scan.step(.02*i,{i*.05,0,0},{});
    assert(scan.phase==Phase::brake);
    for (int i=1;i<110;++i) {
        auto u=scan.step(.4+i*.02,{.937,.0,pi/30},{});
        assert(u.v==0 && u.w==0);
        if (i<100) assert(scan.phase!=Phase::arrived);
    }
    assert(scan.phase==Phase::arrived);
    Controller early(path,true);
    for (int i=0;i<120;++i) early.step(.02*i,{0,0,0},{});
    assert(early.phase==Phase::tracking);
    early.step(2.4,{0,.101,0},{});
    assert(early.phase==Phase::fault);
    auto bad=points;
    for (double v : {-.15,.16,0.,std::nan("")}) {
        bad[3].v=v;
        try { Path x(bad); assert(false); } catch (std::invalid_argument&) {}
    }
    bad=points;
    bad[2].x=bad[1].x;
    try { Path x(bad); assert(false); } catch (std::invalid_argument&) {}
    assert(path.project({.9,0,0},0).s<=.220001);
    Controller c(path);
    assert(c.step(0,{0,.02,0},{}).w<0);
    assert(c.step(.02,{0,.101,0},{}).v==0 && c.phase==Phase::fault);
    assert(c.step(.04,{0,0,0},{}).v==0);
    Controller late(path);
    late.step(0,{0,0,0},{});
    assert(late.step(.13,{0,0,0},{}).v>0 && late.phase!=Phase::fault);
    for (double edge : {.06, .09, .11, .12, .30, .50})
    for (double gap : {edge-1e-6, edge, edge+1e-6}) {
        LoopStats stats;
        assert(stats.observe(gap)==(gap>.5));
        assert(stats.count==(gap>.06 ? 1u : 0u));
        CommandLease lease;
        assert(lease.renew(0,0,0));
        assert(lease.expired(gap)==(gap>.5));
        assert(lease.renew(gap,gap,gap)==(gap<=.5));
        Controller timed(path);
        timed.step(0,{0,0,0},{});
        timed.step(gap,{0,0,0},{});
        assert((timed.phase==Phase::fault)==(gap>.5));
        if (gap>.5) assert(timed.step(gap+.01,{0,0,0},{}).v==0);
        Interlock hb; hb.heartbeat=0;
        assert(hb.stop(gap,false,false,false)==(gap>.5));
    }
    for (double gap : {scan_timeout-1e-6, scan_timeout, scan_timeout+1e-6}) {
        Stamp sensor;
        assert(sensor.update(1., 1., 0.));
        assert(sensor.fresh(gap)==(gap<=scan_timeout));
    }
    Stamp lower;
    assert(!lowerReady(false,false,false,lower,0));
    assert(lowerReady(true,false,false,lower,0));
    for (bool laser : {false,true}) {
        lower=Stamp{};
        assert(!lowerReady(laser,true,false,lower,0));
        assert(lower.update(1.,1.,0));
        assert(lowerReady(laser,true,false,lower,scan_timeout));
        assert(!lowerReady(laser,true,true,lower,0.1));
        assert(!lowerReady(laser,true,false,lower,scan_timeout+1e-6));
        assert(lower.update(2.,2.,1.));
        assert(lowerReady(laser,true,false,lower,1.));
    }
    CommandLease stale;
    assert(!stale.renew(.4,0,.501));
    assert(!stale.renew(0,.4,.501));
    Grid grid{80,80,-2,-2,.05,std::vector<int8_t>(6400)};
    assert(gridClear(grid,path));
    assert(pathInBounds(grid,path));
    assert(!grid.contains({-1.6,0,0}));
    assert(!grid.free({-1.6,0,0}));
    for (int8_t value : {-1,50,100}) {
        grid.cells[40*80+60]=value;
        assert(pathInBounds(grid,path));
        assert(!gridClear(grid,path));
        assert(brakeClearance(grid,{}, {1.,0,0},{},{})<0.);
    }
    grid.cells[40*80+60]=0;
    assert(blocked(path,0,{0,0,0},{{1.15,.1,0}}));
    assert(!blocked(path,0,{0,0,0},{{1.,.65,0}}));
    assert(brakeClearance(grid,{{.65,0,0}},{0,0,0},{.15,.4},{.15,.4})<margin);
    assert(brakeClearance(grid,{{.84,0,0}},{0,0,0},{.15,0},{.15,0})>margin);
    assert(reflectedTwist({.0175,-.005336},{.035,-.010672},true));
    assert(reflectedTwist({.0125,0},{.05,0},true));
    assert(!reflectedTwist({.0175,-.005336},{.035,-.010672},false));
    assert(!reflectedTwist({.0175,.005336},{.035,-.010672},true));
    assert(!reflectedTwist({.035,.005336},{.035,.010672},true));
    DriverEnvelope envelope;
    envelope.include({.038393,-.103466});
    assert(envelope.permits({.038393,-.101373}));
    assert(!envelope.permits({.038393,.101373}));
    assert(!envelope.permits({.039,-.101373}));
    assert(!envelope.permits({-.01,0}));
    assert(!envelope.permits({.038393,-.11}));
    DriverEnvelope ramp;
    ramp.include({.12,.006});
    ramp.decelerating({.12,.186},{.12,.162});
    assert(ramp.permits({.12,.162}));
    assert(!ramp.permits({.12,.190}));
    assert(!ramp.permits({.12,-.162}));
    Stamp stamp;
    assert(!stamp.fresh(0) && stamp.update(30,30.1,0));
    assert(!stamp.update(30,30.1,.1) && !stamp.update(29,30,.1));
    assert(stamp.fresh(.2) && !stamp.fresh(.26));
    Interlock lock;
    lock.heartbeat=1;
    assert(lock.stop(1,false,true,false));
    assert(lock.stop(1.1,false,false,true));
    lock.heartbeat=4;
    assert(lock.stop(4,false,false,false));
    assert(!lock.stop(4,false,false,true));
    assert(!lock.stop(4.31,false,false,false));
    assert(lock.stop(4.501,false,false,false));
    lock.heartbeat=5;
    assert(lock.stop(5,false,false,true));
    Interlock hard;
    hard.heartbeat=5;
    assert(hard.stop(5,true,false,false) && hard.stop(5,false,false,true));
    std::cout<<"path, bounds, brake, obstacle, stamps, pause and watchdog OK\n";
}
