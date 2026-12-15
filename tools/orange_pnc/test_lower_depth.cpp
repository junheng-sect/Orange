#include "lower_depth.hpp"
#include <cassert>
#include <iostream>
using namespace pnc;
using P=LowerProjection;
using R=LowerResult;
constexpr uint64_t ns=1797259525087054116ULL;

void projection() {
    float inf=std::numeric_limits<float>::infinity();
    assert(P::geometry(361,-1.57f,1.57f,.0087f));
    assert(!P::geometry(360,-1.57f,1.57f,.0087f));
    assert(!P::geometry(361,-1.57f,1.57f,.009f));
    assert(P::validRanges({inf,inf},.1,40));
    assert(P::validRanges({inf,.5f,inf},.1,40));
    for (float r:{-inf,0.f,-1.f,.1f,40.f,NAN})
        assert(!P::validRanges({inf,r},.1,40));
    assert(!P::validRanges({},.1,40));
    assert(!P::validRanges({inf},.1,inf));
    const double eps=1e-7;
    for (double d:{-eps,0.,eps}) {
        P low,high,range;
        low.add(1,0,lower_min_height+d);
        high.add(1,0,lower_max_height+d);
        range.add(lower_range+d,0,.4);
        assert(low.near==(d>=0) && high.near==(d<=0) && range.near==(d<=0));
        for (double sign:{-1.,1.})
            assert(P::central(sign*(lower_half_angle*pi/180.+d))==(d<=0));
    }
    for (int n:{99,100,101}) {
        P p;
        unsigned bins=0;
        for (unsigned i=0;i<P::bins;i++) {
            double a=P::start+(i+.5)*P::step;
            if (!P::central(a)) continue;
            ++bins;
            for (int j=0;j<n;j++) p.add(2*std::cos(a),2*std::sin(a),.25);
        }
        assert(bins==81 && p.minimum()==unsigned(n));
        assert((p.failure()==nullptr)==(n>=100));
        p.add(.25,1.2,.4);  // near hit outside the center window
        assert(std::string(p.failure())=="near_point");
    }
    P bad;
    assert(std::string(bad.failure())=="sparse_cloud");
    bad.add(NAN,1,1);
    assert(std::string(bad.failure())=="bad_cloud");
}
void pairing() {
    Stamp stamp;
    LowerDepth gate;
    const LowerProof clear{ns,nullptr,121,2.};
    assert(gate.scan(stamp,ns,ns,1.,false)==R::pending && !stamp.fresh(1.));
    gate.proof({ns-1,nullptr,121,2.});
    assert(gate.poll(stamp,ns,1.)==R::pending && stamp.rx<0);
    gate.proof(clear);
    assert(gate.poll(stamp,ns+50000000,1.05)==R::empty && gate.verified==1);
    assert(stamp.rx==1. && stamp.fresh(1.25) && !stamp.fresh(1.250001));
    assert(gate.scan(stamp,ns,ns,1.1,false)==R::invalid && gate.invalid);
    assert(gate.scan(stamp,ns-1,ns,1.1,true)==R::invalid);
    assert(gate.scan(stamp,ns+1,ns,1.1,true)==R::invalid);
    assert(gate.scan(stamp,ns+1,ns+1,1.1,true)==R::hit && !gate.invalid);
    assert(gate.scan(stamp,ns+2,ns+2,1.2,false)==R::pending);
    assert(gate.scan(stamp,ns+3,ns+3,1.3,true)==R::hit);
    gate.proof({ns+2,nullptr,150,2.});
    assert(gate.poll(stamp,ns+3,1.3)==R::pending && stamp.rx==1.3);
    gate.proof({ns+4,"near_point",250,2.});
    gate.scan(stamp,ns+4,ns+4,1.4,false);
    assert(gate.poll(stamp,ns+4,1.4)==R::invalid && stamp.rx==1.3 && gate.invalid);
    gate.proof({ns+5,nullptr,200,2.});
    gate.scan(stamp,ns+5,ns+5,1.5,false);
    assert(gate.poll(stamp,ns+5,1.5)==R::empty && !gate.invalid);
    assert(gate.verified==2 && gate.minimum==200);
    gate.scan(stamp,ns+6,ns+6,1.6,false);
    gate.proof({ns+7,nullptr,300,3.});
    assert(gate.poll(stamp,ns+7,1.6)==R::pending && stamp.rx==1.5 && gate.missed==1);
    assert(!stamp.fresh(1.76));
    for (uint64_t age:{249999999,250000000,250000001}) {
        LowerDepth check;
        Stamp s;
        assert(check.scan(s,ns,ns,1.,false)==R::pending);
        check.proof(clear);
        assert((check.poll(s,ns+age,1.+age*1e-9)==R::empty)==(age<=250000000));
    }
}
void backlog() {
    LowerDepth gate;
    Stamp stamp;
    assert(gate.scan(stamp,ns,ns,1.,true)==R::hit);
    // Fifty controller ticks without a single worker completion.
    for (uint64_t i=1;i<=50;i++) {
        const uint64_t t=ns+i*20000000;
        const double tick=1.+i*.02;
        gate.scan(stamp,t,t,tick,false);
        assert(gate.poll(stamp,t,tick)==R::pending && stamp.rx==1.);
        assert(gate.waiting.size()<=gate.capacity);
        assert(stamp.fresh(tick)==(i<=12));
    }
    for (uint64_t i=1;i<=30;i++) gate.proof({ns+i*20000000,nullptr,300,400.});
    assert(gate.proofs.size()==gate.capacity && gate.missed>0);
    assert(gate.poll(stamp,ns+1000000000,2.)==R::pending && !stamp.fresh(2.));
    gate.proof({ns+1000000000,nullptr,160,2.});
    assert(gate.poll(stamp,ns+1000000000,2.)==R::empty && stamp.fresh(2.));
}
void sparse() {
    Stamp stamp;
    LowerDepth gate;
    auto pair=[&](unsigned ms, const char* why, bool moving=true) {
        auto t=ns+ms*1000000ULL;
        double tick=ms/1000.;
        assert(gate.scan(stamp,t,t,tick,false)==R::pending);
        gate.proof({t,why,why ? 94u : 222u,1.});
        return gate.poll(stamp,t,tick,moving);
    };
    assert(pair(0,nullptr)==R::empty);
    assert(pair(100,"sparse_cloud")==R::sparse);
    assert(stamp.rx==0 && gate.sparse_count==1 && gate.sparse_min==94);
    assert(gate.ready(false,stamp,.34,true) && !gate.ready(false,stamp,.34,false));
    assert(!gate.ready(false,stamp,.351,true)); // loss of pairs
    assert(pair(300,"sparse_cloud")==R::sparse);
    assert(stamp.rx==0 && gate.ready(false,stamp,.40,true));
    assert(!gate.ready(false,stamp,.400001,true)); // no renewal
    assert(pair(350,nullptr)==R::empty && gate.sparse_at<0);
    assert(pair(450,"sparse_cloud")==R::sparse);
    assert(pair(460,"near_point")==R::invalid && !gate.ready(false,stamp,.46,true));
    assert(pair(470,nullptr)==R::empty);
    assert(pair(480,"sparse_cloud",false)==R::invalid);
}
int main() {
    sparse();
    projection(); pairing(); backlog();
    std::cout<<"Lower camera projection, exact stamp pairing and stalled producer OK\n";
}
